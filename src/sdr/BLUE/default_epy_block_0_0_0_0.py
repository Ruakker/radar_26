import numpy as np
from gnuradio import gr

class blk(gr.basic_block):
    """
    OTA 帧对齐与完整帧提取模块
    输出: 完整的 27 字节空口帧 (Access Code + Length + Payload)
    """
    def __init__(self):
        gr.basic_block.__init__(
            self,
            name='OTA Aligner & Full Frame Extractor',
            in_sig=[np.int8],
            out_sig=[np.uint8]
        )
        
        self.access_code_hex = "2F6F4C74B914492E"
        # 提前把 Access Code 转换为字节数组，方便后面拼接
        self.access_code_bytes = bytes.fromhex(self.access_code_hex)
        self.payload_bytes = 15
        
        # 依然保持 3 个比特的救命容错率
        self.threshold = 3 
        
        self.sync_word = int(self.access_code_hex, 16)
        self.sync_mask = (1 << 64) - 1
        
        # 帧头后需要收集的比特数: (Length重复两次计4字节 + Payload 15字节) * 8 = 152 bits
        self.total_bits = (4 + self.payload_bytes) * 8
        
        self.state = 0 
        self.shift_reg = 0
        self.buffer = np.zeros(self.total_bits, dtype=np.uint8)
        self.idx = 0
        self.out_queue = [] 
        self.match_count = 0

    def general_work(self, input_items, output_items):
        in_bits = input_items[0]
        out_bytes = output_items[0]
        
        in_idx = 0
        out_idx = 0
        
        while len(self.out_queue) > 0 and out_idx < len(out_bytes):
            out_bytes[out_idx] = self.out_queue.pop(0)
            out_idx += 1
            
        while in_idx < len(in_bits) and out_idx < len(out_bytes):
            
            # 安全判定：大于0即为1
            bit = 1 if in_bits[in_idx] > 0 else 0
            in_idx += 1
            
            if self.state == 0:
                self.shift_reg = ((self.shift_reg << 1) | bit) & self.sync_mask
                
                xor_val = self.shift_reg ^ self.sync_word
                errors = bin(xor_val).count('1')
                
                if errors <= self.threshold:
                    self.match_count += 1
                    # 监控探头：你可以根据需要注释掉这行打印
                    print(f"[OTA Block] 抓到帧头! 第 {self.match_count} 次匹配, 误码: {errors} bits")
                    
                    self.state = 1
                    self.idx = 0
                    self.shift_reg = 0 
                    
            elif self.state == 1:
                self.buffer[self.idx] = bit
                self.idx += 1
                
                if self.idx == self.total_bits:
                    # 此时 packed 里面是 19 个字节 (4字节 Length + 15字节 Payload)
                    packed = np.packbits(self.buffer)
                    
                    # =======================================================
                    # 核心修改：不再切片！
                    # 将 8 字节的 Access Code 与后面的 19 字节拼成完整的 27 字节
                    # =======================================================
                    full_frame = list(self.access_code_bytes) + list(packed)
                    
                    for b in full_frame:
                        if out_idx < len(out_bytes):
                            out_bytes[out_idx] = b
                            out_idx += 1
                        else:
                            self.out_queue.append(b)
                            
                    self.state = 0

        self.consume(0, in_idx)
        return out_idx
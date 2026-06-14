import numpy as np
from gnuradio import gr

class blk(gr.basic_block):
    """
    纯粹的干扰波侦听与 Payload 提取模块
    输出: 仅保留 15 字节的 Payload 连续数据流，供下游拼接
    """
    def __init__(self):
        gr.basic_block.__init__(
            self,
            name='Jammer Payload Extractor',
            in_sig=[np.int8],
            out_sig=[np.uint8]
        )
        
        # 1. 仅锁定干扰波专属 Access Code (千万别和信息波搞反)
        self.access_code_hex = "16E8D377151C712D"
        self.access_code_bytes = bytes.fromhex(self.access_code_hex)
        self.payload_bytes = 15
        
        self.threshold = 3 
        self.sync_word = int(self.access_code_hex, 16)
        self.sync_mask = (1 << 64) - 1
        
        # 同步头之后的位数：4 字节 Length 区 + 15 字节 Payload = 19 字节 = 152 bits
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
        
        # 优先清空输出队列中的缓存
        while len(self.out_queue) > 0 and out_idx < len(out_bytes):
            out_bytes[out_idx] = self.out_queue.pop(0)
            out_idx += 1
            
        while in_idx < len(in_bits) and out_idx < len(out_bytes):
            
            bit = 0 if in_bits[in_idx] > 0 else 1
            in_idx += 1
            
            if self.state == 0:
                # 状态 0: 滑动窗口寻找 Access Code
                self.shift_reg = ((self.shift_reg << 1) | bit) & self.sync_mask
                
                xor_val = self.shift_reg ^ self.sync_word
                errors = bin(xor_val).count('1')
                
                if errors <= self.threshold:
                    self.match_count += 1
                    self.state = 1
                    self.idx = 0
                    self.shift_reg = 0 
                    
            elif self.state == 1:
                # 状态 1: 截取紧跟在 Access Code 后面的 152 bits (19 Bytes)
                self.buffer[self.idx] = bit
                self.idx += 1
                
                if self.idx == self.total_bits:
                    # 将 152 个比特打包成 19 个字节
                    packed = np.packbits(self.buffer)
                    
                    # ==========================================================
                    # 核心修改区：只保留 Payload
                    # packed 的结构: [0:4] 是 00 0F 00 0F, [4:19] 是 15B Payload
                    # ==========================================================
                    payload = packed[4:19] 
                    
                    # 调试打印 (可选)
                    # print(f"[SDR RX] 捕获第 {self.match_count} 帧, 提取 Payload: {bytes(payload).hex().upper()}")
                    
                    # 动作：只将这 15 字节的 Payload 连续送入输出流
                    for b in payload:
                        if out_idx < len(out_bytes):
                            out_bytes[out_idx] = b
                            out_idx += 1
                        else:
                            self.out_queue.append(b)
                            
                    # 重置状态，寻找下一个空口帧
                    self.state = 0

        self.consume(0, in_idx)
        return out_idx

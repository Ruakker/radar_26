import numpy as np
from gnuradio import gr

class blk(gr.basic_block):
    """
    红方三级干扰波侦听模块
    功能：锁定 Access Code (2F6F4C74B914492E)，识别 66HERO 密码，重组 27 字节帧
    """
    def __init__(self):
        gr.basic_block.__init__(
            self,
            name='Jammer Level 3 Aligner',
            in_sig=[np.int8],
            out_sig=[np.uint8]
        )
        
        # 三级干扰波 Access Code
        self.access_code_hex = "2F6F4C74B914492E"
        self.access_code_bytes = bytes.fromhex(self.access_code_hex)
        self.sync_word = int(self.access_code_hex, 16)
        self.sync_mask = (1 << 64) - 1
        
        self.payload_bytes = 15
        self.threshold = 3  # 容错门限
        
        # 总比特数: (4字节Header + 15字节Payload) * 8 = 152 bits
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
        
        # 1. 优先清空积压的输出队列
        while len(self.out_queue) > 0 and out_idx < len(out_bytes):
            out_bytes[out_idx] = self.out_queue.pop(0)
            out_idx += 1
            
        # 2. 处理流式比特数据
        while in_idx < len(in_bits) and out_idx < len(out_bytes):
            # 获取比特逻辑 (三级干扰通常维持 0 if > 0 else 1)
            bit = 1 if in_bits[in_idx] > 0 else 0
            in_idx += 1
            
            # 状态 0: 寻找同步字
            if self.state == 0:
                self.shift_reg = ((self.shift_reg << 1) | bit) & self.sync_mask
                
                # 计算汉明距离
                xor_val = self.shift_reg ^ self.sync_word
                errors = bin(xor_val).count('1')
                
                if errors <= self.threshold:
                    self.match_count += 1
                    self.state = 1
                    self.idx = 0
                    self.shift_reg = 0 
                    
            # 状态 1: 填充 152 bits 的后续载荷
            elif self.state == 1:
                self.buffer[self.idx] = bit
                self.idx += 1
                
                if self.idx == self.total_bits:
                    # 将比特流打包为字节数组 (Length=19)
                    packed = np.packbits(self.buffer)
                    
                    # --- 核心修复：根据 HxD 截图对齐偏移量 ---
                    # Access Code 之后 (即 packed 数组内):
                    # 4字节 Header + 1字节 SOF + 2字节 Len + 1字节 Seq + 1字节 CRC8 + 2字节 CmdID = 11字节
                    # 因此密码起始于 index 11
                    password_bytes = packed[11:17] 
                    
                    try:
                        pwd_str = bytes(password_bytes).decode('ascii').strip('\x00')
                        # 仅在获取到有效字符时打印，避免干扰控制台
                        if pwd_str:
                            print(f"[EW RX-LV3] 截获成功! 第 {self.match_count} 次, 密码: {pwd_str}")
                    except:
                        pass
                    
                    # 重组成 27 字节的完整空口帧
                    full_frame = list(self.access_code_bytes) + list(packed)
                    for b in full_frame:
                        if out_idx < len(out_bytes):
                            out_bytes[out_idx] = b
                            out_idx += 1
                        else:
                            self.out_queue.append(b)
                            
                    self.state = 0 # 寻找下一帧

        self.consume(0, in_idx)
        return out_idx
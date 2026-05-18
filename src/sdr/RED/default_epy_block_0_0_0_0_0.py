import numpy as np
from gnuradio import gr

class blk(gr.basic_block):
    """
    纯粹的干扰波侦听与空口帧重组模块
    输出: 完整的 27 字节空口帧 (仅限干扰波)
    """
    def __init__(self):
        gr.basic_block.__init__(
            self,
            name='Jammer Aligner & Password Extractor',
            in_sig=[np.int8],
            out_sig=[np.uint8]
        )
        
        # 仅锁定干扰波专属 Access Code
        self.access_code_hex = "16E8D377151C712D"
        self.access_code_bytes = bytes.fromhex(self.access_code_hex)
        self.payload_bytes = 15
        
        self.threshold = 3 
        self.sync_word = int(self.access_code_hex, 16)
        self.sync_mask = (1 << 64) - 1
        
        # 152 bits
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
            
            bit = 1 if in_bits[in_idx] > 0 else 0
            in_idx += 1
            
            if self.state == 0:
                self.shift_reg = ((self.shift_reg << 1) | bit) & self.sync_mask
                
                xor_val = self.shift_reg ^ self.sync_word
                errors = bin(xor_val).count('1')
                
                if errors <= self.threshold:
                    self.match_count += 1
                    self.state = 1
                    self.idx = 0
                    self.shift_reg = 0 
                    
            elif self.state == 1:
                self.buffer[self.idx] = bit
                self.idx += 1
                
                if self.idx == self.total_bits:
                    packed = np.packbits(self.buffer)
                    
                    # 动作一：打印密码
                    password_bytes = packed[11:17]
                    try:
                        pwd_str = bytes(password_bytes).decode('ascii')
                        print(f"[EW RX] 截获干扰弹! 第 {self.match_count} 次匹配, 密码: {pwd_str}")
                    except:
                        pass
                    
                    # 动作二：组装完整 27 字节并推送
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
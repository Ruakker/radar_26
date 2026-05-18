import numpy as np
from gnuradio import gr

class blk(gr.basic_block):
    """
    二级干扰波侦听与空口帧重组模块
    功能：锁定 Access Code，识别 HERO66 密码，完整重组 27 字节空口帧
    """
    def __init__(self):  # 移除了参数传递，防止 GRC 生成空参数报错
        gr.basic_block.__init__(
            self,
            name='Jammer Level 2 Aligner',
            in_sig=[np.int8],
            out_sig=[np.uint8]
        )
        
        # 二级干扰波专属 Access Code (硬编码，防止参数为空报错)
        self.access_code_hex = "16E8D377151C712D"
        self.access_code_bytes = bytes.fromhex(self.access_code_hex)
        self.sync_word = int(self.access_code_hex, 16)
        self.sync_mask = (1 << 64) - 1
        
        self.payload_bytes = 15
        self.threshold = 3 
        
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
        
        # 1. 处理积压的输出队列
        while len(self.out_queue) > 0 and out_idx < len(out_bytes):
            out_bytes[out_idx] = self.out_queue.pop(0)
            out_idx += 1
            
        # 2. 处理输入的比特流
        while in_idx < len(in_bits) and out_idx < len(out_bytes):
            # 获取当前比特
            bit = 1 if in_bits[in_idx] > 0 else 0
            in_idx += 1
            
            # 状态 0: 寻找 Access Code (同步字)
            if self.state == 0:
                self.shift_reg = ((self.shift_reg << 1) | bit) & self.sync_mask
                
                # 计算汉明距离（允许 threshold 个比特误码）
                xor_val = self.shift_reg ^ self.sync_word
                errors = bin(xor_val).count('1')
                
                if errors <= self.threshold:
                    self.match_count += 1
                    self.state = 1
                    self.idx = 0
                    self.shift_reg = 0 # 清空寄存器准备下一帧
                    
            # 状态 1: 提取后续数据
            elif self.state == 1:
                self.buffer[self.idx] = bit
                self.idx += 1
                
                if self.idx == self.total_bits:
                    # 比特转字节
                    packed = np.packbits(self.buffer)
                    
                    # 提取 HERO66 密码 (通常在第 11-17 字节位置)
                    password_bytes = packed[11:17]
                    try:
                        pwd_str = bytes(password_bytes).decode('ascii')
                        print(f"[EW RX-LV2] 发现二级干扰! 次数: {self.match_count}, 密码: {pwd_str}")
                    except:
                        pass
                    
                    # 组装完整 27 字节帧并入队
                    full_frame = list(self.access_code_bytes) + list(packed)
                    for b in full_frame:
                        if out_idx < len(out_bytes):
                            out_bytes[out_idx] = b
                            out_idx += 1
                        else:
                            self.out_queue.append(b)
                            
                    self.state = 0 # 回到状态 0 寻找下一帧

        self.consume(0, in_idx)
        return out_idx
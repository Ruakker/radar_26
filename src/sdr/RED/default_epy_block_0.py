import numpy as np
from gnuradio import gr

class blk(gr.basic_block):
    def __init__(self):
        gr.basic_block.__init__(
            self,
            name='High-Speed OTA Aligner',
            in_sig=[np.int8],
            out_sig=[np.uint8]
        )
        self.access_code_hex = "2F6F4C74B914492E"
        self.access_code_bytes = np.frombuffer(bytes.fromhex(self.access_code_hex), dtype=np.uint8)
        self.sync_word = int(self.access_code_hex, 16)
        self.sync_mask = (1 << 64) - 1
        
        self.payload_bytes = 15
        self.total_bits = (4 + self.payload_bytes) * 8
        self.state = 0 
        self.shift_reg = 0
        self.idx = 0
        self.buffer = np.zeros(self.total_bits, dtype=np.uint8)
        self.out_queue = bytearray() # 使用 bytearray 存储积压，效率更高

    def general_work(self, input_items, output_items):
        in_bits = input_items[0]
        out_bytes = output_items[0]
        
        in_idx = 0
        out_idx = 0
        
        # 1. 快速清空积压队列（使用 NumPy 批量操作）
        if len(self.out_queue) > 0:
            n = min(len(self.out_queue), len(out_bytes))
            out_bytes[:n] = np.frombuffer(self.out_queue[:n], dtype=np.uint8)
            del self.out_queue[:n]
            out_idx += n

        # 2. 优化循环（减少 Python 内部开销）
        # 这里虽然还是 while，但通过减少打印和简化拼接来提速
        while in_idx < len(in_bits) and out_idx < len(out_bytes):
            bit = 1 if in_bits[in_idx] > 0 else 0
            in_idx += 1
            
            if self.state == 0:
                self.shift_reg = ((self.shift_reg << 1) | bit) & self.sync_mask
                # 如果不需要实时纠错，直接用 == 判断比计算汉明距离快得多
                # 如果必须纠错，建议也只在必要时计算
                if (self.shift_reg ^ self.sync_word).bit_count() <= 3:
                    self.state = 1
                    self.idx = 0
                    self.shift_reg = 0 
                    
            elif self.state == 1:
                self.buffer[self.idx] = bit
                self.idx += 1
                
                if self.idx == self.total_bits:
                    packed = np.packbits(self.buffer)
                    # 批量合并：Access Code (8B) + Packed (19B) = 27B
                    full_frame = np.concatenate((self.access_code_bytes, packed))
                    
                    # 尽可能直接填入输出
                    remaining_out = len(out_bytes) - out_idx
                    if remaining_out >= 27:
                        out_bytes[out_idx:out_idx+27] = full_frame
                        out_idx += 27
                    else:
                        # 只有放不下时才进队列
                        out_bytes[out_idx:] = full_frame[:remaining_out]
                        self.out_queue.extend(full_frame[remaining_out:].tobytes())
                        out_idx = len(out_bytes)
                    
                    self.state = 0

        self.consume(0, in_idx)
        return out_idx
import zmq
import time
import argparse
import sys
import os
import random

def main():
    parser = argparse.ArgumentParser(description="RM 协议恶劣网络模拟器 (粘包/半包生成)")
    parser.add_argument("file_path", type=str, help="输入数据文件 (.bin)")
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--min_chunk", type=int, default=1, help="最小发送切片大小 (字节)")
    parser.add_argument("--max_chunk", type=int, default=60, help="最大发送切片大小 (字节)")
    parser.add_argument("--rate", type=float, default=20.0, help="发送频率 Hz")
    
    args = parser.parse_args()

    if not os.path.exists(args.file_path):
        print(f"[Error] 文件未找到: {args.file_path}")
        return

    context = zmq.Context()
    socket = context.socket(zmq.PUSH)
    socket.bind(f"tcp://*:{args.port}")
    
    print(f"[Chaos] 开始发送乱序流... 端口: {args.port}")
    print(f"[Chaos] 切片大小范围: {args.min_chunk} - {args.max_chunk} Bytes")

    interval = 1.0 / args.rate
    total_bytes_sent = 0

    try:
        with open(args.file_path, "rb") as f:
            while True:
                # 随机决定本次发送多少字节 (模拟 TCP 流的不确定性)
                chunk_size = random.randint(args.min_chunk, args.max_chunk)
                
                # 读取数据
                data = f.read(chunk_size)
                
                # 文件读完，循环回放
                if not data:
                    f.seek(0)
                    continue
                
                # 发送碎片
                socket.send(data)
                total_bytes_sent += len(data)

                # 打印状态 (使用 \r 刷新)
                print(f"\r>> 发送碎片: {len(data):3d} Bytes | 总流量: {total_bytes_sent} Bytes", end="")
                sys.stdout.flush()
                
                time.sleep(interval)

    except KeyboardInterrupt:
        print("\n[Stop] 停止发送")
    finally:
        socket.close()
        context.term()

if __name__ == "__main__":
    main()
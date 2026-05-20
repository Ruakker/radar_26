#!/usr/bin/env python3
"""Read a binary file and push it via ZMQ PUSH socket.

Usage:
    python3 push_binary_zmq.py <binary_file> [--endpoint tcp://127.0.0.1:5557] [--repeat] [--interval 0.1]
"""

import argparse
import sys
import time

import zmq


def main():
    parser = argparse.ArgumentParser(description="Push binary file via ZMQ")
    parser.add_argument("file", help="Path to binary file")
    parser.add_argument(
        "--endpoint",
        default="tcp://127.0.0.1:5557",
        help="ZMQ PUSH endpoint (default: tcp://127.0.0.1:5557)",
    )
    parser.add_argument(
        "--repeat", action="store_true", help="Send repeatedly until Ctrl+C"
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=0.1,
        help="Interval between sends in seconds (default: 0.1)",
    )
    args = parser.parse_args()

    with open(args.file, "rb") as f:
        data = f.read()

    if not data:
        print("Error: file is empty")
        sys.exit(1)

    print(f"File: {args.file} ({len(data)} bytes)")
    print(f"Endpoint: {args.endpoint}")

    ctx = zmq.Context()
    sock = ctx.socket(zmq.PUSH)
    sock.setsockopt(zmq.SNDHWM, 10)
    sock.connect(args.endpoint)

    try:
        if args.repeat:
            print(f"Sending repeatedly every {args.interval}s (Ctrl+C to stop)")
            count = 0
            while True:
                sock.send(data, zmq.NOBLOCK)
                count += 1
                print(f"\rSent #{count}", end="", flush=True)
                time.sleep(args.interval)
        else:
            sock.send(data, zmq.NOBLOCK)
            print(f"Sent {len(data)} bytes")
    except zmq.Again:
        print("Error: send would block (no consumer connected?)")
        sys.exit(1)
    except KeyboardInterrupt:
        print(f"\nStopped after {count} sends")
    finally:
        sock.close()
        ctx.term()


if __name__ == "__main__":
    main()

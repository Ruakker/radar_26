#!/usr/bin/env python3
"""屏幕录制脚本 - 使用 PIL ImageGrab 捕获，ffmpeg 编码。
用法: _screen_recorder.py <output.mp4> [fps]
"""

import sys
import signal
import subprocess
import time

from PIL import ImageGrab


def main():
    output = sys.argv[1] if len(sys.argv) > 1 else "/tmp/screen.mp4"
    fps = int(sys.argv[2]) if len(sys.argv) > 2 else 15

    img = ImageGrab.grab()
    w, h = img.size

    proc = subprocess.Popen(
        [
            "ffmpeg", "-y",
            "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-video_size", f"{w}x{h}",
            "-framerate", str(fps),
            "-i", "-",
            "-c:v", "libx264", "-preset", "ultrafast", "-crf", "23",
            "-pix_fmt", "yuv420p",
            output,
        ],
        stdin=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
    )

    running = True

    def on_signal(sig, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    interval = 1.0 / fps
    frames = 0
    start = time.monotonic()

    while running:
        t0 = time.monotonic()
        img = ImageGrab.grab()
        try:
            proc.stdin.write(img.tobytes())
        except BrokenPipeError:
            break
        frames += 1
        elapsed = time.monotonic() - t0
        if elapsed < interval:
            time.sleep(interval - elapsed)

    proc.stdin.close()
    proc.wait()
    total = time.monotonic() - start
    print(f"录制完成: {frames} 帧, {total:.1f}s, {frames/total:.1f}fps, 输出: {output}")


if __name__ == "__main__":
    main()

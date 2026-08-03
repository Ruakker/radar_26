#!/usr/bin/env python3
"""
用最新 best.pt 对离线视频跑 pose 检测，输出带检测框+关键点的效果视频。

用法:
    python scripts/run_pose_video.py <video1> <video2> ... [--conf 0.1] [--limit N]
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np
from ultralytics import YOLO

MODEL_PATH = "/home/hero/projects/HERO_Radar/training_workspace/laser_detector/runs/pose/train/weights/best.pt"

COLORS = {
    0: (0, 215, 255),    # grey   -> 蓝框
    1: (60, 60, 255),    # colored-> 红框
}


def draw_det(frame, cls, conf, box, kpts, kconf, orig_wh):
    """画单个检测: 框 + 中心关键点。box/kpts 已在原图坐标。"""
    x1, y1, x2, y2 = box
    color = COLORS.get(int(cls), (0, 255, 0))
    label = f"cls{int(cls)} {conf:.2f}"

    # 检测框
    cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)

    # 左上角标签
    (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
    cv2.rectangle(frame, (int(x1), int(y1) - th - 8), (int(x1) + tw + 4, int(y1)), color, -1)
    cv2.putText(frame, label, (int(x1) + 2, int(y1) - 5), cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (0, 0, 0), 2, cv2.LINE_AA)

    # 关键点（1 个, 中心）: 画十字 + 小圆
    if kpts is not None and len(kpts) > 0:
        kx, ky = kpts[0]
        if 0 <= kx < orig_wh[0] and 0 <= ky < orig_wh[1]:
            kx, ky = int(kx), int(ky)
            cv2.circle(frame, (kx, ky), 5, color, -1)
            cv2.line(frame, (kx - 10, ky), (kx + 10, ky), (255, 255, 255), 1)
            cv2.line(frame, (kx, ky - 10), (kx, ky + 10), (255, 255, 255), 1)
            kc = kconf[0] if kconf is not None and len(kconf) > 0 else conf
            cv2.putText(frame, f"kpt {kc:.2f}", (kx + 12, ky - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)


def process_video(model, video_path, out_path, conf=0.1, max_det=1, limit=None):
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        print(f"[ERROR] 无法打开视频: {video_path}")
        return False

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS) or 20.0
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

    writer = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*'mp4v'), fps, (w, h))
    if not writer.isOpened():
        print(f"[ERROR] 无法写入输出视频: {out_path}")
        cap.release()
        return False

    n = 0
    t0 = time.time()
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        n += 1
        if limit and n > limit:
            break

        # 推理: 与 C++ 端一致 (imgsz=1024, conf=0.1, 仅取最高置信度)
        results = model.predict(frame, imgsz=1024, conf=conf, max_det=max_det,
                                verbose=False)

        if len(results) > 0 and results[0].boxes is not None and len(results[0].boxes) > 0:
            r = results[0]
            boxes = r.boxes.xyxy.cpu().numpy()
            confs = r.boxes.conf.cpu().numpy()
            clss = r.boxes.cls.cpu().numpy()
            # 关键点: [N, k, 2] 归一化坐标
            kpts_norm = r.keypoints.xy.cpu().numpy() if (r.keypoints is not None
                                                         and r.keypoints.xy is not None) else None
            kconf = r.keypoints.conf.cpu().numpy() if (r.keypoints is not None
                                                       and r.keypoints.conf is not None) else None

            for i in range(len(boxes)):
                kp = kpts_norm[i] * np.array([w, h]) if kpts_norm is not None else None
                draw_det(frame, clss[i], confs[i], boxes[i], kp,
                         kconf[i] if kconf is not None else None, (w, h))

        writer.write(frame)
        if n % 250 == 0:
            elapsed = time.time() - t0
            print(f"  [{os.path.basename(video_path)}] {n}/{total or '?'} 帧, "
                  f"{elapsed:.1f}s, {n/elapsed:.1f} fps", flush=True)

    cap.release()
    writer.release()
    dt = time.time() - t0
    print(f"[DONE] {os.path.basename(video_path)}: {n} 帧, {dt:.1f}s, {n/dt:.1f} fps -> {out_path}")
    return True


def main():
    ap = argparse.ArgumentParser(description="用 best.pt 跑离线视频 pose 检测")
    ap.add_argument("videos", nargs="+", help="输入视频路径")
    ap.add_argument("--conf", type=float, default=0.1, help="置信度阈值 (默认 0.1)")
    ap.add_argument("--max-det", type=int, default=1, help="每帧最多检测数 (默认 1, 最高置信度)")
    ap.add_argument("--limit", type=int, default=None, help="只处理前 N 帧 (调试用)")
    ap.add_argument("--out-dir", type=str, default="/home/hero/projects/国赛雷达日志/record_8_3/aerial_locker/",
                    help="输出目录")
    ap.add_argument("--suffix", type=str, default="_pose_det", help="输出文件名后缀")
    args = ap.parse_args()

    print(f"加载模型: {MODEL_PATH}")
    model = YOLO(MODEL_PATH)
    print(f"模型就绪. conf={args.conf}, max_det={args.max_det}")

    for v in args.videos:
        if not os.path.exists(v):
            print(f"[WARN] 跳过不存在: {v}")
            continue
        base = os.path.splitext(os.path.basename(v))[0]
        out = os.path.join(args.out_dir, f"{base}{args.suffix}.mp4")
        print(f"\n>>> 处理: {v}\n    输出: {out}")
        process_video(model, v, out, conf=args.conf, max_det=args.max_det, limit=args.limit)

    print("\n全部完成.")


if __name__ == "__main__":
    main()

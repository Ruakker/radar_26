#!/usr/bin/env python3
"""
使用 armor_detector 的 TensorRT engine 模型对 aerial_locker 内录视频
进行推理，按置信度/时间间隔/相似度去重后导出图片和 YOLO 标注标签。

用法:
    python3 scripts/trt_label_export.py
    python3 scripts/trt_label_export.py --conf 0.03 --interval 10 --iou-thres 0.4
    python3 scripts/trt_label_export.py --output /path/to/output --vis  # 同时画可视化
"""

import argparse
import ctypes
import json
import os
import struct
import sys
from pathlib import Path

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# CUDA runtime via ctypes (libcudart.so)
# ---------------------------------------------------------------------------
_cudart = ctypes.CDLL("libcudart.so")

_cudart.cudaMalloc.restype = ctypes.c_int
_cudart.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]

_cudart.cudaFree.restype = ctypes.c_int
_cudart.cudaFree.argtypes = [ctypes.c_void_p]

_cudart.cudaMemcpy.restype = ctypes.c_int
_cudart.cudaMemcpy.argtypes = [
    ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int
]
cudaMemcpyHostToDevice = 1
cudaMemcpyDeviceToHost = 2

_cudart.cudaStreamCreate.restype = ctypes.c_int
_cudart.cudaStreamCreate.argtypes = [ctypes.POINTER(ctypes.c_void_p)]

_cudart.cudaStreamSynchronize.restype = ctypes.c_int
_cudart.cudaStreamSynchronize.argtypes = [ctypes.c_void_p]

_cudart.cudaStreamDestroy.restype = ctypes.c_int
_cudart.cudaStreamDestroy.argtypes = [ctypes.c_void_p]

_cudart.cudaGetErrorString.restype = ctypes.c_char_p
_cudart.cudaGetErrorString.argtypes = [ctypes.c_int]


def _check_cuda(err: int, msg: str = ""):
    if err != 0:
        err_str = _cudart.cudaGetErrorString(err).decode()
        raise RuntimeError(f"CUDA error ({msg}): {err_str} (code {err})")


# ---------------------------------------------------------------------------
# TensorRT engine + inference
# ---------------------------------------------------------------------------
# Ultralytics YOLO export prepends JSON metadata before the "ftrt" magic.
_TRT_MAGIC = struct.unpack("<I", b"ftrt")[0]  # 0x74727466


def load_engine(engine_path: str):
    """Load a TensorRT engine, skipping any ultralytics JSON prefix."""
    import tensorrt as trt

    with open(engine_path, "rb") as f:
        data = f.read()

    # Search for TRT magic "ftrt"
    offset = 0
    for i in range(len(data) - 4):
        magic = struct.unpack_from("<I", data, i)[0]
        if magic == _TRT_MAGIC:
            offset = i
            break
    if offset > 0:
        print(f"[INFO] TRT magic found at offset {offset}, engine size {len(data) - offset}")

    logger = trt.Logger(trt.Logger.WARNING)
    runtime = trt.Runtime(logger)
    engine = runtime.deserialize_cuda_engine(data[offset:])
    print(f"[INFO] Engine loaded: {engine_path}")
    return engine


def get_io_info(engine):
    """Return (input_name, input_shape, input_dtype, output_name, output_shape, output_dtype)."""
    import tensorrt as trt
    input_name, output_name = None, None
    for i in range(engine.num_io_tensors):
        name = engine.get_tensor_name(i)
        mode = engine.get_tensor_mode(name)
        if mode == trt.TensorIOMode.INPUT:
            input_name = name
        else:
            output_name = name
    input_shape = list(engine.get_tensor_shape(input_name))
    output_shape = list(engine.get_tensor_shape(output_name))
    # Replace -1 (dynamic) dims with 1 for size computation
    input_shape_safe = tuple(d if d >= 0 else 1 for d in input_shape)
    output_shape_safe = tuple(d if d >= 0 else 1 for d in output_shape)
    input_dtype = engine.get_tensor_dtype(input_name)
    output_dtype = engine.get_tensor_dtype(output_name)
    return input_name, input_shape_safe, input_dtype, output_name, output_shape_safe, output_dtype


def volume(shape):
    v = 1
    for d in shape:
        if d == -1:
            d = 1
        v *= d
    return v


class TrtInference:
    """Minimal TensorRT inference wrapper (single input, single output, float32)."""

    def __init__(self, engine_path: str):
        import tensorrt as trt

        self.engine = load_engine(engine_path)
        self.context = self.engine.create_execution_context()

        (self.input_name, self.input_shape, self.input_dtype,
         self.output_name, self.output_shape, self.output_dtype) = get_io_info(self.engine)

        print(f"[INFO] Input : {self.input_name} {self.input_shape} dtype={self.input_dtype}")
        print(f"[INFO] Output: {self.output_name} {self.output_shape} dtype={self.output_dtype}")

        # Allow dynamic batch / h/w if set
        self.input_bytes = volume(self.input_shape) * _dtype_bytes(self.input_dtype)
        self.output_bytes = volume(self.output_shape) * _dtype_bytes(self.output_dtype)

        # Allocate device memory
        self.input_dev = _cuda_malloc(self.input_bytes)
        self.output_dev = _cuda_malloc(self.output_bytes)

        # CUDA stream
        self.stream = ctypes.c_void_p()
        _check_cuda(_cudart.cudaStreamCreate(ctypes.byref(self.stream)), "cudaStreamCreate")

    def set_input_shape(self, h: int, w: int):
        """Set dynamic input spatial dimensions (for NHWC/NCHW models)."""
        import tensorrt as trt

        shape = list(self.input_shape)
        if len(shape) == 4:
            # Assume static N and C
            shape[2] = h
            shape[3] = w
            self.context.set_input_shape(self.input_name, trt.Dims4(*shape))
            self.input_shape = self.context.get_tensor_shape(self.input_name)
            actual_bytes = volume(self.input_shape) * _dtype_bytes(self.input_dtype)
            if actual_bytes > self.input_bytes:
                _check_cuda(_cudart.cudaFree(self.input_dev), "cudaFree(input_dev)")
                self.input_dev = _cuda_malloc(actual_bytes)
                self.input_bytes = actual_bytes

    def infer(self, input_data: np.ndarray) -> np.ndarray:
        """Run inference. input_data must be contiguous float32 in the right shape."""
        import tensorrt as trt

        # Upload input
        nbytes = input_data.nbytes
        _check_cuda(
            _cudart.cudaMemcpy(
                self.input_dev, input_data.ctypes.data_as(ctypes.c_void_p),
                nbytes, cudaMemcpyHostToDevice,
            ),
            "cudaMemcpy H2D (input)",
        )

        self.context.set_tensor_address(self.input_name, self.input_dev.value)
        self.context.set_tensor_address(self.output_name, self.output_dev.value)

        if not self.context.execute_async_v3(self.stream.value):
            raise RuntimeError("TensorRT execute_async_v3 failed")

        # Download output
        output = np.empty(self.output_shape, dtype=_trt_dtype_to_np(self.output_dtype))
        _check_cuda(
            _cudart.cudaMemcpy(
                output.ctypes.data_as(ctypes.c_void_p), self.output_dev,
                output.nbytes, cudaMemcpyDeviceToHost,
            ),
            "cudaMemcpy D2H (output)",
        )
        _check_cuda(_cudart.cudaStreamSynchronize(self.stream.value), "cudaStreamSynchronize")

        return output

    def __del__(self):
        for ptr, name in [
            (self.input_dev, "input_dev"),
            (self.output_dev, "output_dev"),
        ]:
            if ptr and ptr.value:
                _cudart.cudaFree(ptr)
        if self.stream and self.stream.value:
            _cudart.cudaStreamDestroy(self.stream)


def _cuda_malloc(nbytes: int) -> ctypes.c_void_p:
    p = ctypes.c_void_p()
    _check_cuda(_cudart.cudaMalloc(ctypes.byref(p), nbytes), "cudaMalloc")
    return p


def _dtype_bytes(trt_dtype) -> int:
    import tensorrt as trt
    return {
        trt.DataType.FLOAT: 4,
        trt.DataType.HALF: 2,
        trt.DataType.INT8: 1,
        trt.DataType.INT32: 4,
        trt.DataType.BOOL: 1,
    }.get(trt_dtype, 4)


def _trt_dtype_to_np(trt_dtype):
    import tensorrt as trt
    return {
        trt.DataType.FLOAT: np.float32,
        trt.DataType.HALF: np.float16,
        trt.DataType.INT8: np.int8,
        trt.DataType.INT32: np.int32,
        trt.DataType.BOOL: np.bool_,
    }.get(trt_dtype, np.float32)


# ---------------------------------------------------------------------------
# Preprocessing (mirrors the C++ letterbox logic)
# ---------------------------------------------------------------------------
def letterbox_preprocess(
    bgr: np.ndarray,
    target_w: int,
    target_h: int,
    input_rgb: bool = True,
) -> tuple[np.ndarray, dict]:
    """
    Resize + pad (letterbox), optionally BGR→RGB, normalize to [0,1] float32 NCHW.

    Returns (float32_array_NCHW, letterbox_info).
    """
    h, w = bgr.shape[:2]
    r = min(target_w / w, target_h / h)
    resized_w = int(round(w * r))
    resized_h = int(round(h * r))
    pad_w = (target_w - resized_w) // 2
    pad_h = (target_h - resized_h) // 2

    resized = cv2.resize(bgr, (resized_w, resized_h), interpolation=cv2.INTER_LINEAR)
    if input_rgb:
        resized = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)

    canvas = np.full((target_h, target_w, 3), 114, dtype=np.float32)
    canvas[pad_h:pad_h + resized_h, pad_w:pad_w + resized_w] = resized

    canvas /= 255.0
    # HWC → CHW (contiguous copy)
    canvas = np.ascontiguousarray(canvas.transpose(2, 0, 1), dtype=np.float32)

    info = {"scale": r, "pad_w": pad_w, "pad_h": pad_h}
    return canvas, info


# ---------------------------------------------------------------------------
# Detection decoding (mirrors C++ PoseTrtDetector::decodeDetections)
# ---------------------------------------------------------------------------
class Detection:
    __slots__ = ("score", "class_id", "kp", "kp_conf", "bbox", "frame_idx")
    score: float
    class_id: int
    kp: tuple[float, float]         # (cx, cy) in original image coords
    kp_conf: float
    bbox: tuple[float, float, float, float]  # (x1, y1, x2, y2) original coords
    frame_idx: int


def decode_detections(
    output: np.ndarray,
    letterbox_info: dict,
    orig_w: int,
    orig_h: int,
    conf_thres: float,
    max_det: int,
    input_w: int,
    input_h: int,
) -> list[Detection]:
    """
    Decode raw TRT output to Detection list (sorted by confidence desc).

    Supports:
      - 8-val:  [x1, y1, x2, y2, conf, cls, kp_x, kp_y]
      - 9-val:  [cx, cy, w, h,  conf, cls, kp_x, kp_y, kp_conf]
    """
    shape = output.shape
    if shape[0] == 1:
        output = output[0]  # squeeze batch dim
    elif len(shape) == 3:
        output = output[0]  # squeeze batch dim

    # Infer n_vals per detection
    if output.ndim == 2:
        rows, n_vals = output.shape
    elif output.ndim == 1:
        return []
    else:
        raise ValueError(f"Unexpected output shape: {shape}")

    # Ignore the "no detection" channels (n_vals must be > 5)
    if n_vals < 6:
        print(f"[WARN] Unexpected output dims: {shape}, n_vals={n_vals}")
        return []

    bbox_is_corner = (n_vals != 9)
    kp_has_conf = (n_vals >= 9)

    r = letterbox_info["scale"]
    pad_w = letterbox_info["pad_w"]
    pad_h = letterbox_info["pad_h"]

    if r == 1.0 and pad_w == 0 and pad_h == 0:
        # No letterbox (resize only)
        sx = orig_w / input_w
        sy = orig_h / input_h
    else:
        sx = 1.0 / r  # scaling factor to go back to original
        sy = 1.0 / r

    def to_image_point(px, py):
        if r == 1.0 and pad_w == 0 and pad_h == 0:
            return np.clip(px * sx, 0, orig_w - 1), np.clip(py * sy, 0, orig_h - 1)
        else:
            x = (px - pad_w) / r
            y = (py - pad_h) / r
            return np.clip(x, 0, orig_w - 1), np.clip(y, 0, orig_h - 1)

    def to_image_rect(x1, y1, x2, y2):
        if r == 1.0 and pad_w == 0 and pad_h == 0:
            return (
                max(0, x1 * sx), max(0, y1 * sy),
                min(orig_w, (x2 - x1) * sx + x1 * sx),
                min(orig_h, (y2 - y1) * sy + y1 * sy),
            )
        else:
            rx1 = max(0.0, (x1 - pad_w) / r)
            ry1 = max(0.0, (y1 - pad_h) / r)
            rx2 = min(float(orig_w), (x2 - pad_w) / r)
            ry2 = min(float(orig_h), (y2 - pad_h) / r)
            return rx1, ry1, rx2, ry2

    dets = []
    for i in range(rows):
        conf = float(output[i, 4])
        if conf < conf_thres:
            continue

        det = Detection()
        det.score = conf
        det.class_id = int(round(output[i, 5]))

        if bbox_is_corner:
            det.bbox = to_image_rect(
                float(output[i, 0]), float(output[i, 1]),
                float(output[i, 2]), float(output[i, 3]),
            )
        else:
            cx, cy = float(output[i, 0]), float(output[i, 1])
            w, h = float(output[i, 2]), float(output[i, 3])
            det.bbox = to_image_rect(
                cx - w * 0.5, cy - h * 0.5,
                cx + w * 0.5, cy + h * 0.5,
            )

        det.kp = to_image_point(float(output[i, 6]), float(output[i, 7]))
        det.kp_conf = float(output[i, 8]) if kp_has_conf else conf
        dets.append(det)

    dets.sort(key=lambda d: d.score, reverse=True)
    if max_det > 0 and len(dets) > max_det:
        dets = dets[:max_det]
    return dets


# ---------------------------------------------------------------------------
# De-duplication helpers
# ---------------------------------------------------------------------------
def bbox_iou(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    """Intersection over Union for two bboxes (x1, y1, x2, y2)."""
    x1 = max(a[0], b[0])
    y1 = max(a[1], b[1])
    x2 = min(a[2], b[2])
    y2 = min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


def is_similar(det_a: Detection, det_b: Detection, iou_thres: float, center_dist: float = 50.0) -> bool:
    """Return True if two detections are too similar (IoU > thres or center distance < threshold)."""
    iou = bbox_iou(det_a.bbox, det_b.bbox)
    if iou > iou_thres:
        return True
    dx = det_a.kp[0] - det_b.kp[0]
    dy = det_a.kp[1] - det_b.kp[1]
    return (dx * dx + dy * dy) < (center_dist * center_dist)


# ---------------------------------------------------------------------------
# Main export logic
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(
        description="TRT armor detection label export",
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--video-dir", default="/home/hero/projects/record/aerial_locker",
                        help="Directory containing .avi recordings")
    parser.add_argument("--engine", default=None,
                        help="Path to .engine file (default: auto-detect in project)")
    parser.add_argument("--conf", type=float, default=0.03,
                        help="Confidence threshold (default: 0.03)")
    parser.add_argument("--max-det", type=int, default=1,
                        help="Max detections per frame (default: 1)")
    parser.add_argument("--interval", type=int, default=10,
                        help="Min frame interval between saved detections (default: 10)")
    parser.add_argument("--iou-thres", type=float, default=0.5,
                        help="IoU threshold for similarity dedup (default: 0.5)")
    parser.add_argument("--output", default=None,
                        help="Output directory (default: ~/projects/record/label_export)")
    parser.add_argument("--vis", action="store_true",
                        help="Also write visualization images with bbox/keypoint overlay")
    parser.add_argument("--format", choices=["yolo", "coco"], default="yolo",
                        help="Label format: yolo or coco (default: yolo)")
    parser.add_argument("--input-width", type=int, default=1024)
    parser.add_argument("--input-height", type=int, default=1024)
    parser.add_argument("--input-rgb", action="store_true", default=True)
    parser.add_argument("--no-letterbox", action="store_true",
                        help="Disable letterbox (resize directly)")
    args = parser.parse_args()

    # Resolve engine path
    if args.engine is None:
        proj_root = Path(__file__).resolve().parents[1]
        args.engine = str(proj_root / "src/aerial_locker/armor_detector/model/pose.engine")
    if not os.path.isfile(args.engine):
        sys.exit(f"Engine not found: {args.engine}")

    # Output dir
    if args.output is None:
        args.output = os.path.expanduser("~/projects/record/label_export")
    os.makedirs(args.output, exist_ok=True)
    images_dir = os.path.join(args.output, "images")
    labels_dir = os.path.join(args.output, "labels")
    os.makedirs(images_dir, exist_ok=True)
    os.makedirs(labels_dir, exist_ok=True)

    # Find videos
    video_dir = Path(args.video_dir)
    videos = sorted(video_dir.glob("*.avi"))
    if not videos:
        sys.exit(f"No .avi files found in {args.video_dir}")

    print(f"[INFO] Found {len(videos)} video(s):")
    for v in videos:
        print(f"  {v.name}")

    # Init TRT
    inferencer = TrtInference(args.engine)
    use_letterbox = not args.no_letterbox

    # State
    saved_detections: list[Detection] = []  # for similarity dedup
    total_frames = 0
    total_detections = 0
    total_saved = 0
    video_stats: list[dict] = []

    for video_path in videos:
        cap = cv2.VideoCapture(str(video_path))
        if not cap.isOpened():
            print(f"[WARN] Cannot open {video_path}, skipping")
            continue

        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        frame_count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        video_stem = video_path.stem
        print(f"\n[INFO] Processing {video_path.name}: {frame_count} frames @ {fps:.1f} fps")

        video_frames = 0
        video_dets = 0
        video_saved_start = total_saved
        last_saved_frame = -9999  # reset per video for interval tracking

        frame_idx = 0
        while True:
            ret, bgr = cap.read()
            if not ret:
                break
            frame_idx += 1
            total_frames += 1
            video_frames += 1

            h, w = bgr.shape[:2]

            # Preprocess
            if use_letterbox:
                input_data, lb_info = letterbox_preprocess(
                    bgr, args.input_width, args.input_height, args.input_rgb
                )
            else:
                resized = cv2.resize(bgr, (args.input_width, args.input_height))
                if args.input_rgb:
                    resized = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
                resized = resized.astype(np.float32) / 255.0
                input_data = np.ascontiguousarray(resized.transpose(2, 0, 1), dtype=np.float32)
                lb_info = {"scale": 1.0, "pad_w": 0, "pad_h": 0}

            # Run inference
            output = inferencer.infer(np.expand_dims(input_data, axis=0))

            # Decode
            detections = decode_detections(
                output, lb_info, w, h,
                conf_thres=args.conf, max_det=args.max_det,
                input_w=args.input_width, input_h=args.input_height,
            )

            if detections:
                total_detections += 1
                video_dets += 1
                best = detections[0]  # already sorted by confidence desc

                # Check time interval (per-video)
                if frame_idx - last_saved_frame >= args.interval:
                    # Check similarity against recently saved
                    is_dup = False
                    for prev in saved_detections[-5:]:  # only check last 5 for efficiency
                        if is_similar(best, prev, args.iou_thres):
                            is_dup = True
                            break

                    if not is_dup:
                        # Save image
                        ts = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
                        img_name = f"{video_stem}_{frame_idx:06d}_c{best.score:.2f}.jpg"
                        img_path = os.path.join(images_dir, img_name)
                        cv2.imwrite(img_path, bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])

                        # Save label
                        label_name = img_name.replace(".jpg", ".txt")
                        label_path = os.path.join(labels_dir, label_name)

                        if args.format == "yolo":
                            _write_yolo_label(label_path, best, w, h)
                        else:
                            _write_coco_annotation(label_path, best, w, h, img_name)

                        # Visualization
                        if args.vis:
                            vis_img = bgr.copy()
                            _draw_detection(vis_img, best)
                            vis_path = os.path.join(
                                args.output, "vis",
                                img_name.replace(".jpg", "_vis.jpg"),
                            )
                            os.makedirs(os.path.dirname(vis_path), exist_ok=True)
                            cv2.imwrite(vis_path, vis_img, [cv2.IMWRITE_JPEG_QUALITY, 90])

                        # Track for dedup
                        best.frame_idx = frame_idx
                        saved_detections.append(best)
                        total_saved += 1
                        last_saved_frame = frame_idx

            # Progress
            if frame_idx % 500 == 0:
                print(f"  [{video_stem}] frame {frame_idx}/{frame_count}  "
                      f"detections={total_detections}  saved={total_saved}")

        cap.release()
        vstat = {
            "video": video_stem,
            "frames": video_frames,
            "frames_with_detections": video_dets,
            "images_saved": total_saved - video_saved_start,
        }
        video_stats.append(vstat)
        print(f"  [{video_stem}] done: {video_frames} frames, "
              f"{video_dets} with dets, {vstat['images_saved']} saved")

    # Write summary
    summary = {
        "conf_threshold": args.conf,
        "interval": args.interval,
        "iou_threshold": args.iou_thres,
        "total_frames": total_frames,
        "total_detections": total_detections,
        "total_saved": total_saved,
        "engine": args.engine,
        "videos": [v.name for v in videos],
        "per_video": video_stats,
    }
    summary_path = os.path.join(args.output, "export_summary.json")
    with open(summary_path, "w") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    print(f"\n[DONE] Exported {total_saved} images + labels to {args.output}")
    print(f"  Summary written to {summary_path}")
    print(f"  Images: {images_dir}/")
    print(f"  Labels: {labels_dir}/")


def _write_yolo_label(path: str, det: Detection, img_w: int, img_h: int):
    """YOLO format: class x_center y_center width height (normalized)."""
    x1, y1, x2, y2 = det.bbox
    xc = (x1 + x2) / 2 / img_w
    yc = (y1 + y2) / 2 / img_h
    bw = (x2 - x1) / img_w
    bh = (y2 - y1) / img_h
    with open(path, "w") as f:
        f.write(f"{det.class_id} {xc:.6f} {yc:.6f} {bw:.6f} {bh:.6f}\n")


def _write_coco_annotation(path: str, det: Detection, img_w: int, img_h: int, img_name: str):
    """Simple JSON per-image for COCO-style annotations."""
    x1, y1, x2, y2 = det.bbox
    ann = {
        "image": img_name,
        "width": img_w,
        "height": img_h,
        "bbox": [x1, y1, x2 - x1, y2 - y1],
        "keypoint": list(det.kp),
        "score": det.score,
        "class_id": det.class_id,
        "kp_conf": det.kp_conf,
    }
    with open(path, "w") as f:
        json.dump(ann, f, indent=2)


def _draw_detection(img: np.ndarray, det: Detection):
    """Draw detection on BGR image (mutates in-place)."""
    x1, y1, x2, y2 = [int(v) for v in det.bbox]
    kpx, kpy = int(det.kp[0]), int(det.kp[1])
    color = (0, 255, 0) if det.class_id == 1 else (255, 255, 255)
    cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
    cv2.circle(img, (kpx, kpy), 5, color, -1)
    label = f"c{det.class_id} {det.score:.2f}"
    cv2.putText(img, label, (x1, max(0, y1 - 5)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)


if __name__ == "__main__":
    main()

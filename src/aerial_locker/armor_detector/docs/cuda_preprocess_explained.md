# Pose TRT 预处理 CUDA Kernel 详解

> 文件: `src/aerial_locker/armor_detector/src/pose_trt_preprocess.cu`
>
> 本文档对该 CUDA 文件进行**逐行/逐段**解释，涵盖运行流程、CUDA 语法和设计决策。

---

## 目录

1. [文件头注释与 includes](#1-文件头注释与-includes)
2. [kernel 函数签名](#2-kernel-函数签名)
3. [线程索引计算](#3-线程索引计算)
4. [Padding 区域判断](#4-padding-区域判断)
5. [双线性插值：坐标映射](#5-双线性插值坐标映射)
6. [双线性插值：texel 定位](#6-双线性插值texel-定位)
7. [双线性插值：权重计算](#7-双线性插值权重计算)
8. [读取 4 个 texel](#8-读取-4-个-texel)
9. [双线性插值：通道累加](#9-双线性插值通道累加)
10. [BGR→RGB 通道交换](#10-bgrrgb-通道交换)
11. [写入 planar CHW 输出](#11-写入-planar-chw-输出)
12. [Host-side launch wrapper](#12-host-side-launch-wrapper)
13. [完整数据流总结](#13-完整数据流总结)

---

## 1. 文件头注释与 includes

```cuda
// Copyright 2026. Licensed under the Apache License, Version 2.0.
//
// Fused CUDA preprocessing kernel for PoseTrtDetector:
//   resize (bilinear) + letterbox pad + BGR→RGB swap + float normalize + planar split
//
// Replaces ~35 lines of CPU OpenCV preprocessing with a single GPU kernel.
// Writes directly to the TensorRT input buffer, eliminating the H2D copy.

#include <cuda_runtime.h>
#include <cstdint>
```

| 语句 | 说明 |
|:---|:---|
| `#include <cuda_runtime.h>` | CUDA 运行时 API：提供 `cudaError_t`、`cudaStream_t`、`cudaGetLastError()` 等。这是 host 端 API，在 `.cu` 文件中由 nvcc 自动链接 |
| `#include <cstdint>` | C++11 标准整数类型：`uint8_t`。确保 `unsigned char` 的语义明确 |

`.cu` 扩展名告诉 CMake **用 nvcc 编译**此文件（而非 g++/clang++）。nvcc 会：
1. 将 `__global__` 函数（GPU 代码）编译为 PTX/SASS
2. 将 host 端 C++ 代码交给 host 编译器（g++）
3. 自动链接 `cudart` 运行时库

---

## 2. kernel 函数签名

```cuda
__global__ void preprocessKernel(
    const uint8_t *__restrict__ src,   // GPU 上的原始 BGR 图像
    int src_w, int src_h,              // 原始图像宽度、高度 (如 2048)
    int src_step,                      // 行步长 (bytes)，即 cv::Mat::step
    float *__restrict__ dst,           // 输出: GPU 上的 float planar buffer
    int dst_w, int dst_h,              // 模型输入尺寸 (1024)
    int resized_w, int resized_h,      // letterbox resize 后的尺寸
    int pad_w, int pad_h,              // padding 偏移
    bool input_rgb                     // true=BGR→RGB, false=保持BGR
)
```

### 语法详解

| 关键字 | 含义 |
|:---|:---|
| `__global__` | 声明这是一个 **GPU kernel**，由 host 端通过 `<<<grid,block>>>` 语法启动，在 device 上执行。_host 调，device 跑_ |
| `__restrict__` | 类似 C99 `restrict`，告诉编译器**该指针是访问对应内存的唯一路径**（无 aliasing）。这让 nvcc 生成更激进的优化，例如把数据缓存在寄存器中，而不是反复从 global memory 重读 |

### 参数图解

```
src (原始 BGR, 如 2048×2048)          dst (输出 planar float32, 1024×1024)
┌─────────────────────┐               ┌──────┬──────┬──────┐
│                     │               │      │      │      │
│   BGR uint8 图像    │   resize+pad  │  R   │  G   │  B   │
│   row-major HWC     │  ─────────→   │plane │plane │plane │
│   每行 src_step 字节 │               │      │      │      │
│                     │               │1024² │1024² │1024² │
└─────────────────────┘               └──────┴──────┴──────┘
                                           3 × 1024 × 1024 floats
                                           = 12,582,912 bytes
```

### `src_step` 与 `src_w * 3` 的区别

OpenCV 的 `cv::Mat` 为提高内存对齐，**行步长可能大于 `cols × elemSize`**：

```
src_w=5, 3 channels → 一行15 bytes
但 cv::Mat::step 可能是 16 (对齐到 4 的倍数)
        有效数据         padding
行0: [BGR BGR BGR BGR BGR] [x]
行1: [BGR BGR BGR BGR BGR] [x]
...

如果用 src_w*3=15 计算指针，读到第二行就会错位！
用 src_step=16 才是正确的。
```

---

## 3. 线程索引计算

```cuda
const int ox = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
const int oy = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);

if (ox >= dst_w || oy >= dst_h) return;
```

### 语法详解

| 内置变量 | 类型 | 含义 |
|:---|:---|:---|
| `blockIdx.x` | `uint3` | 当前 block 在 grid 中的 x 索引 (0 ~ gridDim.x-1) |
| `blockDim.x` | `dim3` | 每个 block 的 x 方向线程数 (kernel 启动时指定) |
| `threadIdx.x` | `uint3` | 当前线程在 block 内的 x 索引 (0 ~ blockDim.x-1) |

### 图解

```
Grid: 32×64 blocks
     ←── gridDim.x = 32 ──→
┌──────┬──────┬──────┬──────┬     ↑
│B(0,0)│B(1,0)│B(2,0)│ ...  │     │
├──────┼──────┼──────┼──────┤     │
│B(0,1)│B(1,1)│B(2,1)│ ...  │  gridDim.y
├──────┼──────┼──────┼──────┤     │ = 64
│ ...  │ ...  │ ...  │ ...  │     │
└──────┴──────┴──────┴──────┘     ↓

每个 Block: 32×16 threads
┌── blockDim.x=32 ──→
│T(0,0) T(1,0) ... T(31,0)   ↑
│T(0,1) T(1,1) ... T(31,1)   │ blockDim.y
│ ...    ...   ... ...        │ = 16
│T(0,15)...     T(31,15)     ↓
└──────────────────────────┘

线程总览:
  ox = blockIdx.x * 32 + threadIdx.x   → 范围 [0, 1023]
  oy = blockIdx.y * 16 + threadIdx.y   → 范围 [0, 1023]
```

`if (ox >= dst_w || oy >= dst_h) return;` — 因为 1024 整除以 block 尺寸 (1024/32=32, 1024/16=64)，没有多余的尾部 block，这个 guard 理论上永远不会触发。但保留它是个好习惯，防止日后修改参数时产生越界。

---

## 4. Padding 区域判断

```cuda
const int rx = ox - pad_w;  // coordinate in resized image
const int ry = oy - pad_h;
const bool in_pad = (rx < 0) || (rx >= resized_w) || (ry < 0) || (ry >= resized_h);

float r_val, g_val, b_val;

if (in_pad) {
    // Padding — constant (114, 114, 114) / 255
    r_val = 114.0f / 255.0f;
    g_val = 114.0f / 255.0f;
    b_val = 114.0f / 255.0f;
}
```

### 图解 Letterbox

```
原始图像 2048×2048          模型输入 1024×1024
┌────────────┐              ┌──────────────────┐
│            │   scale=0.5  │░░░░padding░░░░░░░│ ← pad_h 行灰色
│   BGR      │  ─────────→  │░░░┌────────┐░░░░│
│   uint8    │  resize到    │░░░│ BGR    │░░░░│ ← resized_h
│            │  1024×1024   │░░░│ 1024²  │░░░░│
│            │  (刚好填满)  │░░░└────────┘░░░░│
│            │              │░░░░padding░░░░░░░│
└────────────┘              └──────────────────┘
                              ↑              ↑
                             pad_w          pad_w + resized_w

padding 区域 → 写入 114/255.0 ≈ 0.447 (灰度)
有效区域   → 进入双线性插值分支
```

对于 2048×2048 → 1024×1024 的情况，scale = 0.5，resized_w = 1024，pad_w = 0，padding 区域为空——所有像素都在有效区域内。当源图像不是正方形（如 1920×1080）时，letterbox 才产生真正的 padding。

---

## 5. 双线性插值：坐标映射

```cuda
} else {
    // Bilinear sample from source BGR image.
    // OpenCV INTER_LINEAR coordinate convention:
    //   src_coord = (dst_coord + 0.5) * src_size / dst_size - 0.5
    const float src_x = (static_cast<float>(rx) + 0.5f)
                      * static_cast<float>(src_w)
                      / static_cast<float>(resized_w)
                      - 0.5f;
    const float src_y = (static_cast<float>(ry) + 0.5f)
                      * static_cast<float>(src_h)
                      / static_cast<float>(resized_h)
                      - 0.5f;
```

### 为什么这个公式能匹配 OpenCV

OpenCV `cv::resize(INTER_LINEAR)` 使用**像素中心对齐**约定：

```
目标图像中像素 (dst_x, dst_y) 的中心坐标是 (dst_x+0.5, dst_y+0.5)
这个坐标在源图像中对应:
  src_x = (dst_x + 0.5) * src_w / dst_w - 0.5
  src_y = (dst_y + 0.5) * src_h / dst_h - 0.5
```

### 图解

```
源图像 (src_w=6)                 目标图像 (dst_w=3)
┌─┬─┬─┬─┬─┬─┐                   ┌─┬─┬─┐
│0│1│2│3│4│5│  pixel center      │ │ │ │
└─┴─┴─┴─┴─┴─┘                   └─┴─┴─┘
 0 1 2 3 4 5 6    ← 坐标线       0   1   2   3  ← 坐标线

dst_x=0 → src_x = (0+0.5)*6/3-0.5 = 1.0-0.5 = 0.5  ← 在源像素 0 和 1 之间
dst_x=1 → src_x = (1+0.5)*6/3-0.5 = 3.0-0.5 = 2.5  ← 在源像素 2 和 3 之间
dst_x=2 → src_x = (2+0.5)*6/3-0.5 = 5.0-0.5 = 4.5  ← 在源像素 4 和 5 之间
```

**关键**: `+0.5` 和 `-0.5` 确保像素中心对齐。如果直接用 `dst_x * src_w / dst_w`，边界像素会偏向一侧，产生与 OpenCV 不一致的结果。

### `static_cast<float>` 的作用

CUDA kernel 中对 `int` 和 `float` 的混合运算需显式转换，否则 nvcc 可能产生整数除法（截断），导致灾难性精度损失：

```cuda
// ❌ 错误: 整数除法
src_x = (rx + 0.5) * src_w / resized_w - 0.5;
// src_w/resized_w 先算，整数除法 → 结果可能是 0 或 1

// ✅ 正确: 显式转 float
src_x = (float)(rx + 0.5) * (float)src_w / (float)resized_w - 0.5f;
```

---

## 6. 双线性插值：texel 定位

```cuda
// Integer texel coordinates (top-left of the 2×2 neighborhood)
const int x0 = static_cast<int>(floorf(src_x));
const int y0 = static_cast<int>(floorf(src_y));
const int x1 = min(x0 + 1, src_w - 1);
const int y1 = min(y0 + 1, src_h - 1);
```

### 函数详解

| 函数 | 作用 | 示例 |
|:---|:---|:---|
| `floorf(x)` | 向下取整（float 参数版） | `floorf(2.7f) = 2.0f`, `floorf(-0.3f) = -1.0f` |
| `min(a, b)` | CUDA 内置，取较小值。对应 PTX 的 `min` 指令，无分支 | `min(3, 7) = 3` |

### 图解

```
如果 src_x = 2.3, src_y = 1.7

    x0=2          x1=3
  y0=1  ┌──────┬──────┐
        │p00   │p10   │
        │(2,1) │(3,1) │
        ├──────┼──────┤
  y1=2  │p01   │p11   │  ← src=(2.3, 1.7) 落在这里
        │(2,2) │(3,2) │
        └──────┴──────┘

x0 = floor(2.3) = 2
y0 = floor(1.7) = 1
x1 = min(2+1, src_w-1) = 3
y1 = min(1+1, src_h-1) = 2
```

`min(x0 + 1, src_w - 1)` 防止在图像最右/最下边缘时越界：
- 当 `src_x = src_w - 1` (最后一列像素) 时，`x0 = src_w - 1`，`x1 = min(src_w, src_w-1) = src_w-1`，此时 `x1 == x0`，插值退化为单像素采样

---

## 7. 双线性插值：权重计算

```cuda
// Fractional parts for bilinear weights
const float wx1 = src_x - static_cast<float>(x0);
const float wy1 = src_y - static_cast<float>(y0);
const float wx0 = 1.0f - wx1;
const float wy0 = 1.0f - wy1;
```

### 图解

```
src_x = 2.3 → wx1 = 2.3 - 2.0 = 0.3  (靠近 x0 的程度)
             → wx0 = 1.0 - 0.3 = 0.7  (靠近 x1 的程度)

权重含义:
  最终值 = p00 × wx0 × wy0  ← 离 (x0,y0) 越近权重越大
         + p10 × wx1 × wy0
         + p01 × wx0 × wy1
         + p11 × wx1 × wy1  ← 离 (x1,y1) 越近权重越大

验证: 如果 src_x=2.0, src_y=1.0 (正好在 p00 上)
  wx1=0, wy1=0, wx0=1, wy0=1
  结果 = p00×1×1 + p10×0×1 + p01×1×0 + p11×0×0 = p00 ✓
```

`1.0f - wx1` 比 `1.0 - wx1` (double) 更高效——避免 float↔double 隐式转换。

---

## 8. 读取 4 个 texel

```cuda
// Clamp to valid range (handles extreme cases near image boundary)
const int cx0 = max(x0, 0);
const int cy0 = max(y0, 0);

// Read 4 texels (each is BGR uint8, 3 bytes)
const uint8_t *p00 = src + cy0 * src_step + cx0 * 3;
const uint8_t *p10 = src + cy0 * src_step + x1 * 3;
const uint8_t *p01 = src + y1  * src_step + cx0 * 3;
const uint8_t *p11 = src + y1  * src_step + x1 * 3;
```

### 指针算术详解

```
src 指向 GPU 内存中的 BGR 图像 (HWC, row-major):

  byte offset: 0  1  2  3  4  5  6  7  8  ...
             ┌──┬──┬──┬──┬──┬──┬──┬──┬──┬──
  行0:       │B₀│G₀│R₀│B₁│G₁│R₁│B₂│G₂│R₂│ ...
             └──┴──┴──┴──┴──┴──┴──┴──┴──┴──
             ┌──┬──┬──┬──┬──┬──┬──┬──┬──┬──
  行1:       │B │G │R │B │G │R │B │G │R │ ...
             └──┴──┴──┴──┴──┴──┴──┴──┴──┴──

对于坐标 (cx0, cy0):
  p00 = src + cy0 * src_step + cx0 * 3
                     ↑                ↑
              跳过 cy0 行       跳过 cx0 个像素
             (每行 src_step bytes)  (每个像素 3 bytes BGR)

  p00[0] = B (蓝色)
  p00[1] = G (绿色)
  p00[2] = R (红色)
```

### 为什么需要 `cx0 = max(x0, 0)`

当 `src_x < 0` 时，`x0 = floor(-0.3) = -1`，这在图像左边界之外。`cx0 = max(-1, 0) = 0` 把它 clamp 到第一列。`x1 = min(0, src_w-1) = 0`，所以 `x0 == x1`，插值权重的效果是单像素采样（边缘重复模式）。

`y1` 已经通过 `min(y0+1, src_h-1)` 保证 ≥0（因为 `src_h-1 ≥ 0`，且 `y0+1 ≥ 0` 当 `y0 ≥ -1` 时），所以不需要 `cy1 = max(y1, 0)`。

---

## 9. 双线性插值：通道累加

```cuda
// Bilinear interpolation on each channel (B, G, R)
const float scale = 1.0f / 255.0f;
const float b =
    (static_cast<float>(p00[0]) * wx0 * wy0
   + static_cast<float>(p10[0]) * wx1 * wy0
   + static_cast<float>(p01[0]) * wx0 * wy1
   + static_cast<float>(p11[0]) * wx1 * wy1) * scale;
const float g =
    (static_cast<float>(p00[1]) * wx0 * wy0
   + static_cast<float>(p10[1]) * wx1 * wy0
   + static_cast<float>(p01[1]) * wx0 * wy1
   + static_cast<float>(p11[1]) * wx1 * wy1) * scale;
const float r =
    (static_cast<float>(p00[2]) * wx0 * wy0
   + static_cast<float>(p10[2]) * wx1 * wy0
   + static_cast<float>(p01[2]) * wx0 * wy1
   + static_cast<float>(p11[2]) * wx1 * wy1) * scale;
```

### 为什么分别对 B/G/R 三个通道做插值

BGR 图像存储是交错的——不能简单地对整个像素做加权，因为 B、G、R 是独立的物理量：

```
❌ 错误: 把 BGR 当 3-byte 整体
  val = p00 * wx0 * wy0 + p10 * wx1 * wy0 + ...  ← 无意义

✅ 正确: 分别对 B/G/R 做插值
  b = (p00.B * wx0*wy0 + p10.B * wx1*wy0 + p01.B * wx0*wy1 + p11.B * wx1*wy1) / 255
  g = (p00.G * wx0*wy0 + p10.G * wx1*wy0 + p01.G * wx0*wy1 + p11.G * wx1*wy1) / 255
  r = (p00.R * wx0*wy0 + p10.R * wx1*wy0 + p01.R * wx1*wy0 + p11.R * wx1*wy1) / 255
```

### `* scale` 即 `/255.0f` 为什么写在末尾

用乘法 `* (1.0f/255.0f)` 而非除法 `/255.0f`：
- GPU 上乘法比除法快数倍（除法需要多个时钟周期）
- 编译器常量折叠：`1.0f/255.0f` 在编译时算好，不是运行时算

写在括号外面而非每个 term 内部，减少乘法次数：4 次 `×scale` vs 8 次。

---

## 10. BGR→RGB 通道交换

```cuda
if (input_rgb) {
    // BGR → RGB: p[2]=R, p[1]=G, p[0]=B
    r_val = r;
    g_val = g;
    b_val = b;
} else {
    // Keep BGR order
    r_val = b;
    g_val = g;
    b_val = r;
}
```

### 图解

```
源图像存储: BGR         模型期望: RGB (input_rgb=true)
┌────┬────┬────┐         ┌────┬────┬────┐
│ B  │ G  │ R  │         │ R  │ G  │ B  │
│p[0]│p[1]│p[2]│   →     │p[2]│p[1]│p[0]│
└────┴────┴────┘         └────┴────┴────┘

变量命名约定:
  b = p[0] 的插值结果 (蓝通道原始值)
  g = p[1] 的插值结果 (绿通道原始值)
  r = p[2] 的插值结果 (红通道原始值)

input_rgb=true (模型要 RGB):
  r_val = r  ← 红到 R-plane
  g_val = g  ← 绿到 G-plane
  b_val = b  ← 蓝到 B-plane

input_rgb=false (模型要 BGR):
  r_val = b  ← 蓝到 R-plane (plane 0 实际放的是 B)
  g_val = g  ← 绿到 G-plane
  b_val = r  ← 红到 B-plane (plane 2 实际放的是 R)
```

**注意**: `input_rgb` 在配置文件中默认为 `true`，对应 YOLO 训练时使用 RGB 输入的约定。

---

## 11. 写入 planar CHW 输出

```cuda
// Write planar CHW output: [R-plane | G-plane | B-plane]
const int plane_stride = dst_w * dst_h;
const int idx = oy * dst_w + ox;
dst[idx] = r_val;
dst[idx + plane_stride] = g_val;
dst[idx + 2 * plane_stride] = b_val;
```

### 内存布局图解

```
dst (GPU 内存, float32*, 12,582,912 bytes total)

  offset 0           offset plane_stride    offset 2*plane_stride
  ↓                  ↓                      ↓
┌──────────────────┬──────────────────┬──────────────────┐
│   R-plane        │   G-plane        │   B-plane        │
│   1024×1024 f32  │   1024×1024 f32  │   1024×1024 f32  │
│   = 4,194,304 B  │   = 4,194,304 B  │   = 4,194,304 B  │
└──────────────────┴──────────────────┴──────────────────┘

每个 plane 内部是 row-major:
  pixel (ox, oy) → idx = oy * 1024 + ox
  dst[idx]                     = R-plane 的 (ox, oy) 值
  dst[idx + 1024*1024]         = G-plane 的 (ox, oy) 值
  dst[idx + 2*1024*1024]       = B-plane 的 (ox, oy) 值
```

### 为什么用 planar 而非 interleaved

TensorRT 引擎期望的输入格式（NCHW = batch × channel × height × width）：

```
interleaved (HWC):           planar (CHW):
R₀G₀B₀ R₁G₁B₁ R₂G₂B₂ ...    R₀ R₁ R₂ ... R₁₀₂₃ ▏ G₀ G₁ G₂ ... G₁₀₂₃ ▏ B₀ B₁ B₂ ... B₁₀₂₃
```

GPU 计算时 planar 格式能让相邻线程访问连续内存地址（coalesced access），效率远高于 interleaved。

### `plane_stride` 用 `dst_w * dst_h` 而非 `1024 * 1024`

使用参数化尺寸，代码具有通用性——即使未来模型输入尺寸改变，无需修改 kernel 代码。

---

## 12. Host-side launch wrapper

```cuda
cudaError_t launchPreprocessKernel(
    const uint8_t *src_dev, float *dst_dev,
    int src_w, int src_h, int src_step,
    int dst_w, int dst_h,
    float scale, int pad_w, int pad_h,
    bool input_rgb, cudaStream_t stream)
{
    // Compute resized dimensions (must match the original letterbox() logic)
    const int resized_w = static_cast<int>(roundf(static_cast<float>(src_w) * scale));
    const int resized_h = static_cast<int>(roundf(static_cast<float>(src_h) * scale));

    const dim3 block(32, 16);  // 512 threads/block
    const dim3 grid(
        (static_cast<unsigned int>(dst_w) + block.x - 1) / block.x,
        (static_cast<unsigned int>(dst_h) + block.y - 1) / block.y);

    preprocessKernel<<<grid, block, 0, stream>>>(
        src_dev, src_w, src_h, src_step, dst_dev,
        dst_w, dst_h, resized_w, resized_h, pad_w, pad_h, input_rgb);

    return cudaGetLastError();
}
```

### 逐行解释

#### (1) 计算 resized 尺寸

```cuda
const int resized_w = static_cast<int>(roundf(static_cast<float>(src_w) * scale));
```

| 函数 | 作用 | 示例 |
|:---|:---|:---|
| `roundf(x)` | 四舍五入（float 版） | `roundf(1024.3f) = 1024`, `roundf(1024.7f) = 1025` |

必须与旧版 `letterbox()` 中的 `static_cast<int>(std::round(orig_w * r))` 完全一致，否则 GPU 和 CPU 版本的坐标映射会差 1 像素。

#### (2) 计算 grid 尺寸

```cuda
const dim3 block(32, 16);  // 512 threads/block
const dim3 grid(
    (dst_w + block.x - 1) / block.x,
    (dst_h + block.y - 1) / block.y);
```

`(dst_w + block.x - 1) / block.x` 是整数上取整（ceiling division）：

```
dst_w = 1024, block.x = 32
(1024 + 31) / 32 = 1055 / 32 = 32  ← 整除，无多余 block

dst_w = 1000, block.x = 32
(1000 + 31) / 32 = 1031 / 32 = 32  ← 有 32×32=1024 线程，但只有 1000 个输出像素
                                      多余 24 个线程被 if(ox>=dst_w) return 过滤
```

#### (3) kernel 启动语法

```cuda
preprocessKernel<<<grid, block, 0, stream>>>(args...);
```

| 语法元素 | 含义 |
|:---|:---|
| `<<< >>>` | CUDA kernel 启动运算符（"三重尖括号"），这是 host 调用 GPU 函数的专用语法 |
| `grid` | `dim3` 类型，指定 grid 中 block 的数量 |
| `block` | `dim3` 类型，指定每个 block 中线程的数量 |
| `0` | **shared memory 字节数**。kernel 没有 `__shared__` 变量，填 0 |
| `stream` | 关联的 CUDA stream。所有 GPU 操作（上传、kernel、推理）使用同一个 stream，保证顺序执行 |

#### (4) 错误检测

```cuda
return cudaGetLastError();
```

**只能检测启动阶段错误**（如 grid/block 参数非法、kernel 未找到）。**不能检测 kernel 执行期错误**（如越界访存）——那些是异步的。当前架构中，kernel 之后有 `cudaStreamSynchronize`，执行期错误会在那里被发现。

### Host 端调用链

```
PoseTrtDetector::infer()                        [pose_trt_detector.cpp]
  ├─ 计算 letterbox 参数 (scale, pad_w, pad_h)
  ├─ cudaMemcpyAsync(bgr_img.data → input_src_device_, H2D, stream)
  ├─ launchPreprocessKernel(src_dev, input_device_, ...)   ← 本函数
  │     └─ preprocessKernel<<<grid,block,0,stream>>>(...)
  ├─ context->setTensorAddress(input_name, input_device_)  ← 直接复用 kernel 输出
  ├─ context->enqueueV3(stream)                            ← TRT 推理
  ├─ cudaMemcpyAsync(output_device_ → host, D2H, stream)
  ├─ cudaStreamSynchronize(stream)                         ← 等所有异步操作完成
  └─ decodeDetections(...)
```

关键优化：**kernel 直接写入 `input_device_`**（TRT 的输入 buffer），省去 12MB float32 的 H2D 拷贝。原始 BGR 图像只需 12MB uint8 的 H2D 上传。

---

## 13. 完整数据流总结

```
每一帧处理:

  Host (CPU)                          Device (GPU)
  ──────────                          ────────────
  bgr_img (cv::Mat, 12MB)
      │
      │ cudaMemcpyAsync()
      │  12MB uint8, ~0.1ms
      ├─────────────────────────────→ input_src_device_  (原始 BGR uint8)
      │
      │ launchPreprocessKernel()
      │  grid=32×64, block=32×16     ┌ preprocessKernel
      │  ~0.05ms                     │  每个线程处理 1 个输出像素:
      ├─────────────────────────────→│  1. 判断 padding → 写 114/255
      │                              │  2. 双线性插值 4 texel
      │                              │  3. BGR→RGB 交换
      │                              │  4. 写入 planar dst
      │                              └→ input_device_  (float planar, 12MB)
      │
      │ enqueueV3()
      │  ~1ms
      ├─────────────────────────────→ input_device_ 读入 TRT 引擎
      │                               output_device_ 写入推理结果
      │
      │ cudaMemcpyAsync() D2H
      │  ~0.1ms
      │←───────────────────────────── output_device_ 下载到 host
      │
      │ cudaStreamSynchronize()
      │
      ▼
  decodeDetections() → Armor.msg

总 GPU 时间: ~1.2ms (vs 旧版 CPU 预处理 ~6ms, 约 5x 加速)
```

---

## 附录: 关键 CUDA 术语速查

| 术语 | 说明 |
|:---|:---|
| `__global__` | GPU kernel 函数，host 调、device 跑 |
| `threadIdx` | 线程在 block 内的索引 (x, y, z) |
| `blockIdx` | block 在 grid 中的索引 (x, y, z) |
| `blockDim` | 每个 block 的线程数 |
| `gridDim` | grid 中 block 的数量 |
| warp | 32 个线程的调度单元，同一 warp 内线程同时执行同一条指令 |
| `__restrict__` | 指针无别名提示，帮助编译器优化 |
| `cudaStream_t` | 操作队列，同一 stream 内操作顺序执行 |
| `cudaMemcpyAsync` | 异步内存拷贝，不阻塞 CPU |
| `cudaGetLastError()` | 获取最近一次 CUDA 操作的错误码 |

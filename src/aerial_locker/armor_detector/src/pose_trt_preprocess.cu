// Copyright 2026. Licensed under the Apache License, Version 2.0.
//
// Fused CUDA preprocessing kernel for PoseTrtDetector:
//   resize (bilinear) + letterbox pad + BGR→RGB swap + float normalize + planar split
//
// Replaces ~35 lines of CPU OpenCV preprocessing with a single GPU kernel.
// Writes directly to the TensorRT input buffer, eliminating the H2D copy.

#include <cuda_runtime.h>
#include <cstdint>

namespace armor_detector {

// ---------------------------------------------------------------------------
// Fused preprocessing kernel
// ---------------------------------------------------------------------------
//
// Each thread produces one output pixel in the planar CHW float32 format.
//
//   src:  device pointer to source BGR uint8 image (HWC, row-major, pitch = src_step bytes)
//   dst:  device pointer to output planar float32 [R-plane | G-plane | B-plane]
//         3 × dst_w × dst_h floats, row-major within each plane
//
// Coordinate mapping matches OpenCV cv::resize(INTER_LINEAR):
//   src_coord = (dst_coord + 0.5) * src_size / resized_size - 0.5
__global__ void preprocessKernel(const uint8_t *__restrict__ src, int src_w, int src_h,
                                  int src_step,  // row stride in bytes
                                  float *__restrict__ dst, int dst_w, int dst_h, int resized_w,
                                  int resized_h, int pad_w, int pad_h, bool input_rgb) {
    const int ox = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    const int oy = static_cast<int>(blockIdx.y * blockDim.y + threadIdx.y);

    if (ox >= dst_w || oy >= dst_h) return;

    // Determine if this output pixel falls in the letterbox padding region
    const int rx = ox - pad_w;  // coordinate in resized image
    const int ry = oy - pad_h;
    const bool in_pad = (rx < 0) || (rx >= resized_w) || (ry < 0) || (ry >= resized_h);

    float r_val, g_val, b_val;

    if (in_pad) {
        // Padding — constant (114, 114, 114) / 255
        r_val = 114.0f / 255.0f;
        g_val = 114.0f / 255.0f;
        b_val = 114.0f / 255.0f;
    } else {
        // Bilinear sample from source BGR image.
        // OpenCV INTER_LINEAR coordinate convention:
        //   src_coord = (dst_coord + 0.5) * src_size / dst_size - 0.5
        const float src_x = (static_cast<float>(rx) + 0.5f) * static_cast<float>(src_w) /
                                static_cast<float>(resized_w) -
                            0.5f;
        const float src_y = (static_cast<float>(ry) + 0.5f) * static_cast<float>(src_h) /
                                static_cast<float>(resized_h) -
                            0.5f;

        // Integer texel coordinates (top-left of the 2×2 neighborhood)
        const int x0 = static_cast<int>(floorf(src_x));
        const int y0 = static_cast<int>(floorf(src_y));
        const int x1 = min(x0 + 1, src_w - 1);
        const int y1 = min(y0 + 1, src_h - 1);

        // Fractional parts for bilinear weights
        const float wx1 = src_x - static_cast<float>(x0);
        const float wy1 = src_y - static_cast<float>(y0);
        const float wx0 = 1.0f - wx1;
        const float wy0 = 1.0f - wy1;

        // Clamp to valid range (handles extreme cases near image boundary)
        const int cx0 = max(x0, 0);
        const int cy0 = max(y0, 0);

        // Read 4 texels (each is BGR uint8, 3 bytes)
        const uint8_t *p00 = src + cy0 * src_step + cx0 * 3;
        const uint8_t *p10 = src + cy0 * src_step + x1 * 3;
        const uint8_t *p01 = src + y1 * src_step + cx0 * 3;
        const uint8_t *p11 = src + y1 * src_step + x1 * 3;

        // Bilinear interpolation on each channel (B, G, R)
        const float scale = 1.0f / 255.0f;
        const float b =
            (static_cast<float>(p00[0]) * wx0 * wy0 + static_cast<float>(p10[0]) * wx1 * wy0 +
             static_cast<float>(p01[0]) * wx0 * wy1 + static_cast<float>(p11[0]) * wx1 * wy1) *
            scale;
        const float g =
            (static_cast<float>(p00[1]) * wx0 * wy0 + static_cast<float>(p10[1]) * wx1 * wy0 +
             static_cast<float>(p01[1]) * wx0 * wy1 + static_cast<float>(p11[1]) * wx1 * wy1) *
            scale;
        const float r =
            (static_cast<float>(p00[2]) * wx0 * wy0 + static_cast<float>(p10[2]) * wx1 * wy0 +
             static_cast<float>(p01[2]) * wx0 * wy1 + static_cast<float>(p11[2]) * wx1 * wy1) *
            scale;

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
    }

    // Write planar CHW output: [R-plane | G-plane | B-plane]
    const int plane_stride = dst_w * dst_h;
    const int idx = oy * dst_w + ox;
    dst[idx] = r_val;
    dst[idx + plane_stride] = g_val;
    dst[idx + 2 * plane_stride] = b_val;
}

// ---------------------------------------------------------------------------
// Host-side launch wrapper
// ---------------------------------------------------------------------------

cudaError_t launchPreprocessKernel(const uint8_t *src_dev, float *dst_dev, int src_w, int src_h,
                                    int src_step, int dst_w, int dst_h, float scale, int pad_w,
                                    int pad_h, bool input_rgb, cudaStream_t stream) {
    // Compute resized dimensions (must match the original letterbox() logic)
    const int resized_w = static_cast<int>(roundf(static_cast<float>(src_w) * scale));
    const int resized_h = static_cast<int>(roundf(static_cast<float>(src_h) * scale));

    const dim3 block(32, 16);  // 512 threads/block
    const dim3 grid((static_cast<unsigned int>(dst_w) + block.x - 1) / block.x,
                    (static_cast<unsigned int>(dst_h) + block.y - 1) / block.y);

    preprocessKernel<<<grid, block, 0, stream>>>(src_dev, src_w, src_h, src_step, dst_dev, dst_w,
                                                  dst_h, resized_w, resized_h, pad_w, pad_h,
                                                  input_rgb);

    return cudaGetLastError();
}

}  // namespace armor_detector

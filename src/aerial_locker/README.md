# aerial_locker

## 概述

`aerial_locker` 是 HERO Radar 项目中的空中机器人视觉感知与打击模块。该模块通过订阅相机图像流与相机内参，对 RoboMaster 装甲板进行实时识别与三维位姿解算，为后续瞄准与射击提供目标信息。

核心子模块包括：

- **armor_detector** — 装甲板识别与位姿估计
- **armor_solver** — 弹道解算与瞄准点优化
- **camera_driver** — 相机驱动与图像采集
- **serial_ec** — 串口通信（电控通信）
- **robot_description** — 机器人 URDF 描述
- **utils** — 通用工具库（PnP 解算、数学工具、URL 解析等）

---

## armor_detector 识别流程

`armor_detector` 是整个模块的核心，负责从相机图像中检测 RoboMaster 装甲板并解算其三维位姿。支持两种工作模式：

| 模式 | `detector_mode` | 说明 |
|:---:|:---:|:---|
| **传统视觉模式** | `traditional` | 对全图运行完整的传统 CV 管线（默认） |
| **神经网络 Pose 模式** | `pose_net` | 使用 YOLO-pose 神经网络直接输出目标中心坐标，GPU CUDA kernel 预处理 |

### 识别管线总览

#### 模式 1: 传统视觉 (traditional)

等价于旧版 `use_trt: false`，6 阶段传统 CV 管线（灰度二值化 → 轮廓提取 → 灯条配对 → 多装甲板一致性过滤 → 亚像素修正 → PnP 位姿估计），保持不变。

#### 模式 2: 神经网络 Pose (pose_net)

使用 YOLOv26n-pose 模型（TensorRT 推理，1 个关键点 = 目标中心），**不走传统 CV 管线**：

```
相机图像 (BGR, 2048x2048)
    → CUDA Memcpy H2D (~0.1ms, 原始 BGR uint8)
    → 融合 CUDA Kernel (~0.05ms):
        双线性 resize (OpenCV INTER_LINEAR 等价)
        + letterbox padding (114/255)
        + BGR→RGB 通道交换
        + uint8→float32 归一化 (/255.0)
        + HWC interleaved → CHW planar 拆分
        → 直接写入 TensorRT 输入缓冲区
    → TensorRT 推理 (~1ms)
    → decodeDetections → 取最高置信度目标 → Armor.msg
```

**CUDA 预处理 kernel 详解** (`src/pose_trt_preprocess.cu`)：

| 特性 | 说明 |
|:---|:---|
| **坐标映射** | `src_coord = (dst_coord + 0.5) × src_size / resized_size - 0.5`，与 OpenCV `cv::resize(INTER_LINEAR)` **严格等价** |
| **双线性插值** | 每个输出像素读取 4 个 BGR texel，手动双线性加权（GPU 计算能力充裕，无需 texture memory） |
| **边界处理** | padding 区域写入 `114/255.0 ≈ 0.447`；有效区域坐标自动 clamp 到图像边界 |
| **线程布局** | 32×16 block，grid = ceil(1024/32) × ceil(1024/16)，每个线程处理一个输出像素 |
| **输出格式** | 3 × 1024 × 1024 float32，planar CHW：[R-plane \| G-plane \| B-plane] |
| **性能** | ~0.05ms（原 CPU 预处理 ~6ms，约 **120x 加速**），消除 12MB float H2D 拷贝 |

**为什么不用 OpenCV with CUDA (`cv::cuda`)：**
- 系统 OpenCV 未编译 CUDA 支持，从源码编译需 30-60 分钟且版本兼容性复杂
- 自定义 CUDA kernel 将 resize/pad/swap/normalize/planar 五个操作融合为**单次 GPU 遍历**，消除中间缓冲区和多次数据拷贝
- `cudaArray` 不支持 3-channel 格式，强制用 4-channel 浪费显存；手动双线性在 RTX 4070 Ti SUPER 上开销可忽略

### TRT 预检模式（已移除）

旧版 `use_trt: true` 的 TRT 预检 + 传统 CV 混合路径已**删除**，被 `pose_net` 纯神经网络模式替代。

#### 第一阶段：图像预处理

1. 将 RGB 图像转为灰度图
2. 对灰度图做固定阈值二值化（`binary_thres`，默认 60）
3. 选用灰度二值化而非颜色二值化的原因：工业相机动态范围有限，灯条中心常过曝（R≈B），颜色二值化效果不稳定

#### 第二阶段：灯条提取 (Find Lights)

1. **轮廓检测**：在二值图上调用 `cv::findContours`（`RETR_EXTERNAL` + `CHAIN_APPROX_SIMPLE`），仅保留最外层轮廓
2. **面积初筛**：剔除面积过小（噪声）或过大（粘连）的轮廓
3. **极值点四边形拟合** (`extractAndValidateExtremalQuad`)：
   - 利用 `min(x+y)` / `max(x-y)` / `max(x+y)` / `min(x-y)` 找到四个极值角点
   - 验证 4 个角点互不重复
   - 约束条件：轮廓面积 / 四边形面积比（`min_quad_coverage` ~ `max_quad_coverage`）
   - 约束条件：对边长度比差异（`max_opposite_length_ratio_diff`），确保近似平行四边形
   - 约束条件：对边方向角差异（`max_opposite_angle_diff_deg`），确保对边平行
4. **构建 Light 对象**：计算质心、水平轴方向、长/宽边、倾斜角、面积等几何属性
5. **颜色分类**（沿四边形边缘采样像素）：
   - 计算 `|avg(R) - avg(B)|`：
     - 若差值 > `color_diff_thresh`（默认 100）→ 判定为 RED（R>B）或 BLUE（B>R）
     - 若差值 ≤ 阈值 且 `avg(R+B)/2` ≥ `purple_intensity_thresh` → 判定为 PURPLE（紫色）
     - 否则丢弃
   - 只保留与用户配置 `detect_color` 匹配的灯条
6. **Top-K 筛选**：按面积排序，仅保留前 `max_lights` 个（默认 50）
7. 按 `center.y` 排序输出

#### 第三阶段：灯条配对 (Match Lights)

1. **枚举候选对**：遍历所有灯条两两组合
2. **装甲板几何验证** (`isArmor`)：
   - 尺寸相似性：两灯条长度比 ≥ `min_light_ratio`（默认 0.5）
   - 中心距离：归一化中心距（除以平均灯条高度）在 `[min_center_distance, max_center_distance)` 内（默认 [3.0, 8.0)，对应 42/8≈5.25 的物理比例）
   - 角度约束：两灯条中心连线与平均水平轴法线的夹角 < `max_angle`（默认 35°），确保上下排列
   - 横向偏移：沿平均水平轴方向的归一化偏移 < `max_horizontal_offset`（默认 1.8），防止跨面误配
   - 平行度：两灯条水平轴夹角 < `max_parallel_angle_diff`（默认 30°）
   - 宽度比：min(宽1,宽2)/max(宽1,宽2) ≥ `min_width_ratio`（默认 0.4）
3. **代价函数**：综合尺寸比、角度偏差、横向偏移、平行度、宽度比的加权和
4. **贪心匹配**：按代价升序，每个灯条最多参与一对，形成 Armor 对象（top_light + bottom_light）

#### 第四阶段：多装甲板一致性过滤 (Filter Inconsistent Armors)

当检测到 ≥2 个装甲板时，基于多装甲板间的几何一致性剔除离群值：

1. **共线性过滤**（迭代，最多 5 次）：
   - 对所有 top-light 中心和 bottom-light 中心分别做 PCA 拟合直线
   - 移除到拟合直线距离最大的离群点（阈值 = `max_collinear_dev * avg_light_width`）
2. **平行度检查**：上下拟合直线的夹角应 < 15°，否则移除最大离群点
3. **垂直间距一致性**：每个装甲板的 `center_distance / avg_light_width` 应接近中位数（阈值 = `max_spacing_ratio_diff`）
4. **水平间距一致性**：按 x 坐标排序后，相邻装甲板中心距的归一化比例应接近中位数（阈值 = `max_adjacent_ratio_diff`）。移除评分（共线性偏差 + 间距偏差 + 面积倒数）最高的装甲板

#### 第五阶段：亚像素角点修正（可选）

- 启用 `use_subpix`（默认 true）时，调用 OpenCV `cornerSubPix` 对每个灯条的四个角点进行亚像素级精化
- 在灰度图上寻找角点附近的精确位置，提高后续 PnP 精度

#### 第六阶段：位姿估计 (PnP)

- 使用已知的装甲板物理尺寸（灯条宽 12mm、高 8mm、径向距 25mm、灯条间距 42mm）构建 3D 物体点模型
- 物体点建模两个倾斜面（±22.5°），对应 RoboMaster 装甲板的左右两个可见面
- 通过 PnP 解算器估计装甲板在相机坐标系下的三维位姿（位置 + 四元数姿态）
- 最多保留 2 个装甲板（按灯条面积排序），按 x 坐标从左到右排列

### 传统模式流程

```mermaid
flowchart TD
    A["📷 相机图像 (RGB)"]

    subgraph S1["① 预处理"]
        direction LR
        B["灰度化 + 二值化"] --> C["findContours 轮廓检测"]
    end

    A --> S1

    subgraph S2["② 灯条提取 findLights"]
        direction LR
        D{"面积筛选"} -- 否 --> RJ1[❌]
        D -- 是 --> E["极值点四边形拟合"]
        E --> F{"四边形验证"}
        F -- 否 --> RJ2[❌]
        F -- 是 --> G["构建 Light + 颜色分类"]
        G --> H{"颜色匹配?"}
        H -- 否 --> RJ3[❌]
        H -- 是 --> I["Top-K + 排序"]
    end

    S1 --> S2

    subgraph S3["③ 灯条配对 matchLights"]
        direction LR
        J["两两配对 + isArmor 验证"] --> K{"6 项几何约束"}
        K -- 否 --> RJ4[❌]
        K -- 是 --> L["pairCost 代价评估"]
        L --> M["贪心匹配 → Armor"]
    end

    S2 --> S3

    subgraph S4["④ 多装甲板一致性过滤"]
        direction LR
        N{"≥2 个?"} -- 是 --> O["共线性 → 平行度\n→ 间距一致性过滤"]
        N -- 否 --> P["最终列表"]
        O --> P
    end

    S3 --> S4

    subgraph S5["⑤ 位姿估计"]
        direction LR
        Q{"use_subpix?"} -- 是 --> R["cornerSubPix 亚像素修正"]
        Q -- 否 --> S["PnP 位姿解算"]
        R --> S
        S --> T["输出 3D 位置 + 姿态"]
    end

    S4 --> S5

    T --> OUT["📤 发布 armor + Marker"]

    style A fill:#4a90d9,color:#fff
    style OUT fill:#27ae60,color:#fff
    style RJ1 fill:#e74c3c,color:#fff
    style RJ2 fill:#e74c3c,color:#fff
    style RJ3 fill:#e74c3c,color:#fff
    style RJ4 fill:#e74c3c,color:#fff
```

### Pose 神经网络模式流程

```mermaid
flowchart TD
    A["📷 相机图像 (BGR, 2048x2048)"]
    
    subgraph GPU["🖥️ GPU 端"]
        direction LR
        B["cudaMemcpy H2D\n原始 BGR uint8"] --> C["融合 CUDA Kernel\nresize + pad + BGR→RGB\n+ float normalize + planar"]
        C --> D["TensorRT 推理\nYOLOv26n-pose"]
    end

    A --> GPU
    
    D --> E["decodeDetections\n逆 letterbox 映射"]
    E --> F["取最高置信度目标"]
    F --> G{dets > 0?}
    G -- 是 --> H["valid=true\n发布 Armor.msg"]
    G -- 否 --> I["valid=false"]

    style A fill:#4a90d9,color:#fff
    style C fill:#e67e22,color:#fff
    style D fill:#9b59b6,color:#fff
    style H fill:#27ae60,color:#fff
    style I fill:#95a5a6,color:#fff
```

---

## 参数配置

关键参数文件位于 [aerial_locker/config/armor_detector_params.yaml](aerial_locker/config/armor_detector_params.yaml)

| 参数组 | 关键参数 | 默认值 | 说明 |
|:---|:---|:---:|:---|
| **通用** | `detector_mode` | `traditional` | 检测模式: `traditional` 传统CV / `pose_net` 神经网络 |
| | `debug` | true | 是否发布调试图像 |
| | `aim_x` / `aim_y` | -1 | 瞄准点 (像素)，-1 = 光心 |
| **传统CV** | `binary_thres` | 60 | 灰度二值化阈值 |
| | `detect_color` | `["BLUE"]` | 目标颜色列表 |
| | `use_subpix` | true | 是否启用亚像素角点修正 |
| **灯条** | `light.min_ratio` | 0.25 | 灯条最小长宽比（横/纵） |
| | `light.max_ratio` | 2.5 | 灯条最大长宽比 |
| | `light.max_angle` | 40° | 灯条最大倾斜角 |
| | `light.min_area` | 35 | 灯条最小面积 |
| | `light.max_lights` | 50 | 最多保留候选灯条数 |
| | `light.color_diff_thresh` | 100 | 红/蓝颜色判定阈值 |
| **装甲板** | `armor.min_light_ratio` | 0.5 | 上下灯条最小长度比 |
| | `armor.min_center_distance` | 3.0 | 最小归一化中心距 |
| | `armor.max_center_distance` | 8.0 | 最大归一化中心距 |
| | `armor.max_angle` | 35° | 配对最大倾斜角 |
| | `armor.max_horizontal_offset` | 1.8 | 最大归一化横向偏移 |
| | `armor.max_parallel_angle_diff` | 30° | 上下灯条最大平行度差 |
| | `armor.max_collinear_dev` | 1.5 | 共线性偏差阈值 |
| | `armor.max_spacing_ratio_diff` | 0.5 | 垂直间距一致性阈值 |
| | `armor.max_adjacent_ratio_diff` | 0.5 | 水平间距一致性阈值 |
| **Pose 网络** | `pose_net.engine_path` | `model/pose.engine` | TensorRT 引擎路径 |
| | `pose_net.input_width` / `input_height` | 1024 | 模型输入尺寸 |
| | `pose_net.conf_thres` | 0.1 | 检测置信度阈值 |
| | `pose_net.max_det` | 1 | 最多输出检测数 |
| | `pose_net.input_rgb` | true | 模型是否期望 RGB 输入 |
| | `pose_net.letterbox` | true | 是否保持宽高比 (letterbox padding) |
| **亚像素** | `subpix.win_size` | 3 | 搜索窗口大小 |
| | `subpix.max_iters` | 20 | 最大迭代次数 |
| | `subpix.epsilon` | 0.01 | 收敛精度 |

---

## ROS 2 接口

### 订阅话题

| 话题 | 类型 | 说明 |
|:---|:---|:---|
| `image_raw` | `sensor_msgs/msg/Image` | 相机图像输入 |
| `camera_info` | `sensor_msgs/msg/CameraInfo` | 相机内参 |

### 发布话题

| 话题 | 类型 | 说明 |
|:---|:---|:---|
| `armor_detector/armor` | `aerial_interfaces/msg/Armor` | 识别到的装甲板 3D 位姿 |
| `armor_detector/marker` | `visualization_msgs/msg/MarkerArray` | RViz 可视化标记 |
| `armor_detector/result_img` | `sensor_msgs/msg/Image` | 识别结果可视化图像 (debug) |
| `armor_detector/binary_img` | `sensor_msgs/msg/Image` | 二值化中间结果 (debug) |

---

## 物理模型

装甲板物理尺寸常量（定义于 `types.hpp`）：

| 参数 | 值 | 说明 |
|:---|:---:|:---|
| `LIGHT_WIDTH` | 12 mm | 灯条宽度 |
| `LIGHT_HEIGHT` | 8 mm | 灯条高度 |
| `LIGHT_RADIAL` | 25 mm | 灯条到装甲板中心径向距离 |
| `LIGHT_DISTANCE` | 42 mm | 上下灯条中心间距 |

PnP 物体点建模两个倾斜面（±22.5°），对应 RoboMaster 标准装甲板的左右两个可见面。

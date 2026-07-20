# armor_detector

订阅相机参数及图像流进行装甲板的识别并解算三维位置，输出识别到的装甲板在输入 frame 下的三维位置（一般是以相机光心为原点的相机坐标系）。

## 识别流程概览

```mermaid
flowchart TD
    A["RGB 图像"] --> B["灰度化 + 二值化"]
    B --> C["轮廓检测 findContours"]
    C --> D["极值点四边形拟合"]
    D --> E["颜色分类 (R/B/PURPLE)"]
    E --> F["灯条配对 matchLights"]
    F --> G["多装甲板一致性过滤"]
    G --> H["亚像素角点修正 (可选)"]
    H --> I["PnP 位姿估计"]
    I --> J["输出 3D 位姿"]
```

### 第一阶段：图像预处理 (`preprocessImage`)

| 原图 | 灰度二值化 |
|:---:|:---:|
| ![](docs/raw.png) | ![](docs/gray_bin.png) |

由于一般工业相机的动态范围不够大，灯条中心容易过曝（像素值 R≈B），基于颜色信息的二值化效果不佳。因此本实现采用**灰度二值化**：先转灰度图，再做固定阈值二值化（`binary_thres`，默认 60），将灯条颜色判断放在后续处理中。

### 第二阶段：灯条提取 (`findLights`)

1. 在二值图上调用 `cv::findContours`（`RETR_EXTERNAL` + `CHAIN_APPROX_SIMPLE`），仅保留最外层轮廓
2. 面积初筛：剔除面积过小（噪声）或过大（粘连）的轮廓
3. **极值点四边形拟合** (`extractAndValidateExtremalQuad`)：
   - 利用 `min(x+y)` / `max(x-y)` / `max(x+y)` / `min(x-y)` 从轮廓点中找到四个极值角点
   - 验证 4 个角点互不重复
   - 验证轮廓面积 / 四边形面积覆盖率在 `[min_quad_coverage, max_quad_coverage]` 范围内
   - 验证对边长度比差异 < `max_opposite_length_ratio_diff`
   - 验证对边方向角差异 < `max_opposite_angle_diff_deg`
4. 构建 `Light` 对象，计算质心、水平轴、长短边、倾斜角、面积等几何属性
5. **颜色分类**：沿四边形四个边缘逐像素采样 R/B 值：
   - 若 `|avg(R) - avg(B)| > color_diff_thresh` → 判定 RED（R>B）或 BLUE（B>R）
   - 若差值 ≤ 阈值且 `avg(R+B)/2 ≥ purple_intensity_thresh` → 判定 PURPLE
   - 否则丢弃该轮廓
6. 仅保留与 `detect_color` 配置匹配的灯条
7. 按面积 Top-K 筛选（`max_lights`），按 `center.y` 排序

| 红色灯条 | 蓝色灯条 |
|:---:|:---:|
| ![](docs/red.png) | ![](docs/blue.png) |

### 第三阶段：灯条配对 (`matchLights`)

对灯条做两两配对，通过 `isArmor()` 验证几何约束：

| 约束条件 | 参数 | 说明 |
|:---|:---|:---|
| 尺寸相似性 | `min_light_ratio` | 上下灯条长度比 ≥ 阈值 |
| 中心距离 | `min_center_distance` ~ `max_center_distance` | 归一化中心距（除以平均灯条高度） |
| 角度约束 | `max_angle` | 中心连线与平均水平轴法线夹角 |
| 横向偏移 | `max_horizontal_offset` | 沿平均水平轴方向的归一化偏移 |
| 平行度 | `max_parallel_angle_diff` | 两灯条水平轴夹角 |
| 宽度比 | `min_width_ratio` | min(宽1, 宽2) / max(宽1, 宽2) |

通过代价函数 `pairCost()` 综合评估候选对质量：
```
cost = (1 - size_ratio)
     + 0.2 * (angle_to_normal / max_angle)
     + 0.2 * (horizontal_offset / max_horizontal_offset)
     + 0.2 * (parallel_angle / max_parallel_angle_diff)
     + 0.2 * (1 - width_ratio)
```

按代价升序做贪心匹配：每个灯条最多参与一个配对，形成 `Armor` 对象。

### 第四阶段：多装甲板一致性过滤 (`filterInconsistentArmors`)

当检测到 ≥2 个装甲板时，基于多装甲板间的几何一致性剔除离群值：

1. **共线性过滤**：对所有 top/bottom 灯条中心分别做 PCA 拟合直线，迭代移除最大离群点（阈值 = `max_collinear_dev * avg_light_width`）
2. **平行度检查**：上下拟合线的夹角应 < 15°，否则剔除最大离群点
3. **垂直间距一致性**：各装甲板的 `center_distance / avg_light_width` 应接近中位数
4. **水平间距一致性**：相邻装甲板间距的归一化比例应接近中位数，通过综合评分（共线性 + 间距 + 面积倒数）剔除异常配对

### 第五阶段：亚像素角点修正（可选）

当 `use_subpix: true` 时，使用 OpenCV `cornerSubPix` 对每个灯条的四个角点进行亚像素级位置精化，在灰度图上寻找角点附近的精确边缘位置，提高 PnP 精度。

### 第六阶段：位姿估计 (`ArmorPoseEstimator`)

- 使用装甲板物理尺寸常量（灯条宽 12mm、高 8mm、径向距 25mm、灯条间距 42mm）构建 3D 物体点
- 物体点建模左右两个倾斜面（±22.5°），对应 RoboMaster 标准装甲板结构
- 通过 PnP 解算器估计装甲板在相机坐标系下的 3D 位姿（位置 + 四元数姿态）
- 最多保留 2 个装甲板，按 x 坐标排列

---

## TRT 预检模式

当 `use_trt: true` 时，先通过 TensorRT YOLO 检测模型做 ROI 预检：

```mermaid
flowchart LR
    A["全图"] --> B["TensorRT YOLO 推理"]
    B --> C["取最高置信度 ROI"]
    C --> D["扩展 ROI + 裁剪"]
    D --> E["ROI 内运行传统检测管线"]
    E --> F["坐标偏移回全图"]
```

- 模型输出检测框、置信度和类别（RED/BLUE/PURPLE）
- 按 `roi_padding`（默认 0.1）扩展 ROI 避免截断灯条
- 传统检测器的 `detect_colors` 设为该 ROI 的映射颜色，减少误检

---

## ArmorDetectorNode

装甲板识别 ROS 2 节点

### 发布话题

| 话题 | 类型 | 说明 |
|:---|:---|:---|
| `armor_detector/armor` | `aerial_interfaces/msg/Armor` | 识别到的装甲板 3D 位姿 |
| `armor_detector/marker` | `visualization_msgs/msg/MarkerArray` | RViz 可视化标记 |
| `armor_detector/result_img` | `sensor_msgs/msg/Image` | 识别结果可视化图像 (debug) |
| `armor_detector/binary_img` | `sensor_msgs/msg/Image` | 二值化图像 (debug) |

### 订阅话题

| 话题 | 类型 | 说明 |
|:---|:---|:---|
| `image_raw` | `sensor_msgs/msg/Image` | 相机图像输入 |
| `camera_info` | `sensor_msgs/msg/CameraInfo` | 相机内参 |

### 关键参数

| 参数 | 类型 | 默认值 | 说明 |
|:---|:---|:---:|:---|
| `debug` | bool | true | 是否开启调试可视化和话题发布 |
| `binary_thres` | int | 60 | 灰度二值化阈值 (0-255) |
| `detect_color` | list | `["BLUE"]` | 目标颜色：RED/BLUE/PURPLE |
| `use_trt` | bool | false | 是否启用 TensorRT 预检 |
| `use_subpix` | bool | true | 是否启用亚像素角点修正 |
| `light.min_ratio` | double | 0.25 | 灯条最小横纵比 |
| `light.max_ratio` | double | 2.5 | 灯条最大横纵比 |
| `light.max_angle` | double | 40.0 | 灯条最大倾斜角 (°) |
| `light.min_area` | double | 35.0 | 灯条最小面积 |
| `light.max_lights` | int | 50 | 最多保留候选灯条数 |
| `light.color_diff_thresh` | int | 100 | R/B 颜色差异阈值 |
| `armor.min_light_ratio` | double | 0.5 | 上下灯条最小长度比 |
| `armor.min_center_distance` | double | 3.0 | 最小归一化中心距 |
| `armor.max_center_distance` | double | 8.0 | 最大归一化中心距 |
| `armor.max_angle` | double | 35.0 | 配对最大倾斜角 (°) |
| `armor.max_horizontal_offset` | double | 1.8 | 最大归一化横向偏移 |
| `armor.max_parallel_angle_diff` | double | 30.0 | 上下灯条最大平行偏差 (°) |
| `armor.max_collinear_dev` | double | 1.5 | 共线性偏差阈值 |
| `armor.max_spacing_ratio_diff` | double | 0.5 | 垂直间距一致性阈值 |
| `armor.max_adjacent_ratio_diff` | double | 0.5 | 水平间距一致性阈值 |
| `trt.conf_thres` | double | 0.3 | TRT 置信度阈值 |
| `trt.roi_padding` | double | 0.1 | ROI 扩展比例 |
| `subpix.win_size` | int | 3 | 亚像素搜索窗口 |
| `subpix.max_iters` | int | 20 | 亚像素最大迭代次数 |
| `subpix.epsilon` | double | 0.01 | 亚像素收敛精度 |

---

## 关键数据结构

### Light

| 字段 | 类型 | 说明 |
|:---|:---|:---|
| `corners` | `array<Point2f,4>` | 四角点（TL/TR/BR/BL 顺序） |
| `center` | `Point2f` | 质心 |
| `left` / `right` | `Point2f` | 左右中点 |
| `top` / `bottom` | `Point2f` | 上下中点 |
| `axis` | `Point2f` | 水平轴方向（归一化） |
| `length` | double | 长边长度 |
| `width` | double | 短边长度 |
| `area` | double | 四边形面积 |
| `tilt_angle` | float | 倾斜角 (°) |
| `color` | EnemyColor | 颜色分类（RED/BLUE/PURPLE） |

### Armor

| 字段 | 类型 | 说明 |
|:---|:---|:---|
| `top_light` | `Light` | 上灯条 |
| `bottom_light` | `Light` | 下灯条 |
| `center` | `Point2f` | 装甲板中心（两灯条中心的中点） |
| `lights_area` | double | 两灯条总面积 |

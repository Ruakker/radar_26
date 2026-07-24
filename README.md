# HERO_Radar

## 项目概述

系统集成**单目视觉定位**、**激光雷达感知**、**软件无线电（SDR）信息波解析**、**裁判系统通信**以及**无人机反制（自瞄）**五大子系统，为 RoboMaster 赛场提供实时全域态势感知。

---

## 系统架构

### 整体架构

```mermaid
flowchart TB
    subgraph L1["<b>感知层 Perception</b>"]
        direction LR
        CAM["工业相机<br/>海康 20MP USB3.0"]
        LIDAR["激光雷达<br/>Livox Mid-360 / HAP"]
        SDR_HW["SDR 前端<br/>LimeSDR / PlutoSDR"]
        REF_SYS["裁判系统<br/>DJI RefSystem V2"]
        GIMBAL_MCU["云台 MCU<br/>串口控制"]
    end

    subgraph L2["<b>处理层 Processing</b>"]
        direction LR
        CAM_DET["<b>camera_detector</b><br/>YOLOv12 级联检测<br/>射线投射 3D 定位<br/>匈牙利匹配追踪"]
        LIDAR_DET["<b>lidar_detector</b><br/>GICP 点云配准定位<br/>KD-Tree 地图减法<br/>欧式聚类动态检测"]
        SDR["<b>sdr</b><br/>GNU Radio 2GFSK 解调<br/>DJI 协议帧解析<br/>3 路跳频切换"]
        AERIAL["<b>aerial_locker</b><br/>YOLO-pose / 传统CV 双模式<br/>角度空间 EKF 4 维追踪"]
    end

    subgraph L3["<b>通信层 Communication</b>"]
        direction LR
        ROS2["<b>ROS 2 Humble</b><br/>话题通信 —— 模块间数据交互"]
        ZMQ["<b>ZeroMQ</b><br/>跨进程通信 —— 仅 SDR ↔ referee_comm"]
    end

    subgraph L4["<b>决策展示层 Decision & Display</b>"]
        direction LR
        REF_COMM["<b>referee_comm</b><br/>裁判协议栈解析<br/>双倍易伤决策·坐标分发"]
        UI["<b>radar_ui</b><br/>PyQt5 雷达面板<br/>目标叠加·标记状态"]
    end

    %% ===== 感知层 → 处理层 =====
    CAM     -->  CAM_DET
    LIDAR   -->  LIDAR_DET
    SDR_HW  -->  SDR

    %% ===== 处理层 → 通信层 (ROS 2) =====
    CAM_DET    -- "ROS 2" --> ROS2
    LIDAR_DET  -- "ROS 2" --> ROS2
    AERIAL     -- "ROS 2" --> ROS2

    %% ===== 通信层 → 决策展示层 (ROS 2) =====
    ROS2 -- "ROS 2" --> REF_COMM
    ROS2 -- "ROS 2" --> UI

    %% ===== SDR ↔ referee_comm (ZMQ，唯一非 ROS 通道) =====
    SDR       -.->|"ZMQ PUSH :5556 / :5557"| REF_COMM
    REF_COMM  -.->|"ZMQ PULL :5555"| SDR

    %% ===== 决策展示层 → 外部设备 =====
    REF_COMM == "串口 115200bps" ==> REF_SYS
    AERIAL    -->  GIMBAL_MCU
    CAM_DET   -->  UI

    %% ===== 样式 =====
    style L1 fill:#1a1a2e,stroke:#3a3a5e,color:#c0c0d0
    style L2 fill:#0f3460,stroke:#1a5276,color:#c0d0e0
    style L3 fill:#2d2d4a,stroke:#6c5ce7,color:#d0c0f0
    style L4 fill:#4a1a2e,stroke:#c0392b,color:#e0c0c0
```

> **图例**：`-->` ROS 2 话题 | `-.->` ZeroMQ | `==>` 串口

### 进程部署架构（tmux 会话）

```
┌─ hero_radar (tmux session) ─────────────────────────────────────────────────┐
│                                                                             │
│  ┌─ camera_armor ───┐  ┌─ robot_desc ──────┐  ┌─ serial_ec ──────────────┐ │
│  │ camera_driver +   │  │ robot_description │  │ gimbal MCU serial comm  │ │
│  │ armor_detector    │  │ URDF publisher    │  │ (Boost.Asio, CRC)       │ │
│  │ (ComposableNode)  │  └──────────────────┘  └──────────────────────────┘ │
│  └──────────────────┘                                                      │
│                                                                             │
│  ┌─ livox_driver ───┐  ┌─ lidar ─────────────┐  ┌─ solver ───────────────┐ │
│  │ Livox LiDAR ROS2  │  │ localization +      │  │ EKF tracking + gimbal │ │
│  │ driver node       │  │ dynamic_cloud       │  │ command generation    │ │
│  └──────────────────┘  │ (ComposableNode)    │  └────────────────────────┘ │
│                         └────────────────────┘                              │
│  ┌─ referee ────────────┐  ┌─ sdr ──────────────────────────────────────┐  │
│  │ referee_comm_node    │  │ GNU Radio 2GFSK flowgraph                  │  │
│  │ (serial + ZMQ + ROS) │  │ (LimeSDR → demod → ZMQ output)             │  │
│  └──────────────────────┘  └────────────────────────────────────────────┘  │
│                                                                             │
│  ┌─ camera_det ──────────────────────────────────────────────────────────┐  │
│  │ main.py (PyQt5 UI + detection + ray-casting + Hungarian tracking)     │  │
│  └───────────────────────────────────────────────────────────────────────┘  │
│                                                                             │
│  ┌─ record ───────────┐  ┌─ screen_rec ──────┐                            │
│  │ ros2 bag recording │  │ screen recording  │                            │
│  └────────────────────┘  └───────────────────┘                            │
└─────────────────────────────────────────────────────────────────────────────┘
```

各窗口由 `_restart_wrapper.sh` 包装，进程崩溃后自动重启（延迟 1s）。通过环境变量控制模块启停：`ENABLE_AERIAL_LOCKER`、`ENABLE_CAMERA_DETECTOR`、`ENABLE_REFEREE_COMM`、`ENABLE_SDR`、`SDR_SIDE`（RED/BLUE）。

---

## 模块详解

### 1. camera_detector — 视觉检测与射线求交定位

高分辨率工业相机图像采集 → 多层级目标检测 → 三维射线投射定位 → 匈牙利匹配多目标追踪 → PyQt5 雷达面板展示。包含相机标定（PnP 外参求解）、实时 UI 控制（曝光/增益）、裁判系统数据收发。

#### 整体数据流

```mermaid
flowchart TD
    CAM["<b>图像输入</b> (3 模式)<br/>① 海康相机: 5472×3648 Bayer→RGB<br/>② ROS 话题: 订阅指定 image topic<br/>③ 本地视频: 读取文件用于仿真测试"]

    subgraph DETECT["检测管线 (BaseDetector)"]
        direction LR
        CAR_DET["<b>Stage 1<br/>车辆检测</b><br/>YOLO12-s + ByteTrack<br/>输入 1280×1280<br/>conf≥0.05, max_det=10"]
        CROP["<b>ROI 裁剪</b><br/>每辆车裁剪<br/>装甲板区域"]
        ARMOR_DET["<b>Stage 2<br/>装甲板检测</b><br/>YOLO26-n, 输入 192×192<br/>位置 + 颜色(蓝/红/灰)"]
        DIGIT["<b>Stage 3<br/>数字分类</b><br/>MobileNet-V2<br/>输入 64×64, FP16<br/>输出: 1/2/3/4/S"]
        FUSE["<b>分类融合</b><br/>颜色 + 数字 → class_id<br/>0-4:蓝 5-9:红 10-14:死亡"]
        RAY["<b>3D 定位</b><br/>底边中点→PixelToWorld<br/>去畸变→反投影→射线求交"]
        MAX_ARMOR["<b>取最大置信度</b><br/>装甲板作为<br/>该车辆最终检测"]
    end

    subgraph TRACK["追踪管线 (CascadeMatchTracker)"]
        direction LR
        KF_PRED["<b>卡尔曼预测</b><br/>KFBox: 8维 [cx,cy,w,h,...]<br/>KF2d: 4维 [x,y,vx,vy]<br/>对 CONFIRMED/LOST 预测"]
        HUNG["<b>匈牙利匹配</b><br/>W1×类别置信度 + W2×IoU<br/>+ W4×3D距离 + bot_id<br/>scipy.linear_sum_assignment"]
        FSM["<b>状态机更新</b><br/>INACTIVE → TENTATIVE(≥2 hit)<br/>→ CONFIRMED → LOST<br/>→ (miss≥5) → INACTIVE + 猜点"]
    end

    subgraph OUTPUT["输出"]
        direction LR
        subgraph PUB["ROS 2 发布 (RefereeRosClient)"]
            direction TB
            PUB_MAP["RadarMapData<br/>/referee/radar_map_data<br/>12 机器人全量坐标"]
            PUB_CMD["RadarCustomCmd<br/>/referee/radar_custom_cmd<br/>坐标 + 飞镖预警"]
        end
        subgraph UI_PANEL["PyQt5 雷达面板 (主线程)"]
            direction TB
            UI_IMG["实时图像显示"]
            UI_FIELD["场地投影<br/>12 机器人位置<br/>阵营自适应翻转"]
            UI_STATUS["状态监控<br/>相机/裁判连接<br/>双倍易伤/干扰波/飞镖闸门"]
        end
    end

    CAM -->|"图像帧"| CAR_DET
    CAR_DET --> CROP --> ARMOR_DET --> DIGIT --> FUSE
    FUSE --> MAX_ARMOR
    CAR_DET -.-> MAX_ARMOR
    CAR_DET --> RAY --> MAX_ARMOR
    MAX_ARMOR -->|"SingleDetectionResult[]"| KF_PRED
    KF_PRED --> HUNG --> FSM
    FSM --> PUB_MAP
    FSM --> PUB_CMD
    FSM -->|"12 机器人坐标"| UI_FIELD

    CAM -.->|"原始帧"| UI_IMG
```
```

#### 检测管线详解

##### Stage 1: 车辆检测 (PredictorWithTracker)

- 模型：YOLOv12-s，TensorRT 加速（`.pt` 或 `.engine`）
- 输入分辨率 1280×1280，`conf_thres=0.05`, `iou_thres=0.5`, `max_det=10`
- ByteTrack 内置于 `model.track()` 调用中（`persist=True`），自动为每辆车分配 `track_id`
- 输出：`(class_id, xyxy, confidence, track_id)` — class_id 目前固定为 0（单类 "car"），track_id 由 ByteTrack 维护

##### Stage 2: 装甲板检测 (YOLOv12-n)

- 按车辆 ROI 裁剪原图 → 输入 192×192 → YOLOv12-n 检测装甲板
- 输出 15 类：B1-B4 + BS (蓝方), R1-R4 + RS (红方), G1-G4 + GS (死亡/灰)
- 颜色推断：蓝色(0-4)、红色(5-9)、灰色/死亡(10-14)

##### Stage 3: 数字分类 (MobileNet-V2)

- 按装甲板 ROI 裁剪原图 → PIL.Image → NormalTransform(64×64) → FP16 推理
- 分类 5 类数字：1, 2, 3, 4, S（哨兵）
- 支持模型切换：`mobilenet` / `resnet18` / `efficientnet`，通过配置文件 `digit_model_type` 指定
- 批量推理：所有车辆的所有装甲板一次性 batch 推理

##### 分类融合

将 Stage 2 的颜色（0=蓝/1=红/2=灰）与 Stage 3 的数字（0-4）合并为最终 class_id：

- 蓝色(0) + pattern_id → class_id 0-4 (B1-B7)
- 红色(1) + pattern_id → class_id 5-9 (R1-R7)
- 灰色(2/死亡) + pattern_id → class_id 10-14

每辆车取最高装甲板置信度的检测结果作为该车的最终检测。

#### 三维射线投射定位

突破传统透视变换的平面假设，直接通过相机模型与世界坐标系的几何关系求解三维位置：

```
像素坐标 (u, v)
    │
    ▼
去畸变: cv2.undistortPoints(u, v, K, dist)
    │
    ▼
相机系方向: cam_dir = K⁻¹ · [u', v', 1]ᵀ
    │
    ▼
世界系方向: world_dir = Rᵀ · cam_dir
    │
    ▼
射线求交: Open3D RaycastingScene.cast_rays(eye=C, dir=world_dir)
    │
    ▼
世界坐标: (X, Y, Z)
```

取车辆检测框的**底边中点** `((x1+x2)/2, y2)` 作为像素输入，射线与场地 PLY 网格模型求交，交点即为目标在场地坐标系下的 (X, Y, Z)。更换 PLY 场地文件即可适配不同赛季场地。

#### 匈牙利匹配多目标追踪

将多目标追踪建模为二分图最优匹配问题：

- **代价矩阵** — 融合四维特征：
  - **类别置信度** `W1=5.0` — BotIdTrack 维护每个 tracker ID 过去 30 帧的 class_id 历史，指数衰减权重（τ=0.5）计算各类别置信度分布，死亡类别（10-14）按 0.8 权重反向映射到活机器人
  - **IoU 距离** `W2=1.0` — 检测框与追踪框的交并比
  - **3D 中心距离** `W4=0.4` — 射线投射 3D 位置的欧氏距离
  - **bot_id 匹配** — 检测的 ByteTrack tracker_id 与追踪的 bot_id 一致时 +1.0
- **匈牙利求解** — `scipy.optimize.linear_sum_assignment` 求解全局最小代价匹配，INACTIVE/TENTATIVE 使用宽松阈值 `-1.0`，CONFIRMED/LOST 使用严格阈值 `-0.5`
- **卡尔曼滤波** — 双滤波器并行：
  - `KalmanFilterBox` (8 维) — 图像空间 `[cx, cy, w, h, vcx, vcy, vw, vh]`，跳跃检测阈值 100px
  - `KalmanFilter2d` (4 维) — 世界空间 `[x, y, vx, vy]`，过程噪声由 `q_std=2.0` 调制，测量噪声 `r_std=1.0`，离群过滤阈值 1.5m
- **坐标变换** — 3D 相机系坐标通过 `solidwork2uwb` 转换为 UWB 场地坐标系：红方 `pos_x=-z+14.0, pos_y=-x+7.5`，蓝方取镜像
- **状态机** — 维护 10 个目标槽位（B1-B7, R1-R7）：
  - `INACTIVE` → (匹配成功) → `TENTATIVE`（hit_count=0）
  - `TENTATIVE` → (连续 ≥2 命中) → `CONFIRMED`（重置 Kalman）
  - `CONFIRMED` → (失配) → `LOST`（miss_count=0）
  - `LOST` → (失配 < 5 帧) → 保持；→ (失配 ≥ 5 帧) → `INACTIVE` + 反向猜点
  - bot_id 跳变时自动重置 Kalman 滤波器
- **反向猜点** — 目标丢失后，`PointGuesser` 根据 Kalman 速度方向与预配置猜点（`guess_pts.yaml`，按阵营自适应）计算余弦相似度 + 距离衰减得分，选取最优猜点位置

#### Lidar 无人机数据融合

`MainEventLoop` 在追踪结果更新后，从 `RefereeRosClient` 获取 LiDAR 检测的敌方无人机位置（`/perception/enemy_aerial_dart_status`），覆盖视觉追踪中对应无人机的目标槽位。若 LiDAR 数据超时（0.5s），回退到猜点配置 `guess_pts.yaml` 中的 E6 预设位置。

#### ROS 2 数据发布

`RefereeRosClient` 作为独立 ROS 2 Node，在后台线程（`SingleThreadedExecutor`）运行，负责：

- **订阅** — `/referee/robot_status`, `/referee/game_status`, `/referee/game_robot_hp`, `/referee/dart_info`, `/referee/radar_mark_progress`, `/referee/radar_info`, `/perception/enemy_aerial_dart_status`
- **发布** — `RadarMapData`（12 机器人全量坐标 → `/referee/radar_map_data`）、`RadarCustomCmd`（坐标 + 飞镖预警 → `/referee/radar_custom_cmd`）
- **阵营识别** — 根据 `robot_id < 100`（红方）或 `≥ 100`（蓝方）自动切换坐标系
- **超时管理** — 裁判系统 1.2s 超时断连，LiDAR 数据超时可配置（默认 1.2s）

---

### 2. aerial_locker — 无人机反制/视觉自瞄系统

运行在机器人端的完整视觉自瞄系统。`camera_driver` 与 `armor_detector` 以 ComposableNode 形式共置在同一多线程容器（`vision_container`）中，通过进程内通信零拷贝传递图像；`armor_solver` 与 `serial_ec` 独立进程运行。

```mermaid
flowchart TD
    subgraph CONTAINER["vision_container (ComposableNodeContainer, 进程内通信)"]
        direction LR
        subgraph CAM_DRV["camera_driver"]
            HIK["海康 MVS SDK<br/>Bayer→RGB<br/>动态曝光/增益"]
        end
        subgraph ARMOR_DET["armor_detector (双模式)"]
            direction TB
            TRAD["<b>traditional</b><br/>灰度→二值→轮廓提取<br/>灯条配对→PnP 解算"]
            POSE["<b>pose_net</b><br/>YOLO26n-pose TensorRT<br/>直接输出关键点中心"]
        end
    end

    subgraph SOLVER["armor_solver (独立进程)"]
        direction LR
        EKF_TRACK["EKF 追踪器<br/>状态: yaw,v_yaw,pitch,v_pitch<br/>观测: 角度恒等<br/>Ceres autodiff Jacobian"]
        GATE["Mahalanobis 离群过滤<br/>自适应误差比例限速"]
        SOLVE["Solver: 速度预测<br/>250Hz GimbalCmd"]
    end

    subgraph SERIAL_EC["serial_ec (独立进程)"]
        direction LR
        MODE["模式仲裁<br/>manual > tracking > scan"]
        CLAMP["角度钳位 + 反向<br/>CRC8/CRC16 串口协议<br/>0xAA 帧头·1000Hz"]
        EC["云台 MCU"]
    end

    CAM_DRV -- "image_raw<br/>camera_info" --> ARMOR_DET
    ARMOR_DET -- "Armor (center, yaw, pitch)" --> EKF_TRACK
    EKF_TRACK --> GATE --> SOLVE
    SOLVE -- "GimbalCmd (yaw,pitch)" --> MODE
    MODE --> CLAMP --> EC
    EC -- "GimbalFb (yaw,pitch 反馈)" --> MODE
```

#### 装甲板检测管线（传统 CV 模式）

仅 `detector_mode: "traditional"` 时启用：

1. **预处理** — RGB 转灰度，自适应二值阈值分割
2. **灯条提取** — `findContours` 提取轮廓，四边形验证（长宽比、倾斜角、凸性、面积），支持 `cv::cornerSubPix` 亚像素精化
3. **灯条配对** — 按目标颜色（RED/BLUE/PURPLE）筛选，贪心几何约束配对
4. **PCA 共线过滤** — 对所有候选装甲板的上下灯条中心分别做 PCA 拟合直线，计算每个装甲板到该直线的垂直距离，迭代剔除偏离超过 `max_collinear_dev * light_width` 的离群装甲板（最多 5 轮）。随后校验两线平行度、垂直间距一致性、水平间距一致性
5. **PnP 位姿解算** — 使用 8 点 3D 模型（上下灯条各 4 角点，灯条宽 12mm 高 8mm，径向深 25mm，灯条距 42mm），两面对称（±22.5°），`cv::solvePnP` + `solvePnPRefineLM` 精化。验证条件：Z>0 且重投影误差 < 100px

#### 检测路径

支持两种独立检测模式，通过 `detector_mode` 配置切换：

| 模式 | `detector_mode` | 说明 |
|------|:---:|------|
| 传统 CV | `"traditional"` | 全图灰度阈值 → 轮廓灯条提取 → 配对 → PnP 位姿解算（要求 ≥2 装甲板） |
| Pose 网络 | `"pose_net"` | TensorRT YOLO26n-pose 端到端推理，直接输出关键点中心 + 边界框 |

##### Pose 网络模式

- **模型架构**：YOLO26n-pose，在 COCO-pose 预训练权重上微调
- **数据集**：`training_workspace/laser_detector/laser_detector_split/`（841 train / 226 val）
- **类别**：2 类 — `grey`(0) / `colored`(1)（红/蓝/紫统一）
- **输出**：1 个关键点 (kpt_shape=[1,2])，即装甲板中央光斑的中心坐标
- **输入分辨率**：640×640，letterbox 预处理
- **推理格式**：`[1, 300, 8]` — 8 值/检测：`[x1, y1, x2, y2, conf, cls, kp_x, kp_y]`

**导出 Engine**：
```bash
# 1. 训练 (train_config.yaml)
python3 train.py train_config.yaml

# 2. 导出 ONNX (venv 中执行)
python3 -c "from ultralytics import YOLO; YOLO('best.pt').export(format='onnx', imgsz=640, half=False, simplify=True, end2end=True)"

# 3. 构建 TRT Engine（必须用系统 TRT 10.13，不能用 venv 的 10.12！）
/usr/src/tensorrt/bin/trtexec --onnx=best.onnx --saveEngine=pose.engine --fp16

# 4. 部署到 model 目录
cp pose.engine src/aerial_locker/armor_detector/model/
```

> ⚠️ **版本兼容**：系统 TRT 为 10.13.2.6，venv 中 TensorRT 为 10.12.x。engine 不跨版本兼容，**必须用系统 `trtexec` 构建 engine**。

**配置示例** (`armor_detector_params.yaml`)：
```yaml
detector_mode: "pose_net"
pose_net:
  engine_path: "package://armor_detector/model/pose.engine"
  input_width: 640
  input_height: 640
  conf_thres: 0.3
  max_det: 1
  input_rgb: true
  letterbox: true
```

#### 视觉伺服数据流

```mermaid
flowchart LR
    subgraph 检测路径["两种检测模式（二选一）"]
        direction TB
        TRAD["<b>traditional</b><br/>灰度→轮廓→灯条配对<br/>PnP 位姿解算<br/>(≥2 装甲板)"]
        POSE["<b>pose_net</b><br/>YOLO26n-pose TensorRT<br/>直接输出关键点中心<br/>+ angular deviation"]
    end
    SOLVER["<b>armor_solver</b><br/>角度空间 EKF 追踪<br/>状态: yaw,v_yaw,pitch,v_pitch<br/>测量模型: 恒等观测<br/>Ceres autodiff Jacobian"]
    SERIAL["<b>serial_ec</b><br/>串口收发<br/>250Hz GimbalCmd"]

    TRAD --> SOLVER
    POSE --> SOLVER
    SOLVER --> SERIAL
```

**两种模式输出统一的 `Armor.msg`**（`center_x, center_y, yaw, pitch, valid`），下游 `armor_solver` 无感知切换。

#### EKF 角度空间追踪

4 维扩展卡尔曼滤波，在图像角度空间追踪：

$$x = [yaw, v\_yaw, pitch, v\_pitch]^T \qquad z = [yaw, pitch]^T$$

- **状态转移** — 恒速运动模型 `yaw_{t+1}=yaw+v_yaw·dt`, `pitch_{t+1}=pitch+v_pitch·dt`（Ceres Jet autodiff）
- **观测模型** — 恒等观测 `z[0]=x[0], z[1]=x[2]`（检测器直接给出目标与光轴的角偏差）
- **测量值** — `target_yaw = gimbal_fb.yaw - Armor.yaw`，`target_pitch = gimbal_fb.pitch + Armor.pitch`
- **过程噪声** — `sigma2_q` 调制，Q 矩阵按 dt 的 4 次/2 次幂缩放
- **测量噪声** — `r` 对角阵
- **离群过滤** — Mahalanobis 距离门限 `maha_gate`，超过 χ²(2) 阈值的测量被拒绝
- **自适应速率限制** — 每帧输出步长 = 误差 × `error_gain`，误差大时快跟，误差小时自动减速
- **Solver** — 速度预测 `position + velocity × (dt + prediction_delay)`，输出 250Hz `GimbalCmd`

**关键配置** (`armor_solver_params.yaml`)：
```yaml
ekf:
  sigma2_q: 1.0          # 过程噪声
  r: 1e-3                # 测量噪声 (rad²)
tracker:
  tracking_thres: 2      # 连续 N 帧命中 → TRACKING
  lost_time_thres: 0.1   # 连续 N 秒丢失 → LOST
  maha_gate: 50.0        # 马氏距离平方门限
solver:
  prediction_delay: 0.0  # 预测延迟补偿 (s)
  error_gain: 0.3        # 自适应速率增益 (0~1)
  max_rate: 400.0        # 安全上限 (deg/s)
```

#### serial_ec 串口通信

- **三模式仲裁** — manual（键盘/话题）> tracking（来自 armor_solver，超时可配）> scanning（自动扫描指定范围）
- **协议** — 帧头 `0xAA` + 长度 + 序号 + CRC8 头校验 + CmdID `0x01` + `Ctrl_info_t`（yaw/pitch/fire floats），1000Hz 收发
- **反馈** — 接收云台编码器角度，发布 `gimbal_fb` 话题，广播 `odom → gimbal_link` TF

---

### 3. lidar_detector — 激光雷达感知

Livox 激光雷达驱动的实时定位、动态目标检测与离线地图构建。`localization` 与 `dynamic_cloud` 以 ComposableNode 形式共置在同一多线程容器（`lidar_container`）中，通过进程内通信零拷贝传递点云；`map_builder` 独立运行。

```mermaid
flowchart TD
    LIVOX["Livox LiDAR<br/>Mid-360 / HAP"] -->|"/livox/lidar<br/>PointCloud2"| INPUT

    subgraph CONTAINER["lidar_container (ComposableNodeContainer, intra-process)"]
        direction TB

        subgraph LOCAL["localization 节点"]
            direction LR
            G_ACCUM["GridMap 累积<br/>20 帧滑动窗口<br/>0.1° 方位/仰角网格<br/>每格保留最远点"]
            G_CROP["空间裁剪<br/>x:5→30, y:-10→8, z<7"]
            G_VOXEL["VoxelGrid 下采样<br/>leaf=0.1m (源+目标)"]
            G_GICP["GICP 配准<br/>fitnessScore < 0.2 锁定<br/>跳过后续帧配准"]
            G_TF["TF 广播<br/>rm_frame → livox_frame"]
            G_MAP["发布 /livox/map<br/>(每10s)"]
        end

        subgraph DYN["dynamic_cloud 节点"]
            direction LR
            D_KDTREE["加载地图 PCD<br/>VoxelGrid 0.1m<br/>构建 KD-Tree"]
            D_TF["TF 查询<br/>rm_frame→livox_frame<br/>点云坐标变换"]
            D_ROI["ROI 空间过滤<br/>主动态区: x 3→28, y 0→15, z 0→1.4<br/>排除: 机器人站立区·菱形禁区<br/>分流: 无人机区 + 飞镖闸门区"]
            D_SUB["12 线程 KD-Tree 减法<br/>distance² > 0.1 → 动态点"]
            D_ACCUM["3 帧滑动窗口累积<br/>动态云 + 其他云"]
            D_DART["飞镖闸门检测<br/>x:27→28, y:3.725→4.725, z:2→3<br/>点数 > min_cloud_size"]
            D_AERIAL["无人机检测<br/>x:12→27, y:1→3.5, z:1.7→3<br/>欧式聚类 Tol=0.35m<br/>5~1000 点, 取最大簇质心"]
        end

        G_ACCUM --> G_CROP --> G_VOXEL --> G_GICP --> G_TF
        G_GICP --> G_MAP
        D_KDTREE --> D_SUB
        D_TF --> D_ROI --> D_SUB --> D_ACCUM --> D_DART
        D_ACCUM --> D_AERIAL
    end

    subgraph MB["map_builder 节点 (独立进程)"]
        direction LR
        M_FILTER["点云过滤<br/>距离 1→80m<br/>包围盒 ±80m"]
        M_VOXEL1["逐帧 VoxelGrid<br/>leaf=0.05m"]
        M_ACCUM["地图累积 +="]
        M_VOXEL2["地图 VoxelGrid<br/>leaf=0.10m"]
        M_BUDGET["点预算管理<br/>max 1,200,000 点<br/>CropBox 收缩"]
        M_SAVE["保存 PCD<br/>每 20 帧"]
        M_PUB["发布 /livox/built_map<br/>(每 1s)"]
    end

    INPUT --> G_ACCUM
    INPUT --> D_TF
    INPUT --> MB

    D_DART --> OUT_MSG["/perception/<br/>enemy_aerial_dart_status"]
    D_AERIAL --> OUT_MSG
    D_ACCUM --> DYN_OUT["/livox/lidar_dynamic<br/>/livox/lidar_other"]
    G_VOXEL --> G_FLT_PUB["/filter_map"]
```

> **虚线方框** `lidar_container` 内为 ComposableNode 容器，`localization` 与 `dynamic_cloud` 通过 `use_intra_process_comms` 零拷贝共享点云数据。`map_builder` 为独立 `rclcpp::Node`。

#### localization — GICP 定位

1. **GridMap 累积**（20 帧滑动窗口）— 每帧点云映射到方位角/仰角网格（0.1° 分辨率），每个格保留距离最远的点，滤除近处遮挡物，提取环境轮廓
2. **空间裁剪** — 保留场地有效区域 `x ∈ (5, 30), y ∈ (-10, 8), z < 7`
3. **VoxelGrid 下采样** — 源点云和目标地图（预建 PCD）均降采样至 0.1m 分辨率
4. **GICP 配准** — 使用人工设定的初始位姿 `(x,y,z,roll,pitch,yaw)` 进行 GICP 配准；当 `fitnessScore < 0.2` 时锁定 `has_aligned_`，后续帧跳过配准仅发布已收敛的 TF
5. **TF 发布** — 广播 `rm_frame → livox_frame` 变换，供 `dynamic_cloud` 和下游模块查询使用
6. **地图发布** — 每 10s 将预建地图 PCD 发布到 `/livox/map`

#### dynamic_cloud — 动态目标检测

1. **加载静态地图** — 从 `localization` 包读取 `RM2026.pcd`，VoxelGrid 0.1m 降采样，构建全局 KD-Tree
2. **TF 坐标变换** — 查询 `rm_frame → livox_frame`（来自 localization），将当前帧点云变换到场地坐标系
3. **ROI 空间过滤**（在 `rm_frame` 下执行）：
   - **主动态检测区** `x ∈ (3, 28), y ∈ (0, 15), z ∈ (0, 1.4)` — 地面车辆活动范围
   - **排除区 1** `y ∈ (0, 5) ∧ x > 25` — 机器人站立区域（雷达自身位置）
   - **排除区 2** 菱形禁区 — `(x+y)` 与 `(y-x)` 两对角约束，排除固定障碍物
   - **分流** — 飞镖闸门区 `x:27→28, y:3.725→4.725, z:2→3` 和无人机区 `x:13→27.5, y:0.2→6.2, z:1.7→3` 单独进入 `other_filtered_cloud`
4. **KD-Tree 地图减法**（12 线程并行）— 对过滤后的每个点 K=1 最近邻搜索，距离² > 0.1 判定为动态点
5. **3 帧滑动窗口累积** — 动态点云和 other 点云分别维护 3 帧 FIFO 窗口，拼接后发布到 `/livox/lidar_dynamic` 和 `/livox/lidar_other`
6. **飞镖闸门检测** — 从 other 累积云中按空间范围 `x:27→28, y:3.725→4.725, z:2→3` 提取，点数 > `dart_gate_min_cloud_size`（3）判定闸门开启
7. **无人机检测** — 从 other 累积云中按空间范围 `x:12→27, y:1→3.5, z:1.7→3` 提取，欧式聚类（Tol=0.35m, 5~1000 点），取最大簇质心作为无人机 3D 位置
8. **状态发布** — `EnemyAerialDartStatus`（无人机位置/有效性/最大簇大小/总簇数 + 飞镖闸门开启状态/点云数量）发布到 `/perception/enemy_aerial_dart_status`

#### map_builder — 离线建图

1. **点云过滤** — 距离 1~80m，包围盒 `x,y ∈ [-80,80], z ∈ [-5,10]`，排除无效点（NaN/Inf）
2. **逐帧降采样** — `pass_leaf_size=0.05m` VoxelGrid，减少单帧噪声
3. **地图累积** — 逐帧添加到全局地图 `map_cloud_ += filtered`
4. **全局降采样** — `voxel_leaf_size=0.10m` VoxelGrid 压缩整体点密度
5. **点预算管理** — 超过 1,200,000 点后使用 CropBox 按包围盒尺寸逐步收缩，防止内存溢出
6. **定期保存** — 每 20 帧保存 PCD（二进制格式）；析构时自动保存
7. **实时发布** — 每 1s 将构建中的地图发布到 `/livox/built_map`

---

### 4. sdr — 软件无线电信息波解析

基于 GNU Radio + LimeSDR 的 2GFSK 信号实时解调，解析 DJI 通信协议以获取敌方位置与密码。

```mermaid
flowchart LR
    subgraph 射频前端["射频前端"]
        ANT["天线接收"]
        LIMESDR["LimeSDR/PlutoSDR<br/>IIO 数据采集"]
    end

    subgraph GNU Radio 流图["GNU Radio 信号处理"]
        SELECTOR["频率选择器<br/>3 路跳频切换<br/>ZMQ 控制:5555"]
        FILTER["数字下变频 + 低通滤波"]
        DEMOD["2GFSK 解调<br/>Quadrature Demod"]
        CLOCK["时钟恢复<br/>Symbol Sync"]
        FRAME_SYNC["帧同步<br/>CRC 校验"]
    end

    subgraph 协议解析["DJI 协议解析"]
        EPY_INFO["Embedded Python Block<br/>信息帧解析<br/>0x0A01-0x0A05"]
        EPY_INTER["Embedded Python Block<br/>干扰帧解析<br/>0x0A06"]
    end

    subgraph 输出["数据输出"]
        ZMQ_INFO["ZMQ PUSH<br/>tcp://127.0.0.1:5556<br/>敌方位置/血量/子弹"]
        ZMQ_INTER["ZMQ PUSH<br/>tcp://127.0.0.1:5557<br/>密码破解密钥"]
    end

    ANT --> LIMESDR --> SELECTOR --> FILTER --> DEMOD --> CLOCK --> FRAME_SYNC
    FRAME_SYNC --> EPY_INFO --> ZMQ_INFO
    FRAME_SYNC --> EPY_INTER --> ZMQ_INTER
```

**信号处理链路**：天线 → LimeSDR IIO 采集 → 频率选择器（3 路，ZMQ 控制切换）→ 数字下变频 + 低通滤波 → Quadrature Demod 2GFSK 解调 → Symbol Sync 时钟恢复 → 帧同步 + CRC 校验 → Embedded Python Block 协议解析。

**关键设计**：
- 红蓝双模 — RED/BLUE 两套独立 GNU Radio 流图，适配不同阵营的频点和协议参数
- 跳频支持 — referee_comm 通过 ZMQ 控制端口（5555）发送路径切换指令，在 3 个频段间实时切换
- 双通道输出 — 信息通道（ZMQ:5556，0x0A01-0x0A05 帧）与干扰通道（ZMQ:5557，0x0A06 帧）独立推流

---

### 5. referee_comm — 裁判系统通信与雷达决策

裁判系统与 ROS 2 生态之间的枢纽，负责串口协议解析、SDR 数据中转、雷达决策逻辑执行、多机器人坐标分发。

```mermaid
flowchart TD
    subgraph 输入源["数据输入"]
        SERIAL_IN["裁判系统串口<br/>/dev/ttyREFEREE<br/>115200bps"]
        ZMQ_SDR_INFO["SDR 信息通道<br/>tcp://127.0.0.1:5556"]
        ZMQ_SDR_INTER["SDR 干扰通道<br/>tcp://127.0.0.1:5557"]
    end

    subgraph 协议解析["协议解析"]
        REF_PARSER["RefSystem V2 协议栈<br/>mod_RefSystem.c"]
        ZMQ_PARSER["zmq_dji_parser<br/>DJI 帧解析"]
    end

    subgraph ROS 发布["ROS 2 数据发布"]
        GAME_STATUS["/referee/game_status"]
        ROBOT_HP["/referee/game_robot_hp"]
        ROBOT_STATUS["/referee/robot_status"]
        RADAR_MAP["/referee/radar_map_data<br/>12 机器人位姿"]
        RADAR_INFO["/referee/radar_info<br/>双倍易伤/干扰"]
        DART_INFO["/referee/dart_info"]
    end

    subgraph 决策逻辑["雷达决策"]
        DV_DECISION["双倍易伤触发判定"]
        PWD_CRACK["密码破解与发送"]
        FREQ_CTRL["SDR 跳频控制<br/>ZMQ → SDR:5555"]
    end

    subgraph 坐标分发["多机协同"]
        COORD_SEND["向己方机器人发送<br/>雷达地图坐标"]
    end

    SERIAL_IN --> REF_PARSER
    ZMQ_SDR_INFO --> ZMQ_PARSER
    ZMQ_SDR_INTER --> ZMQ_PARSER

    REF_PARSER --> GAME_STATUS
    REF_PARSER --> ROBOT_HP
    REF_PARSER --> ROBOT_STATUS
    REF_PARSER --> DART_INFO
    ZMQ_PARSER --> RADAR_MAP
    REF_PARSER --> RADAR_INFO

    RADAR_MAP --> DV_DECISION --> SERIAL_OUT["裁判系统串口发送"]
    RADAR_MAP --> PWD_CRACK --> SERIAL_OUT
    RADAR_MAP --> FREQ_CTRL
    RADAR_MAP --> COORD_SEND --> SERIAL_OUT
```

**三通道数据融合**：

| 通道 | 协议 | 端点 | 方向 |
|------|------|------|------|
| 裁判系统串口 | DJI RefSystem V2 | `/dev/ttyREFEREE` @ 115200 | 双向 |
| SDR 信息通道 | ZMQ PUSH/PULL | `tcp://127.0.0.1:5556` | SDR → referee |
| SDR 干扰通道 | ZMQ PUSH/PULL | `tcp://127.0.0.1:5557` | SDR → referee |
| SDR 控制通道 | ZMQ PULL/PUSH | `tcp://127.0.0.1:5555` | referee → SDR |

**双倍易伤决策逻辑**：基于比赛剩余时间和基地血量的双重阈值判定，触发时通过串口向裁判系统发送双倍易伤指令：

```
触发条件:
  剩余时间 < 360s 且 标记数 >= 2  →  触发
  剩余时间 < 300s 且 标记数 >= 1  →  触发
  基地血量 <= 4000  且 标记数 >= 2  →  触发
  基地血量 <= 3000  且 标记数 >= 1  →  触发
```

**多机协同**：referee_comm 将通过 SDR 解析获得的 12 机器人全量坐标（`RadarMapData`）通过裁判系统串口分发给己方各机器人，实现雷达到机器人的坐标下发。

---

### 6. radar_interfaces — 自定义 ROS 2 消息

系统各模块间通信的数据格式定义，统一由 `radar_interfaces` 包管理：

| 消息类型 | 用途 |
|----------|------|
| `RadarMapData` | 12 机器人全量位置坐标（6 敌方 + 6 己方） |
| `RadarDecisionCmd` | 雷达决策指令（双倍易伤触发、密码指令） |
| `RadarMarkProgress` | 各机器人标记状态（0=未标记, 1=已标记） |
| `EnemyAerialDartStatus` | 敌方无人机位置 + 飞镖闸门状态 |
| `GameStatus` | 比赛类型、阶段、剩余时间 |
| `GameRobotHP` | 己方 6 机器人 + 前哨站 + 基地血量 |
| `RobotStatus` | 单机器人 ID、等级、HP、枪管热量、底盘功率 |
| `DartInfo` | 飞镖剩余时间、命中与累积命中 |
| `RadarCustomCmd` | 自定义指令（对手位置 + 飞镖预警） |

---

## 目录结构

```
HERO_Radar/
├── src/
│   ├── camera_detector/        # 单目相机识别 + 射线定位 + 追踪 + UI
│   │   ├── model/              # YOLOv12, MobileNet-V2 检测模型
│   │   ├── tracker/            # 匈牙利匹配多目标追踪器 (CascadeMatchTracker)
│   │   ├── transform/          # 射线投射定位 + PnP 标定
│   │   ├── driver/             # 海康相机驱动 + 裁判串口驱动
│   │   ├── field/              # 场地 PLY 网格模型
│   │   ├── weights/            # TensorRT 引擎 + MobileNet 权重
│   │   ├── radar_ui/           # PyQt5 雷达控制面板
│   │   ├── main.py             # 程序入口
│   │   └── main_event_loop.py  # 推理主事件循环
│   │
│   ├── aerial_locker/          # 无人机反制 / 视觉自瞄系统
│   │   ├── armor_detector/     # C++ 装甲板检测 (TensorRT + 传统 CV)
│   │   ├── armor_solver/       # EKF 追踪 + 云台指令生成
│   │   ├── camera_driver/      # 海康相机 C++ 驱动
│   │   ├── serial_ec/          # 云台串口通信 (Boost.Asio)
│   │   ├── robot_description/  # URDF 机器人模型
│   │   └── utils/              # EKF/PnP/弹道补偿/粒子滤波
│   │
│   ├── lidar_detector/         # 激光雷达感知
│   │   ├── localization/       # GICP 定位节点
│   │   ├── dynamic_cloud/      # 动态目标检测 + 无人机/闸门检测
│   │   └── map_builder/        # 离线点云地图构建
│   │
│   ├── livox_driver/           # Livox 官方激光雷达 ROS 2 驱动
│   ├── referee_comm/           # 裁判系统通信 + DJI RefSystem V2 协议栈
│   ├── sdr/                    # 软件无线电 (RED/BLUE 独立流图)
│   └── radar_interfaces/       # 自定义 ROS 2 消息定义
│
├── scripts/                    # 启动/停止脚本
│   ├── start_all               # 主 tmux 启动脚本
│   ├── stop_all                # 停止脚本
│   └── _restart_wrapper.sh     # 崩溃自动重启包装器
│
└── training_workspace/         # 训练数据集与结果
```

---

## 技术参考

核心算法引用：

| 算法 | 参考文献 |
|------|----------|
| 匈牙利匹配 | Kuhn, H. W. "The Hungarian method for the assignment problem." *Naval Research Logistics*, 1955 |
| 卡尔曼滤波 | Kalman, R. E. "A New Approach to Linear Filtering and Prediction Problems." *J. Basic Eng.*, 1960 |
| SORT 追踪器 | Bewley, A. et al. "Simple Online and Realtime Tracking." *ICIP*, 2016 |
| MobileNet-V2 | Sandler, M. et al. "MobileNetV2: Inverted Residuals and Linear Bottlenecks." *CVPR*, 2018 |
| GICP 配准 | Segal, A. et al. "Generalized-ICP." *Robotics: Science and Systems*, 2009 |

> 📋 详细技术报告：[HKUST ENTERPRIZE RM2025 雷达站开源报告](src/camera_detector/docs/HKUST_ENTERPRIZE_RM2025_Radar开源报告.pdf)

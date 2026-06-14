# HERO_Radar

## 项目概述

系统集成**单目视觉定位**、**激光雷达感知**、**软件无线电（SDR）信息波解析**、**裁判系统通信**以及**无人机反制（自瞄）**五大子系统，为 RoboMaster 赛场提供实时全域态势感知。

---

## 系统架构

### 整体架构

```mermaid
graph TB
    subgraph 感知层["感知层 Perception"]
        CAM["海康工业相机<br/>20MP USB3.0"]
        LIVOX["Livox Mid-360/HAP<br/>激光雷达"]
        SDR_ANT["LimeSDR/PlutoSDR<br/>软件无线电"]
        REF_SYS["裁判系统<br/>DJI RefSystem V2"]
    end

    subgraph 处理层["处理层 Processing"]
        CAM_DET["camera_detector<br/>视觉检测 + 射线定位<br/>+ 匈牙利匹配追踪"]
        LIDAR_DET["lidar_detector<br/>激光雷达定位<br/>+ 动态目标检测"]
        SDR_DEMOD["sdr 解调<br/>GNU Radio 2GFSK<br/>+ DJI 协议解析"]
        AERIAL_LOCK["aerial_locker<br/>装甲板检测 + EKF 追踪<br/>+ 云台控制"]
    end

    subgraph 通信层["通信层 Communication"]
        ROS2["ROS 2 Humble<br/>话题通信"]
        ZMQ["ZeroMQ<br/>跨进程桥接"]
        SERIAL["串口通信<br/>115200bps"]
    end

    subgraph 决策展示层["决策与展示层"]
        RADAR_UI["radar_ui<br/>PyQt5 雷达控制面板"]
        REF_COMM["referee_comm<br/>裁判系统通信 + 雷达决策"]
        GIMBAL["云台/Gimbal<br/>串行指令控制"]
    end

    CAM -->|USB3.0| CAM_DET
    LIVOX -->|Ethernet| LIDAR_DET
    SDR_ANT -->|USB3.0| SDR_DEMOD
    REF_SYS -->|串口| REF_COMM

    CAM_DET --> ROS2
    LIDAR_DET --> ROS2
    AERIAL_LOCK --> ROS2
    REF_COMM --> ROS2

    ROS2 <-->|"/referee/*"<br/>"/perception/*"<br/>"/livox/*"| REF_COMM
    SDR_DEMOD -->|"ZMQ PUSH<br/>Info:5556<br/>Interference:5557"| REF_COMM
    REF_COMM -->|"ZMQ PULL<br/>Control:5555"| SDR_DEMOD

    REF_COMM --> SERIAL
    SERIAL -->|"雷达地图数据<br/>双倍易伤指令"| REF_SYS

    CAM_DET -->|"检测+定位结果"| RADAR_UI
    AERIAL_LOCK -->|"GimbalCmd"| GIMBAL

    style 感知层 fill:#1a1a2e,stroke:#16213e,color:#e0e0e0
    style 处理层 fill:#0f3460,stroke:#16213e,color:#e0e0e0
    style 通信层 fill:#533483,stroke:#16213e,color:#e0e0e0
    style 决策展示层 fill:#e94560,stroke:#16213e,color:#e0e0e0
```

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

高分辨率工业相机图像采集 → 多层级目标检测 → 三维射线投射定位 → 多目标匈牙利匹配追踪 → PyQt5 雷达面板展示。

```mermaid
flowchart LR
    subgraph 输入["输入"]
        CAM["海康工业相机<br/>5472×3648 @ 10fps"]
    end

    subgraph Stage1["Stage 1: 车辆检测"]
        YOLO_CAR["YOLOv12-s<br/>TensorRT 加速"]
    end

    subgraph Stage2["Stage 2: 装甲板检测"]
        ROI["ROI 裁剪 192×192"]
        YOLO_ARMR["YOLOv12-n<br/>装甲板位置 + 灯条颜色"]
    end

    subgraph Stage3["Stage 3: 数字分类"]
        DIGIT["MobileNet-V2<br/>识别 B1-R7 兵种"]
    end

    subgraph 定位["3D 定位"]
        RAY["PixelToWorld<br/>射线投射算法"]
        MESH["场地 3D 网格<br/>PLY 模型"]
    end

    subgraph 追踪["多目标追踪"]
        KF["卡尔曼滤波器<br/>恒速运动模型"]
        HUNG["匈牙利匹配<br/>多维特征代价"]
        FSM["状态机<br/>INACTIVE→TENTATIVE<br/>→CONFIRMED→LOST"]
    end

    subgraph 输出["输出"]
        UI["PyQt5 雷达面板"]
        ROS_OUT["ROS 2 多目标位置发布"]
    end

    CAM --> YOLO_CAR --> ROI --> YOLO_ARMR --> DIGIT
    DIGIT --> RAY
    MESH --> RAY
    RAY --> KF --> HUNG --> FSM
    FSM --> UI
    FSM --> ROS_OUT
```

**检测架构**：采用级联检测策略——YOLOv12-s 首先检测车辆位置，裁剪 ROI 后由 YOLOv12-n 检测装甲板及灯条颜色，最后 MobileNet-V2 识别装甲板数字（B1-R7）。所有模型均经 TensorRT 优化，输入分辨率分别为 1280×1280、192×192、64×64。

#### 射线投射三维定位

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

1. **射线生成** — 像素坐标 $(u,v)$ 经相机内参 $K$ 反投影为相机系方向向量
2. **畸变校正** — 使用 `cv2.undistortPoints` 消除镜头畸变
3. **世界变换** — 由外参旋转矩阵 $R$ 将射线变换至世界系
4. **网格求交** — 使用 Open3D `RaycastingScene` 与场地 PLY 网格模型求交，交点即为目标在场地坐标系下的 $(X,Y,Z)$
5. **场地适配** — 更换 PLY 场地文件即可适配不同赛季场地，仅需标定 4~6 个点

#### 匈牙利匹配多目标追踪

将多目标追踪建模为二分图最优匹配问题：

- **代价矩阵** — 融合 IoU 距离、位置距离、类别历史分布、几何空间约束构建"软外观模型"
- **匈牙利求解** — 使用 Kuhn-Munkres 算法求解全局最小代价匹配
- **状态机** — 维护 12 个目标槽位的生命周期：`INACTIVE → TENTATIVE → CONFIRMED → LOST`
- **盲区猜点** — 目标被遮挡时，卡尔曼滤波器（恒速模型）预测位置，结合场地猜点配置进行补偿

---

### 2. aerial_locker — 无人机反制/视觉自瞄系统

运行在机器人端的完整视觉自瞄系统，从图像采集到云台控制的全链路闭环。

```mermaid
flowchart TD
    subgraph 图像采集["图像采集"]
        CAM_DRV["camera_driver<br/>海康 MVS SDK<br/>曝光 1300μs"]
    end

    subgraph 装甲板检测["armor_detector"]
        PREPROC["预处理<br/>灰度二值化"]
        FIND_LIGHT["寻找灯条<br/>findContours + minAreaRect<br/>长宽比 + 倾斜角过滤"]
        MATCH["灯条配对<br/>颜色筛选 + 几何约束"]
        CORNER["PCA 角点矫正<br/>沿对称轴寻找<br/>亮度变化最大点"]
        PNP["PnP 位姿解算<br/>装甲板 3D 位置"]
        NUM_CLS["数字分类<br/>LeNet-5<br/>透视变换 + 大津二值化"]
    end

    subgraph 目标追踪["armor_solver"]
        EKF["扩展卡尔曼滤波器<br/>9维状态向量"]
        TRACKER["SORT 追踪器<br/>DETECTING→TRACKING<br/>→TEMP_LOST→LOST"]
        COMPENSATE["弹道补偿<br/>重力+空气阻力<br/>预测延迟补偿"]
    end

    subgraph 执行["执行"]
        SERIAL_OUT["serial_ec<br/>云台控制指令<br/>CRC 校验"]
        GIMBAL_MCU["云台 MCU<br/>PID 控制"]
    end

    CAM_DRV --> PREPROC --> FIND_LIGHT --> MATCH --> CORNER --> PNP
    PNP --> NUM_CLS
    PNP --> EKF --> TRACKER --> COMPENSATE --> SERIAL_OUT --> GIMBAL_MCU
```

**检测流程**：灰度二值化 → `findContours` 提取轮廓 → `minAreaRect` 拟合旋转矩形 → 长宽比与倾斜角几何过滤筛选灯条 → 颜色匹配配对 → PCA 角点矫正。

#### PCA 灯条角点矫正

解决传统旋转矩形顶点法受二值化阈值影响的角点不稳定问题：

1. 对灯条轮廓点集执行 PCA（主成分分析），提取对称轴方向
2. 沿对称轴双向搜索，定位亮度变化最大处（明暗交界）
3. 以此作为灯条角点 — 在不同光照下表现出高度一致性

角点矫正后使用 PnP（Perspective-n-Point）解算装甲板三维位姿。

#### EKF 目标追踪

9 维扩展卡尔曼滤波状态估计：

$$x = [x_c, y_c, z, yaw, v_{xc}, v_{yc}, v_z, v_{yaw}, r]^T$$

其中 $(x_c, y_c)$ 为装甲板中心坐标，$r$ 为装甲板到车辆中心的距离，$yaw$ 为朝向角。状态转移采用恒速运动模型，观测为 PnP 解算的三维位置。通过 EKF 预测-更新循环实现目标平滑追踪与短时丢失补偿。

**SORT 追踪器状态机**：`DETECTING → TRACKING → TEMP_LOST → LOST`，L2 距离匹配。弹道补偿包含重力和空气阻力建模，同时补偿预测延迟。

---

### 3. lidar_detector — 激光雷达感知

Livox 激光雷达驱动的定位、动态目标检测与离线地图构建。

```mermaid
flowchart TD
    LIVOX["Livox LiDAR<br/>Mid-360/HAP"] -->|"/livox/lidar"| LOCAL["localization 节点"]
    LIVOX -->|"/livox/lidar"| DYN_CLOUD["dynamic_cloud 节点"]
    LIVOX -->|"/livox/lidar"| MAP_BLD["map_builder 节点"]

    subgraph Localization["定位"]
        MAP_PCD["预建地图 PCD"]
        GICP["GICP 点云配准"]
        ODOM["TF /odom 发布"]
        MAP_PCD --> GICP
        LOCAL --> GICP --> ODOM
    end

    subgraph DynamicCloud["动态目标检测"]
        KD_TREE["KD-Tree 地图减法"]
        EUC_CLUSTER["欧式聚类<br/>Tolerance: 0.35m<br/>Min: 5, Max: 1000"]
        AERIAL_DET["无人机检测"]
        DART_DET["飞镖闸门检测<br/>Min Cloud Size: 3"]
    end

    subgraph MapBuilder["离线建图"]
        ACCUM["点云累积"]
        VOXEL["体素滤波"]
        SAVE["保存 PCD 地图"]
    end

    DYN_CLOUD --> KD_TREE --> EUC_CLUSTER --> AERIAL_DET
    EUC_CLUSTER --> DART_DET
    AERIAL_DET --> ROS_OUT["/perception/enemy_aerial_dart_status"]
    DART_DET --> ROS_OUT
```

#### 动态目标检测

1. **GICP 定位** — Generalized-ICP 将当前帧与预建静态地图 PCD 配准，发布 `/odom` TF 变换
2. **地图减法** — 当前帧点云与预建静态地图通过 KD-Tree 进行差分，提取动态点
3. **欧式聚类** — 对差分后的动态点云执行欧式距离聚类（`aerial_cluster_tolerance: 0.35m`）
4. **尺寸过滤** — 按聚类点数量筛选：无人机 5~1000 点，飞镖闸门 ≥3 点
5. **状态发布** — 输出 `EnemyAerialDartStatus` 包含无人机 3D 位置及闸门开启状态

离线建图通过点云累积 + 体素滤波实现，保存为 PCD 格式供后续定位使用。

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

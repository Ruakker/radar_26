# HERO_Radar — HKUST ENTERPRIZE RoboMaster 雷达站系统

<p align="center">
  <img src="src/camera_detector/docs/logo.png" width="300"/>
</p>

<p align="center">
  <a href="./LICENSE"><img alt="License" src="https://img.shields.io/badge/License-MIT-yellow"></a>
  <a href="#"><img alt="ROS2" src="https://img.shields.io/badge/ROS2-Humble-blue"></a>
  <a href="#"><img alt="Python" src="https://img.shields.io/badge/Python-3.10-blue"></a>
  <a href="#"><img alt="C++" src="https://img.shields.io/badge/C%2B%2B-17-ff69b4"></a>
  <a href="#"><img alt="GPU" src="https://img.shields.io/badge/GPU-CUDA%2012.8-green"></a>
</p>

---

## 项目概述

HERO_Radar 是香港科技大学 ENTERPRIZE 战队为 RoboMaster 2025 赛季研发的**雷达站综合感知与决策系统**。系统集成**单目视觉定位**、**激光雷达感知**、**软件无线电（SDR）信息波解析**、**裁判系统通信**以及**无人机反制（自瞄）**五大子系统，为战场提供实时、精准的全域态势感知。

### 核心贡献

- 🎯 **射线投射三维定位算法** — 突破传统透视变换的平面限制，适配台阶、斜坡等复杂非平面场地
- 🛡️ **多层级深度学习检测架构** — 基于天然遮挡数据的 YOLOv12 + MobileNet-V2 级联检测
- 🔄 **匈牙利匹配多目标追踪** — 融合多维特征代价的全局最优身份管理
- 📡 **SDR 信息波拦截** — 基于 GNU Radio 的 2GFSK 实时解调，获取敌方位置与密码
- 🚁 **激光雷达动态目标检测** — 基于欧式聚类的无人机与飞镖闸门状态感知

### 竞赛成绩（2025 赛季复活赛）

| 指标 | 数值 |
|------|------|
| 单局最高易伤时间 | **1912.1s** |
| 单局平均最高机器人易伤时间 | **321.8s** |
| 局均易伤时间 | **1618.3s** |
| 额外伤害 | **420.2** |

---

## 系统架构

### 整体架构图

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

### 进程部署架构（tmux 会话布局）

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

---

## 模块详解

### 1. camera_detector — 视觉检测与射线交求定位

**职责**：高分辨率工业相机图像采集 → 多层级目标检测 → 三维射线投射定位 → 多目标匈牙利匹配追踪 → PyQt5 雷达面板展示

```mermaid
flowchart LR
    subgraph 输入["输入"]
        CAM["海康工业相机<br/>5472×3648 @ 10fps"]
    end

    subgraph Stage1["Stage 1: 车辆检测"]
        YOLO_CAR["YOLOv12-s<br/>TensorRT 加速<br/>输入 1280×1280"]
    end

    subgraph Stage2["Stage 2: 装甲板检测"]
        ROI["ROI 裁剪<br/>192×192"]
        YOLO_ARMR["YOLOv12-n<br/>TensorRT 加速<br/>装甲板位置 + 灯条颜色"]
    end

    subgraph Stage3["Stage 3: 数字分类"]
        DIGIT["MobileNet-V2<br/>输入 64×64<br/>识别 B1-R7 兵种"]
    end

    subgraph 定位["3D 定位"]
        RAY["PixelToWorld<br/>射线投射算法"]
        MESH["场地 3D 网格<br/>PLY 模型"]
    end

    subgraph 追踪["多目标追踪"]
        KF["卡尔曼滤波器<br/>恒速运动模型"]
        HUNG["匈牙利匹配<br/>多维特征代价"]
        FSM["状态机管理<br/>INACTIVE→TENTATIVE<br/>→CONFIRMED→LOST"]
    end

    subgraph 输出["输出"]
        UI["PyQt5 雷达面板<br/>检测叠加 / 2D 投影<br/>标记状态 / 易伤状态"]
        ROS_OUT["ROS 2 多目标位置发布"]
    end

    CAM --> YOLO_CAR --> ROI --> YOLO_ARMR --> DIGIT
    DIGIT --> RAY
    MESH --> RAY
    RAY --> KF --> HUNG --> FSM
    FSM --> UI
    FSM --> ROS_OUT
```

#### 核心算法：射线投射三维定位

突破传统透视变换的平面假设，直接通过相机模型与世界坐标系的几何关系求解三维位置：

1. **射线生成** — 像素坐标 $(u,v)$ 经相机内参 $K$ 反投影为相机系方向向量
2. **畸变校正** — 使用 `cv2.undistortPoints` 消除镜头畸变
3. **世界变换** — 由外参旋转矩阵 $R$ 将射线变换至世界系
4. **网格求交** — 使用 Open3D `RaycastingScene` 与场地 PLY 网格模型求交
5. **坐标输出** — 交点即为目标在场地坐标系下的 $(X,Y,Z)$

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

- **理论精度**：< 1.6m（高地下投影歧义区域经调参可达）
- **场地适配**：更换 PLY 场地文件即可适配不同赛季场地，仅需标定 4~6 个点

#### 核心算法：匈牙利匹配多目标追踪

将多目标追踪建模为二分图最优匹配问题：

- **代价矩阵** — 融合 IoU 距离、位置距离、类别历史分布、几何空间约束构建"软外观模型"
- **匈牙利求解** — 使用 Kuhn-Munkres 算法求解全局最小代价匹配
- **状态机** — 维护 12 个目标槽位的生命周期：`INACTIVE → TENTATIVE → CONFIRMED → LOST`
- **盲区猜点** — 目标被遮挡时，卡尔曼滤波器预测位置 + 场地猜点配置

---

### 2. aerial_locker — 无人机反制/视觉自瞄系统

**职责**：运行在机器人端的完整视觉自瞄系统，从图像采集到云台控制的全链路闭环处理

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
        EKF["扩展卡尔曼滤波器<br/>9维状态向量<br/>(x_c,y_c,z,yaw,v_x,v_y,v_z,v_yaw,r)"]
        TRACKER["SORT 追踪器<br/>L2 距离匹配<br/>DETECTING→TRACKING<br/>→TEMP_LOST→LOST"]
        COMPENSATE["弹道补偿<br/>重力+空气阻力<br/>预测延迟补偿"]
    end

    subgraph 执行["执行"]
        SERIAL_OUT["serial_ec<br/>云台控制指令<br/>CRC 校验"]
        GIMBAL_MCU["云台 MCU<br/>PID 控制"]
    end

    CAM_DRV -->|"/camera_driver/image_raw"| PREPROC
    PREPROC --> FIND_LIGHT --> MATCH --> CORNER --> PNP
    PNP --> NUM_CLS
    PNP -->|"/armor_detector/armors"| EKF
    EKF --> TRACKER --> COMPENSATE -->|"/armor_solver/cmd_gimbal"| SERIAL_OUT
    SERIAL_OUT --> GIMBAL_MCU
```

#### 核心算法：PCA 灯条角点矫正

解决传统旋转矩形顶点法受二值化阈值影响的角点不稳定问题：

1. 对灯条轮廓点集执行 PCA（主成分分析），提取对称轴方向
2. 沿对称轴双向搜索，定位亮度变化最大处（明暗交界）
3. 以此作为灯条角点 — 在不同光照下表现出高度一致性

#### 核心算法：EKF 目标追踪

9 维扩展卡尔曼滤波状态估计：

$$x = [x_c, y_c, z, yaw, v_{xc}, v_{yc}, v_z, v_{yaw}, r]^T$$

其中 $(x_c, y_c)$ 为装甲板中心坐标，$r$ 为装甲板到车辆中心的距离，$yaw$ 为朝向角。状态转移采用恒速运动模型，观测为 PnP 解算的三维位置。通过 EKF 预测-更新循环实现目标平滑追踪与短时丢失补偿。

---

### 3. lidar_detector — 激光雷达感知

**职责**：Livox 激光雷达驱动的定位、动态目标检测与离线地图构建

```mermaid
flowchart TD
    LIVOX["Livox LiDAR<br/>Mid-360/HAP"] -->|"/livox/lidar"<br/>PointCloud2| LOCAL["localization 节点"]
    LIVOX -->|"/livox/lidar"| DYN_CLOUD["dynamic_cloud 节点"]
    LIVOX -->|"/livox/lidar"| MAP_BLD["map_builder 节点"]

    subgraph Localization["定位"]
        MAP_PCD["预建地图 PCD<br/>RM2026.pcd"]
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
    AERIAL_DET -->|"/perception/enemy_aerial_dart_status"| ROS_OUT["ROS 2 发布"]
    DART_DET --> ROS_OUT
```

#### 核心算法：动态目标检测

1. **地图减法** — 当前帧点云与预建静态地图通过 KD-Tree 进行差分
2. **欧式聚类** — 对差分后的动态点云执行欧式距离聚类（`aerial_cluster_tolerance: 0.35m`）
3. **尺寸过滤** — 按聚类点数量筛选（无人机：5~1000 点，飞镖闸门：≥3 点）
4. **状态发布** — 输出 `EnemyAerialDartStatus` 包含无人机 3D 位置及闸门开启状态

---

### 4. sdr — 软件无线电信息波解析

**职责**：基于 GNU Radio + LimeSDR 的 2GFSK 信号实时解调，解析 DJI 通信协议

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

#### 核心特性

- **跳频支持** — 通过 ZMQ 控制端口（5555）接收 referee_comm 发送的路径切换指令，在 3 个频段间实时切换
- **双通道输出** — 信息通道（5556）与干扰通道（5557）独立推流
- **红蓝双模** — RED/BLUE 两套独立流图，适配不同阵营的频点和协议参数

---

### 5. referee_comm — 裁判系统通信与雷达决策

**职责**：裁判系统与 ROS 2 生态之间的枢纽，负责串口协议解析、SDR 数据中转、雷达决策逻辑执行、多机器人坐标分发

```mermaid
flowchart TD
    subgraph 输入源["数据输入"]
        SERIAL_IN["裁判系统串口<br/>/dev/ttyREFEREE<br/>115200bps"]
        ZMQ_SDR_INFO["SDR 信息通道<br/>tcp://127.0.0.1:5556<br/>0x0A01-0x0A05"]
        ZMQ_SDR_INTER["SDR 干扰通道<br/>tcp://127.0.0.1:5557<br/>0x0A06"]
    end

    subgraph 协议解析["协议解析"]
        REF_PARSER["RefSystem V2 协议栈<br/>mod_RefSystem.c"]
        ZMQ_PARSER["zmq_dji_parser<br/>DJI 帧解析"]
    end

    subgraph ROS 发布["ROS 2 数据发布"]
        GAME_STATUS["/referee/game_status<br/>比赛状态"]
        ROBOT_HP["/referee/game_robot_hp<br/>己方血量"]
        ROBOT_STATUS["/referee/robot_status<br/>机器人状态"]
        RADAR_MAP["/referee/radar_map_data<br/>12 机器人位姿"]
        RADAR_INFO["/referee/radar_info<br/>双倍易伤/干扰"]
        DART_INFO["/referee/dart_info<br/>飞镖信息"]
    end

    subgraph 决策逻辑["雷达决策 REF_RADAR_DECISION"]
        DV_DECISION["双倍易伤触发判定<br/>时间阈值: 360s / 300s<br/>血量阈值: 4000 / 3000"]
        PWD_CRACK["密码破解与发送"]
        FREQ_CTRL["SDR 跳频控制<br/>ZMQ 发送:5555"]
    end

    subgraph 坐标分发["多机协同 REF_RADAR_COORDINATE_SEND"]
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

    RADAR_MAP --> DV_DECISION -->|"触发指令"| SERIAL_OUT["裁判系统串口发送"]
    RADAR_MAP --> PWD_CRACK -->|"密码指令"| SERIAL_OUT
    RADAR_MAP --> FREQ_CTRL -->|"路径选择"| ZMQ_CTRL["ZMQ → SDR:5555"]
    RADAR_MAP --> COORD_SEND -->|"地图数据"| SERIAL_OUT
```

#### 关键通信接口

| 接口 | 协议 | 端口/设备 | 方向 |
|------|------|-----------|------|
| 裁判系统串口 | DJI RefSystem V2 | `/dev/ttyREFEREE` @ 115200 | 双向 |
| SDR 信息通道 | ZMQ PUSH/PULL | `tcp://127.0.0.1:5556` | SDR → referee |
| SDR 干扰通道 | ZMQ PUSH/PULL | `tcp://127.0.0.1:5557` | SDR → referee |
| SDR 控制通道 | ZMQ PULL/PUSH | `tcp://127.0.0.1:5555` | referee → SDR |

#### 双倍易伤决策策略

```
触发条件:
  剩余时间 < 360s 且 标记数 >= 2  →  触发
  剩余时间 < 300s 且 标记数 >= 1  →  触发
  基地血量 <= 4000  且 标记数 >= 2  →  触发
  基地血量 <= 3000  且 标记数 >= 1  →  触发
```

---

### 6. radar_interfaces — 自定义 ROS 2 消息

定义系统各模块间通信的统一数据格式：

| 消息类型 | 用途 |
|----------|------|
| `RadarMapData` | 12 机器人全量位置坐标（含 6 敌方 + 6 己方） |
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
│   │   ├── config/             # 相机/模型/追踪器配置 YAML
│   │   ├── model/              # YOLOv12, MobileNet-V2 检测模型
│   │   ├── tracker/            # 匈牙利匹配多目标追踪器
│   │   │   └── CascadeMatchTracker/
│   │   ├── transform/          # 射线投射定位 + PnP 标定
│   │   ├── driver/             # 海康相机驱动 + 裁判串口驱动
│   │   ├── field/              # 场地 PLY 网格模型
│   │   ├── weights/            # TensorRT 引擎 + MobileNet 权重
│   │   ├── radar_ui/           # PyQt5 雷达控制面板
│   │   ├── main.py             # 程序入口
│   │   └── main_event_loop.py  # 推理主事件循环
│   │
│   ├── aerial_locker/          # 无人机反制 / 视觉自瞄系统
│   │   ├── armor_detector/     # C++ 装甲板检测（TensorRT + 传统 CV）
│   │   ├── armor_solver/       # EKF 追踪 + 云台指令生成
│   │   ├── camera_driver/      # 海康相机 C++ 驱动
│   │   ├── serial_ec/          # 云台串口通信（Boost.Asio）
│   │   ├── robot_description/  # URDF 机器人模型
│   │   └── utils/              # EKF/PnP/弹道补偿/粒子滤波
│   │
│   ├── lidar_detector/         # 激光雷达感知
│   │   ├── localization/       # GICP 定位节点
│   │   ├── dynamic_cloud/      # 动态目标检测 + 无人机/闸门检测
│   │   └── map_builder/        # 离线点云地图构建
│   │
│   ├── livox_driver/           # Livox 官方激光雷达 ROS 2 驱动
│   │
│   ├── referee_comm/           # 裁判系统通信
│   │   ├── src/                # C++ 节点实现
│   │   └── RefSystem_V2/       # DJI 裁判系统协议栈（C）
│   │
│   ├── sdr/                    # 软件无线电
│   │   ├── RED/                # 红方 2GFSK 解调流图
│   │   └── BLUE/               # 蓝方 2GFSK 解调流图
│   │
│   └── radar_interfaces/       # 自定义 ROS 2 消息定义
│
├── scripts/                    # 启动/停止/调试脚本
│   ├── start_all               # 主启动脚本（tmux 多窗口）
│   ├── stop_all                # 停止脚本
│   └── _restart_wrapper.sh     # 崩溃自动重启包装器
│
├── training_workspace/         # 训练数据集与结果
├── colcon_defaults.yaml        # ROS 2 构建配置
└── README.md
```

---

## 硬件与软件要求

### 硬件配置

| 组件 | 推荐型号 | 备注 |
|------|----------|------|
| 运算平台 | 机械革命蛟龙16Pro / RTX 5070 | 实际比赛使用 |
| GPU | RTX 3060 及以上 | 最低可运行配置 |
| 相机 | 海康 MV-CS200-10UC (20MP, USB3.0) | 视野覆盖全场 |
| 镜头 | 海康 MVL-KF1224M-25MP (12-24mm) | |
| 激光雷达 | Livox Mid-360 / HAP | |
| SDR | LimeSDR / PlutoSDR | 信号接收 |

### 软件依赖

| 依赖 | 版本 |
|------|------|
| 操作系统 | Ubuntu 22.04 LTS |
| ROS 2 | Humble |
| Python | 3.10 |
| PyTorch | 2.7.1 + CUDA 12.8 |
| TensorRT | 10.12.0 |
| OpenCV | 4.12.0 |
| Open3D | 0.19.0 |
| Ultralytics | 8.3.222 |
| GNU Radio | 3.10 |
| PCL | 1.12+ |
| Eigen3 | 3.4+ |

---

## 编译与运行

### 编译

```bash
# 安装 ROS 2 Humble（略）
# 安装系统依赖
sudo apt install -y libpcl-dev libeigen3-dev libzmq3-dev libboost-all-dev

# 创建 Python 虚拟环境
python3.10 -m venv .venv
source .venv/bin/activate
pip install -r src/camera_detector/requirements.txt

# 安装 GNU Radio 3.10
sudo apt install -y gnuradio-dev

# 编译 ROS 2 工作空间
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 运行

```bash
# 启动全部模块（默认红方 SDR）
./scripts/start_all

# 启动蓝方 SDR
SDR_SIDE=BLUE ./scripts/start_all

# 选择性启动
ENABLE_AERIAL_LOCKER=0 ENABLE_SDR=0 ./scripts/start_all

# 仅启动相机检测器
./scripts/run_camera_detector

# 仅启动自瞄系统
./scripts/run_aerial_locker

# 查看运行状态
tmux attach -t hero_radar

# 停止全部
./scripts/stop_all
```

### 训练模型

```bash
# Car Detector — 使用 Ultralytics 训练接口
# 配置参考: src/camera_detector/config/car_training_config.yaml

# Armor Detector — 使用 Ultralytics 训练接口
# 配置参考: src/camera_detector/config/armor_training_config.yaml

# Digit Classifier — MobileNet-V2
python -m model.digit_classifier.train --dataset-path /path/to/dataset --batch-size 32

# 模型转换到 TensorRT
python -m utils.convert_pt2tensorrt
```

---

## 技术论文与参考

> 📋 技术详情请参考：[HKUST ENTERPRIZE RM2025 雷达站开源报告](src/camera_detector/docs/HKUST_ENTERPRIZE_RM2025_Radar开源报告.pdf)

### 算法参考

| 算法 | 参考文献 |
|------|----------|
| 匈牙利匹配 | Kuhn, H. W. "The Hungarian method for the assignment problem." *Naval Research Logistics*, 1955 |
| 卡尔曼滤波 | Kalman, R. E. "A New Approach to Linear Filtering and Prediction Problems." *J. Basic Eng.*, 1960 |
| SORT 追踪器 | Bewley, A. et al. "Simple Online and Realtime Tracking." *ICIP*, 2016 |
| YOLOv12 | Ultralytics YOLOv12 |
| MobileNet-V2 | Sandler, M. et al. "MobileNetV2: Inverted Residuals and Linear Bottlenecks." *CVPR*, 2018 |
| GICP 配准 | Segal, A. et al. "Generalized-ICP." *Robotics: Science and Systems*, 2009 |
| 射线追踪 | Open3D RaycastingScene |

---

## 未来优化方向

1. **模型性能提升** — 引入 DETR 系列 Transformer 架构，探索多模态（视觉 + 激光雷达）融合
2. **哨兵数据融合** — 结合哨兵返回的己方坐标，为匈牙利匹配引入额外匹配先验
3. **相对动态匹配** — 引入帧间相对运动特征，进一步提升严重遮挡场景的匹配鲁棒性
4. **端到端优化** — 探索从检测到定位的端到端学习方案

---

## 开源协议

本项目基于 [MIT 许可证](LICENSE) 开源。引用时请注明项目来源：

> 香港科技大学 ENTERPRIZE 战队 RoboMaster 2025 雷达站算法开源项目

---

## 联系方式

- **作者邮箱**: zguobd@connect.ust.hk / szhoubx@connect.ust.hk
- **作者微信**: guozilin200429 / s9647814
- **QQ 交流群**: 581184202
- **微信公众号**: HKUST ENTERPRIZE (ID: gh_855d709c046e)
- **Bilibili**: 港科大ENTERPRIZE战队 (UID: 634988052)

---

<p align="center">
  若您在项目中受益于我们的工作，请在引用中注明来源，并为我们的项目点 Star ⭐<br/>
  让我们携手共建鼓励创新、协作与超越的 RM 开源生态！🎉
</p>

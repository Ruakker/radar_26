# RoboMaster Radar

RoboMaster 雷达站系统 —— 基于 **单目视觉 + 激光雷达 + 软件无线电（SDR）** 的全域态势感知与决策平台。

系统实时估计场上双方 12 台机器人的位置，融合裁判系统与 SDR 情报，完成坐标下发、双倍易伤决策，并提供视觉自瞄（无人机反制）能力。

> 本文档只描述可复现的技术实现。`src/aerial_locker/camera_driver`、`src/livox_driver`、`src/referee_comm/RefSystem_V2` 等目录包含第三方 SDK/协议栈，遵循各自原始协议。

---

## 一、系统架构

整套系统运行在 Ubuntu + **ROS 2** 之上，按「感知 → 处理 → 通信 → 决策/展示」分层，进程由 tmux + 崩溃自动重启脚本统一托管。

```mermaid
flowchart LR
    subgraph P[感知]
        CAM[工业相机<br/>Hikrobot 20MP]
        LIDAR[Livox LiDAR]
        SDRHW[SDR 前端<br/>ADALM-PLUTO]
        REF[DJI 裁判系统]
        EC[云台 MCU]
    end

    subgraph PROC[处理]
        CD[camera_detector<br/>YOLO 级联检测 + 射线定位 + 多目标追踪]
        LD[lidar_detector<br/>GICP 定位 + KD-Tree 动静分离]
        SDR[sdr<br/>GNU Radio 2GFSK 解调]
        AL[aerial_locker<br/>装甲检测 + 角度 EKF + 云台控制]
    end

    subgraph COMM[通信]
        ROS[ROS 2 话题]
        ZMQ[ZeroMQ]
    end

    subgraph DEC[决策 / 展示]
        RC[referee_comm<br/>协议解析 + 双倍易伤决策]
        UI[radar_ui<br/>PyQt5 雷达面板]
    end

    CAM --> CD
    LIDAR --> LD
    SDRHW --> SDR
    CD --> ROS
    LD --> ROS
    AL --> ROS
    ROS --> RC
    ROS --> UI
    SDR -. ZMQ .-> RC
    RC == 串口 115200 ==> REF
    AL == 串口 ==> EC
```

| 子系统 | 语言 | 职责 |
|--------|------|------|
| `camera_detector` | Python | 单目视觉检测、三维射线定位、多目标追踪、雷达 UI |
| `aerial_locker` | C++ | 装甲板检测、角度空间 EKF、视觉自瞄、云台串口控制 |
| `lidar_detector` | C++ | GICP 定位、点云动态目标 / 无人机 / 飞镖闸门检测、离线建图 |
| `sdr` | Python (GNU Radio) | 2GFSK 解调与 DJI 协议帧解析 |
| `referee_comm` | C++ | 裁判系统协议栈、双倍易伤决策、多机坐标分发 |
| `radar_interfaces` | ROS 2 | 跨模块自定义消息定义 |
| `radar_ui` | Python | PyQt5 雷达交互面板 |

---

## 二、技术点

### 1. camera_detector —— 单目视觉定位与全域追踪
- **三级级联检测**：车辆检测（YOLO / TensorRT，1280×1280）→ ROI 内装甲板检测（192×192）→ 数字分类（MobileNetV2，64×64，FP16），颜色与图案融合得到 15 类目标 `B1–B4/BS`、`R1–R4/RS`、`G1–G4/GS`。
- **三维射线投射定位**：不做平面透视假设。像素去畸变 → 反投影得相机系射线 → 旋到世界系 → 与场地 **PLY 网格**求交，得到目标 `(X,Y,Z)`，天然适配台阶、斜坡等非平面地形。更换 PLY 即可切换赛季场地。
- **匈牙利匹配多目标追踪**：以「类别置信度（历史分布）+ IoU + 3D 距离 + ByteTrack ID」构造代价矩阵，`scipy.linear_sum_assignment` 求解；配 8 维图像空间 + 4 维世界空间双卡尔曼滤波，状态机 `INACTIVE → TENTATIVE → CONFIRMED → LOST` 管理 10 个兵种槽位，丢失后按速度方向做**猜点**。
- **LiDAR 融合**：订阅 `/perception/enemy_aerial_dart_status` 用雷达位置覆盖视觉中的无人机槽位，超时回退猜点。
- **输出**：`RadarMapData`（12 机全量坐标）与 `RadarCustomCmd`（坐标 + 飞镖预警）发布到 ROS 2，供裁判系统与 UI 使用。

### 2. aerial_locker —— 视觉自瞄 / 无人机反制
- **双模式装甲检测**（统一输出 `Armor.msg`，下游无感切换）：
  - `traditional`：灰度二值 → 轮廓灯条提取 → 几何约束配对 → PCA 共线性过滤 → `solvePnP` 位姿解算。
  - `pose_net`：YOLO-pose（TensorRT，单关键点即光斑中心），配套自研**融合 CUDA kernel** 将 resize+letterbox+BGR→RGB+归一化+CHW 合并为单次 GPU 遍历，把 CPU 预处理从毫秒级降到亚毫秒级。
- **角度空间 EKF**：状态 `[yaw, v_yaw, pitch, v_pitch]`，恒速模型 + 恒等观测（检测器直接给出与光轴的角偏差），Ceres autodiff 求雅可比，马氏距离门限剔除离群测量，自适应限速输出 **250 Hz** 云台指令。
- **serial_ec**：Boost.Asio 串口，**1 kHz** 收发（CRC 校验帧协议），按 `manual > tracking > scan` 仲裁，反馈编码器角度并广播 `odom→gimbal_link` TF。
- **ComposableNode**：相机驱动与检测器同容器零拷贝传图（`rclcpp_components`）。

### 3. lidar_detector —— 激光雷达感知
- **GICP 定位**：20 帧方位/仰角网格累积 → 空间裁剪 → VoxelGrid 降采样 → GICP 配准预建 PCD；`fitnessScore` 收敛后锁定并持续广播 `rm_frame→livox_frame` TF。
- **动态目标检测**：静态地图 KD-Tree 做「点云减法」（多线程），ROI 过滤 + 3 帧滑窗累积，欧式聚类提取**无人机**质心，并按空间范围判定**飞镖闸门**开合。
- **map_builder**：逐帧累积 + 体素降采样 + 点预算裁剪，离线构建静态 PCD 地图。

### 4. sdr —— 软件无线电信息波解析
- GNU Radio 流图完成 **2GFSK** 解调：IIO 采集 → 下变频 + 低通 → Quadrature Demod → Symbol Sync 时钟恢复 → 帧同步 + CRC。
- 3 频点跳频，由 `referee_comm` 经 ZMQ（5555）实时切换；信息帧与干扰帧经 ZMQ（5556 / 5557）推送给决策层。

### 5. referee_comm —— 裁判系统与雷达决策
- 移植 DJI **RefSystem V2** 协议栈，串口 115200 双向收发；解析比赛状态、血量、标记进度等并发布为 ROS 2 话题。
- **双倍易伤决策**：基于剩余时间 / 基地血量与标记数的双重阈值判定并下发。
- **多机协同**：经 SDR 或裁判系统链路向下发给己方机器人全量坐标。
- 提供 `virtual_referee_comm_node` 仿真节点，便于无实车联调。

### 6. radar_ui —— 雷达交互面板
- PyQt5 实时图像与场地投影，12 机器人目标叠加、阵营自适应翻转、相机/裁判连接与决策状态监控，支持交互式标定。

---

## 三、技术栈

- **框架**：ROS 2（rclcpp / rclpy / rclcpp_components）、colcon
- **视觉 / 算法**：OpenCV、Eigen、Ceres Solver（autodiff）、PCL、Open3D
- **深度学习**：Ultralytics YOLO、MobileNetV2、TensorRT、CUDA
- **信号处理**：GNU Radio、SoapySDR / IIO（ADALM-PLUTO）
- **通信**：ZeroMQ、Boost.Asio 串口、DJI RefSystem 协议
- **界面**：PyQt5

---

## 四、目录结构

```
HERO_Radar/
├── src/
│   ├── camera_detector/     # Python：检测 / 射线定位 / 追踪 (main.py 入口)
│   ├── aerial_locker/       # C++ ROS 2：自瞄子工作区
│   │   ├── armor_detector/  armor_solver/ camera_driver/
│   │   ├── serial_ec/  utils/  video_player/  robot_description/
│   ├── lidar_detector/      # C++ ROS 2：localization / dynamic_cloud / map_builder
│   ├── referee_comm/        # C++ ROS 2：裁判协议 + 决策
│   ├── radar_interfaces/    # 自定义消息
│   ├── radar_ui/            # PyQt5 面板
│   ├── sdr/                 # GNU Radio 流图 (RED / BLUE)
│   └── livox_driver/        # Livox 官方 ROS 2 驱动（第三方）
├── scripts/                 # tmux 启停 / 录包 / 标定 / 调试脚本
├── colcon_defaults.yaml
└── README.md
```

---

## 五、快速开始

```bash
# 1) 构建 ROS 2 工作区
colcon build --symlink-install

# 2) 一键启动全部模块（tmux，崩溃自动重启）
scripts/start_all

# 3) 单独调试
scripts/run_aerial_locker
scripts/run_camera_detector

# 4) 停止
scripts/stop_all
```

`start_all` 通过环境变量控制模块启停：`ENABLE_AERIAL_LOCKER`、`ENABLE_CAMERA_DETECTOR`、`ENABLE_REFEREE_COMM`、`ENABLE_SDR`、`SDR_SIDE`（RED/BLUE）。日志写入 `~/projects/record/logs/<时间戳>/`。

> `camera_detector` 与 `radar_ui` 为纯 Python 程序，运行前需准备 `.venv` 并 `export PYTHONPATH=$PWD/src:$PYTHONPATH`；相机驱动依赖 Hikrobot MVS SDK，模型以 TensorRT engine 形式加载。

---

## 六、依赖

- ROS 2（Humble）
- OpenCV 4、Eigen3、Ceres、PCL、Open3D
- CUDA + TensorRT（模型推理）
- Hikrobot MVS SDK（相机）
- GNU Radio + SoapySDR / IIO（SDR）
- PyTorch、Ultralytics、PyQt5（Python 侧，详见 `src/camera_detector/requirements.txt`）

---

## 七、许可与致谢

- 本项目自研代码采用 MIT 许可证（见 `LICENSE`）。
- `src/livox_driver`、`src/aerial_locker/camera_driver/hikSDK`、`src/referee_comm/RefSystem_V2` 等为第三方组件，版权与许可见各自目录。
- 感谢 RoboMaster 社区各战队公开的技术资料。

# camera_detector

HERO Radar 的单目视觉子系统（Python）。输入工业相机图像，输出双方机器人（12 台）在场地坐标系下的实时位置，并驱动 PyQt5 雷达面板。

## 职责

- 高分辨率图像采集（海康 MVS SDK / ROS 图像话题 / 本地视频三种输入）
- 三级级联目标检测
- 三维射线投射定位
- 匈牙利匹配多目标追踪 + 卡尔曼滤波 + 猜点
- 与裁判系统交互、发布雷达坐标、PyQt5 交互面板

## 数据流

```
图像 → 车辆检测(YOLO,1280²) → ROI 装甲板检测(192²) → 数字分类(MobileNetV2,64²)
     → 颜色+图案融合 → 底边中点反投影成射线 → 与场地 PLY 求交得世界坐标
     → 多目标追踪(匈牙利匹配 + 双卡尔曼) → RadarMapData / RadarCustomCmd
```

## 关键实现

- **射线投射定位** (`transform/ray_renderer.py`, `transform/solvepnp.py`)：像素去畸变 → `K⁻¹` 反投影 → 世界系射线 → Open3D `RaycastingScene` 与场地网格求交。非平面地形同样适用；仅需标定 4~6 个场地关键点。世界坐标经 `transform/solidwork2uwb.py` 转成 UWB 场地坐标系（红/蓝方镜像）。
- **级联检测** (`model/`)：`yolov12/predictor_with_tracker.py`（ByteTrack 车辆追踪）、`armor_detector.py`（装甲板 + 图案两级融合）、`digit_classifier/`（MobileNetV2 / ResNet18 / EfficientNet 可选）。
- **追踪** (`tracker/CascadeMatchTracker/`)：代价矩阵融合类别置信度、IoU、3D 距离与 bot_id，`scipy.optimize.linear_sum_assignment` 求解；状态机 `INACTIVE → TENTATIVE → CONFIRMED → LOST`；`kalman.py` 含图像空间(8D)/世界空间(4D) 滤波器；`guess_pts.py` 盲区猜点。
- **裁判通信** (`driver/referee/referee_ros.py`)：订阅裁判系统/雷达话题，发布 `RadarMapData`、`RadarCustomCmd`。
- **界面** (`src/radar_ui/`)：PyQt5 面板、场地投影、交互式标定。

## 目录

```
camera_detector/
├── main.py                 # 入口（加载相机/裁判/事件循环/UI）
├── main_event_loop.py      # 推理主循环
├── model/                  # yolov12 检测器、装甲板/数字分类
├── tracker/                # 匈牙利匹配追踪、卡尔曼、猜点
├── transform/              # 射线投射、PnP、坐标变换
├── driver/                 # 海康相机 + 裁判串口驱动
├── field/                  # 场地 PLY 网格与场地图
├── weights/                # TensorRT engine 与 MobileNet 权重
├── config/                 # params.yaml / device.yaml / 训练配置
└── utils/                  # 配置解析、TensorRT 转换
```

## 运行

```bash
# 先准备 .venv 并安装 requirements.txt
export PYTHONPATH=$PWD/src:$PYTHONPATH
python main.py --config config/params.yaml --device_config config/device.yaml
```

`config/params.yaml` 中可切换视频推理 (`debug.inference_video`)、ROS 图像 (`debug.inference_ros_image`) 或实时相机，并配置相机内参、场地文件与关键点。

## 训练

- 车辆 / 装甲板检测：Ultralytics，配置见 `config/car_training_config.yaml`、`config/armor_training_config.yaml`。
- 图案分类：`python -m model.digit_classifier.train --dataset-path <dir>`
- PT → TensorRT：`python -m utils.convert_pt2tensorrt`

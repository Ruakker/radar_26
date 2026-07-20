# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

HERO Radar is a RoboMaster robot perception and targeting system. It detects enemy robots via camera and LiDAR, computes aiming solutions, and controls a gimbal over serial.

**Top-level packages** in `src/`:

| Package | Lang | Role |
|---------|------|------|
| `aerial_locker/` | C++ | Aerial defense: armor detection, gimbal control, serial EC |
| `camera_detector/` | Python | Ground-level camera detection (YOLO-based, separate pipeline) |
| `lidar_detector/` | C++/Python | LiDAR-based detection and localization |
| `radar_interfaces/` | ROS 2 | Shared custom messages and services |
| `referee_comm/` | C++ | Referee system communication |
| `radar_ui/` | ? | UI components |
| `sdr/` | Python (GNU Radio) | Software-defined radio signal processing |
| `livox_driver/` | ROS 2 | Livox LiDAR driver launch/config |

## Build & Run

```bash
# Build everything
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

# Build specific packages (faster for iteration)
colcon build --packages-select aerial_interfaces armor_detector armor_solver --cmake-args -DCMAKE_BUILD_TYPE=Release

# Run the full system (tmux-managed, auto-restart on crash)
scripts/start_all                    # default SDR side=RED
SDR_SIDE=BLUE scripts/start_all      # override SDR side

# Run just aerial_locker sub-system
scripts/run_aerial_locker

# Stop everything
scripts/stop_all

# Debug mode (single-node testing)
scripts/debug_aerial_locker

# Source the workspace after building
source install/setup.bash
```

The `scripts/start_all` script creates a tmux session named `hero_radar` with one window per process. Each process runs under `scripts/_restart_wrapper.sh` for crash recovery. Logs go to `~/projects/record/logs/<timestamp>/`.

## aerial_locker Architecture (the main C++ module)

`aerial_locker/` is a ROS 2 workspace containing 9 packages:

```
aerial_interfaces/    Custom .msg definitions (Armor, Target, GimbalCmd, GimbalFb, Measurement)
camera_driver/        Hikrobot industrial camera driver (MVS SDK, composable node)
armor_detector/       Armor plate detection + angular deviation from optical axis (composable node)
armor_solver/         EKF tracking in angle space + gimbal command output (composable node)
serial_ec/            Serial communication with EC board (standalone node, 1ms send/receive loop)
robot_description/    Gimbal URDF model (robot_state_publisher)
utils/                Shared math library (EKF, Kalman filter, rotation utils, Ceres helpers)
video_player/         Offline video playback for testing (standalone node)
aerial_locker/        Metapackage: launch files and config YAMLs
```

### Data flow (image-based visual servoing)

```
camera_driver ──image_raw──→ armor_detector ──Armor.msg──→ armor_solver ──GimbalCmd──→ serial_ec ──[serial]──→ EC board
              ──camera_info─→   (detection +                       ↑
                                 pixel→angle)                      │
                                                            GimbalFb feedback
```

- **armor_detector**: Receives `image_raw` + `camera_info`. Detects armor plates (traditional CV contour/light matching, optionally TRT-assisted). Computes angular deviation from optical axis: `yaw = atan2(center_x - cx, fx)`, `pitch = atan2(center_y - cy, fy)`. Publishes `Armor.msg` with `center_x`, `center_y`, `yaw`, `pitch`, `valid`.

- **armor_solver**: Receives `Armor.msg` and `GimbalFb`. Computes absolute target angle (`gimbal_fb + armor.yaw/pitch`). Runs a 4-state EKF `[yaw, v_yaw, pitch, v_pitch]` with constant-velocity motion model and identity measurement model. 4ms timer outputs `GimbalCmd` with absolute yaw/pitch. State machine: LOST → DETECTING → TRACKING → TEMP_LOST.

- **serial_ec**: Receives `GimbalCmd`, sends yaw/pitch/fire to EC board over serial (1ms). Publishes `GimbalFb` and `odom→gimbal_link` TF transforms. Supports scan mode when no command is received.

### Key config files

```
aerial_locker/config/armor_detector_params.yaml   # Detection thresholds, TRT settings
aerial_locker/config/armor_solver_params.yaml     # EKF noise params, tracker thresholds
aerial_locker/config/serial_ec_params.yaml        # Serial port, angle limits, scan speeds
camera_driver/config/camera_info.yaml             # Camera intrinsics K/D/P matrices
camera_driver/config/camera_info.75mm.yaml        # Alternate lens calibration
```

### Detection pipeline (armor_detector)

The armor detector supports two modes controlled by `use_trt`:

1. **Traditional** (`use_trt: false`): Full-frame processing: grayscale → binary threshold → contour extraction → quadrilateral fitting → color classification → light pairing with 6 geometric constraints → multi-armor consistency filtering → angular deviation calculation.

2. **TRT-assisted** (`use_trt: true`): TensorRT YOLO detects ROIs first, then traditional pipeline runs only within each ROI, results offset back to full-image coordinates.

Core detection classes in `armor_detector/include/armor_detector/`:
- `types.hpp` — `Light` struct (quad corners, centroid, axis, color, tilt) and `Armor` struct (light pair, center), plus physical constants
- `armor_detector.hpp` — `Detector` class with `LightParams`, `ArmorParams`, main `detect()` method

### utils library

Shared math components in `utils/include/utils/math/`:
- `extended_kalman_filter.hpp` — Templated EKF with Ceres auto-diff Jacobians (used by armor_solver)
- `kalman_filter.hpp` — Standard linear Kalman filter
- `utils.hpp` — `cvToEigen()`, `eigenToCv()`, `eulerToMatrix()`, `matrixToEuler()`, `getRPY()`
- `trajectory_compensator.hpp` — Bullet drop compensation (no longer used in current pipeline, retained for reference)
- `manual_compensator.hpp` — Manual pitch offset lookup table (retained for reference)

## camera_detector (Python pipeline)

Separate Python-based ground detection system at `src/camera_detector/`. Uses YOLO models for object detection with its own tracking and coordinate transformation. Run independently via `scripts/start_all` with `ENABLE_CAMERA_DETECTOR=1`. Uses the `.venv` Python environment for dependencies including PyTorch, PyQt5.

## Key custom messages

Defined in `aerial_interfaces/msg/`:
- `Armor.msg` — `header`, `valid`, `center_x`, `center_y`, `yaw`, `pitch` (target angular deviation from optical axis)
- `Target.msg` — `header`, `tracking`, `yaw`, `pitch`, `v_yaw`, `v_pitch` (EKF-filtered target state)
- `GimbalCmd.msg` — `header`, `tracking`, `tentative`, `yaw`, `pitch` (absolute gimbal command)
- `GimbalFb.msg` — `header`, `yaw`, `pitch` (gimbal feedback from EC board)
- `Measurement.msg` — `yaw`, `pitch` (raw measurement for debug)

Defined in `radar_interfaces/msg/` — higher-level radar decision/status messages shared across modules.

## Coordinate conventions

- Camera: Z-forward, X-right, Y-down (OpenCV convention)
- Image: origin at top-left, x-right, y-down
- Gimbal angles: radians, published by `serial_ec` as `odom→gimbal_link` TF (RPY = [0, pitch, yaw])
- EC board: degrees, negated before sending over serial (serial_ec handles the conversion)

## Dependencies

- ROS 2 Humble with `rclcpp_components` (composable nodes for zero-copy intra-process communication)
- OpenCV 4, Eigen3, Ceres Solver (auto-diff Jacobians for EKF)
- TensorRT 10.12+, CUDA (optional, for TRT-assisted detection)
- Hikrobot MVS SDK (camera driver)
- Boost.Asio (serial communication)
- Qt5/PyQt5, PyTorch (camera_detector Python pipeline)

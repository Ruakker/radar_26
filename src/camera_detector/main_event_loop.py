# -*- coding: utf-8 -*-
"""
Main Event Loop for RM2025 Radar Algorithm System
Copyright (c) 2025 香港科技大学ENTERPRIZE战队（HKUST ENTERPRIZE Team）

Licensed under the MIT License. See LICENSE file in the project root for license information.
"""
from driver.referee.referee_ros import *
from tracker.CascadeMatchTracker.type import RefereeDivision2dPosition
import yaml
import traceback
from threading import Thread, Event, Lock
import logging
import time


logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

import os


class MainEventLoop:

    _instance = None
    TRACK_TO_DIVISION_IDX = {
        0: 0,   # B1
        1: 1,   # B2
        2: 2,   # B3
        3: 3,   # B4
        4: 5,   # B7
        5: 6,   # R1
        6: 7,   # R2
        7: 8,   # R3
        8: 9,   # R4
        9: 11,  # R7
    }
    _OPPONENT_PREFIXES = [
        "opponent_hero_position",
        "opponent_engineer_position",
        "opponent_infantry_3_position",
        "opponent_infantry_4_position",
        "opponent_aerial_position",
        "opponent_sentry_position",
    ]
    _ALLY_PREFIXES = [
        "ally_hero_position",
        "ally_engineer_position",
        "ally_infantry_3_position",
        "ally_infantry_4_position",
        "ally_aerial_position",
        "ally_sentry_position",
    ]

    @property
    def DIVISION_PREFIXES(self):
        if self.faction == FACTION.BLUE:
            return self._ALLY_PREFIXES + self._OPPONENT_PREFIXES
        return self._OPPONENT_PREFIXES + self._ALLY_PREFIXES

    def __init__(self, camera, referee: RefereeRosClient):
        self.config = yaml.safe_load(open("config/params.yaml", "r"))
        self.camera = camera
        self.camera.register_group("tracker")
        self.referee = referee
        self.inference_fps = 0
        self.imgsize = self.config["car_detector"]["img_size"]
        os.environ["OPENBLAS_FPE"] = "0"
        self.divisions_pos = [
            RefereeDivision2dPosition(-1, -1, False) for _ in range(12)
        ]
        self.tracker = None
        self._tracker_ready = False
        self._pending_calibration = None
        self._pixel_world_lock = Lock()

        # 空中单位有效数据超时控制（500ms）
        self._aerial_valid_timeout = 0.5  # seconds
        self._last_aerial_valid_time = 0.0

        self.__class__._instance = self

        # 后台加载模型，不阻塞 UI
        Thread(target=self._load_models, daemon=True).start()

    def _load_models(self):
        try:
            from transform.ray_renderer import PixelToWorld
            self.dummy_pixel_world_transform = PixelToWorld.build_from_config(self.config)
            logger.info("[startup] PixelToWorld loaded")

            from tracker.CascadeMatchTracker.tracker import CascadeMatchTracker
            self.tracker = CascadeMatchTracker(
                self.config,
                pixel_world_transform=self.dummy_pixel_world_transform,
                visualize=True,
            )
            logger.info("[startup] Tracker loaded, warming up...")

            self.tracker.warmup(warmup_num=20)
            self._tracker_ready = True
            logger.info("[startup] Tracker ready")

            # 应用缓存的标定参数
            if self._pending_calibration is not None:
                R, T = self._pending_calibration
                self._apply_calibration(R, T)
                self._pending_calibration = None
        except Exception:
            logger.error(f"[startup] 模型加载失败: {traceback.format_exc()}")

    def _apply_calibration(self, calibrated_R, calibrated_T):
        from transform.ray_renderer import PixelToWorld
        new_transform = PixelToWorld.build_from_config_and_extrinsics(
            self.config, calibrated_R, calibrated_T
        )
        with self._pixel_world_lock:
            # 保持旧对象引用，防止 GC 在 tracker 线程使用时回收
            self._old_pixel_world_transform = getattr(self, 'pixel_world_transform', None)
            self.pixel_world_transform = new_transform
            self.calibrated_R = calibrated_R
            self.calibrated_T = calibrated_T
            if self.tracker is not None:
                self.tracker.pixel_world_transform = new_transform

    def set_calibrated_param(self, calibrated_R, calibrated_T):
        """Set the calibrated parameters for the pixel to world transformation."""
        try:
            if self._tracker_ready:
                self._apply_calibration(calibrated_R, calibrated_T)
            else:
                self._pending_calibration = (calibrated_R, calibrated_T)
                logger.info("[startup] 标定参数已缓存，等待模型加载完成后应用")
        except Exception:
            logger.error(f"[startup] 标定参数应用失败: {traceback.format_exc()}")

    def run(self):
        """Run the main event loop for the tracker."""
        if getattr(self, "set_event", None) is not None and self.set_event is not None:
            logger.warning("Main event loop is already running, ignoring duplicate run()")
            return
        self.thread = Thread(target=self.main_loop_thread, daemon=False)
        self.set_event = Event()
        self.thread.start()

    def stop(self):
        """Stop the main event loop."""
        if getattr(self, "set_event", None) is None:
            logger.warning("Main event loop is not running, nothing to stop.")
            return
        elif getattr(self, "thread", None) is None:
            logger.warning("Main event loop thread is not running, nothing to stop.")
            return
        self.set_event.set()
        self.thread.join()

    def _get_radar_msg_data(self, time_stamp):
        """生成雷达消息通用的坐标数据字典"""
        data = {"time_stamp": time_stamp}

        for i, prefix in enumerate(self.DIVISION_PREFIXES):
            pos = self.divisions_pos[i]
            x = pos.x if pos.is_valid else 0
            y = pos.y if pos.is_valid else 0

            data[f"{prefix}_x"] = x
            data[f"{prefix}_y"] = y

        return data

    def _pack_radar_custom_cmd_msg(self, time_stamp) -> RadarCustomCmdMessage:
        """
        打包雷达发给其他机器人的消息
        """
        data = self._get_radar_msg_data(time_stamp)
        dart_warning = (
            1
            if getattr(self.referee.enemy_aerial_dart_info, "enemy_dart_gate_active", False)
            else 0
        )
        return RadarCustomCmdMessage(**data, dart_warning=dart_warning)

    def _pack_radar_map_data_msg(self, time_stamp) -> RadarMapDataMessage:
        """
        打包雷达发给裁判系统的消息
        """
        data = self._get_radar_msg_data(time_stamp)
        return RadarMapDataMessage(**data)

    def _enemy_aerial_division_idx(self):
        # Enemy is RED when we are BLUE; otherwise enemy is BLUE.
        return 10 if self.faction == FACTION.BLUE else 4

    def _track_to_division_idx(self, class_id: int):
        return self.TRACK_TO_DIVISION_IDX.get(class_id, -1)

    def _enemy_aerial_guess_point(self):
        """当 LiDAR 数据超时时，从猜点配置读取敌方无人机预估位置。返回 (x_cm, y_cm) 或 None。"""
        try:
            config = yaml.safe_load(open("config/guess_pts.yaml", "r"))
            pts = config.get("guess_points", {}).get("E6", [])
            if pts:
                x, y = pts[0][0], pts[0][1]
                if self.faction == FACTION.BLUE:
                    x = 28.0 - x
                    y = 15.0 - y
                return int(x * 100), int(y * 100)
        except Exception:
            pass
        return None

    def _apply_enemy_aerial_from_lidar(self):
        self.divisions_pos[4] = RefereeDivision2dPosition(x=-1, y=-1, is_valid=False)
        self.divisions_pos[10] = RefereeDivision2dPosition(x=-1, y=-1, is_valid=False)

        enemy_idx = self._enemy_aerial_division_idx()
        aerial_info = getattr(self.referee, "enemy_aerial_dart_info", None)
        now = time.time()
        if aerial_info is not None and aerial_info.enemy_aerial_valid:
            self._last_aerial_valid_time = now
            ax = aerial_info.enemy_aerial_x
            ay = aerial_info.enemy_aerial_y
            if self.faction == FACTION.BLUE:
                ax = 28.0 - ax
                ay = 15.0 - ay
            self.divisions_pos[enemy_idx] = RefereeDivision2dPosition(
                x=int(ax * 100),
                y=int(ay * 100),
                is_valid=True,
            )
        elif now - self._last_aerial_valid_time > self._aerial_valid_timeout:
            # 超过 500ms 无有效 aerial 数据，回退到猜点
            guess = self._enemy_aerial_guess_point()
            if guess is not None:
                self.divisions_pos[enemy_idx] = RefereeDivision2dPosition(
                    x=guess[0], y=guess[1], is_valid=True
                )

    def main_loop_thread(self):
        logger.info("Main loop started, waiting for tracker to load...")
        while not self.set_event.is_set():
            time.sleep(0.01)
            start = time.time()
            # Update faction
            self.faction = self.referee.get_faction()

            try:
                # Get the latest frame from the camera
                frame, time_stamp = self.camera.get_image_latest("tracker", timeout=0.1)
                if frame is None:
                    continue

                if not self._tracker_ready:
                    self.detect_vis_img = frame
                    self.track_vis_img = frame
                    continue

                # 在锁内获取当前 pixel_world_transform 引用，防止标定时被替换
                with self._pixel_world_lock:
                    current_tracker = self.tracker
                if current_tracker is None:
                    continue

                # Process the frame with the tracker
                self.tracks, self.detect_vis_img, self.track_vis_img = (
                    current_tracker.track(frame, faction=self.faction)
                )

                # Get faction of the image
                for track in self.tracks:
                    division_idx = self._track_to_division_idx(track.class_id)
                    if division_idx == -1:
                        continue

                    if track.is_active:
                        self.divisions_pos[division_idx] = RefereeDivision2dPosition(
                            x=int(track.pos_2d_uwb[0] * 100),
                            y=int(track.pos_2d_uwb[1] * 100),
                            is_valid=True,
                        )

                    elif track.is_start_guess:
                        self.divisions_pos[division_idx] = RefereeDivision2dPosition(
                            x=int(track.guess_point[0] * 100),
                            y=int(track.guess_point[1] * 100),
                            is_valid=True,
                        )

                    else:
                        self.divisions_pos[division_idx] = RefereeDivision2dPosition(
                            x=-1, y=-1, is_valid=False
                        )

                # Enemy-only aerial integration from LiDAR.
                self._apply_enemy_aerial_from_lidar()
                # send the message to other robots and the referee
                self.referee.radar_custom_cmd_msg = self._pack_radar_custom_cmd_msg(
                    time_stamp=time_stamp
                )
                self.referee.radar_map_data_msg = self._pack_radar_map_data_msg(
                    time_stamp=time_stamp
                )

                self.referee.publish_radar_custom_cmd()
                self.referee.publish_radar_map_data()

            except Exception:
                logger.error(f"Error in main loop: {traceback.format_exc()}")
            finally:
                end = time.time()
                self.inference_fps = 1 / (end - start) if end - start > 0 else 0
                logger.info(f"Inference FPS: {self.inference_fps:.2f}")

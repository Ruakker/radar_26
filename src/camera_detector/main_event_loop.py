# -*- coding: utf-8 -*-
"""
Main Event Loop for RM2025 Radar Algorithm System
Copyright (c) 2025 香港科技大学ENTERPRIZE战队（HKUST ENTERPRIZE Team）

Licensed under the MIT License. See LICENSE file in the project root for license information.
"""
from driver.referee.referee_ros import *
from tracker.CascadeMatchTracker.type import RefereeDivision2dPosition
from tracker.CascadeMatchTracker.tracker import CascadeMatchTracker
import yaml
from transform.ray_renderer import PixelToWorld
from threading import Thread, Event
import logging
import time
from copy import deepcopy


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
    DIVISION_PREFIXES = [
        "b1_hero",
        "b2_engineer",
        "b3_infantry",
        "b4_infantry",
        "b6_aerial",
        "b7_sentry",
        "r1_hero",
        "r2_engineer",
        "r3_infantry",
        "r4_infantry",
        "r6_aerial",
        "r7_sentry",
    ]

    def __init__(self, camera, referee: RefereeRosClient):
        # print(f"In initializer: {calibrated_R}, {calibrated_T}")
        self.config = yaml.safe_load(open("config/params.yaml", "r"))
        self.camera = camera
        self.camera.register_group("tracker")
        self.referee = referee
        ## Display status
        self.inference_fps = 0
        self.imgsize = self.config["car_detector"]["img_size"]

        os.environ["OPENBLAS_FPE"] = "0"

        # 12 slots: B1/B2/B3/B4/B6/B7 + R1/R2/R3/R4/R6/R7
        self.divisions_pos = [
            RefereeDivision2dPosition(-1, -1, False) for _ in range(12)
        ]

        # Load weight to the cuda during the initialization
        self.dummy_pixel_world_transform = PixelToWorld.build_from_config(self.config)

        self.tracker = CascadeMatchTracker(
            self.config,
            pixel_world_transform=self.dummy_pixel_world_transform,
            visualize=True,
        )

        # warm up
        self.tracker.warmup(warmup_num=20)

        self.__class__._instance = self

        ## Update the reference of the visualization image

    def set_calibrated_param(self, calibrated_R, calibrated_T):
        """Set the calibrated parameters for the pixel to world transformation."""
        self.pixel_world_transform = PixelToWorld.build_from_config_and_extrinsics(
            self.config, calibrated_R, calibrated_T
        )
        self.calibrated_R = calibrated_R
        self.calibrated_T = calibrated_T
        self.tracker.pixel_world_transform = self.pixel_world_transform

    def run(self):
        """Run the main event loop for the tracker."""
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

    def _pack_radar_client_cmd_msg(self, time_stamp) -> RadarClientCmdMessage:
        """
        打包雷达发给裁判系统的消息
        """
        data = self._get_radar_msg_data(time_stamp)
        return RadarClientCmdMessage(**data)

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
                return int(pts[0][0] * 100), int(pts[0][1] * 100)
        except Exception:
            pass
        return None

    def _apply_enemy_aerial_from_lidar(self):
        self.divisions_pos[4] = RefereeDivision2dPosition(x=-1, y=-1, is_valid=False)
        self.divisions_pos[10] = RefereeDivision2dPosition(x=-1, y=-1, is_valid=False)

        enemy_idx = self._enemy_aerial_division_idx()
        aerial_info = getattr(self.referee, "enemy_aerial_dart_info", None)
        if aerial_info is not None and aerial_info.enemy_aerial_valid:
            self.divisions_pos[enemy_idx] = RefereeDivision2dPosition(
                x=int(aerial_info.enemy_aerial_x * 100),
                y=int(aerial_info.enemy_aerial_y * 100),
                is_valid=True,
            )
        else:
            # LiDAR 超时，回退到猜点
            guess = self._enemy_aerial_guess_point()
            if guess is not None:
                self.divisions_pos[enemy_idx] = RefereeDivision2dPosition(
                    x=guess[0], y=guess[1], is_valid=True
                )

    def main_loop_thread(self):
        logger.info(
            "Tracker initialized and the model weights are loaded, starting main loop."
        )
        time.sleep(2)  # Allow some time for the tracker to initialize
        while not self.set_event.is_set():
            time.sleep(0.01)
            start = time.time()
            # Update faction
            self.faction = self.referee.get_faction()

            try:
                # Get the latest frame from the camera
                frame, time_stamp = self.camera.get_image_latest("tracker", timeout=0.1)
                if frame is None:
                    # logger.warning("No frame received from camera, skipping iteration.")
                    continue
                # Process the frame with the tracker
                self.tracks, self.detect_vis_img, self.track_vis_img = (
                    self.tracker.track(frame, faction=self.faction, sentry_info_list=self.referee.sentry_info_msg.f_target_pos)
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

                    elif (
                        track.class_id <= 4
                        and self.faction == FACTION.BLUE
                        and self.referee.sentry_info_msg.f_target_pos[
                            track.class_id
                        ].is_valid
                    ):  # friendly BLUE
                        self.divisions_pos[division_idx] = deepcopy(
                            self.referee.sentry_info_msg.f_target_pos[track.class_id]
                        )

                    elif (
                        track.class_id >= 5
                        and self.faction
                        in (
                            FACTION.RED,
                            FACTION.UNKNOWN,
                        )
                        and self.referee.sentry_info_msg.f_target_pos[
                            track.class_id - 5
                        ].is_valid
                    ):  # friendly RED or UNKNOWN
                        self.divisions_pos[division_idx] = deepcopy(
                            self.referee.sentry_info_msg.f_target_pos[
                                track.class_id - 5
                            ]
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
                self.referee.radar_client_cmd_msg = self._pack_radar_client_cmd_msg(
                    time_stamp=time_stamp
                )

                self.referee.publish_radar_custom_cmd()
                self.referee.publish_radar_client_cmd()

            except Exception as e:
                import traceback

                logger.error(f"Error in main loop: {traceback.format_exc()}")
            finally:
                end = time.time()
                self.inference_fps = 1 / (end - start) if end - start > 0 else 0
                logger.info(f"Inference FPS: {self.inference_fps:.2f}")

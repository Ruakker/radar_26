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

        # 0 - 4 for blue, 5 - 9 for red
        self.divisions_pos = [
            RefereeDivision2dPosition(-1, -1, False) for _ in range(10)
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
        prefixes = [
            "b1_hero",
            "b2_engineer",
            "b3_infantry",
            "b4_infantry",
            "b7_sentry",
            "r1_hero",
            "r2_engineer",
            "r3_infantry",
            "r4_infantry",
            "r7_sentry",
        ]

        data = {"time_stamp": time_stamp}

        for i, prefix in enumerate(prefixes):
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
        return RadarCustomCmdMessage(**data, dart_warning=0)

    def _pack_radar_client_cmd_msg(self, time_stamp) -> RadarClientCmdMessage:
        """
        打包雷达发给裁判系统的消息
        """
        data = self._get_radar_msg_data(time_stamp)
        return RadarClientCmdMessage(**data)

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
                    if track.is_active:
                        self.divisions_pos[track.class_id] = RefereeDivision2dPosition(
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
                        self.divisions_pos[track.class_id] = deepcopy(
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
                        self.divisions_pos[track.class_id] = deepcopy(
                            self.referee.sentry_info_msg.f_target_pos[
                                track.class_id - 5
                            ]
                        )

                    elif track.is_start_guess:
                        self.divisions_pos[track.class_id] = RefereeDivision2dPosition(
                            x=int(track.guess_point[0] * 100),
                            y=int(track.guess_point[1] * 100),
                            is_valid=True,
                        )

                    else:
                        self.divisions_pos[track.class_id] = RefereeDivision2dPosition(
                            x=-1, y=-1, is_valid=False
                        )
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

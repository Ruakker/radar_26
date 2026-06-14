# -*- coding: utf-8 -*-
"""
Main entry point for RM2025 Radar Algorithm System
Copyright (c) 2025 香港科技大学ENTERPRIZE战队（HKUST ENTERPRIZE Team）

Licensed under the MIT License. See LICENSE file in the project root for license information.
"""
import sys
import traceback
import faulthandler

# C 级别崩溃 (segfault) 的堆栈跟踪，输出到 stderr
faulthandler.enable()


def _global_excepthook(exc_type, exc_value, exc_tb):
    """捕获所有未处理的异常，打印到 stderr 后退出"""
    traceback.print_exception(exc_type, exc_value, exc_tb)
    sys.exit(1)


sys.excepthook = _global_excepthook


from driver.referee.referee_ros import RefereeRosClient
from utils.config import (
    load_cfg_from_cfg_file,
    merge_cfg_from_list,
)

import argparse
import rclpy


def get_parser():
    parser = argparse.ArgumentParser(
        description="Pytorch Referring Expression Segmentation"
    )
    parser.add_argument("--gpu", default="0,1")
    parser.add_argument(
        "--config", default="path to xxx.yaml", type=str, help="config file"
    )
    parser.add_argument(
        "--device_config",
        default="path to device.yaml",
        type=str,
        help="camera and lidar setting",
    )
    parser.add_argument(
        "--opts",
        default=None,
        nargs=argparse.REMAINDER,
        help="override some settings in the config.",
    )

    args = parser.parse_args()
    assert args.config is not None
    cfg = load_cfg_from_cfg_file(args.device_config)
    if args.opts is not None:
        cfg = merge_cfg_from_list(cfg, args.opts)
    return cfg


def load_yaml_config(path: str):
    import yaml

    with open(path, "r") as file:
        config = yaml.safe_load(file)
    return config


if __name__ == "__main__":
    args = get_parser()
    yaml_config = load_yaml_config("config/params.yaml")
    rclpy.init()

    if yaml_config["debug"]["inference_video"]:
        from driver.hik_camera.mock_hik import SimpleHikCamera

        camera = SimpleHikCamera(video_source=yaml_config["debug"]["video_source"])
    elif yaml_config["debug"]["inference_ros_image"]:
        from driver.hik_camera.ros_hik import SimpleHikCamera

        camera = SimpleHikCamera(topic_name=yaml_config["debug"]["ros_image_topic"])
    else:
        from driver.hik_camera.hik import SimpleHikCamera

        camera = SimpleHikCamera(args)

    referee = RefereeRosClient()
    referee.start()

    from main_event_loop import MainEventLoop
    event_loop = MainEventLoop(camera=camera, referee=referee)
    camera.start_streaming()

    if (
        not yaml_config["debug"]["inference_video"]
        and not yaml_config["debug"]["inference_ros_image"]
        and yaml_config["debug"]["streaming_video"]
    ):
        camera.start_saving_threads()

    from radar_ui.core import launch
    launch(camera, referee, yaml_config)
    import time

    ## do not terminate the main eventloop
    try:
        while True:
            time.sleep(0.1)
    except KeyboardInterrupt:
        print("KeyboardInterrupt received, stopping...")
    finally:
        referee.close()
        camera.stop_streaming()
        camera.stop_saving_images()
        camera.close()
        event_loop.stop()

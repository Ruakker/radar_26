#!/bin/bash

ros2 topic pub /armor_solver/gimbal_cmd aerial_interfaces/msg/GimbalCmd "{header: {stamp: {sec: 0, nanosec: 0}}, yaw: 10.0, pitch: -5.0}" --qos-profile sensor_data

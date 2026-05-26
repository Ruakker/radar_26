import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_map = os.path.join(
        get_package_share_directory("localization"), "config", "RM2026.pcd"
    )
    return LaunchDescription([
        DeclareLaunchArgument("map_pcd_path", default_value=default_map),
        DeclareLaunchArgument("init_x",      default_value="0.0"),
        DeclareLaunchArgument("init_y",      default_value="0.0"),
        DeclareLaunchArgument("init_z",      default_value="0.0"),
        DeclareLaunchArgument("init_roll",   default_value="0.0"),
        DeclareLaunchArgument("init_pitch",  default_value="0.0"),
        DeclareLaunchArgument("init_yaw",    default_value="0.0"),
        Node(
            package="localization",
            executable="localization_node",
            name="localization_node",
            output="screen",
            parameters=[
                {
                    "map_pcd_path": LaunchConfiguration("map_pcd_path"),
                    "init_x":      LaunchConfiguration("init_x"),
                    "init_y":      LaunchConfiguration("init_y"),
                    "init_z":      LaunchConfiguration("init_z"),
                    "init_roll":   LaunchConfiguration("init_roll"),
                    "init_pitch":  LaunchConfiguration("init_pitch"),
                    "init_yaw":    LaunchConfiguration("init_yaw"),
                }
            ],
        ),
    ])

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
        Node(
            package="localization",
            executable="localization_node",
            name="localization_node",
            output="screen",
            parameters=[
                {
                    "map_pcd_path": LaunchConfiguration("map_pcd_path"),
                }
            ],
        ),
    ])

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('video_player')

    return LaunchDescription([
        Node(
            package='video_player',
            executable='video_player_node',
            name='video_player',
            parameters=[{
                'video_path': '/home/hero/projects/分区赛雷达日志/record_6.2.2/aerial_locker/2026-06-02_15-46-30.avi',
                'fps': 20.0,
                'camera_info_path': os.path.join(pkg_share, 'config', 'camera_info.yaml'),
                'loop': True,
            }],
        ),
    ])

import os

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('camera_driver'), 'config', 'camera_params.yaml')

    # camera_info url is in the cpp code

    return LaunchDescription([
        DeclareLaunchArgument(name='params_file',
                              default_value=params_file),

        Node(
            package='camera_driver',
            executable='camera_driver_node',
            output='screen',
            emulate_tty=True,
            parameters=[LaunchConfiguration('params_file')],
        )
    ])

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('referee_comm'),
        'config',
        'referee_params.yaml'
    )

    return LaunchDescription([
        Node(
            package='referee_comm',
            executable='referee_comm_node',
            name='referee_comm_node',
            output='screen',
            parameters=[config]
        )
    ])

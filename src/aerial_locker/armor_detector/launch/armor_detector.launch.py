from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    param_file = os.path.join(get_package_share_directory('armor_detector'), 'config', 'armor_detector_params.yaml')
    node = Node(
        package='armor_detector',
        executable='armor_detector_node',
        name='armor_detector',
        output='both',
        parameters=[param_file],
    )
    return LaunchDescription([node])

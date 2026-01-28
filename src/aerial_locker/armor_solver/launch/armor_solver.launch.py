from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    param_file = os.path.join(get_package_share_directory('aerial_locker'), 'config', 'armor_solver_params.yaml')
    node = Node(
        package='armor_solver',
        executable='armor_solver_node',
        name='armor_solver',
        output='both',
        emulate_tty=True,
        parameters=[param_file],
    )
    return LaunchDescription([node])

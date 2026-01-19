from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
import os
import yaml

def generate_launch_description():
    config_dir = get_package_share_directory('robot_description')
    params_path = os.path.join(config_dir, 'config', 'robot_description_params.yaml')
    launch_params = yaml.safe_load(open(params_path))

    xacro_file = os.path.join(get_package_share_directory('robot_description'), 'urdf', 'gimbal.urdf.xacro')
    robot_description = Command([
        'xacro ', xacro_file,
        ' xyz_camera:=', launch_params['gimbal2camera']['xyz'],
        ' rpy_camera:=', launch_params['gimbal2camera']['rpy'],
        ' xyz_gun:=', launch_params['gimbal2gun']['xyz'],
        ' rpy_gun:=', launch_params['gimbal2gun']['rpy'],
    ])

    node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'publish_frequency': 1000.0}]
    )

    return LaunchDescription([node])

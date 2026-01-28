from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    package_name = 'serial_ec'
    
    # 1. 声明 YAML 文件路径参数
    param_file_arg = DeclareLaunchArgument(
        'param_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('aerial_locker'),
            'config',
            'serial_ec_params.yaml'
        ])
    )

    # 2. 声明你想要临时覆盖的具体参数（设置默认值与 YAML 一致）
    manual_control_arg = DeclareLaunchArgument(
        'manual_control_enable',
        default_value='false',  # 注意：launch 里的布尔值通常传字符串 'true'/'false'
        description='Whether to enable manual control'
    )

    serial_node = Node(
        package=package_name,
        executable='serial_ec_node',
        name='serial_ec',
        output='screen',
        namespace='',  
        parameters=[
            LaunchConfiguration('param_file'), # 1. 先加载 YAML
            { # 2. 后加载单个覆盖项（后写者优先）
                'manual_control_enable': LaunchConfiguration('manual_control_enable')
            }
        ]
    )
    
    return LaunchDescription([
        param_file_arg,
        manual_control_arg, # 别忘了把声明加入 Description
        serial_node
    ])
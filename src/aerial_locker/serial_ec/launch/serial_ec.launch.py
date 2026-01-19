from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 获取包路径
    package_name = 'serial_ec'
    
    # 声明参数文件路径，允许从命令行覆盖
    param_file_arg = DeclareLaunchArgument(
        'param_file',
        default_value=PathJoinSubstitution([
            FindPackageShare(package_name),
            'config',
            'serial_ec_params.yaml'
        ]),
        description='Full path to the parameter file to load'
    )
    # 创建串口节点
    serial_node = Node(
        package=package_name,
        executable='serial_ec_node',
        name='serial_ec',
        output='screen',
        namespace='',  
        parameters=[LaunchConfiguration('param_file')]
    )
    
    return LaunchDescription([
        param_file_arg,
        serial_node
    ])
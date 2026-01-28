import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    camera_params = os.path.join(
        get_package_share_directory('aerial_locker'), 'config', 'camera_params.yaml')
    armor_params = os.path.join(
        get_package_share_directory('aerial_locker'), 'config', 'armor_detector_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(name='camera_params', default_value=camera_params),
        DeclareLaunchArgument(name='armor_params', default_value=armor_params),

        ComposableNodeContainer(
            name='vision_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_mt',
            output='screen',
            composable_node_descriptions=[
                ComposableNode(
                    package='camera_driver',
                    plugin='camera_driver::CameraDriverNode',
                    name='camera_driver',
                    parameters=[LaunchConfiguration('camera_params')],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='armor_detector',
                    plugin='armor_detector::ArmorDetectorNode',
                    name='armor_detector',
                    parameters=[LaunchConfiguration('armor_params')],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
            ],
        ),
    ])

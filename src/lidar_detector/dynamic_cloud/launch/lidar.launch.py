import os
import sys
import yaml
from launch_ros.descriptions import ComposableNode
from launch_ros.actions import ComposableNodeContainer, Node
from launch.actions import TimerAction, Shutdown, DeclareLaunchArgument
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import launch
from ament_index_python.packages import get_package_share_directory

def dump_params(param_file_path, node_name):
    with open(param_file_path, 'r') as file:
        return [yaml.safe_load(file)[node_name]['ros__parameters']]

def generate_launch_description():
    dynamic_cloud_param_file = os.path.join(
        get_package_share_directory('dynamic_cloud'),
        'config',
        'lidar_params.yaml'
    )
    default_map = os.path.join(
        get_package_share_directory("localization"), "config", "RM2026.pcd"
    )
    
    def get_localization_node(package, plugin):
        return ComposableNode(
            package=package,
            plugin=plugin,
            name='localization_node',
            parameters=[
                {
                    "map_pcd_path": LaunchConfiguration("map_pcd_path"),
                    "init_x":      LaunchConfiguration("init_x"),
                    "init_y":      LaunchConfiguration("init_y"),
                    "init_z":      LaunchConfiguration("init_z"),
                    "init_roll":   LaunchConfiguration("init_roll"),
                    "init_pitch":  LaunchConfiguration("init_pitch"),
                    "init_yaw":    LaunchConfiguration("init_yaw"),
                }
            ],
            extra_arguments=[{'use_intra_process_comms': True},
                             {'use_multi_threaded_executor': True}],
        )
        
    def get_dynamic_cloud_node(package, plugin):
        return ComposableNode(
            package=package,
            plugin=plugin,
            name='dynamic_cloud_node',
            parameters=dump_params(dynamic_cloud_param_file, 'dynamic_cloud_node'),
            extra_arguments=[{'use_intra_process_comms': True}]
        )

    def get_container(*nodes):
        print(os.getcwd())
        return ComposableNodeContainer(
            name='lidar_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=list(nodes),
            output='both',
            emulate_tty=True,
            on_exit=Shutdown(),
        )
        
    localization_node = get_localization_node('localization', 'tdt_radar::Localization')
    dynamic_cloud_node = get_dynamic_cloud_node('dynamic_cloud', 'tdt_radar::DynamicCloud')

    lidar_detector = get_container(
                                    localization_node,
                                    dynamic_cloud_node
                                   )
    
    return LaunchDescription([
            DeclareLaunchArgument("map_pcd_path", default_value=default_map, description="Absolute path to localization map PCD"),
            DeclareLaunchArgument("init_x",      default_value="5.30"),
            DeclareLaunchArgument("init_y",      default_value="-0.40"),
            DeclareLaunchArgument("init_z",      default_value="3.70"),
            DeclareLaunchArgument("init_roll",   default_value="0.0"),
            DeclareLaunchArgument("init_pitch",  default_value="0.0"),
            DeclareLaunchArgument("init_yaw",    default_value="0.0"),
            lidar_detector
            ])
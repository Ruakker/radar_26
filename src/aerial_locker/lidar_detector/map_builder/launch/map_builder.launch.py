from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('map_builder')
    params_file = os.path.join(pkg_share, 'config', 'map_builder.yaml')
    current_ld_library_path = os.environ.get('LD_LIBRARY_PATH', '')
    system_lib_paths = '/lib/x86_64-linux-gnu:/usr/lib/x86_64-linux-gnu'

    # Force this node to load system libusb first to avoid SDK-bundled incompatible libusb.
    node_env = {
        'LD_PRELOAD': '/lib/x86_64-linux-gnu/libusb-1.0.so.0',
        'LD_LIBRARY_PATH': f'{system_lib_paths}:{current_ld_library_path}',
    }

    map_builder_node = Node(
        package='map_builder',
        executable='map_builder_node',
        name='map_builder',
        output='screen',
        parameters=[params_file],
        additional_env=node_env,
    )

    return LaunchDescription([map_builder_node])

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('control'), 'config',
                          'morai_sim_ros2_config.json')
    nodes = [('perception', 'camera_node', {}), ('perception', 'lidar_node', {}),
             ('decision', 'key_listener', {}), ('decision', 'decision_node', {}),
             ('control', 'sim_gateway', {}), ('control', 'control_node', {}), ('control', 'morai_setup', {'config_file': config})]
    return LaunchDescription([
        Node(package=pkg, executable=exe, name=exe, output='screen',
             parameters=[params] if params else [])
        for pkg, exe, params in nodes
    ])

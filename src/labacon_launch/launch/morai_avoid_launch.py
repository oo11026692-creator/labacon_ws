#!/usr/bin/env python3
"""MORAI 장애물(벽) 회피 데모 launch — 콘이 없는 맵용.

라이다만 사용한다. 카메라/YOLO/경로 계획/MPC 제어는 쓰지 않는다.

    MORAI 라이다 -> morai_cloud_to_base -> /lidar/points -> wall_avoid -> /cmd_vel
        -> morai_cmd_bridge -> /ctrl_cmd -> MORAI

시뮬레이션 전용. 차가 스스로 저속으로 전진하며 벽을 피한다.
"""
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    calib_dir = get_package_share_directory('calibration_data')
    labacon_dir = get_package_share_directory('labacon_launch')
    with open(os.path.join(calib_dir, 'config_sim', 'sim_mount.yaml'), 'r', encoding='utf-8') as f:
        lidar_offset = [float(v) for v in yaml.safe_load(f)['lidar_offset_xyz']]

    def num(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    args = [
        DeclareLaunchArgument('lidar_topic', default_value='/lidar3D',
                              description='MORAI 라이다 PointCloud2 토픽 (센서 좌표)'),
        DeclareLaunchArgument('max_speed', default_value='1.5', description='전진 속도 상한 [m/s]'),
        DeclareLaunchArgument('stop_distance', default_value='0.8', description='이 거리 안이면 정지 [m]'),
        DeclareLaunchArgument('steer_sign', default_value='1.0',
                              description='조향이 반대로 움직이면 -1.0'),
        DeclareLaunchArgument('max_speed_kmh', default_value='7.0',
                              description='MORAI 로 보내는 속도 상한 [km/h] (안전용)'),
    ]

    sim_setup = Node(
        package='labacon_launch', executable='morai_sim_setup', name='morai_sim_setup',
        output='screen',
        parameters=[{'config_file': os.path.join(labacon_dir, 'config', 'morai_sim_ros2_config.json')}],
    )
    cloud_to_base = Node(
        package='labacon_launch', executable='morai_cloud_to_base', name='morai_cloud_to_base',
        output='screen',
        parameters=[{
            'input_topic': LaunchConfiguration('lidar_topic'),
            'output_topic': '/lidar/points',
            'frame_id': 'base_link',
            'offset_xyz': lidar_offset,
        }],
    )
    wall_avoid = Node(
        package='labacon_launch', executable='wall_avoid', name='wall_avoid', output='screen',
        parameters=[{
            'cloud_topic': '/lidar/points',
            'cmd_topic': '/cmd_vel',
            'max_speed': num('max_speed'),
            'stop_distance': num('stop_distance'),
        }],
    )
    cmd_bridge = Node(
        package='labacon_launch', executable='morai_cmd_bridge', name='morai_cmd_bridge',
        output='screen',
        parameters=[{
            'input_topic': '/cmd_vel',
            'output_topic': '/ctrl_cmd',
            'max_speed_kmh': num('max_speed_kmh'),
            'steer_sign': num('steer_sign'),
        }],
    )
    return LaunchDescription(args + [sim_setup, cloud_to_base, wall_avoid, cmd_bridge])

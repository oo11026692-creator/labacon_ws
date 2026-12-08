#!/usr/bin/env python3
import os
import xacro
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    velodyne_node = Node(
        package='velodyne_laserscan',
        executable='velodyne_laserscan_node',
        name='velodyne_laserscan_node',
        output='screen',
        parameters=[
            {'ring': 8},                # VLP-16에서 수평에 가까운 링 (0..15)
            {'resolution': 0.007},      # 각도 해상도(rad)
        ],
        remappings=[('velodyne_points', '/velodyne_points')],
    )

    # IMU pipeline: raw publisher -> parser -> cov adapter
    ebimu_node = Node(
        package='ebimu_pkg',
        executable='ebimu_publisher',
        name='ebimu_publisher',
        output='screen',
        parameters=[
            {'serial_port': '/dev/ttyUSB3'},
            {'baud_rate': 921600},
        ],
    )

    imu_parser_node = Node(
        package='ebimu_pkg',
        executable='imu_parser',
        name='imu_parser',
        output='screen',
    )

    imu_cov_adapter_node = Node(
        package='localization',
        executable='imu_cov_adapter',
        name='imu_cov_adapter',
        output='screen',
    )

    slam_tb_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
        ]),
        launch_arguments={
            'scan_topic': '/scan',
            'map_frame': 'map',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'params_file': os.path.join(get_package_share_directory('labacon_launch'), 'config', 'slam_toolbox_params.yaml'),
        }.items()
    )

    # Static transform from base_link -> velodyne (adjust values to your rig)
    velodyne_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='velodyne_static_tf',
        output='screen',
        # Use 'lidar_link' to match URDF (`TF.xacro`) child link name
        arguments=['0.0', '0.0', '0.2', '0.0', '0.0', '0.0', 'base_link', 'lidar_link'],
    )

    # Include local EKF (robot_localization) to produce /odom
    local_ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('localization'), 'launch', 'local_ekf_launch.py')
        ])
    )

    # Robot description (publish static TFs for fixed joints in TF.xacro)
    xacro_file = os.path.join(get_package_share_directory('labacon_launch'), 'urdf', 'TF.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw}]
    )

    return LaunchDescription([
        ebimu_node,
        imu_parser_node,
        imu_cov_adapter_node,
        local_ekf_launch,
        robot_state_publisher,
        velodyne_node,
        velodyne_static_tf,
        slam_tb_launch,
    ])

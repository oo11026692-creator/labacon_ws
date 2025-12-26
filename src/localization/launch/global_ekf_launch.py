import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 설정 파일들의 경로를 가져옵니다.
    localization_pkg_dir = get_package_share_directory('localization')
    ekf_global_config_path = os.path.join(
        localization_pkg_dir,
        'config',
        'ekf_global.yaml'
    )
    gps_config_path = os.path.join(
        get_package_share_directory('ublox_gps'),
        'config',
        'zed_f9p.yaml'
    )
    navsat_transform_config_path = os.path.join(
        localization_pkg_dir,
        'config',
        'navsat_transform.yaml'
    )

    return LaunchDescription([
        # 1. GPS 드라이버 노드
        Node(
            package='ublox_gps',
            executable='ublox_gps_node',
            name='ublox_gps_node',
            output='screen',
            parameters=[gps_config_path]
        ),

        # 2. Navsat Transform 노드: GPS 데이터를 map 좌표계의 주행 정보로 변환
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform_node',
            output='screen',
            parameters=[navsat_transform_config_path],
            remappings=[
                ('/imu', '/imu/data_parsed'),
                ('/gps/fix', '/fix'),
                ('/odometry/gps', '/odometry/gps')
            ]
        ),

        # 3. Global EKF 노드: Local 주행 정보와 GPS 주행 정보를 융합
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node_global',
            output='screen',
            parameters=[ekf_global_config_path],
            remappings=[
                # Local EKF의 출력 토픽을 Global EKF의 입력으로 리매핑
                ('/odometry/filtered', '/odometry/local')
            ]
        )
    ])

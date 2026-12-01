#!/usr/bin/env python3
"""MORAI 시뮬레이터용 launch.

실제 차량 launch(labacon_launch.py)에서 하드웨어(카메라/라이다/IMU/GPS/ERP42)와 EKF 를 빼고,
MORAI 브릿지(morai_bridge.py)로 대체한 구성이다.

    MORAI --(ROS2 bridge)--> /Ego_topic, 카메라 압축 이미지, 라이다 PointCloud2
    labacon 파이프라인   --> /cmd_vel --> morai_cmd_bridge --> /ctrl_cmd --> MORAI

사전 조건 (README 의 'MORAI 시뮬레이션' 참고):
  - ~/autonomous_ws/install/setup.bash 를 source 해서 morai_msgs 를 사용할 수 있어야 한다.
  - MORAI 센서 설정의 토픽 이름이 아래 launch 인자 기본값과 같거나, 인자로 넘겨야 한다.
  - MORAI 센서 장착 위치가 config/morai/SensorInfo_WeGo_ERP42.json(-> urdf/TF_sim.xacro, config_sim)과 같아야 한다.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    calib_dir = get_package_share_directory('calibration_data')
    labacon_dir = get_package_share_directory('labacon_launch')

    # 시뮬레이션 전용 TF/캘리브레이션: MORAI 센서 프리셋에서 tools/gen_morai_sim_calib.py 로 계산한 값
    def cfg(name):
        return os.path.join(calib_dir, 'config_sim', name)

    with open(cfg('sim_mount.yaml'), 'r', encoding='utf-8') as f:
        lidar_offset = [float(v) for v in yaml.safe_load(f)['lidar_offset_xyz']]

    # ---------------------------------------------------------------- 인자
    args = [
        DeclareLaunchArgument('ego_topic', default_value='/Ego_topic',
                              description='MORAI EgoVehicleStatus 토픽'),
        DeclareLaunchArgument('left_compressed', default_value='/camera/left/image_jpeg/compressed'),
        DeclareLaunchArgument('center_compressed', default_value='/camera/center/image_jpeg/compressed'),
        DeclareLaunchArgument('right_compressed', default_value='/camera/right/image_jpeg/compressed'),
        DeclareLaunchArgument('lidar_topic', default_value='/lidar3D',
                              description='MORAI 라이다 PointCloud2 토픽 (센서 좌표)'),
        DeclareLaunchArgument('max_speed_kmh', default_value='10.0',
                              description='MORAI 로 보내는 속도 상한 [km/h] (안전용)'),
        DeclareLaunchArgument('steer_sign', default_value='1.0',
                              description='조향이 반대로 움직이면 -1.0'),
        DeclareLaunchArgument('yolo_confidence', default_value='0.1'),
    ]

    # ------------------------------------------------------ MORAI 브릿지
    # MORAI 에 ROS 2 토픽 설정을 보내고 유지한다 (config/morai_sim_ros2_config.json)
    sim_setup = Node(
        package='labacon_launch', executable='morai_sim_setup', name='morai_sim_setup',
        output='screen',
        parameters=[{
            'config_file': os.path.join(labacon_dir, 'config', 'morai_sim_ros2_config.json'),
        }],
    )

    ego_odom = Node(
        package='labacon_launch', executable='morai_ego_odom', name='morai_ego_odom',
        output='screen',
        parameters=[{
            'input_topic': LaunchConfiguration('ego_topic'),
            'output_topic': '/odometry/filtered',
            'frame_id': 'map',
            'child_frame_id': 'base_link',
        }],
    )

    cmd_bridge = Node(
        package='labacon_launch', executable='morai_cmd_bridge', name='morai_cmd_bridge',
        output='screen',
        parameters=[{
            'input_topic': '/cmd_vel',
            'output_topic': '/ctrl_cmd',
            'max_speed_kmh': ParameterValue(LaunchConfiguration('max_speed_kmh'), value_type=float),
            'steer_sign': ParameterValue(LaunchConfiguration('steer_sign'), value_type=float),
        }],
    )

    cameras = []
    for side in ('left', 'center', 'right'):
        cameras.append(Node(
            package='labacon_launch', executable='morai_camera_adapter',
            name=f'morai_camera_{side}', output='screen',
            parameters=[{
                'compressed_topic': LaunchConfiguration(f'{side}_compressed'),
                'image_topic': f'/camera/{side}/image_raw',
                'camera_info_topic': f'/camera/{side}/camera_info',
                'frame_id': f'camera_{side}_optical',
                'camera_info_yaml': cfg(f'{side}_camera_info.yaml'),
            }],
        ))

    # MORAI 라이다 점군(센서 좌표) -> base_link 좌표 (/lidar/points)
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

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': xacro.process_file(
                os.path.join(labacon_dir, 'urdf', 'TF_sim.xacro')).toxml(),
        }],
    )

    # ------------------------------------------------------- 인식 파이프라인
    yolo = Node(
        package='yolo', executable='cone', name='yolo_seg_node', output='screen',
        parameters=[{
            'multi_camera_mode': True,
            'left_image_topic': '/camera/left/image_raw',
            'center_image_topic': '/camera/center/image_raw',
            'right_image_topic': '/camera/right/image_raw',
            'detection_output_topic_left': '/cone_detections_2d_left',
            'detection_output_topic_center': '/cone_detections_2d_center',
            'detection_output_topic_right': '/cone_detections_2d_right',
            'frame_id_left': 'camera_left_optical',
            'frame_id_center': 'camera_center_optical',
            'frame_id_right': 'camera_right_optical',
            'target_color': 'all',
            'imgsz': [480, 1920],
            'confidence_threshold': ParameterValue(
                LaunchConfiguration('yolo_confidence'), value_type=float),
            'sync_queue_size': 20,
            'approx_sync_slop': 0.1,
            'publish_combined_detection': False,
            'center_roi_margin_px': 80.0,
        }],
    )

    lidar_clusters = Node(
        package='cone_perception_cpp', executable='lidar_cone_cluster_node_cpp',
        name='lidar_cone_cluster_node_cpp', output='screen',
        parameters=[{
            'pointcloud_topic': '/lidar/points',
            'output_topic': '/cone_lidar_clusters',
            'cluster_tolerance': 0.25,
            'min_cluster_points': 8,
            'z_min': -0.76,
            'z_max': 1.5,
        }],
    )

    # 3개의 융합 노드는 labacon_launch.py 와 같은 설정 (target_class/margin 만 다름)
    fusion = []
    fusion_settings = {
        'left': {'target_class': 'yellow', 'margin_px': 50.0, 'margin_ratio': 0.35, 'min_depth': 0.01},
        'center': {'target_class': '', 'margin_px': 45.0, 'margin_ratio': 0.3},
        'right': {'target_class': 'blue', 'margin_px': 50.0, 'margin_ratio': 0.35},
    }
    for side, extra in fusion_settings.items():
        params = {
            'cluster_topic': '/cone_lidar_clusters',
            'output_topic': f'/cone_3d_positions_{side}',
            'detections_topic': f'/cone_detections_2d_{side}',
            'camera_info_topic': f'/camera/{side}/camera_info',
        }
        for s in ('left', 'center', 'right'):
            params[f'{s}.extrinsic_path'] = cfg(f'{s}_lidar_extrinsic.yaml')
            params[f'{s}.detections_topic'] = f'/cone_detections_2d_{s}'
            params[f'{s}.camera_info_topic'] = f'/camera/{s}/camera_info'
        if side == 'left':
            params['cluster_sync_slop'] = 0.1
        params.update(extra)
        fusion.append(Node(
            package='cone_perception_cpp', executable='cone_fusion_cpp_node',
            name=f'cone_fusion_cpp_node_{side}', output='screen', parameters=[params],
        ))

    projector = Node(
        package='cone_perception', executable='cone_projector_node',
        name='cone_projector_node', output='screen',
        parameters=[{
            'target_frame': 'base_link',
            'lidar_frame': 'lidar_link',
            'left_extrinsic_path': cfg('left_lidar_extrinsic.yaml'),
            'right_extrinsic_path': cfg('right_lidar_extrinsic.yaml'),
            'center_extrinsic_path': cfg('center_lidar_extrinsic.yaml'),
        }],
    )

    # 시뮬레이션에는 EKF/odom 프레임이 없고 MORAI 가 map 기준 위치를 직접 주므로 map 으로 변환한다.
    cone_odom = Node(
        package='cone_perception', executable='cone_odom_transform_node',
        name='cone_odom_transform_node', output='screen',
        parameters=[{
            'left_input_topic': '/cone_3d_positions_left_bl',
            'right_input_topic': '/cone_3d_positions_right_bl',
            'target_frame': 'map',
            'duplicate_distance': 0.45,
        }],
    )

    planner = Node(
        package='cone_perception', executable='path_planner_node',
        name='path_planner_node', output='screen',
        parameters=[{
            'yellow_topic': '/yellow_odom',
            'blue_topic': '/blue_odom',
            'odometry_topic': '/odometry/filtered',
            'path_topic': '/global_path',
            'publish_markers': True,
            'frame_id': 'map',
        }],
    )

    controller = Node(
        package='controller_pkg', executable='controller_node', name='controller_node',
        output='screen', parameters=[{'use_sim_time': False}],
    )

    return LaunchDescription(
        args + [sim_setup, ego_odom, cmd_bridge, cloud_to_base, robot_state_publisher] + cameras +
        [yolo, lidar_clusters] + fusion + [projector, cone_odom, planner, controller]
    )

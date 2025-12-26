#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro

def generate_launch_description():


    calib_dir = get_package_share_directory('calibration_data')
    labacon_dir = get_package_share_directory('labacon_launch')

    left_camera = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='left_camera',
        namespace='camera',
        parameters=[
            {
                'video_device': '/dev/video2',
                'framerate': 30.0,
                'io_method': 'mmap',
                'frame_id': 'camera_left_optical',
                'pixel_format': 'mjpeg2rgb',
                'image_width': 640,
                'image_height': 480,
                'camera_name': 'left_camera',
                'camera_info_url': f'file://{os.path.join(calib_dir, "config", "left_camera_info.yaml")}',
                'auto_white_balance': False,
                'white_balance': 5500,
                'autoexposure': True,
                'autofocus': False,
                'focus': -1
            }
        ],
        ros_arguments=['--log-level', 'WARN'],
        remappings=[
            ('image_raw',  '/camera/left/image_raw'),
            ('camera_info','/camera/left/camera_info'),
        ]
    )

    center_camera = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='center_camera',
        namespace='camera',
        parameters=[
            {
                'video_device': '/dev/video4',
                'framerate': 30.0,
                'io_method': 'mmap',
                'frame_id': 'camera_center_optical',
                'pixel_format': 'mjpeg2rgb',
                'image_width': 640,
                'image_height': 480,
                'camera_name': 'center_camera',
                'camera_info_url': f'file://{os.path.join(calib_dir, "config", "center_camera_info.yaml")}',
                'auto_white_balance': False,
                'white_balance': 5500,
                'autoexposure': True,
                'autofocus': False,
                'focus': -1
            }
        ],
        ros_arguments=['--log-level', 'WARN'],
        remappings=[
            ('image_raw',  '/camera/center/image_raw'),
            ('camera_info','/camera/center/camera_info'),
        ]
    )

    right_camera = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='right_camera',
        namespace='camera',
        parameters=[
            {
                'video_device': '/dev/video0',
                'framerate': 30.0,
                'io_method': 'mmap',
                'frame_id': 'camera_right_optical',
                'pixel_format': 'mjpeg2rgb',
                'image_width': 640,
                'image_height': 480,
                'camera_name': 'right_camera',
                'camera_info_url': f'file://{os.path.join(calib_dir, "config", "right_camera_info.yaml")}',
                'auto_white_balance': False,
                'white_balance': 5500,
                'autoexposure': True,
                'autofocus': False,
                'focus': -1
            }
        ],
        ros_arguments=['--log-level', 'WARN'],
        remappings=[
            ('image_raw',  '/camera/right/image_raw'),
            ('camera_info','/camera/right/camera_info'),
        ]
    )

    yolov8_cone_detector_node = Node(
        package='yolo',
        executable='cone',
        name='yolo_seg_node',
        output='screen',
        parameters=[
            {'multi_camera_mode': True},
            {'left_image_topic': '/camera/left/image_raw'},
            {'center_image_topic': '/camera/center/image_raw'},
            {'right_image_topic': '/camera/right/image_raw'},
            {'detection_output_topic_left': '/cone_detections_2d_left'},
            {'detection_output_topic_center': '/cone_detections_2d_center'},
            {'detection_output_topic_right': '/cone_detections_2d_right'},
            {'frame_id_left': 'camera_left_optical'},
            {'frame_id_center': 'camera_center_optical'},
            {'frame_id_right': 'camera_right_optical'},
            {'target_color': 'all'},
            {'imgsz': [480, 1920]},
            {'confidence_threshold': 0.1},
            {'sync_queue_size': 20},
            {'approx_sync_slop': 0.1},
            {'publish_combined_detection': False},
            {'center_roi_margin_px': 80.0},
            
        ]
    )


    lidar_clusters = Node(
        package='cone_perception_cpp',
        executable='lidar_cone_cluster_node_cpp',
        name='lidar_cone_cluster_node_cpp',
        output='screen',
        ros_arguments=['--ros-args', '--log-level', 'WARN'],
        parameters=[
            {'pointcloud_topic': '/lidar/points'},
            {'output_topic': '/cone_lidar_clusters'},
            {'cluster_tolerance': 0.25},
            {'min_cluster_points': 8},
            {'z_min': -0.76},
            {'z_max': 1.5},
        ],
    )

    fusion_node_left = Node(
        package='cone_perception_cpp',
        executable='cone_fusion_cpp_node',
        name='cone_fusion_cpp_node_left',
        output='screen',
        ros_arguments=['--ros-args', '--log-level', 'WARN'],
        parameters=[
            {'cluster_topic': '/cone_lidar_clusters'},
            {'output_topic': '/cone_3d_positions_left'},
            {'detections_topic': '/cone_detections_2d_left'},
            {'camera_info_topic': '/camera/left/camera_info'},
            {'left.extrinsic_path': os.path.join(calib_dir, 'config', 'left_lidar_extrinsic.yaml')},
            {'center.extrinsic_path': os.path.join(calib_dir, 'config', 'center_lidar_extrinsic.yaml')},
            {'right.extrinsic_path': os.path.join(calib_dir, 'config', 'right_lidar_extrinsic.yaml')},
            {'left.detections_topic': '/cone_detections_2d_left'},
            {'center.detections_topic': '/cone_detections_2d_center'},
            {'right.detections_topic': '/cone_detections_2d_right'},
            {'left.camera_info_topic': '/camera/left/camera_info'},
            {'center.camera_info_topic': '/camera/center/camera_info'},
            {'right.camera_info_topic': '/camera/right/camera_info'},
            {'target_class': 'yellow'},
            {'cluster_sync_slop': 0.1},
            {'margin_px': 50.0},
            {'margin_ratio': 0.35},
            {'min_depth': 0.01},
        ]
    )

    fusion_node_center = Node(
        package='cone_perception_cpp',
        executable='cone_fusion_cpp_node',
        name='cone_fusion_cpp_node_center',
        output='screen',
        ros_arguments=['--ros-args', '--log-level', 'WARN'],
        parameters=[
            {'cluster_topic': '/cone_lidar_clusters'},
            {'output_topic': '/cone_3d_positions_center'},
            {'detections_topic': '/cone_detections_2d_center'},
            {'camera_info_topic': '/camera/center/camera_info'},
            {'left.extrinsic_path': os.path.join(calib_dir, 'config', 'left_lidar_extrinsic.yaml')},
            {'center.extrinsic_path': os.path.join(calib_dir, 'config', 'center_lidar_extrinsic.yaml')},
            {'right.extrinsic_path': os.path.join(calib_dir, 'config', 'right_lidar_extrinsic.yaml')},
            {'left.detections_topic': '/cone_detections_2d_left'},
            {'center.detections_topic': '/cone_detections_2d_center'},
            {'right.detections_topic': '/cone_detections_2d_right'},
            {'left.camera_info_topic': '/camera/left/camera_info'},
            {'center.camera_info_topic': '/camera/center/camera_info'},
            {'right.camera_info_topic': '/camera/right/camera_info'},
            {'target_class': ''},
            {'margin_px': 45.0},
            {'margin_ratio': 0.3},
        ]
    )

    fusion_node_right = Node(
        package='cone_perception_cpp',
        executable='cone_fusion_cpp_node',
        name='cone_fusion_cpp_node_right',
        output='screen',
        ros_arguments=['--ros-args', '--log-level', 'WARN'],
        parameters=[
            {'cluster_topic': '/cone_lidar_clusters'},
            {'output_topic': '/cone_3d_positions_right'},
            {'detections_topic': '/cone_detections_2d_right'},
            {'camera_info_topic': '/camera/right/camera_info'},
            {'left.extrinsic_path': os.path.join(calib_dir, 'config', 'left_lidar_extrinsic.yaml')},
            {'center.extrinsic_path': os.path.join(calib_dir, 'config', 'center_lidar_extrinsic.yaml')},
            {'right.extrinsic_path': os.path.join(calib_dir, 'config', 'right_lidar_extrinsic.yaml')},
            {'left.detections_topic': '/cone_detections_2d_left'},
            {'center.detections_topic': '/cone_detections_2d_center'},
            {'right.detections_topic': '/cone_detections_2d_right'},
            {'left.camera_info_topic': '/camera/left/camera_info'},
            {'center.camera_info_topic': '/camera/center/camera_info'},
            {'right.camera_info_topic': '/camera/right/camera_info'},
            {'target_class': 'blue'},
            {'margin_px': 50.0},
            {'margin_ratio': 0.35},
        ]
    )

    projector = Node(
        package='cone_perception',
        executable='cone_projector_node',
        name='cone_projector_node',
        output='screen',
        parameters=[
            {'target_frame': 'base_link'},
            {'lidar_frame': 'lidar_link'},
            {'left_extrinsic_path': os.path.join(calib_dir, 'config', 'left_lidar_extrinsic.yaml')},
            {'right_extrinsic_path': os.path.join(calib_dir, 'config', 'right_lidar_extrinsic.yaml')},
            {'center_extrinsic_path': os.path.join(calib_dir, 'config', 'center_lidar_extrinsic.yaml')},
        ]
    )

    cone_odom = Node(
        package='cone_perception',
        executable='cone_odom_transform_node',
        name='cone_odom_transform_node',
        output='screen',
        parameters=[
            {'left_input_topic': '/cone_3d_positions_left_bl'},
            {'right_input_topic': '/cone_3d_positions_right_bl'},
            {'target_frame': 'odom'},
            {'duplicate_distance': 0.45},
        ]
    )

    planner = Node(
        package='cone_perception',
        executable='path_planner_node',
        name='path_planner_node',
        output='screen',
        ros_arguments=['--log-level', 'WARN'],
        parameters=[
            {'yellow_topic': '/yellow_odom'},
            {'blue_topic': '/blue_odom'},
            {'odometry_topic': '/odometry/filtered'},
            {'path_topic': '/global_path'},
            {'publish_markers': True},
            {'frame_id': 'map'}  # Use the drift-corrected map frame
        ]
    )

    local_ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('localization'), 'launch', 'local_ekf_launch.py')
        ])
    )

    global_ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_global',
        output='screen',
        parameters=[os.path.join(get_package_share_directory('localization'), 'config', 'ekf_global.yaml')],
        remappings=[('/odometry/filtered', '/odometry/local')]
    )

    controller_node = Node(
        package='controller_pkg',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{'use_sim_time': False}],
    )

    vehicle_communication_node = Node(
        package='erp42_driver',
        executable='erp42_driver_node',
        name='vehicle_communication_node',
        output='screen',
        parameters=[{'port': '/dev/ttyUSB0'}, {'baudrate': 115200}]
    )

    xacro_file = os.path.join(labacon_dir, 'urdf', 'TF.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw}]
    )

    velodyne_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('velodyne'), 'launch', 'velodyne-all-nodes-VLP16-launch.py')
        ])
    )

    ublox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ublox_dgnss'), 'launch', 'ublox_rover_hpposllh_navsatfix.launch.py')
        ]),
        launch_arguments={
            'log_level': 'ERROR',
            'device_family': 'F9P',
            'frame_id': 'ubx'
        }.items()
    )

    ntrip_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ublox_dgnss'), 'launch', 'ntrip_client.launch.py')
        ]),
        launch_arguments={
            'log_level': 'ERROR',
            'use_https': 'false',
            'host': 'RTS1.ngii.go.kr',
            'port': '2101',
            'mountpoint': 'RTK-RTCM32',
            'username': os.environ.get('NTRIP_USERNAME', 'ghltjd2913'),
            'password': os.environ.get('NTRIP_PASSWORD', 'ngii'),
            'maxage_conn': '30'
        }.items()
    )

    navsat_config_path = os.path.join(
        get_package_share_directory('localization'),
        'config',
        'navsat_transform.yaml'
    )

    navsat_transform_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        output='screen',
        parameters=[navsat_config_path],
        remappings=[
            ('imu/data', '/imu'),
            ('imu', '/imu'),
            ('gps/fix', '/fix'),
            ('odometry/filtered', '/odometry/filtered'),
            ('gps/odom', '/odometry/gps'),
        ]
    )

    ubx_tf_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='ubx_tf_publisher',
        output='screen',
        arguments=['0.45', '0.0', '0.65', '0.0', '0.0', '0.0', 'base_link', 'ubx'],
    )

    ebimu_publisher_node = Node(
        package='ebimu_pkg',
        executable='ebimu_publisher',
        name='ebimu_publisher',
        output='screen',
        parameters=[
            {'port': '/dev/ttyUSB1'},
            {'baudrate': 921600},
        ]
    )

    imu_parser_node = Node(
        package='ebimu_pkg',
        executable='imu_parser',
        name='imu_parser',
        output='screen',
        remappings=[('/imu/data_parsed', '/imu')],
    )

    imu_cov_adapter_node = Node(
        package='localization',
        executable='imu_cov_adapter',
        name='imu_cov_adapter',
        output='screen',
        remappings=[('/imu/data_parsed', '/imu')],
    )

    encoder_data_extractor_node = Node(
        package='localization',
        executable='encoder_data_extractor',
        name='encoder_data_extractor',
        output='screen',
    )

    erp_twist_world_node = Node(
        package='localization',
        executable='erp_twist_world',
        name='erp_twist_world',
        output='screen',
        parameters=[{
            'status_topic': '/erp42_status',
            'imu_topic': '/imu/data_parsed_cov',
            'twist_topic': '/erp42/twist/body',
            'frame_id': 'base_link',
            'yaw_offset': 1.3962634,  # 약 80도. 실제 헤딩과 맞지 않으면 조정 필요
        }]
    )

    encoder_odom_publisher_node = Node(
        package='localization',
        executable='encoder_odom_publisher',
        name='encoder_odom_publisher',
        output='screen',
        parameters=[{
            'encoder_topic': '/fl_encoder_ticks',
            'imu_topic': '/imu/data_parsed_cov',
            'odom_topic': '/odom/encoder',
            'pose_unobserved_variance': 4.0,
            'twist_unobserved_variance': 1.0,
            'twist_is_world_frame': False,
            'yaw_offset': 1.3962634,
        }]
    )

    return LaunchDescription([
        left_camera, center_camera, right_camera,
        yolov8_cone_detector_node,
        lidar_clusters,
        fusion_node_left, fusion_node_center, fusion_node_right,
        projector, cone_odom, planner,
        local_ekf_launch,
        global_ekf_node, # Add global EKF to the launch list
        controller_node,
        vehicle_communication_node,
        robot_state_publisher, #joint_state_publisher,
        velodyne_launch,
        ublox_launch,
        navsat_transform_node,
        ubx_tf_publisher,
        ebimu_publisher_node, imu_parser_node,
        encoder_data_extractor_node, erp_twist_world_node, encoder_odom_publisher_node,
        imu_cov_adapter_node,
        TimerAction(
            period=5.0,
            actions=[
                ntrip_launch,
            ]
        ),
    ])

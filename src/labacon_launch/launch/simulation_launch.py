#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    """Generate launch description for Gazebo-based simulation setup."""

    # ========================================================================
    # =========== 1. Gazebo execution and robot spawn sequence ===============
    # ========================================================================

    pkg_robot_description = get_package_share_directory('labacon_launch')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    urdf_file_path = os.path.join(pkg_robot_description, 'urdf', 'TF.urdf')

    with open(urdf_file_path, 'r', encoding='utf-8') as urdf_file:
        robot_description_content = urdf_file.read()

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        )
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        )
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content, 'use_sim_time': True}]
    )

    spawn_entity = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=['-topic', 'robot_description', '-entity', 'my_car'],
                output='screen'
            )
        ]
    )

    # ========================================================================
    # =================== 2. Core algorithm nodes ============================
    # =========== (hardware drivers removed, use_sim_time enabled) ===========
    # ========================================================================

    yolov5_device_arg = DeclareLaunchArgument('yolov5_device', default_value='cuda:0')
    yolov5_conf_arg = DeclareLaunchArgument('yolov5_confidence', default_value='0.05')
    yolov5_device = LaunchConfiguration('yolov5_device')
    yolov5_conf = LaunchConfiguration('yolov5_confidence')

    calib_dir = get_package_share_directory('calibration_data')

    yolov5_left = Node(
        package='cone_perception',
        executable='yolov5_cone_detector',
        name='yolov5_cone_detector_left',
        parameters=[
            {'use_sim_time': True},
            {'device': yolov5_device},
            {'confidence_threshold': yolov5_conf},
            {'image_topic': '/camera/left/image_raw'},
            {'detection_topic': '/cone_detections_2d_left'},
            {'target_class': 'cone'},
            {'allowed_colors': 'yellow'},
        ],
    )

    yolov5_right = Node(
        package='cone_perception',
        executable='yolov5_cone_detector',
        name='yolov5_cone_detector_right',
        parameters=[
            {'use_sim_time': True},
            {'device': yolov5_device},
            {'confidence_threshold': yolov5_conf},
            {'image_topic': '/camera/right/image_raw'},
            {'detection_topic': '/cone_detections_2d_right'},
            {'target_class': 'cone'},
            {'allowed_colors': 'blue'},
        ],
    )

    lidar_clusters = Node(
        package='cone_perception_cpp',
        executable='lidar_cone_cluster_node_cpp',
        name='lidar_cone_cluster_node_cpp',
        parameters=[
            {'use_sim_time': True},
            {'pointcloud_topic': '/lidar/points'},
            {'output_topic': '/cone_lidar_clusters'},
            {'min_width': 0.05}, {'max_width': 3.0},
            {'min_depth': 0.05}, {'max_depth': 3.0},
            {'min_height': 0.05}, {'max_height': 3.0},
            {'zone_tolerances': [0.3, 0.5, 0.7, 1.0, 1.2]},
            {'y_abs_max': 15.0},
        ],
    )

    fusion_node = Node(
        package='cone_perception_cpp',
        executable='cone_fusion_cpp_node',
        name='cone_fusion_cpp_node',
        parameters=[
            {'use_sim_time': True},
            {'cluster_topic': '/cone_lidar_clusters'},
            {'output_topic_left': '/cone_3d_positions_left_bl'},
            {'output_topic_right': '/cone_3d_positions_right_bl'},
            {'margin_px': 5.0},
            {'cluster_timeout': 0.4},
            {'min_depth': 0.05},
            {'duplicate_distance_threshold': 0.3},
            {'duplicate_time_threshold': 0.25},
            {'left.detections_topic': '/cone_detections_2d_left'},
            {'left.camera_info_topic': '/camera/left/camera_info'},
            {'left.extrinsic_path': os.path.join(calib_dir, 'config', 'left_lidar_extrinsic.yaml')},
            {'left.frame_id_override': 'camera_left_optical'},
            {'left.allowed_colors': ['yellow']},
            {'left.force_color': 'yellow'},
            {'center.detections_topic': '/cone_detections_2d_center'},
            {'center.camera_info_topic': '/camera/center/camera_info'},
            {'center.extrinsic_path': os.path.join(calib_dir, 'config', 'center_lidar_extrinsic.yaml')},
            {'center.frame_id_override': 'camera_center_optical'},
            {'center.allowed_colors': ['yellow', 'blue']},
            {'center.force_color': ''},
            {'right.detections_topic': '/cone_detections_2d_right'},
            {'right.camera_info_topic': '/camera/right/camera_info'},
            {'right.extrinsic_path': os.path.join(calib_dir, 'config', 'right_lidar_extrinsic.yaml')},
            {'right.frame_id_override': 'camera_right_optical'},
            {'right.allowed_colors': ['blue']},
            {'right.force_color': 'blue'},
        ],
    )

    cone_odom = Node(
        package='cone_perception',
        executable='cone_odom_transform_node',
        name='cone_odom_transform_node',
        parameters=[
            {'use_sim_time': True},
            {'left_input_topic': '/cone_3d_positions_left_bl'},
            {'right_input_topic': '/cone_3d_positions_right_bl'},
            {'target_frame': 'odom'},
            {'duplicate_distance': 0.45},
        ],
    )

    planner = Node(
        package='cone_perception',
        executable='path_planner_node',
        name='path_planner_node',
        parameters=[
            {'use_sim_time': True},
            {'yellow_topic': '/yellow_odom'},
            {'blue_topic': '/blue_odom'},
            {'odometry_topic': '/odom'},
            {'path_topic': '/global_path'},
        ],
    )

    controller_node = Node(
        package='controller_pkg',
        executable='controller_node',
        name='controller_node',
        parameters=[{'use_sim_time': True}],
    )

    local_ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(get_package_share_directory('localization'), 'launch', 'local_ekf_launch.py')]
        )
    )

    return LaunchDescription([
        yolov5_device_arg,
        yolov5_conf_arg,
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_entity,
        yolov5_left,
        yolov5_right,
        lidar_clusters,
        fusion_node,
        cone_odom,
        planner,
        local_ekf_launch,
        controller_node,
    ])

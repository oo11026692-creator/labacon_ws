#!/usr/bin/env python3
"""MORAI 시뮬레이터 <-> labacon 파이프라인 브릿지 노드 모음.

- morai_ego_odom      : morai_msgs/EgoVehicleStatus -> nav_msgs/Odometry (+ TF map->base_link)
- morai_cmd_bridge    : geometry_msgs/Twist(/cmd_vel) -> morai_msgs/CtrlCmd(/ctrl_cmd)
- morai_camera_adapter: sensor_msgs/CompressedImage -> sensor_msgs/Image + CameraInfo

단위 주의: MORAI 의 속도(EgoVehicleStatus.velocity, CtrlCmd.velocity)는 km/h,
labacon 파이프라인(제어기/EKF)은 m/s 를 쓴다. 변환은 여기서만 한다.

morai_msgs 는 ~/autonomous_ws 에 빌드되어 있으므로 실행 전에 해당 워크스페이스를 source 해야 한다.
"""
import math

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_ros import TransformBroadcaster

KMH_TO_MS = 1.0 / 3.6
MS_TO_KMH = 3.6


class MoraiEgoOdom(Node):
    """MORAI 차량 상태를 /odometry/filtered 로 변환한다 (속도는 m/s 로)."""

    def __init__(self):
        super().__init__('morai_ego_odom')
        from morai_msgs.msg import EgoVehicleStatus

        self.declare_parameter('input_topic', '/Ego_topic')
        self.declare_parameter('output_topic', '/odometry/filtered')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('heading_in_degrees', True)
        self.declare_parameter('speed_scale', KMH_TO_MS)  # MORAI km/h -> m/s
        self.declare_parameter('publish_tf', True)
        # TF 는 base_footprint 에 붙인다. (TF.xacro 에 base_footprint -> base_link 정적 변환이
        # 이미 있어서 base_link 에 직접 붙이면 부모가 둘이 된다.)
        self.declare_parameter('tf_child_frame_id', 'base_footprint')

        self.frame_id = self.get_parameter('frame_id').value
        self.child_frame_id = self.get_parameter('child_frame_id').value
        self.tf_child_frame_id = self.get_parameter('tf_child_frame_id').value
        self.heading_in_degrees = bool(self.get_parameter('heading_in_degrees').value)
        self.speed_scale = float(self.get_parameter('speed_scale').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        self.pub = self.create_publisher(
            Odometry, self.get_parameter('output_topic').value, 10)
        self.create_subscription(
            EgoVehicleStatus, self.get_parameter('input_topic').value, self._on_ego, 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

    def _on_ego(self, msg):
        heading = float(msg.heading)
        if self.heading_in_degrees:
            heading = math.radians(heading)

        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = self.child_frame_id
        odom.pose.pose.position.x = float(msg.position.x)
        odom.pose.pose.position.y = float(msg.position.y)
        odom.pose.pose.position.z = float(msg.position.z)
        odom.pose.pose.orientation.z = math.sin(heading * 0.5)
        odom.pose.pose.orientation.w = math.cos(heading * 0.5)

        # 제어기는 twist.linear.x 를 전진 속력(m/s)으로 사용한다.
        # MORAI velocity 는 월드 좌표계 벡터이므로 크기를 구해 변환한다.
        speed = math.hypot(float(msg.velocity.x), float(msg.velocity.y)) * self.speed_scale
        odom.twist.twist.linear.x = speed
        self.pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = self.tf_child_frame_id
            tf.transform.translation.x = odom.pose.pose.position.x
            tf.transform.translation.y = odom.pose.pose.position.y
            tf.transform.translation.z = odom.pose.pose.position.z
            tf.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf)


class MoraiCmdBridge(Node):
    """제어기의 /cmd_vel(m/s, yaw rate)을 MORAI CtrlCmd(km/h, 조향각 rad)로 변환한다."""

    def __init__(self):
        super().__init__('morai_cmd_bridge')
        from morai_msgs.msg import CtrlCmd
        self._CtrlCmd = CtrlCmd

        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter('output_topic', '/ctrl_cmd')
        self.declare_parameter('longl_cmd_type', 2)      # 2: 목표 속도 직접 전달
        self.declare_parameter('speed_scale', MS_TO_KMH)  # m/s -> km/h
        self.declare_parameter('wheelbase', 1.04)         # ERP42 축거 [m]
        self.declare_parameter('steer_sign', 1.0)
        self.declare_parameter('max_steer', 0.4)          # [rad] 안전 제한
        self.declare_parameter('max_speed_kmh', 10.0)     # [km/h] 안전 제한

        self.longl_cmd_type = int(self.get_parameter('longl_cmd_type').value)
        self.speed_scale = float(self.get_parameter('speed_scale').value)
        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.steer_sign = float(self.get_parameter('steer_sign').value)
        self.max_steer = float(self.get_parameter('max_steer').value)
        self.max_speed_kmh = float(self.get_parameter('max_speed_kmh').value)

        self.pub = self.create_publisher(CtrlCmd, self.get_parameter('output_topic').value, 10)
        self.create_subscription(
            Twist, self.get_parameter('input_topic').value, self._on_cmd, 10)

    def _on_cmd(self, msg):
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        steer = math.atan2(w * self.wheelbase, v) if abs(v) > 1e-3 else 0.0
        steer = max(-self.max_steer, min(self.max_steer, steer * self.steer_sign))
        speed_kmh = max(0.0, min(self.max_speed_kmh, v * self.speed_scale))

        out = self._CtrlCmd()
        out.longl_cmd_type = self.longl_cmd_type
        out.accel = 0.0
        out.brake = 0.0
        out.steering = steer
        out.velocity = speed_kmh
        out.acceleration = 0.0
        self.pub.publish(out)


class MoraiCameraAdapter(Node):
    """MORAI 의 압축 이미지를 Image 로 풀고, 캘리브레이션 파일로 CameraInfo 를 발행한다."""

    def __init__(self):
        super().__init__('morai_camera_adapter')
        import cv2
        from cv_bridge import CvBridge
        self._cv2 = cv2
        self._bridge = CvBridge()

        self.declare_parameter('compressed_topic', '/image_jpeg/compressed')
        self.declare_parameter('image_topic', '/camera/left/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/left/camera_info')
        self.declare_parameter('frame_id', 'camera_left_optical')
        self.declare_parameter('camera_info_yaml', '')

        self.frame_id = self.get_parameter('frame_id').value
        self.info = self._load_info(self.get_parameter('camera_info_yaml').value)

        self.image_pub = self.create_publisher(Image, self.get_parameter('image_topic').value, 10)
        self.info_pub = self.create_publisher(
            CameraInfo, self.get_parameter('camera_info_topic').value, 10)
        self.create_subscription(
            CompressedImage, self.get_parameter('compressed_topic').value, self._on_image, 10)

    def _load_info(self, path):
        if not path:
            self.get_logger().warn('camera_info_yaml 이 비어 있어 CameraInfo 를 발행하지 않습니다.')
            return None
        with open(path, 'r', encoding='utf-8') as f:
            c = yaml.safe_load(f)
        info = CameraInfo()
        info.width = int(c['image_width'])
        info.height = int(c['image_height'])
        info.distortion_model = c.get('distortion_model', 'plumb_bob')
        info.d = [float(x) for x in c['distortion_coefficients']['data']]
        info.k = [float(x) for x in c['camera_matrix']['data']]
        info.r = [float(x) for x in c['rectification_matrix']['data']]
        info.p = [float(x) for x in c['projection_matrix']['data']]
        return info

    def _on_image(self, msg):
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        bgr = self._cv2.imdecode(arr, self._cv2.IMREAD_COLOR)
        if bgr is None:
            self.get_logger().warn('이미지 디코딩 실패', throttle_duration_sec=5.0)
            return
        stamp = self.get_clock().now().to_msg()
        img = self._bridge.cv2_to_imgmsg(bgr, encoding='bgr8')
        img.header.stamp = stamp
        img.header.frame_id = self.frame_id
        self.image_pub.publish(img)
        if self.info is not None:
            self.info.header.stamp = stamp
            self.info.header.frame_id = self.frame_id
            self.info_pub.publish(self.info)


class MoraiCloudToBase(Node):
    """MORAI 라이다 점군(센서 좌표)을 base_link 좌표로 옮긴다.

    cone_fusion / cone_projector 는 라이다 점이 base_link 좌표라고 가정하고
    (extrinsic 의 frame_in: base_link) 계산하므로, 시뮬레이션에서는 센서 장착 위치만큼 평행이동한다.
    장착 위치는 urdf/TF.xacro 의 base_to_lidar 와 같은 값(기본 1.38, 0, 0.70).
    """

    def __init__(self):
        super().__init__('morai_cloud_to_base')
        from sensor_msgs.msg import PointCloud2
        self._PointCloud2 = PointCloud2

        self.declare_parameter('input_topic', '/lidar3D')
        self.declare_parameter('output_topic', '/lidar/points')
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('offset_xyz', [1.38, 0.0, 0.70])
        self.declare_parameter('flip_y', False)  # MORAI 점군의 y 방향이 반대로 나오면 True

        self.frame_id = self.get_parameter('frame_id').value
        self.offset = np.array(self.get_parameter('offset_xyz').value, dtype=np.float32)
        self.flip_y = bool(self.get_parameter('flip_y').value)

        self.pub = self.create_publisher(PointCloud2, self.get_parameter('output_topic').value, 5)
        self.create_subscription(
            PointCloud2, self.get_parameter('input_topic').value, self._on_cloud, 5)

    def _on_cloud(self, msg):
        from sensor_msgs_py import point_cloud2
        pts = point_cloud2.read_points(msg, field_names=['x', 'y', 'z'], skip_nans=True)
        xyz = np.column_stack([pts['x'], pts['y'], pts['z']]).astype(np.float32)
        if self.flip_y:
            xyz[:, 1] *= -1.0
        xyz += self.offset

        out = point_cloud2.create_cloud_xyz32(msg.header, xyz)
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        self.pub.publish(out)


class MoraiSimSetup(Node):
    """MORAI 에 'ROS 2 로 어떤 토픽을 켤지' 설정(/morai_sim_ros2_setup)을 보내고 계속 유지한다.

    MORAI-Example-ROS2 의 morai_sim_ros2_connector 는 설정을 한 번 보내고 종료하는데,
    이 토픽은 TRANSIENT_LOCAL 이라 발행자가 살아 있어야 늦게 접속한 시뮬레이터도 받는다.
    같은 JSON 형식(VehicleInterface / SensorInterface)을 읽는다.
    """

    def __init__(self):
        super().__init__('morai_sim_setup')
        import json
        from morai_msgs.msg import MoraiSimConfig
        from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                               QoSReliabilityPolicy)

        self.declare_parameter('config_file', '')
        path = self.get_parameter('config_file').value
        with open(path, 'r', encoding='utf-8') as f:
            cfg = json.load(f)

        def pick(section, index, key):
            items = cfg.get(section, [])
            return items[index].get(key, []) if index < len(items) else []

        lidar = []
        for item in cfg.get('SensorInterface', []):
            for key in ('lidarList', 'LidarList', 'Lidar3DList', 'Lidar2DList'):
                lidar.extend(item.get(key, []))

        enc = json.JSONEncoder().encode
        msg = MoraiSimConfig()
        msg.publisher_list = enc(pick('VehicleInterface', 0, 'publisherList'))
        msg.subscriber_list = enc(pick('VehicleInterface', 1, 'subscriberList'))
        msg.service_list = enc(pick('VehicleInterface', 2, 'serviceList'))
        msg.sensor_config_file_name = enc(
            cfg['SensorInterface'][0].get('sensorConfigFileName', ''))
        msg.camera_list = enc(pick('SensorInterface', 1, 'cameraList'))
        msg.gps_list = enc(pick('SensorInterface', 2, 'GPSList'))
        msg.imu_list = enc(pick('SensorInterface', 3, 'IMUList'))
        msg.lidar_list = enc(lidar)
        msg.radar_list = enc([])

        qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=10,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MoraiSimConfig, '/morai_sim_ros2_setup', qos)
        self.pub.publish(msg)
        self.get_logger().info(
            f'MORAI ROS2 설정 발행: 카메라 {len(json.loads(msg.camera_list))}개, '
            f'라이다 {len(lidar)}개 ({path})')


def _run(node_cls, args=None):
    rclpy.init(args=args)
    node = node_cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def ego_odom_main(args=None):
    _run(MoraiEgoOdom, args)


def cmd_bridge_main(args=None):
    _run(MoraiCmdBridge, args)


def camera_adapter_main(args=None):
    _run(MoraiCameraAdapter, args)


def cloud_to_base_main(args=None):
    _run(MoraiCloudToBase, args)


def sim_setup_main(args=None):
    _run(MoraiSimSetup, args)

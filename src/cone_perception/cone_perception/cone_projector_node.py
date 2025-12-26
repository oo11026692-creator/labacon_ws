#!/usr/bin/env python3
import os
import yaml
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time

from geometry_msgs.msg import PointStamped
from visualization_msgs.msg import Marker

import tf2_geometry_msgs
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException


class ConeProjector(Node):
    """
    입력: /cone_3d_positions_left, /cone_3d_positions_right (optical frame 기준)
    동작: TF로 base_link 변환 → /cone_3d_positions_left_bl /right_bl + /cones_markers_fused 퍼블리시
    """
    def __init__(self):
        super().__init__('cone_projector_node')

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('lidar_frame', 'lidar_link')
        self.declare_parameter('left_extrinsic_path', '')
        self.declare_parameter('right_extrinsic_path', '')
        self.declare_parameter('center_extrinsic_path', '')

        self.target_frame = self.get_parameter('target_frame').get_parameter_value().string_value
        self.lidar_frame = self.get_parameter('lidar_frame').get_parameter_value().string_value

        paths = {
            'left': self.get_parameter('left_extrinsic_path').get_parameter_value().string_value,
            'right': self.get_parameter('right_extrinsic_path').get_parameter_value().string_value,
            'center': self.get_parameter('center_extrinsic_path').get_parameter_value().string_value,
        }
        self.T_opt_to_lidar = {}
        for side, path in paths.items():
            mat = self._load_extrinsic_matrix(path, side)
            if mat is not None:
                # optical 기준 extrinsic 그대로 사용 (역행렬만 계산)
                self.T_opt_to_lidar[side] = mat

        self.sub_left = self.create_subscription(PointStamped, '/cone_3d_positions_left', self._cb_left, 10)
        self.sub_right = self.create_subscription(PointStamped, '/cone_3d_positions_right', self._cb_right, 10)
        self.sub_center = None
        if 'center' in self.T_opt_to_lidar:
            self.sub_center = self.create_subscription(PointStamped, '/cone_3d_positions_center', self._cb_center, 10)

        self.pub_marker = self.create_publisher(Marker, '/cones_markers_fused', 10)
        self.pub_left_bl = self.create_publisher(PointStamped, '/cone_3d_positions_left_bl', 10)
        self.pub_right_bl = self.create_publisher(PointStamped, '/cone_3d_positions_right_bl', 10)
        self.pub_center_bl = self.create_publisher(PointStamped, '/cone_3d_positions_center_bl', 10)

        self._id_l = 0
        self._id_r = 0
        self._id_c = 0
        self.get_logger().info(
            f'ConeProjector started. target_frame={self.target_frame}, lidar_frame={self.lidar_frame}'
        )

    def _cb_left(self, p: PointStamped): self._on_point(p, 'left')
    def _cb_right(self, p: PointStamped): self._on_point(p, 'right')
    def _cb_center(self, p: PointStamped): self._on_point(p, 'center')

    def _on_point(self, p: PointStamped, side: str):
        if side not in self.T_opt_to_lidar:
            self.get_logger().warn(f'[{side}] extrinsic not loaded; skip point')
            return
        try:
            p_bl = self._camera_to_base(p, side)
        except Exception as e:
            self.get_logger().warn(f'[{side}] transform failed: {e}')
            return

        p_bl.header.frame_id = self.target_frame
        if side == 'right':
            self.pub_right_bl.publish(p_bl); mid = self._id_r; self._id_r += 1
        elif side == 'center':
            self.pub_center_bl.publish(p_bl); mid = self._id_c; self._id_c += 1
        else:
            self.pub_left_bl.publish(p_bl); mid = self._id_l; self._id_l += 1

        self._publish_marker(p_bl, side, mid)

    def _camera_to_base(self, p: PointStamped, side: str) -> PointStamped:
        stamp = p.header.stamp if (p.header.stamp.sec or p.header.stamp.nanosec) else self.get_clock().now().to_msg()

        # YAML provides T_base_to_cam, so we compute its inverse for T_cam_to_base
        T_base_to_cam = self.T_opt_to_lidar[side]
        try:
            T_cam_to_base = np.linalg.inv(T_base_to_cam)
        except np.linalg.LinAlgError as e:
            self.get_logger().error(f'Failed to invert extrinsic matrix for {side}: {e}')
            raise

        # Create a 4D vector from the input point
        cam_vec = np.array([p.point.x, p.point.y, p.point.z, 1.0], dtype=np.float64)

        # Transform the point directly to the base_link frame
        base_vec = T_cam_to_base @ cam_vec

        # Create and return the transformed PointStamped message
        p_base = PointStamped()
        p_base.header.stamp = stamp
        p_base.header.frame_id = self.target_frame  # 'base_link'
        p_base.point.x = base_vec[0]
        p_base.point.y = base_vec[1]
        p_base.point.z = base_vec[2]

        return p_base

    def _load_extrinsic_matrix(self, path: str, side: str):
        if not path:
            self.get_logger().warn(f'[{side}] extrinsic path not provided')
            return None
        if not os.path.isfile(path):
            self.get_logger().warn(f'[{side}] extrinsic file not found: {path}')
            return None
        try:
            with open(path, 'r') as f:
                data = yaml.safe_load(f)
            if 'T_lidar_to_camera' in data:
                raw = data['T_lidar_to_camera']
                arr = np.array(raw.get('data', raw), dtype=float)
            elif 'R' in data and 'T' in data:
                arr = np.concatenate([data['R'], data['T']]).astype(float)
            elif 'rotation' in data and 'translation' in data:
                arr = np.concatenate([data['rotation'], data['translation']]).astype(float)
            else:
                raise ValueError('No valid extrinsic keys found')

            if arr.size == 16:
                mat = arr.reshape(4, 4)
            elif arr.size == 12:
                mat = np.eye(4, dtype=float)
                mat[:3, :3] = arr[:9].reshape(3, 3)
                mat[:3, 3] = arr[9:12]
            else:
                raise ValueError('Extrinsic matrix must have 12 or 16 entries')

            self.get_logger().info(f'[{side}] extrinsic loaded: {path}')
            return mat
        except Exception as exc:
            self.get_logger().error(f'[{side}] extrinsic load failed: {exc}')
            return None

    def _publish_marker(self, p_bl: PointStamped, side: str, mid: int):
        m = Marker()
        m.header = p_bl.header
        m.header.frame_id = self.target_frame
        m.ns = side
        m.id = mid
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = p_bl.point.x
        m.pose.position.y = p_bl.point.y
        m.pose.position.z = p_bl.point.z
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.2

        if side == 'right':
            m.color.r, m.color.g, m.color.b = 1.0, 0.0, 0.0
        elif side == 'center':
            m.color.r, m.color.g, m.color.b = 0.0, 1.0, 0.0
        else:
            m.color.r, m.color.g, m.color.b = 0.0, 0.4, 1.0

        m.color.a = 0.9
        m.lifetime = Duration(seconds=0.5).to_msg()
        self.pub_marker.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = ConeProjector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

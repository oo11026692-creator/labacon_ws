#!/usr/bin/env python3
import math
from typing import List, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException
import tf2_geometry_msgs


class ConeOdomTransformer(Node):
    def __init__(self):
        super().__init__('cone_odom_transform_node')

        self.declare_parameter('left_input_topic', '/cone_3d_positions_left_bl')
        self.declare_parameter('right_input_topic', '/cone_3d_positions_right_bl')
        self.declare_parameter('target_frame', 'odom')
        self.declare_parameter('duplicate_distance', 0.45)
        self.declare_parameter('throttle_sec', 1.0)
        self.declare_parameter('max_points', 400)

        self.left_topic = self.get_parameter('left_input_topic').get_parameter_value().string_value
        self.right_topic = self.get_parameter('right_input_topic').get_parameter_value().string_value
        self.target_frame = self.get_parameter('target_frame').get_parameter_value().string_value
        self.dup_dist = max(0.0, float(self.get_parameter('duplicate_distance').value))
        self.throttle_sec = float(self.get_parameter('throttle_sec').value)
        self.max_points = max(10, int(self.get_parameter('max_points').value))

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )

        self.left_sub = self.create_subscription(PointStamped, self.left_topic, self._left_cb, qos)
        self.right_sub = self.create_subscription(PointStamped, self.right_topic, self._right_cb, qos)

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )

        self.yellow_pub = self.create_publisher(PointStamped, '/yellow_odom', reliable_qos)
        self.blue_pub = self.create_publisher(PointStamped, '/blue_odom', reliable_qos)

        self.yellow_points: List[Tuple[float, float]] = []
        self.blue_points: List[Tuple[float, float]] = []

        self.get_logger().info(
            f'Cone odom transformer ready: target_frame={self.target_frame}, '
            f'duplicate_distance={self.dup_dist:.2f}'
        )

    def _left_cb(self, msg: PointStamped):
        self._process(msg, self.yellow_points, self.yellow_pub)

    def _right_cb(self, msg: PointStamped):
        self._process(msg, self.blue_points, self.blue_pub)

    def _process(self, msg: PointStamped, storage: List[Tuple[float, float]], pub):
        transformed = self._transform(msg)
        if transformed is None:
            return

        pt = transformed.point
        xy = (float(pt.x), float(pt.y))

        if self._is_duplicate(storage, xy):
            return

        storage.append(xy)
        if len(storage) > self.max_points:
            storage.pop(0)
        pub.publish(transformed)

    def _transform(self, msg: PointStamped) -> PointStamped:
        source_frame = msg.header.frame_id or 'base_link'
        source_frame = source_frame.lstrip('/')

        tf = None
        try:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                msg.header.stamp,
                timeout=Duration(seconds=0.2),
            )
        except (LookupException, ConnectivityException, ExtrapolationException):
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    source_frame,
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.2),
                )
            except (LookupException, ConnectivityException, ExtrapolationException):
                tf = None

        out = PointStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.target_frame
        out.point.x = float(msg.point.x)
        out.point.y = float(msg.point.y)
        out.point.z = float(msg.point.z)

        if tf is None:
            if source_frame != self.target_frame:
                self.get_logger().warn(
                    f'Falling back to {source_frame} coordinates; TF {source_frame}->{self.target_frame} unavailable.',
                    throttle_duration_sec=self.throttle_sec,
                )
            return out

        return tf2_geometry_msgs.do_transform_point(out, tf)

    def _is_duplicate(self, storage: List[Tuple[float, float]], xy: Tuple[float, float]) -> bool:
        if self.dup_dist <= 0.0:
            return False
        xx, yy = xy
        for sx, sy in storage:
            if math.hypot(sx - xx, sy - yy) <= self.dup_dist:
                return True
        return False


def main(args=None):
    rclpy.init(args=args)
    node = ConeOdomTransformer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

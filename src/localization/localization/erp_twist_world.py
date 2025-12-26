import json
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf_transformations import euler_from_quaternion


class ErpTwistWorld(Node):
    def __init__(self) -> None:
        super().__init__('erp_twist_world')

        self.declare_parameter('status_topic', '/erp42_status')
        self.declare_parameter('imu_topic', '/imu/data_parsed_cov')
        self.declare_parameter('twist_topic', '/erp42/twist/body')
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('yaw_offset', 0.0)

        status_topic = self.get_parameter('status_topic').value
        imu_topic = self.get_parameter('imu_topic').value
        twist_topic = self.get_parameter('twist_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self._yaw_offset = float(self.get_parameter('yaw_offset').value)

        qos_default = QoSProfile(depth=10)
        self.create_subscription(String, status_topic, self._status_cb, qos_default)
        self.create_subscription(Imu, imu_topic, self._imu_cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(TwistWithCovarianceStamped, twist_topic, qos_default)

        self._last_speed_mps: Optional[float] = None
        self._last_yaw: Optional[float] = None
        self._last_corrected_yaw: Optional[float] = None

    def _imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        quat = (q.x, q.y, q.z, q.w)
        _, _, yaw = euler_from_quaternion(quat)
        self._last_yaw = float(yaw)
        self._publish_if_ready()

    def _status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn('Failed to decode /erp42_status JSON')
            return

        speed_kph = data.get('speed_kph')
        gear = data.get('gear')
        if speed_kph is None or gear is None:
            return

        speed_mps = float(speed_kph) / 3.6
        if isinstance(gear, str):
            gear_lower = gear.lower()
            if 'reverse' in gear_lower:
                speed_mps *= -1.0
            elif 'neutral' in gear_lower:
                speed_mps = 0.0

        self._last_speed_mps = speed_mps
        self._publish_if_ready()

    def _publish_if_ready(self) -> None:
        if self._last_yaw is None or self._last_speed_mps is None:
            return

        corrected_yaw = self._last_yaw + self._yaw_offset
        self._last_corrected_yaw = corrected_yaw
        v = self._last_speed_mps
        vx = float(-v)
        vy = 0.0

        msg = TwistWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.linear.z = 0.0
        msg.twist.twist.angular.x = 0.0
        msg.twist.twist.angular.y = 0.0
        msg.twist.twist.angular.z = 0.0

        cov = np.zeros((6, 6), dtype=float)
        cov[0, 0] = 0.1
        cov[1, 1] = 0.1
        cov[5, 5] = 0.1
        msg.twist.covariance = cov.flatten().tolist()

        self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ErpTwistWorld()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

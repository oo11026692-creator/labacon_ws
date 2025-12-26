#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

ORI_STD_RP = math.radians(1.0)
ORI_STD_Y = math.radians(2.0)
GYR_STD = 0.01
ACC_STD = 0.20

def _q_norm_ok(m: Imu):
    q2 = m.orientation.x**2 + m.orientation.y**2 + m.orientation.z**2 + m.orientation.w**2
    return q2 > 1e-6

def _normalize_q(m: Imu):
    q2 = m.orientation.x**2 + m.orientation.y**2 + m.orientation.z**2 + m.orientation.w**2
    if q2 <= 0.0:
        return False
    inv = 1.0 / math.sqrt(q2)
    m.orientation.x *= inv
    m.orientation.y *= inv
    m.orientation.z *= inv
    m.orientation.w *= inv
    return True

class ImuCovAdapter(Node):
    def __init__(self):
        super().__init__('imu_cov_adapter')
        self.sub = self.create_subscription(Imu, '/imu/data_parsed', self.cb, 100)
        self.pub = self.create_publisher(Imu, '/imu/data_parsed_cov', 100)

    def cb(self, m: Imu):
        if _q_norm_ok(m):
            _normalize_q(m)
        # Covariance is now set by imu_parser.py, so we pass it through.
        # If quaternion was invalid, orientation_covariance[0] will be -1.0 from imu_parser.py

        self.pub.publish(m)

def main():
    rclpy.init()
    n = ImuCovAdapter()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


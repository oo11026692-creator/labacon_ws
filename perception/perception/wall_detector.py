#!/usr/bin/env python3
"""라이다 점군에서 차 앞 통로 안의 가장 가까운 장애물(벽) 거리를 낸다.

출력 /perception/front_distance (Float32, m, 라이다 기준). 장애물이 없으면 MAX_RANGE.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32

MAX_RANGE = 30.0


def front_distance(x, y, z, half_width=0.45, z_min=-0.30, z_max=0.8, min_points=5):
    """라이다 좌표(x 앞). 라이다 높이 0.4m 이므로 z_min -0.30 은 지면 위 0.1m."""
    m = (x > 0.3) & (x < MAX_RANGE) & (np.abs(y) < half_width) & (z > z_min) & (z < z_max)
    xs = x[m]
    if xs.size < min_points:
        return MAX_RANGE
    # 튀는 점 하나에 반응하지 않도록 min_points 번째로 가까운 값을 쓴다
    return float(np.partition(xs, min_points - 1)[min_points - 1])


class WallDetector(Node):
    def __init__(self):
        super().__init__('wall_detector')
        self.declare_parameter('cloud_topic', '/lidar3D')
        self.pub = self.create_publisher(Float32, '/perception/front_distance', 10)
        self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value,
                                 self.on_cloud, qos_profile_sensor_data)

    def on_cloud(self, msg):
        p = point_cloud2.read_points(msg, field_names=['x', 'y', 'z'], skip_nans=True)
        self.pub.publish(Float32(data=front_distance(p['x'], p['y'], p['z'])))


def main():
    rclpy.init()
    try:
        rclpy.spin(WallDetector())
    except KeyboardInterrupt:
        pass

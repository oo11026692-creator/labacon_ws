#!/usr/bin/env python3
"""MORAI 에 ROS 2 로 켤 토픽 설정(/morai_sim_ros2_setup)을 보낸다.

카메라 토픽이 생길 때까지 5초마다 다시 보낸다. (시뮬레이터를 나중에 켜도 되게)
"""
import json

import rclpy
from morai_msgs.msg import MoraiSimConfig
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

CHECK_TOPIC = '/camera/center/image_jpeg/compressed'


def build_message(cfg):
    vehicle, sensor = cfg['VehicleInterface'], cfg['SensorInterface']

    def pick(items, key):
        return [e for item in items for e in item.get(key, [])]

    msg = MoraiSimConfig()
    msg.publisher_list = json.dumps(pick(vehicle, 'publisherList'))
    msg.subscriber_list = json.dumps(pick(vehicle, 'subscriberList'))
    msg.service_list = json.dumps(pick(vehicle, 'serviceList'))
    msg.sensor_config_file_name = json.dumps('')
    msg.camera_list = json.dumps(pick(sensor, 'cameraList'))
    msg.gps_list = json.dumps(pick(sensor, 'GPSList'))
    msg.imu_list = json.dumps(pick(sensor, 'IMUList'))
    msg.lidar_list = json.dumps(pick(sensor, 'lidarList'))
    msg.radar_list = json.dumps([])
    return msg


class MoraiSetup(Node):
    def __init__(self):
        super().__init__('morai_setup')
        path = self.declare_parameter('config_file', '').value
        with open(path, encoding='utf-8') as f:
            self.msg = build_message(json.load(f))
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MoraiSimConfig, '/morai_sim_ros2_setup', qos)
        self.pub.publish(self.msg)
        self.create_timer(5.0, self.retry)

    def retry(self):
        if self.count_publishers(CHECK_TOPIC) == 0:
            self.get_logger().info('MORAI 토픽이 아직 없어 설정을 다시 보냅니다.')
            self.pub.publish(self.msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(MoraiSetup())
    except KeyboardInterrupt:
        pass

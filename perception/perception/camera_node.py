#!/usr/bin/env python3
"""인지: 중앙 카메라 -> 차선 방향(LEFT/RIGHT/STRAIGHT)과 갈 수 있는 거리.

출력
  /perception/lane_direction (String)  LEFT | RIGHT | STRAIGHT | NONE
  /perception/lane (Float32MultiArray) [valid, target_x, target_y(오른쪽+)]
  /perception/free (Float32MultiArray) [차선 방향, 왼쪽, 오른쪽, 꺾어서 갈 수 있는 최대] 도로가 이어지는 거리 [m]
                                       + 그 최대 곡선의 k (오른쪽 휘면 +), 앞 왼쪽/오른쪽 지면의 도로 비율
  /perception/branches (String) 갈림길에서 길이 있는 방향, 예: 'LEFT STRAIGHT'
  /perception/stop_line (Float32) 갈림길 앞 정지선까지 거리 [m], 없으면 -1
"""
import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float32, Float32MultiArray, String

from perception.lane import (arc_free, branch_open, find_lane, free_distance, road_mask,
                             side_road, stop_line_distance)

CAMERA_X = 0.4          # 차 기준점에서 카메라까지 [m]
STRAIGHT_DEG = 5.0      # 이 각도 안이면 직진으로 본다


def lane_direction(valid, tx, ty):
    if not valid:
        return 'NONE'
    deg = math.degrees(math.atan2(-ty, tx + CAMERA_X))
    if deg > STRAIGHT_DEG:
        return 'LEFT'
    if deg < -STRAIGHT_DEG:
        return 'RIGHT'
    return 'STRAIGHT'


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        self.lane_width = self.declare_parameter('lane_width', 1.0).value
        self.predicted = 0.0
        self.lane_pub = self.create_publisher(Float32MultiArray, '/perception/lane', 5)
        self.dir_pub = self.create_publisher(String, '/perception/lane_direction', 5)
        self.free_pub = self.create_publisher(Float32MultiArray, '/perception/free', 5)
        self.stop_pub = self.create_publisher(Float32, '/perception/stop_line', 5)
        self.branch_pub = self.create_publisher(String, '/perception/branches', 5)
        self.debug = self.create_publisher(CompressedImage, '/perception/debug/compressed', 2)
        self.create_subscription(CompressedImage, '/camera/center/image_jpeg/compressed',
                                 self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            return
        valid, tx, ty, near, points = find_lane(bgr, self.lane_width, self.predicted)
        self.predicted = near if valid else 0.0
        road = road_mask(bgr)
        # 정면 거리는 차선이 보이면 차선이 가는 방향으로 휘어진 통로를 따라 잰다
        curve = float(np.clip(ty / (tx * tx), -0.15, 0.15)) if valid else 0.0
        free = [free_distance(road, 0.0, curve=curve),
                free_distance(road, -1.0), free_distance(road, 1.0)] + list(arc_free(road)) + [
                side_road(road, -1), side_road(road, 1)]
        branches = ' '.join(s for s in ('LEFT', 'STRAIGHT', 'RIGHT') if branch_open(road, s))
        self.branch_pub.publish(String(data=branches))
        direction = lane_direction(valid, tx, ty)
        self.stop_pub.publish(Float32(data=stop_line_distance(bgr)))
        self.lane_pub.publish(Float32MultiArray(data=[float(valid), float(tx), float(ty)]))
        self.dir_pub.publish(String(data=direction))
        self.free_pub.publish(Float32MultiArray(data=[float(f) for f in free]))
        if self.debug.get_subscription_count():
            for p in points:
                cv2.circle(bgr, p, 4, (0, 0, 255), -1)
            cv2.putText(bgr, f'{direction} free={free[0]:.1f}m', (10, 30), 0, 1, (0, 255, 255), 2)
            out = CompressedImage(header=msg.header, format='jpeg')
            out.data = cv2.imencode('.jpg', bgr)[1].tobytes()
            self.debug.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(CameraNode())
    except KeyboardInterrupt:
        pass

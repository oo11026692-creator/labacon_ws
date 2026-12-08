#!/usr/bin/env python3
"""제어: 목표 속도/조향을 가속·브레이크 페달과 기어로 바꾼다.

MORAI 의 '목표 속도' 방식은 후진이나 완전 정지 뒤에 가속 0 으로 멈추는 일이 있어 페달을 직접 제어한다.
꺼져 있으면 아무것도 보내지 않아 키보드 조작을 방해하지 않는다.
"""
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from morai_msgs.msg import EgoVehicleStatus
from morai_msgs.srv import MoraiEventCmdSrv
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String

CTRL_KEYBOARD, CTRL_AUTO = 1, 3
GEAR_REVERSE, GEAR_DRIVE = 2, 4


def pedals(target, current, max_accel=0.6):
    """목표 속력과 현재 속력[m/s] -> (accel, brake)."""
    if target < 1e-3:
        return 0.0, 1.0
    error = target - current
    if error < -0.4:                                   # 너무 빠르면 브레이크
        return 0.0, min(0.8, 0.3 * -error)
    return max(0.0, min(max_accel, 0.08 + 0.04 * target + 0.3 * error)), 0.0


class ControlNode(Node):
    def __init__(self):
        super().__init__('control_node')
        self.steer_sign = self.declare_parameter('steer_sign', 1.0).value
        self.max_speed = self.declare_parameter('max_speed', 5.5).value        # [m/s]
        self.enabled, self.stop_count, self.gear = False, 0, None
        self.shift_until = 0.0
        self.speed = 0.0
        self.target, self.target_t = Twist(), 0.0
        self.pub = self.create_publisher(String, '/control/sim_cmd', 5)
        self.event = self.create_client(MoraiEventCmdSrv, '/morai_msgs/MoraiEventCmdSrv')
        self.create_subscription(Bool, '/decision/enable', self.on_enable, 5)
        self.create_subscription(Twist, '/decision/command', self.on_command, 5)
        self.create_subscription(EgoVehicleStatus, '/Ego_topic',
                                 lambda m: setattr(self, 'speed', math.hypot(m.velocity.x, m.velocity.y)),
                                 qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send_event(self, ctrl_mode, gear=None):
        if not self.event.service_is_ready():
            self.get_logger().warn('MORAI 이벤트 서비스 없음 (브릿지 확인)', throttle_duration_sec=3.0)
            return False
        req = MoraiEventCmdSrv.Request()
        req.request.option = 1 if gear is None else 3      # 1: 제어모드, 2: 기어
        req.request.ctrl_mode = ctrl_mode
        if gear is not None:
            req.request.gear = gear
        self.event.call_async(req)
        return True

    def on_enable(self, m):
        if self.enabled and not m.data:
            self.stop_count = 20                            # 1초 정지 명령 후 키보드 모드
        if m.data and not self.enabled:
            self.gear = None
        self.enabled = m.data

    def on_command(self, m):
        self.target, self.target_t = m, self.now()

    def send(self, accel, brake, steer):
        cmd = {'longlCmdType': 1, 'longl_cmd_type': 1, 'accel': float(accel), 'brake': float(brake),
               'velocity': 0.0, 'steering': float(steer * self.steer_sign), 'acceleration': 0.0}
        self.pub.publish(String(data=json.dumps(cmd)))

    def tick(self):
        if self.enabled:
            target = self.target if self.now() - self.target_t < 0.5 else Twist()
            speed, steer = target.linear.x, target.angular.z
            wanted = GEAR_REVERSE if speed < 0 else GEAR_DRIVE
            if self.gear is None or (speed != 0 and wanted != self.gear):
                if self.gear is not None and self.speed > 0.2:     # 완전히 선 뒤에 변속
                    self.send(0.0, 1.0, steer)
                    return
                if self.send_event(CTRL_AUTO, wanted):
                    self.gear, self.shift_until = wanted, self.now() + 0.3
            if self.now() < self.shift_until:
                self.send(0.0, 1.0, steer)
                return
            accel, brake = pedals(min(self.max_speed, abs(speed)), self.speed,
                                  0.3 if speed < 0 else 0.6)
            self.send(accel, brake, steer)
        elif self.stop_count > 0:
            self.send(0.0, 1.0, 0.0)
            self.stop_count -= 1
            if self.stop_count == 0:
                self.send_event(CTRL_KEYBOARD)


def main():
    rclpy.init()
    try:
        rclpy.spin(ControlNode())
    except KeyboardInterrupt:
        pass

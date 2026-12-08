#!/usr/bin/env python3
"""시뮬레이터 접속 담당. 계속 켜 두는 노드 (다른 노드를 다시 켜도 접속이 안 끊기게).

/control/sim_cmd (String, CtrlCmd JSON) 를 받아 시뮬레이터의 /ctrl_cmd 구독(websocket 9090)으로 보낸다.
"""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from control.sim_link import SimLink


class SimGateway(Node):
    def __init__(self):
        super().__init__('sim_gateway')
        topic = self.declare_parameter('ctrl_topic', '/ctrl_cmd').value
        try:
            link = SimLink(9090, log=self.get_logger().info)
        except OSError:
            self.get_logger().warn('9090 포트를 이미 다른 sim_gateway 가 쓰고 있습니다. 그쪽을 사용합니다.')
            raise SystemExit(0)
        self.create_subscription(String, '/control/sim_cmd',
                                 lambda m: link.publish(topic, json.loads(m.data)), 5)


def main():
    rclpy.init()
    try:
        rclpy.spin(SimGateway())
    except KeyboardInterrupt:
        pass

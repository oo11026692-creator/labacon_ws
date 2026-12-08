#!/usr/bin/env python3
"""판단: 내 차가 보는 방향과 가야 할 방향을 비교해 조향하고, 제동/후진/회전을 결정한다.

상태
  IDLE   꺼짐
  DRIVE  차선 따라 주행 (heading error = 가야 할 방향 - 내 방향)
  BRAKE  벽(도로 끝)에 닿을 것 같아 제동
  BACK   후진 (제동 후에도 앞이 막혔거나, 부딪혀서 못 움직일 때)
  TURN   더 트인 쪽으로 꺾으며 천천히 전진
  CORNER 모서리(앞 도로가 끝나고 옆으로 꺾임): 도로가 이어지는 쪽으로 크게 꺾으며 천천히
  WAIT   갈림길(정지선) 앞에 서서 A/W/D 입력을 기다림
  CROSS  고른 방향으로 갈림길 통과 (정지선까지 직진 -> 좌/우는 약 90도 회전)

출력 /decision/command (Twist): linear.x 속도[m/s] (음수=후진, 0=제동), angular.z 조향각[rad] (왼쪽+)
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from morai_msgs.msg import EgoVehicleStatus
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

from decision import track_map as tm

DEFAULTS = {
    'speed': 5.5,           # 직선 속도 [m/s] (20 km/h)
    'curve_speed': 2.6,     # 커브/차선 놓침
    'turn_speed': 1.5,
    'back_speed': 1.2,
    # MORAI WeGo ERP42 제원: 축거 0.447m, 최대 조향 35°(0.61rad), 폭 1.14m
    'max_steer': 0.55, 'wheelbase': 0.447, 'camera_x': 0.4, 'steer_gain': 1.0,
    'heading_gain': 1.6,    # 갈림길 회전: 방향 오차[rad] -> 조향
    'brake_margin': 1.8,    # 이 거리 + 제동거리 안에 벽이 있으면 제동
    'decel': 3.0,           # 가정한 감속도 [m/s^2]
    'back_time': 2.0, 'turn_time': 1.8,
    'stuck_time': 1.5,      # 가라고 했는데 이 시간 동안 안 움직이면 부딪힌 것으로 본다
    'timeout': 0.7,
    'corner_dist': 4.5,     # 앞 도로가 이만큼 안 남으면 모서리 대비 감속 [m]
    'corner_close': 3.0,    # 이보다 가까우면 차선 대신 도로가 이어지는 쪽으로 크게 꺾는다 [m]
    'junction_stop': 2.2,   # 정지선이 이 거리 + 제동거리 안이면 멈춘다 [m]
    'stop_before': 1.7,     # 교차로 중심 이만큼 앞에서 선다 [m]
    'turn_start': 0.8,      # 교차로 중심까지 이만큼 남으면 꺾기 시작 [m] (회전 반경 약 0.8m)
    'cross_exit': 1.4,      # 직진 통과: 교차로 중심을 이만큼 지나면 차선 주행으로 [m]
    'lateral_gain': 0.8,    # 교차로 안에서 도로 중심선으로 붙이는 세기 [rad/m]
    'junction_rearm': 4.0,  # 갈림길 통과 후 이만큼 가기 전에는 정지선을 무시 [m]
}


class Brain:
    """ROS 와 무관한 상태 기계."""

    def __init__(self, params=None):
        self.p = dict(DEFAULTS, **(params or {}))
        self.reset()

    def reset(self):
        self.state, self.since, self.still_since = 'IDLE', 0.0, None
        self.turn_dir, self.last_steer, self.heading_error = 1.0, 0.0, 0.0
        self.choice, self.line_left, self.ignore_left = None, 0.0, 0.0
        self.travel, self.turned, self.prev_pose = 0.0, 0.0, None
        self.branches, self.rejected, self.corner = None, None, False
        self.road_hd = self.target_hd = 0.0
        self.heading_error_val = 0.0
        self.node = self.last_node = self.approach = None

    def go(self, state, now):
        self.state, self.since, self.still_since = state, now, None

    def pursue(self, tx, ty):
        p = self.p
        x = tx + p['camera_x']
        self.heading_error = math.atan2(-ty, x)      # 가야 할 방향 - 내 방향 (왼쪽+)
        steer = math.atan2(2 * p['wheelbase'] * math.sin(self.heading_error), math.hypot(x, ty))
        return max(-p['max_steer'], min(p['max_steer'], steer * p['steer_gain']))

    def track(self, pose):
        """pose=(x, y, heading[deg]). 이번 주기에 간 거리와 돌아간 각도를 누적한다."""
        moved = turned = 0.0
        if pose is not None and self.prev_pose is not None:
            moved = math.hypot(pose[0] - self.prev_pose[0], pose[1] - self.prev_pose[1])
            turned = (pose[2] - self.prev_pose[2] + 180.0) % 360.0 - 180.0
        self.prev_pose = pose
        self.moved = moved
        self.travel += moved
        self.turned += turned
        self.ignore_left = max(0.0, self.ignore_left - moved)

    def cross(self, now):
        """갈림길 통과 시작: 들어온 도로 방향과 나갈 도로 방향(목표 방향)을 정한다."""
        self.go('CROSS', now)
        self.travel, self.turned = 0.0, 0.0
        self.road_hd = tm.heading_of(self.approach)
        self.exit = tm.exit_dir(self.approach, self.choice)
        self.target_hd = tm.heading_of(self.exit)

    def heading_err(self, target):
        """가야 할 방향 - 내 방향 [rad] (왼쪽 +)."""
        here = self.prev_pose[2] if self.prev_pose else 0.0
        return math.radians((target - here + 180.0) % 360.0 - 180.0)

    def steer_to(self, target):
        p = self.p
        self.heading_error_val = self.heading_err(target)
        return max(-p['max_steer'], min(p['max_steer'], p['heading_gain'] * self.heading_error_val))

    def pursue_point(self, tx, ty):
        """월드 좌표 점 (tx, ty) 로 가는 pure pursuit 조향."""
        p = self.p
        x, y, h = self.prev_pose
        ld = math.hypot(tx - x, ty - y)
        alpha = math.atan2(ty - y, tx - x) - math.radians(h)
        alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
        self.heading_error = alpha
        steer = math.atan2(2 * p['wheelbase'] * math.sin(alpha), max(ld, 0.5))
        return max(-p['max_steer'], min(p['max_steer'], steer))

    def follow_road(self, d):
        """교차로 지도 기준 d 방향 도로의 중심선을 따라가는 조향."""
        p = self.p
        x, y, _ = self.prev_pose
        offset = tm.offset_from_road(x, y, self.node[0], self.node[1], d)   # 왼쪽으로 벗어난 거리
        target = tm.heading_of(d) - math.degrees(max(-0.6, min(0.6, p['lateral_gain'] * offset)))
        return self.steer_to(target)

    def cross_command(self, lane, front=10.0):
        """반환 (속도, 조향) 또는 통과가 끝났으면 None."""
        p = self.p
        x, y, _ = self.prev_pose
        along = tm.along_to(x, y, self.node[0], self.node[1], self.approach)   # 교차로 중심까지 남은 거리
        if self.choice == 'STRAIGHT':
            if along < -p['cross_exit']:
                return None
            return p['curve_speed'], self.follow_road(self.approach)
        if along > p['turn_start'] and self.turned == 0.0:
            return p['turn_speed'], self.follow_road(self.approach)       # 꺾기 전까지 도로 중심 따라 직진
        self.turned = 1.0
        if abs(self.heading_err(self.target_hd)) < math.radians(15.0):
            return None                                                   # 목표 방향에 거의 맞춤 -> 도로 주행
        return p['turn_speed'], self.steer_to(self.target_hd)

    def step(self, now, enabled, lane, free, speed, stop_line=-1.0, choice=None, pose=None,
             branches=None):
        """lane=(valid,tx,ty), free=(차선방향,왼,오[,최대곡선]), speed[m/s]. 반환 (목표속도, 조향).

        branches: 갈림길에서 길이 있는 방향 집합 (None 이면 확인 안 함)."""
        p = self.p
        if not enabled:
            self.reset()
            return 0.0, 0.0
        if lane is None or free is None:             # 카메라가 끊기면 정지
            self.go('BRAKE', now)
            return 0.0, 0.0
        if self.state == 'IDLE':
            self.go('DRIVE', now)
        front, left, right = free[:3]
        arc = free[3] if len(free) > 3 else front     # 꺾어서라도 갈 수 있는 거리
        side_l, side_r = (free[5], free[6]) if len(free) > 6 else (0.0, 0.0)
        open_side = 1.0 if side_l >= side_r else -1.0     # 도로가 더 이어지는 쪽 (왼쪽 +)
        side_ok = max(side_l, side_r) > 0.25
        self.track(pose)
        self.rejected = None
        branches = self.branches if self.state == 'WAIT' else branches
        if choice:
            if self.state == 'WAIT' and branches is not None and choice not in branches:
                self.rejected = choice                 # 길이 없는 방향은 받지 않는다
            else:
                self.choice = choice
        elapsed = now - self.since
        brake_at = p['brake_margin'] + speed ** 2 / (2 * p['decel'])

        # 부딪힘 감지: 움직이라고 했는데 속력이 0
        if self.state in ('DRIVE', 'TURN', 'CROSS') and speed < 0.15 and elapsed > 1.0:
            self.still_since = self.still_since or now
            if now - self.still_since > p['stuck_time']:
                self.turn_dir = open_side
                self.go('BACK', now)
        else:
            self.still_since = None

        # 갈림길: 교차로 지도에서 앞에 있는 교차로를 찾는다 (정지선이 없는 교차로도)
        ahead = tm.node_ahead(*pose) if pose is not None else None
        junction = (self.state == 'DRIVE' and ahead is not None and (ahead[0], ahead[1]) != self.last_node
                    and ahead[3] < p['stop_before'] + speed ** 2 / (2 * p['decel']) + 0.3 * speed)
        if junction:
            self.node, self.approach = (ahead[0], ahead[1]), ahead[2]
            self.branches = set(tm.choices(ahead[0], ahead[1], ahead[2]))
            if len(self.branches) == 1:                       # 길이 하나뿐(모서리)이면 서지 않고 돈다
                self.choice = next(iter(self.branches))
                self.cross(now)
            else:
                self.choice = choice if choice in self.branches else None   # 옛 선택은 쓰지 않는다
                self.go('WAIT', now)
        elif self.state == 'WAIT':
            if self.choice and speed < 0.2:
                self.cross(now)
        elif self.state == 'CROSS' and arc < 1.0:
            self.go('BRAKE', now)
        elif self.state == 'DRIVE' and (arc < 1.0 or (arc < brake_at and not side_ok)):
            self.go('BRAKE', now)
        elif self.state == 'BRAKE' and speed < 0.2 and elapsed > 0.3:
            if arc >= p['brake_margin'] + 0.5:
                self.go('DRIVE', now)
            else:
                self.turn_dir = open_side
                self.go('BACK', now)
        elif self.state == 'BACK' and now - self.since > p['back_time']:
            self.go('TURN', now)
        elif self.state == 'TURN':
            if arc < 1.2:
                self.go('BRAKE', now)
            elif now - self.since > p['turn_time'] and (lane[0] or arc > brake_at + 1.0):
                self.go('DRIVE', now)

        if self.state == 'WAIT':
            return 0.0, 0.0
        if self.state == 'CROSS':
            command = self.cross_command(lane, front)
            if command is not None:
                return command
            self.last_node, self.choice, self.last_steer = self.node, None, 0.0
            self.go('DRIVE', now)
        if self.state == 'DRIVE' and pose is not None:
            target = tm.road_target(*pose)
            if target is not None:                    # 격자 구간: 지도 도로 중심선을 따라간다
                self.corner = False
                self.last_steer = self.pursue_point(*target)
                ahead = tm.node_ahead(*pose, max_dist=4.0)
                near_node = ahead is not None and ahead[3] < 2.5
                fast = abs(self.last_steer) < 0.12 and not near_node and arc > brake_at + 1.0
                return (p['speed'] if fast else p['curve_speed']), self.last_steer
        if self.state == 'DRIVE':
            valid, tx, ty = lane
            corner = side_ok and (front < p['corner_close'] or (not valid and front < p['corner_dist']))
            if corner:
                self.corner = True
                self.last_steer = open_side * p['max_steer']
                return p['turn_speed'], self.last_steer
            self.corner = False
            if valid:
                self.last_steer = self.pursue(tx, ty)
            if front < p['corner_dist']:
                return p['turn_speed'], self.last_steer   # 모서리 직전: 미리 감속
            # 차선 방향이 멀리 트여 있고 거의 직진일 때만 빠르게 (커브 앞에서는 미리 감속)
            straight = valid and abs(self.last_steer) < 0.12 and front > brake_at + 2.0
            return (p['speed'] if straight else p['curve_speed']), self.last_steer
        if self.state == 'BRAKE':
            return 0.0, self.last_steer
        if self.state == 'BACK':                     # 후진하며 반대로 꺾으면 머리가 turn_dir 쪽으로 돈다
            return -p['back_speed'], -self.turn_dir * p['max_steer']
        return p['turn_speed'], self.turn_dir * p['max_steer']


class DecisionNode(Node):
    def __init__(self):
        super().__init__('decision_node')
        self.brain = Brain({k: self.declare_parameter(k, v).value for k, v in DEFAULTS.items()})
        self.enabled, self.speed = False, 0.0
        self.pose, self.choice = None, None
        self.data = {}
        self.pub = self.create_publisher(Twist, '/decision/command', 5)
        self.state_pub = self.create_publisher(String, '/decision/state', 5)
        self.branch_pub = self.create_publisher(String, '/decision/branches', 5)   # 갈림길에서 고를 수 있는 방향
        self.create_subscription(Bool, '/decision/enable', self.on_enable, 5)
        self.create_subscription(String, '/decision/choice',
                                 lambda m: setattr(self, 'choice', m.data), 5)
        self.create_subscription(String, '/perception/branches',
                                 lambda m: self.keep('branches', set(m.data.split())), 5)
        self.create_subscription(Float32, '/perception/stop_line',
                                 lambda m: self.keep('stop_line', m.data), 5)
        self.create_subscription(Float32MultiArray, '/perception/lane',
                                 lambda m: self.keep('lane', (m.data[0] > 0.5, m.data[1], m.data[2])), 5)
        self.create_subscription(Float32MultiArray, '/perception/free',
                                 lambda m: self.keep('free', tuple(m.data)), 5)
        self.create_subscription(Float32, '/perception/front_distance',
                                 lambda m: self.keep('lidar', m.data), 5)
        self.create_subscription(String, '/perception/lane_direction',
                                 lambda m: self.keep('direction', m.data), 5)
        self.create_subscription(EgoVehicleStatus, '/Ego_topic', self.on_ego, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)
        self.shown = ''

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def keep(self, key, value):
        self.data[key] = (value, self.now())

    def fresh(self, key):
        value, stamp = self.data.get(key, (None, 0.0))
        return value if self.now() - stamp < self.brain.p['timeout'] else None

    def on_enable(self, m):
        self.enabled = m.data

    def on_ego(self, m):
        self.pose = (m.position.x, m.position.y, m.heading)
        self.speed = math.hypot(m.velocity.x, m.velocity.y)   # MORAI EgoVehicleStatus 속도는 m/s

    def tick(self):
        free, lidar = self.fresh('free'), self.fresh('lidar')
        if free is not None and lidar is not None:
            free = (min(free[0], lidar),) + tuple(free[1:3]) + (min(free[3], lidar),) + tuple(free[4:])
        stop_line = self.fresh('stop_line')
        speed, steer = self.brain.step(
            self.now(), self.enabled, self.fresh('lane'), free, self.speed,
            -1.0 if stop_line is None else stop_line, self.choice, self.pose, self.fresh('branches'))
        self.choice = None
        keys = {'LEFT': 'A(왼쪽)', 'STRAIGHT': 'W(직진)', 'RIGHT': 'D(오른쪽)'}
        if self.brain.state == 'WAIT' and self.shown.split(' ')[0] != 'WAIT':
            open_ = self.brain.branches
            self.get_logger().info('갈림길입니다. ' + ' / '.join(
                keys[k] for k in keys if open_ is None or k in open_) + ' 를 누르세요.')
        if self.brain.rejected:
            self.get_logger().warn(f'{keys[self.brain.rejected]} 방향은 길이 없습니다. 다른 방향을 고르세요.')
        out = Twist()
        out.linear.x, out.angular.z = float(speed), float(steer)
        self.pub.publish(out)
        state = 'CORNER' if self.brain.state == 'DRIVE' and self.brain.corner else self.brain.state
        self.state_pub.publish(String(data=state))
        self.branch_pub.publish(String(data=' '.join(sorted(self.brain.branches or [])) if state == 'WAIT' else ''))
        text = f"{state} {self.fresh('direction') or ''}"
        if text != self.shown:
            self.get_logger().info(
                f'상태: {text} | 방향차 {math.degrees(self.brain.heading_error):+.0f}° | '
                f'앞 {free[0] if free else -1:.1f}m | {self.speed * 3.6:.0f}km/h')
            self.shown = text


def main():
    rclpy.init()
    try:
        rclpy.spin(DecisionNode())
    except KeyboardInterrupt:
        pass

#!/usr/bin/env python3
"""라이다 기반 반응형 장애물(벽) 회피.

콘이 없는 맵에서 차가 벽에 박지 않고 저속으로 돌아다니게 하는 단순한 'follow the gap' 방식이다.
  - 입력 : /lidar/points (PointCloud2, base_link 좌표: x 앞, y 왼쪽, z 위)
  - 출력 : /cmd_vel (geometry_msgs/Twist, linear.x [m/s], angular.z [rad/s], 왼쪽 회전이 +)

동작
  1. 지면보다 위(z_min..z_max)에 있는 점만 장애물로 본다.
  2. 전방 -fov/2 ~ +fov/2 를 bin 으로 나눠 각 방향의 가장 가까운 장애물 거리(여유 거리)를 구한다.
  3. 차체 폭(+여유)을 고려해 각 방향으로 직진했을 때 부딪히지 않는 거리를 구하고,
     여유가 크고 정면에 가까운 방향을 고른다. 그 방향으로 가는 조향각을 pure pursuit 식으로 계산한다.
  4. 정면 여유가 줄어들면 속도를 줄이고, stop_distance 보다 가까우면 정지한다.

주의: 시뮬레이션 전용 데모이며 안전 장치가 아니다. 후진은 하지 않는다.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2


class AvoidParams:
    def __init__(self, **kw):
        self.max_speed = 1.5          # [m/s] 직진 속도 상한
        self.min_speed = 0.4          # [m/s] 회피 중 최저 속도 (조향해서 빠져나오기 위해)
        self.slow_distance = 4.0      # [m] 정면 여유가 이보다 작으면 감속 시작
        self.stop_distance = 0.8      # [m] 정면 여유가 이보다 작으면 정지
        self.look_ahead = 6.0         # [m] 이 거리까지만 장애물을 본다
        self.half_width = 0.33        # [m] 차체 반폭 (ERP42 약 0.65m)
        self.margin = 0.30            # [m] 좌우 안전 여유
        self.fov_deg = 180.0          # 탐색 시야각
        self.bin_deg = 5.0
        self.z_min = 0.05             # [m] base_link 기준 (지면은 -0.11)
        self.z_max = 1.50
        self.wheelbase = 1.04
        self.max_steer = 0.40         # [rad]
        self.straight_bias = 0.35     # 정면 선호 정도 (클수록 덜 꺾음)
        self.__dict__.update(kw)


def compute_command(points_xyz, p: AvoidParams):
    """points_xyz: (N,3) base_link 좌표. 반환: (speed [m/s], steer [rad], debug dict)"""
    pts = np.asarray(points_xyz, dtype=np.float32).reshape(-1, 3)
    # 장애물 후보: 지면 위, 앞쪽, 탐색 거리 안
    m = (pts[:, 2] > p.z_min) & (pts[:, 2] < p.z_max) & (pts[:, 0] > 0.1)
    pts = pts[m]
    rng = np.hypot(pts[:, 0], pts[:, 1])
    pts, rng = pts[rng < p.look_ahead], rng[rng < p.look_ahead]

    bins = np.deg2rad(np.arange(-p.fov_deg / 2, p.fov_deg / 2 + 1e-6, p.bin_deg))
    clearance = np.full(len(bins), p.look_ahead, dtype=np.float32)
    if len(pts):
        x, y = pts[:, 0], pts[:, 1]
        safe = p.half_width + p.margin
        for i, th in enumerate(bins):
            # 방향 th 로 직진했을 때 차체 폭 안에 들어오는 점 -> 가장 가까운 것까지의 거리
            along = x * math.cos(th) + y * math.sin(th)
            lateral = np.abs(-x * math.sin(th) + y * math.cos(th))
            hit = (along > 0.0) & (lateral < safe)
            if np.any(hit):
                clearance[i] = max(0.0, float(along[hit].min()) - 0.0)

    # 방향 선택: 여유가 크고 정면에 가까울수록 좋게 (인접 bin 을 섞어 날카로운 한 점에 휘둘리지 않게 평활화)
    k = np.ones(3) / 3.0
    smooth = np.convolve(np.pad(clearance, 1, mode='edge'), k, mode='valid')
    score = smooth - p.straight_bias * p.look_ahead * (np.abs(bins) / (math.pi / 2))
    best = int(np.argmax(score))
    target = float(bins[best])

    front = float(clearance[np.argmin(np.abs(bins))])          # 정면 방향 여유
    front_min = float(np.min(clearance[np.abs(bins) < math.radians(20)]))  # 정면 ±20° 최소 여유

    # 조향: 목표 방향각 alpha 로 가는 pure pursuit
    lookahead = max(1.5, min(p.look_ahead, float(smooth[best])))
    steer = math.atan2(2.0 * p.wheelbase * math.sin(target), lookahead)
    steer = max(-p.max_steer, min(p.max_steer, steer))

    # 속도: 정면 여유에 따라 감속/정지
    if front_min <= p.stop_distance:
        speed = 0.0
    elif front_min >= p.slow_distance:
        speed = p.max_speed
    else:
        t = (front_min - p.stop_distance) / (p.slow_distance - p.stop_distance)
        speed = p.min_speed + t * (p.max_speed - p.min_speed)
    return speed, steer, {'front': front, 'front_min': front_min,
                          'target_deg': math.degrees(target), 'n_obstacle_pts': int(len(pts))}


class WallAvoidNode(Node):
    def __init__(self):
        super().__init__('wall_avoid')
        defaults = AvoidParams()
        self.declare_parameter('cloud_topic', '/lidar/points')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('rate_hz', 15.0)
        self.declare_parameter('enabled', True)
        self.declare_parameter('cloud_timeout', 0.5)  # [s] 점군이 끊기면 정지
        for k, v in defaults.__dict__.items():
            self.declare_parameter(k, v)
        self.p = AvoidParams(**{k: self.get_parameter(k).value for k in defaults.__dict__})

        self.points = None
        self.last_cloud = None
        self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value, self._on_cloud, 2)
        self.pub = self.create_publisher(Twist, self.get_parameter('cmd_topic').value, 10)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self._tick)
        self.get_logger().info('wall_avoid 시작: 라이다 점군이 들어오면 저속으로 전진하며 벽을 피합니다.')

    def _on_cloud(self, msg):
        from sensor_msgs_py import point_cloud2
        a = point_cloud2.read_points(msg, field_names=['x', 'y', 'z'], skip_nans=True)
        self.points = np.column_stack([a['x'], a['y'], a['z']]).astype(np.float32)
        self.last_cloud = self.get_clock().now()

    def _tick(self):
        out = Twist()
        timeout = float(self.get_parameter('cloud_timeout').value)
        fresh = self.last_cloud is not None and \
            (self.get_clock().now() - self.last_cloud).nanoseconds * 1e-9 < timeout
        if bool(self.get_parameter('enabled').value) and fresh:
            speed, steer, dbg = compute_command(self.points, self.p)
            out.linear.x = float(speed)
            out.angular.z = float(speed * math.tan(steer) / self.p.wheelbase)
            self.get_logger().info(
                f'v={speed:.2f} m/s steer={math.degrees(steer):+.1f}deg '
                f'정면여유={dbg["front_min"]:.1f}m 목표방향={dbg["target_deg"]:+.0f}deg',
                throttle_duration_sec=1.0)
        else:
            self.get_logger().warn('점군 없음/비활성: 정지 명령 발행', throttle_duration_sec=5.0)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = WallAvoidNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())  # 종료 시 정지
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

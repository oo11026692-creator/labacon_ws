#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path, Odometry
import math
import numpy as np
from scipy.spatial import KDTree
from rclpy.qos import qos_profile_sensor_data
from typing import Optional

def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v

class ControllerNode(Node):
    def __init__(self):
        super().__init__('controller_node')

        self.declare_parameter('stanley_k_base', 0.6)
        self.declare_parameter('stanley_k_speed_factor', 0.1)
        self.declare_parameter('stanley_k_cte', 1.0)
        self.declare_parameter('max_steer_angle_deg', 28.0)

        self.declare_parameter('v_max', 3.0/3.6)
        self.declare_parameter('v_min', 0.0/3.6)

        self.declare_parameter('ay_max', 2.5)
        self.declare_parameter('ax_max', 1.8)
        self.declare_parameter('ax_min', -2.2)
        self.declare_parameter('kappa_eps', 1e-3)

        self.declare_parameter('preview_distance', 3.0)  # 원래 1.5 → 3.0
        self.declare_parameter('speed_lpf_alpha', 0.35)

        self.declare_parameter('pid_kp', 1.1)
        self.declare_parameter('pid_ki', 0.05)
        self.declare_parameter('pid_kd', 0.0)
        self.declare_parameter('pid_i_limit', 3.0)

        self.declare_parameter('start_speed_threshold', 0.25)
        self.declare_parameter('odom_timeout', 0.5)

        self.declare_parameter('a_max_up', 1.6)
        self.declare_parameter('a_max_down', 1.8)
        self.declare_parameter('v_start_cap', 1.0)
        self.declare_parameter('steer_engage_deg', 20.5)

        self.k_base = float(self.get_parameter('stanley_k_base').value)
        self.k_speed_factor = float(self.get_parameter('stanley_k_speed_factor').value)
        self.k_cte = float(self.get_parameter('stanley_k_cte').value)
        self.max_steer_rad = math.radians(float(self.get_parameter('max_steer_angle_deg').value))

        self.v_max = float(self.get_parameter('v_max').value)
        self.v_min = float(self.get_parameter('v_min').value)
        self.ay_max = float(self.get_parameter('ay_max').value)
        self.ax_max = float(self.get_parameter('ax_max').value)
        self.ax_min = float(self.get_parameter('ax_min').value)
        self.kappa_eps = float(self.get_parameter('kappa_eps').value)

        self.preview_dist = float(self.get_parameter('preview_distance').value)
        self.speed_alpha = float(self.get_parameter('speed_lpf_alpha').value)

        self.vKp = float(self.get_parameter('pid_kp').value)
        self.vKi = float(self.get_parameter('pid_ki').value)
        self.vKd = float(self.get_parameter('pid_kd').value)
        self.vIlim = float(self.get_parameter('pid_i_limit').value)

        self.start_speed_threshold = float(self.get_parameter('start_speed_threshold').value)
        self.odom_timeout = float(self.get_parameter('odom_timeout').value)

        self.a_max_up = float(self.get_parameter('a_max_up').value)
        self.a_max_down = float(self.get_parameter('a_max_down').value)
        self.v_start_cap = float(self.get_parameter('v_start_cap').value)
        self.steer_engage_deg = float(self.get_parameter('steer_engage_deg').value)

        self.path_sub = self.create_subscription(Path, '/global_path', self.path_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odometry/filtered', self.odom_callback, qos_profile_sensor_data)
        self.cmd_pub  = self.create_publisher(Twist, '/cmd_vel', 10)

        self.waypoints_x, self.waypoints_y, self.waypoints_yaw = [], [], []
        self.path_s = []
        self.kappa = []
        self.v_profile = np.array([], dtype=float)
        self.kdt: Optional[KDTree] = None
        self.path_frame = 'unknown'

        self.x = 0.0; self.y = 0.0; self.yaw = 0.0
        self.v = 0.0
        self.last_odom_time = self.get_clock().now()

        self.vel_i = 0.0
        self.vel_prev_err = 0.0
        self.v_target_lpf = 0.0
        self.prev_v_cmd = 0.0

        self.last_ctrl_time = self.get_clock().now()
        self.timer = self.create_timer(1.0/50.0, self._on_timer)

        self._zero_reason = ""
        self._last_zero_log = self.get_clock().now()

        self.get_logger().info('Controller Node started (stabilized).')

    def path_callback(self, msg: Path):
        try:
            if not msg.poses:
                self.kdt = None
                self.v_profile = np.array([], dtype=float)
                self._zero_reason = "NO_PATH_POSES"
                return

            self.path_frame = msg.header.frame_id if msg.header.frame_id else 'unknown'
            self.waypoints_x = [p.pose.position.x for p in msg.poses]
            self.waypoints_y = [p.pose.position.y for p in msg.poses]

            self.waypoints_yaw = []
            self.path_s = [0.0]
            for i in range(len(self.waypoints_x) - 1):
                dx = self.waypoints_x[i+1] - self.waypoints_x[i]
                dy = self.waypoints_y[i+1] - self.waypoints_y[i]
                self.waypoints_yaw.append(math.atan2(dy, dx))
                self.path_s.append(self.path_s[-1] + math.hypot(dx, dy))
            if self.waypoints_yaw:
                self.waypoints_yaw.append(self.waypoints_yaw[-1])

            if len(self.waypoints_x) < 2:
                self.kdt = None
                self.v_profile = np.array([], dtype=float)
                self._zero_reason = "PATH_TOO_SHORT"
                return

            pts = np.column_stack([self.waypoints_x, self.waypoints_y])
            self.kdt = KDTree(pts)

            self.kappa = self._compute_curvature_array(pts)
            v_curve = np.sqrt(self.ay_max / (np.maximum(np.abs(self.kappa), self.kappa_eps)))
            v_curve = np.clip(v_curve, self.v_min, self.v_max)
            self.v_profile = self._apply_longitudinal_limits(
                v_curve, np.array(self.path_s), ax_max=self.ax_max, ax_min=self.ax_min
            )
            self.v_target_lpf = float(self.v_profile[0]) if getattr(self.v_profile, 'size', 0) > 0 else 0.0
            self._zero_reason = ""
        except Exception as e:
            self.kdt = None
            self.v_profile = np.array([], dtype=float)
            self._zero_reason = f"PATH_EXCEPTION:{type(e).__name__}"
            self.get_logger().error(f'path_callback exception: {e}')

    def odom_callback(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))
        self.v = msg.twist.twist.linear.x
        self.last_odom_time = self.get_clock().now()

    def _on_timer(self):
        now = self.get_clock().now()
        dt = (now - self.last_ctrl_time).nanoseconds * 1e-9
        if dt <= 0.0:
            dt = 1e-3
        self.last_ctrl_time = now

        if (now - self.last_odom_time).nanoseconds * 1e-9 > self.odom_timeout:
            self._publish_zero("ODOM_TIMEOUT")
            return

        if (self.kdt is None) or (getattr(self.v_profile, 'size', 0) == 0):
            reason = self._zero_reason if self._zero_reason else "NO_KDT_OR_VPROFILE"
            self._publish_zero(reason)
            return

        self.run_controller(dt)

    def run_controller(self, dt: float):
        qx, qy, qyaw = self._get_pose_in_path_frame()

        _, idx = self.kdt.query([qx, qy])
        if idx >= len(self.waypoints_x) - 1:
            self._publish_zero("IDX_AT_PATH_END")
            return

        s_now = self.path_s[idx]
        s_ref = s_now + self.preview_dist
        j = int(np.searchsorted(self.path_s, s_ref, side='right'))
        j = int(clamp(j, 0, len(self.v_profile) - 1))
        v_ref = float(self.v_profile[j])
        self.v_target_lpf = (1.0 - self.speed_alpha) * self.v_target_lpf + self.speed_alpha * v_ref
        v_target = float(clamp(self.v_target_lpf, self.v_min, self.v_max))

        path_yaw = self.waypoints_yaw[idx]
        heading_error = self._wrap(path_yaw - qyaw)

        dx = self.waypoints_x[idx] - qx
        dy = self.waypoints_y[idx] - qy
        cte = -math.sin(qyaw) * dx + math.cos(qyaw) * dy

        adj_k = self.k_base / (abs(self.v) + self.k_speed_factor)
        adj_k = float(clamp(adj_k, 0.1, 2.0))

        steer = heading_error + math.atan2(adj_k * (self.k_cte * cte), (abs(self.v) + 1e-3))
        steer = float(clamp(steer, -self.max_steer_rad, self.max_steer_rad))

        err = v_target - self.v
        self.vel_i = clamp(self.vel_i + err * dt, -self.vIlim, self.vIlim)
        d_err = (err - self.vel_prev_err) / dt if dt > 0.0 else 0.0
        self.vel_prev_err = err
        pid = self.vKp * err + self.vKi * self.vel_i + self.vKd * d_err
        v_cmd_raw = float(clamp(v_target + pid, 0.0, self.v_max))

        dv_up = self.a_max_up * dt
        dv_dn = self.a_max_down * dt
        v_cmd = v_cmd_raw
        if v_cmd_raw > self.prev_v_cmd + dv_up:
            v_cmd = self.prev_v_cmd + dv_up
        elif v_cmd_raw < self.prev_v_cmd - dv_dn:
            v_cmd = self.prev_v_cmd - dv_dn

        self.prev_v_cmd = v_cmd
        self.publish_control(v_cmd, steer)

    def _get_pose_in_path_frame(self):
        if self.path_frame == 'base_link':
            return 0.0, 0.0, 0.0
        return self.x, self.y, self.yaw

    def _compute_curvature_array(self, pts: np.ndarray) -> np.ndarray:
        n = pts.shape[0]
        kappa = np.zeros(n)
        for i in range(1, n - 1):
            p1 = pts[i - 1]; p2 = pts[i]; p3 = pts[i + 1]
            area = 0.5 * abs(p1[0]*(p2[1]-p3[1]) + p2[0]*(p3[1]-p1[1]) + p3[0]*(p1[1]-p2[1]))
            d12 = np.linalg.norm(p1 - p2); d23 = np.linalg.norm(p2 - p3); d31 = np.linalg.norm(p3 - p1)
            if d12 * d23 * d31 > 1e-8:
                kappa[i] = 4.0 * area / (d12 * d23 * d31)
            else:
                kappa[i] = 0.0
        if n >= 2:
            kappa[0] = kappa[1]
            kappa[-1] = kappa[-2]
        return kappa

    def _apply_longitudinal_limits(self, v_curve: np.ndarray, s: np.ndarray, ax_max: float, ax_min: float) -> np.ndarray:
        n = len(v_curve)
        v = np.copy(v_curve)
        for i in range(1, n):
            ds = max(s[i] - s[i - 1], 1e-6)
            v_limit = math.sqrt(max(v[i - 1] ** 2 + 2.0 * ax_max * ds, 0.0))
            v[i] = min(v[i], v_limit, self.v_max)
        for i in range(n - 2, -1, -1):
            ds = max(s[i + 1] - s[i], 1e-6)
            v_limit = math.sqrt(max(v[i + 1] ** 2 + 2.0 * abs(ax_min) * ds, 0.0))
            v[i] = min(v[i], v_limit, self.v_max)
        return np.clip(v, self.v_min, self.v_max)

    def publish_control(self, v: float, w: float):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.cmd_pub.publish(msg)

    def _publish_zero(self, reason: str):
        self.publish_control(0.0, 0.0)
        now = self.get_clock().now()
        if (now - self._last_zero_log).nanoseconds * 1e-9 > 0.5:
            self.get_logger().warn(f'CMD_ZERO due to {reason}')
            self._last_zero_log = now

    @staticmethod
    def _wrap(a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


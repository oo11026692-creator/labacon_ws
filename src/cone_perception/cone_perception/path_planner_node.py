#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import PointStamped, PoseStamped
import numpy as np
from scipy.interpolate import splprep, splev
from scipy.spatial.distance import cdist
import tf2_ros
from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs
import math
from typing import List, Optional

def quaternion_from_euler(ai, aj, ak):
    ai /= 2.0; aj /= 2.0; ak /= 2.0
    ci, si = math.cos(ai), math.sin(ai)
    cj, sj = math.cos(aj), math.sin(aj)
    ck, sk = math.cos(ak), math.sin(ak)
    q = np.empty((4,))
    q[0] = cj*(si*ck) - sj*(ci*sk)
    q[1] = cj*(si*sk) + sj*(ci*ck)
    q[2] = cj*(ci*sk) - sj*(si*sk)
    q[3] = cj*(ci*ck) + sj*(si*sk)
    return q

def arc_length_resample(xy: np.ndarray, num: int) -> np.ndarray:
    if xy.shape[0] < 2:
        return xy
    d = np.sqrt(((np.diff(xy, axis=0))**2).sum(axis=1))
    s = np.concatenate([[0.0], np.cumsum(d)])
    s_new = np.linspace(0.0, s[-1], num=max(2, num))
    x = np.interp(s_new, s, xy[:,0])
    y = np.interp(s_new, s, xy[:,1])
    return np.stack([x, y], axis=1)

def bspline_smooth(xy: np.ndarray, num: int, smooth: float = 0.5) -> np.ndarray:
    if xy.shape[0] < 4:
        return arc_length_resample(xy, num)
    try:
        tck, u = splprep([xy[:,0], xy[:,1]], s=smooth, k=3)
        u_new = np.linspace(u.min(), u.max(), num)
        x_new, y_new = splev(u_new, tck)
        return np.stack([x_new, y_new], axis=1)
    except Exception:
        return arc_length_resample(xy, num)

class RealtimePathPlanner(Node):
    def __init__(self):
        super().__init__('realtime_path_planner_node')
        self.declare_parameter('left_cone_topic', '/cone_3d_positions_left_bl')
        self.declare_parameter('right_cone_topic', '/cone_3d_positions_right_bl')
        self.declare_parameter('planned_path_topic', '/global_path')
        self.declare_parameter('target_frame', 'base_link')
        self.declare_parameter('path_points', 50)
        self.declare_parameter('max_edge_length', 10.0)
        self.declare_parameter('waypoint_order_dist', 3.0)
        self.declare_parameter('spline_smooth', 1.0)
        self.declare_parameter('resample_by_arclength', True)
        self.declare_parameter('planner_frequency', 10.0)
        self.declare_parameter('odometry_topic', '/odometry/filtered')
        self.declare_parameter('prune_forward_distance', 15.0)
        self.declare_parameter('prune_backward_distance', 2.0)
        self.declare_parameter('prune_lateral_distance', 10.0)
        self.declare_parameter('loop_reset_forward_distance', 20.0)
        self.declare_parameter('path_continuity_ratio', 0.5)
        self.declare_parameter('track_width', 2.0)
        self.declare_parameter('pair_require_mutual_nn', True)
        self.declare_parameter('pair_dx_thresh', 1.0)
        self.declare_parameter('pair_enable_min_dist', False)
        self.declare_parameter('pair_min_dist', 0.5)

        left_topic = self.get_parameter('left_cone_topic').value
        right_topic = self.get_parameter('right_cone_topic').value
        self.path_topic = self.get_parameter('planned_path_topic').value
        self.target_frame = self.get_parameter('target_frame').value

        self.num_path_points = int(self.get_parameter('path_points').value)
        self.max_edge_length = float(self.get_parameter('max_edge_length').value)
        self.waypoint_order_dist = float(self.get_parameter('waypoint_order_dist').value)
        self.smooth = float(self.get_parameter('spline_smooth').value)
        self.use_arc_resample = bool(self.get_parameter('resample_by_arclength').value)
        planner_frequency = float(self.get_parameter('planner_frequency').value)
        odom_topic = self.get_parameter('odometry_topic').value

        self.prune_forward_distance = float(self.get_parameter('prune_forward_distance').value)
        self.prune_backward_distance = float(self.get_parameter('prune_backward_distance').value)
        self.prune_lateral_distance = float(self.get_parameter('prune_lateral_distance').value)
        self.loop_reset_forward_distance = float(self.get_parameter('loop_reset_forward_distance').value)
        self.path_continuity_ratio = float(self.get_parameter('path_continuity_ratio').value)
        self.track_width = float(self.get_parameter('track_width').value)
        self.half_width = self.track_width * 0.5

        self.pair_require_mutual_nn = bool(self.get_parameter('pair_require_mutual_nn').value)
        self.pair_dx_thresh = float(self.get_parameter('pair_dx_thresh').value)
        self.pair_enable_min_dist = bool(self.get_parameter('pair_enable_min_dist').value)
        self.pair_min_dist = float(self.get_parameter('pair_min_dist').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.left_cones: List[List[float]] = []
        self.right_cones: List[List[float]] = []
        self.max_keep = 120
        self.last_path: Optional[np.ndarray] = None
        self.current_speed = 0.0

        self.left_sub = self.create_subscription(PointStamped, left_topic, self.left_cb, 20)
        self.right_sub = self.create_subscription(PointStamped, right_topic, self.right_cb, 20)
        self.path_pub = self.create_publisher(Path, self.path_topic, 10)
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.odom_cb, 50)
        self.timer = self.create_timer(1.0 / planner_frequency, self.plan_path)

    def left_cb(self, msg: PointStamped):
        p = self._transform_point(msg)
        if p is not None:
            self._append_and_clip(self.left_cones, p)

    def right_cb(self, msg: PointStamped):
        p = self._transform_point(msg)
        if p is not None:
            self._append_and_clip(self.right_cones, p)

    def _transform_point(self, msg: PointStamped) -> Optional[np.ndarray]:
        try:
            tf = self.tf_buffer.lookup_transform(self.target_frame, msg.header.frame_id, rclpy.time.Time())
            p = tf2_geometry_msgs.do_transform_point(msg, tf)
            return np.array([p.point.x, p.point.y], dtype=float)
        except TransformException:
            return None

    def _append_and_clip(self, lst: List[List[float]], pt: np.ndarray):
        merged = False
        for i, old in enumerate(lst):
            if len(old) < 2:
                continue
            if np.linalg.norm(np.array(old) - pt) < 0.3:
                alpha = 0.7
                lst[i][0] = alpha * old[0] + (1.0 - alpha) * pt[0]
                lst[i][1] = alpha * old[1] + (1.0 - alpha) * pt[1]
                merged = True
                break
        if not merged:
            lst.append(pt.tolist())
        if len(lst) > self.max_keep:
            lst.pop(0)
        self._prune_stale_cones()

    def _prune_stale_cones(self, force: bool = False):
        if not self.left_cones and not self.right_cones:
            return
        def _prune_list(points: List[List[float]], forward_limit: float) -> List[List[float]]:
            pruned: List[List[float]] = []
            for item in points:
                if len(item) < 2:
                    continue
                x, y = float(item[0]), float(item[1])
                if x < -self.prune_backward_distance:
                    continue
                if x > forward_limit:
                    continue
                if abs(y) > self.prune_lateral_distance:
                    continue
                pruned.append([x, y])
            return pruned
        forward_cap = self.prune_forward_distance
        if force:
            forward_cap = min(forward_cap, self.loop_reset_forward_distance)
        self.left_cones = _prune_list(self.left_cones, forward_cap)
        self.right_cones = _prune_list(self.right_cones, forward_cap)

    def odom_cb(self, msg: Odometry):
        self.current_speed = float(msg.twist.twist.linear.x)

    def _calculate_midpoints(self, left_cones: np.ndarray, right_cones: np.ndarray) -> np.ndarray:
        midpoints = []
        if left_cones.shape[0] > 0 and right_cones.shape[0] > 0:
            L, R = left_cones, right_cones
            D = cdist(L, R)
            nn_r = np.argmin(D, axis=1)
            nn_l = np.argmin(D, axis=0)
            for i in range(L.shape[0]):
                j = nn_r[i]
                if self.pair_require_mutual_nn and nn_l[j] != i:
                    continue
                if self.pair_dx_thresh > 0.0 and abs(L[i,0] - R[j,0]) > self.pair_dx_thresh:
                    continue
                dij = D[i, j]
                if self.pair_enable_min_dist and dij < self.pair_min_dist:
                    continue
                if dij < self.max_edge_length:
                    midpoints.append((L[i] + R[j]) * 0.5)
        elif left_cones.shape[0] > 0:
            shift = np.array([0.0, -self.half_width])
            for p in left_cones:
                midpoints.append(p + shift)
        elif right_cones.shape[0] > 0:
            shift = np.array([0.0, +self.half_width])
            for p in right_cones:
                midpoints.append(p + shift)
        if not midpoints:
            return np.empty((0, 2))
        mp = np.unique(np.array(midpoints), axis=0)
        if self.current_speed >= -0.1:
            mp = mp[mp[:,0] > -0.5]
        else:
            mp = mp[mp[:,0] < 0.5]
        mp = mp[np.abs(mp[:,1]) < self.prune_lateral_distance]
        if self.last_path is not None and self.last_path.shape[0] > 0:
            ref = self.last_path[-1]
            keep = []
            for p in mp:
                if np.linalg.norm(p - ref) < 8.0:
                    keep.append(p)
            if len(keep) > 0:
                mp = np.array(keep)
        return mp

    def _order_waypoints(self, waypoints: np.ndarray) -> np.ndarray:
        if waypoints.shape[0] == 0:
            return np.empty((0, 2))
        ordered = []
        remaining = list(waypoints)
        current_pos = np.array([0.0, 0.0])
        current_dir = np.array([1.0, 0.0]) if self.current_speed >= -0.1 else np.array([-1.0, 0.0])
        while remaining:
            best_idx = -1
            best_dist = None
            for idx, pt in enumerate(remaining):
                vec = pt - current_pos
                dist = np.linalg.norm(vec)
                if dist < 1e-6:
                    continue
                heading_cos = np.dot(vec, current_dir) / (np.linalg.norm(vec) * np.linalg.norm(current_dir))
                if heading_cos < 0.0 and len(ordered) > 0:
                    continue
                if dist > self.waypoint_order_dist and len(ordered) > 0:
                    continue
                if best_idx == -1 or dist < best_dist:
                    best_idx = idx
                    best_dist = dist
            if best_idx == -1:
                break
            chosen = remaining.pop(best_idx)
            ordered.append(chosen)
            if len(ordered) >= 2:
                current_dir = ordered[-1] - ordered[-2]
                if np.linalg.norm(current_dir) < 1e-6:
                    current_dir = np.array([1.0, 0.0]) if self.current_speed >= -0.1 else np.array([-1.0, 0.0])
            current_pos = chosen
        return np.array(ordered)

    def _forward_monotonic_crop(self, pts: np.ndarray) -> np.ndarray:
        if pts.shape[0] < 2:
            return pts
        if self.current_speed >= -0.1:
            cropped = [pts[0]]
            for i in range(1, pts.shape[0]):
                if pts[i,0] + 0.2 >= cropped[-1][0]:
                    cropped.append(pts[i])
                else:
                    break
            return np.array(cropped)
        else:
            cropped = [pts[0]]
            for i in range(1, pts.shape[0]):
                if pts[i,0] - 0.2 <= cropped[-1][0]:
                    cropped.append(pts[i])
                else:
                    break
            return np.array(cropped)

    def _build_path_msg(self, waypoints: np.ndarray) -> Optional[Path]:
        if waypoints.shape[0] < 1:
            return None
        waypoints = np.vstack((np.array([[0.0, 0.0]]), waypoints))
        waypoints = self._forward_monotonic_crop(waypoints)
        if waypoints.shape[0] < 2:
            return None
        pts = bspline_smooth(waypoints, self.num_path_points, self.smooth)
        if self.use_arc_resample:
            pts = arc_length_resample(pts, self.num_path_points)
        horizon_len = 0.0
        for i in range(len(pts)-1):
            horizon_len += float(np.linalg.norm(pts[i+1] - pts[i]))
        if horizon_len < 5.0 and self.last_path is not None and self.last_path.shape[0] > 1:
            pts = self.last_path.copy()
        else:
            self.last_path = pts.copy()
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.target_frame
        for i in range(len(pts)):
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = float(pts[i,0])
            pose.pose.position.y = float(pts[i,1])
            pose.pose.position.z = 0.0
            if i > 0:
                yaw = math.atan2(pts[i,1]-pts[i-1,1], pts[i,0]-pts[i-1,0])
            else:
                yaw = math.atan2(pts[1,1]-pts[0,1], pts[1,0]-pts[0,0])
            if self.current_speed < -0.1:
                yaw = (yaw + math.pi) % (2*math.pi)
            q = quaternion_from_euler(0, 0, yaw)
            pose.pose.orientation.x = q[0]
            pose.pose.orientation.y = q[1]
            pose.pose.orientation.z = q[2]
            pose.pose.orientation.w = q[3]
            path_msg.poses.append(pose)
        return path_msg

    def plan_path(self):
        self._prune_stale_cones()
        left_np = np.array(self.left_cones, dtype=float)
        right_np = np.array(self.right_cones, dtype=float)
        if left_np.shape[0] == 0 and right_np.shape[0] == 0:
            if self.last_path is not None and self.last_path.shape[0] > 1:
                msg = self._build_path_msg(self.last_path.copy())
                if msg:
                    self.path_pub.publish(msg)
            return
        midpoints = self._calculate_midpoints(left_np, right_np)
        if midpoints.shape[0] == 0:
            if self.last_path is not None and self.last_path.shape[0] > 1:
                msg = self._build_path_msg(self.last_path.copy())
                if msg:
                    self.path_pub.publish(msg)
            return
        centerline = self._order_waypoints(midpoints)
        if centerline.shape[0] < 2:
            if self.last_path is not None and self.last_path.shape[0] > 1:
                msg = self._build_path_msg(self.last_path.copy())
                if msg:
                    self.path_pub.publish(msg)
            return
        if self.last_path is not None and self.last_path.shape[0] > 1:
            keep_idx = int(self.last_path.shape[0] * (1.0 - self.path_continuity_ratio))
            prev_seg = self.last_path[keep_idx:, :]
            last_prev = prev_seg[-1]
            distances_to_new = cdist([last_prev], centerline)
            start_idx_new = int(np.argmin(distances_to_new))
            if self.current_speed >= -0.1:
                if centerline[start_idx_new,0] + 0.1 >= last_prev[0]:
                    centerline = np.vstack([prev_seg, centerline[start_idx_new:, :]])
                else:
                    centerline = prev_seg
            else:
                if centerline[start_idx_new,0] - 0.1 <= last_prev[0]:
                    centerline = np.vstack([prev_seg, centerline[start_idx_new:, :]])
                else:
                    centerline = prev_seg
        msg = self._build_path_msg(centerline)
        if msg:
            self.path_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RealtimePathPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


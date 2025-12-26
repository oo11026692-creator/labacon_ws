#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import yaml
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
)
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray
from geometry_msgs.msg import PointStamped, PoseArray
import message_filters

COLOR_BOX = (0, 255, 255)
COLOR_IN = (0, 0, 255)


class ConeFusionNodeCenter(Node):

    def __init__(self):
        super().__init__('cone_fusion_node_center')

        self.declare_parameter('image_topic', '/camera/center/image_raw')
        self.declare_parameter('detections_topic', '/cone_detections_2d_center')
        self.declare_parameter('cluster_topic', '/cone_lidar_clusters')
        self.declare_parameter('camera_info_topic', '/camera/center/camera_info')
        self.declare_parameter('output_topic', '/cone_3d_positions_center')
        self.declare_parameter('viz_topic', '/cone_fusion_center/viz_image')
        self.declare_parameter('extrinsic_path', '')
        self.declare_parameter('bbox_margin_px', 12.0)
        self.declare_parameter('ground_filter_y_threshold', -0.5)
        self.declare_parameter('publish_viz_image', True)
        self.declare_parameter('target_colors', 'yellow,blue')
        self.declare_parameter('color_threshold', 0.2)
        self.declare_parameter('color_orange_lower', [10, 80, 80])
        self.declare_parameter('color_orange_upper', [25, 255, 255])
        self.declare_parameter('color_yellow_lower', [20, 30, 50])
        self.declare_parameter('color_yellow_upper', [40, 255, 255])
        self.declare_parameter('color_blue_lower', [90, 50, 30])
        self.declare_parameter('color_blue_upper', [140, 255, 255])
        self.declare_parameter('cluster_min_points', 3)
        self.declare_parameter('cluster_focus_count', 3)
        self.declare_parameter('cluster_radius_scale', 0.03)
        self.declare_parameter('cluster_min_radius', 0.03)
        self.declare_parameter('cluster_max_radius', 0.25)
        self.declare_parameter('reprojection_margin_px', 6.0)
        self.declare_parameter('reprojection_margin_ratio', 0.10)

        self.image_topic = self.get_parameter('image_topic').value
        self.detections_topic = self.get_parameter('detections_topic').value
        self.cluster_topic = self.get_parameter('cluster_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.viz_topic = self.get_parameter('viz_topic').value
        self.ext_yaml = self.get_parameter('extrinsic_path').value
        self.margin = float(self.get_parameter('bbox_margin_px').value)
        self.publish_viz = bool(self.get_parameter('publish_viz_image').value)
        self.target_colors = {
            s.strip().lower()
            for s in self.get_parameter('target_colors').value.split(',')
            if s.strip()
        }
        self.color_thresh = float(self.get_parameter('color_threshold').value)
        self.color_ranges = self._assemble_color_ranges()
        self.cluster_min_pts = max(1, int(self.get_parameter('cluster_min_points').value))
        self.cluster_radius_scale = max(0.0, float(self.get_parameter('cluster_radius_scale').value))
        self.cluster_min_radius = max(0.0, float(self.get_parameter('cluster_min_radius').value))
        self.cluster_max_radius = max(
            self.cluster_min_radius, float(self.get_parameter('cluster_max_radius').value)
        )
        self.cluster_focus_cnt = max(1, int(self.get_parameter('cluster_focus_count').value))
        self.reproj_margin = max(0.0, float(self.get_parameter('reprojection_margin_px').value))
        self.reproj_margin_ratio = max(
            0.0, float(self.get_parameter('reprojection_margin_ratio').value)
        )

        self.bridge = CvBridge()
        self.K, self.D = None, None
        self.R_cam_to_optical = np.array(
            [[0., -1., 0.],
             [0., 0., -1.],
             [1., 0., 0.]],
            dtype=np.float32,
        )
        self.R_lidar_to_cam = np.eye(3)
        self.T_lidar_to_cam = np.zeros((3, 1))
        self.T_lidar_to_opt = np.eye(4, dtype=np.float32)
        self.extrinsic_loaded = False
        if self.ext_yaml and os.path.isfile(self.ext_yaml):
            try:
                self.R_lidar_to_cam, self.T_lidar_to_cam = load_extrinsic_yaml(self.ext_yaml)
                self.extrinsic_loaded = True
                T = np.eye(4, dtype=np.float32)
                T[:3, :3] = self.R_lidar_to_cam.astype(np.float32)
                T[:3, 3] = self.T_lidar_to_cam.reshape(3)
                self.T_lidar_to_opt = T
                self.get_logger().info(f'[CENTER] Extrinsic loaded: {self.ext_yaml}')
            except Exception as exc:
                self.get_logger().error(f'[CENTER] Extrinsic load failed: {exc}')

        self.cluster_frame = 'lidar_link'
        self.cluster_stamp = None
        self.cluster_points = np.zeros((0, 3), dtype=np.float32)

        self.create_subscription(CameraInfo, self.camera_info_topic, self._caminfo_cb, 10)

        self.img_sub = message_filters.Subscriber(self, Image, self.image_topic)
        self.det_sub = message_filters.Subscriber(self, Detection2DArray, self.detections_topic)

        self.cluster_sub = self.create_subscription(
            PoseArray,
            self.cluster_topic,
            self._cluster_cb,
            QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=5,
                durability=QoSDurabilityPolicy.VOLATILE,
            ),
        )

        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.img_sub, self.det_sub], queue_size=10, slop=0.05
        )
        self.sync.registerCallback(self._synced_cb)

        self.pub_3d = self.create_publisher(PointStamped, self.output_topic, 10)
        if self.publish_viz:
            qos = QoSProfile(
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.VOLATILE,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.viz_pub = self.create_publisher(Image, self.viz_topic, qos)

        self.get_logger().info('Cone Fusion Node (CENTER) ready.')

    def _assemble_color_ranges(self):
        def clamp(values):
            return [int(max(0, min(255, v))) for v in list(values)[:3]]

        ranges = {}
        for name in ('orange', 'yellow', 'blue'):
            lower_vals = clamp(self.get_parameter(f'color_{name}_lower').value)
            upper_vals = clamp(self.get_parameter(f'color_{name}_upper').value)
            if len(lower_vals) == 3 and len(upper_vals) == 3:
                ranges[name] = {
                    'lower': np.array(lower_vals, dtype=np.uint8),
                    'upper': np.array(upper_vals, dtype=np.uint8),
                }
        return ranges

    def _caminfo_cb(self, msg: CameraInfo):
        try:
            k = list(msg.k) if msg.k is not None else []
            if len(k) == 9 and any(k):
                self.K = np.asarray(k, float).reshape(3, 3)
                self.D = np.asarray(msg.d or [], float).ravel()
                self.get_logger().info('[CENTER] CameraInfo loaded.')
        except Exception as exc:
            self.get_logger().warn(f'[CENTER] CameraInfo parse failed: {exc}')

    def _cluster_cb(self, msg: PoseArray):
        if msg.poses:
            pts = [[pose.position.x, pose.position.y, pose.position.z] for pose in msg.poses]
            self.cluster_points = np.asarray(pts, dtype=np.float32)
        else:
            self.cluster_points = np.zeros((0, 3), dtype=np.float32)
        self.cluster_frame = msg.header.frame_id or 'lidar_link'
        self.cluster_stamp = msg.header.stamp

    def _synced_cb(self, img_msg: Image, det_msg: Detection2DArray):
        self._image_det_cb(img_msg, det_msg)

    def _image_det_cb(self, img_msg: Image, det_msg: Detection2DArray):
        cv_image = self.bridge.imgmsg_to_cv2(img_msg, 'bgr8')
        raw_boxes = self._build_bbox_list(det_msg, self.margin)

        boxes = []
        for x0, y0, x1, y1 in raw_boxes:
            ratio = _color_ratio_bgr_roi(
                cv_image, x0, y0, x1, y1, self.target_colors, self.color_ranges
            )
            self.get_logger().info(
                f'[CENTER] ROI=({x0},{y0},{x1},{y1}) color_ratio={ratio:.3f}'
            )
            if ratio >= self.color_thresh:
                boxes.append((x0, y0, x1, y1))
                if self.publish_viz:
                    cv2.rectangle(cv_image, (x0, y0), (x1, y1), COLOR_BOX, 2)

        if self.K is None or self.cluster_points.shape[0] == 0:
            if self.publish_viz:
                out = self.bridge.cv2_to_imgmsg(cv_image, 'bgr8')
                out.header = img_msg.header
                self.viz_pub.publish(out)
            return

        pts = self.cluster_points.astype(np.float32)
        ones = np.ones((pts.shape[0], 1), dtype=np.float32)
        pts_h = np.hstack((pts, ones))
        pts_opt_h = (self.T_lidar_to_opt @ pts_h.T).T
        pts_opt = pts_opt_h[:, :3]

        front = pts_opt[:, 2] > 0.05
        if not np.any(front):
            if self.publish_viz:
                out = self.bridge.cv2_to_imgmsg(cv_image, 'bgr8')
                out.header = img_msg.header
                self.viz_pub.publish(out)
            return

        pts_opt = pts_opt[front]
        idx_map = np.nonzero(front)[0]

        proj, _ = cv2.projectPoints(
            pts_opt, np.zeros(3), np.zeros(3), self.K, self.D
        )
        proj = proj.reshape(-1, 2)

        used_clusters = set()

        for (x0, y0, x1, y1) in boxes:
            u = proj[:, 0]
            v = proj[:, 1]
            inside = (
                (u >= x0 - self.reproj_margin)
                & (u <= x1 + self.reproj_margin)
                & (v >= y0 - self.reproj_margin)
                & (v <= y1 + self.reproj_margin)
            )
            cand_idx = np.nonzero(inside)[0]
            cand_idx = [i for i in cand_idx if idx_map[i] not in used_clusters]
            if not cand_idx:
                continue

            depths = pts_opt[cand_idx, 2]
            chosen_idx = cand_idx[int(np.argmin(depths))]
            used_clusters.add(idx_map[chosen_idx])

            if self.publish_viz:
                uu, vv = proj[chosen_idx]
                cv2.circle(cv_image, (int(uu), int(vv)), 3, COLOR_IN, -1)

            best_idx = idx_map[chosen_idx]
            best_lidar = pts[best_idx]

            p = PointStamped()
            stamp = self.cluster_stamp if self.cluster_stamp is not None else img_msg.header.stamp
            p.header.stamp = stamp
            p.header.frame_id = self.cluster_frame or 'lidar_link'
            p.point.x, p.point.y, p.point.z = map(float, best_lidar)
            self.pub_3d.publish(p)

        if self.publish_viz:
            out = self.bridge.cv2_to_imgmsg(cv_image, 'bgr8')
            out.header = img_msg.header
            self.viz_pub.publish(out)

    def _build_bbox_list(self, det_msg: Detection2DArray, margin_px: float):
        boxes = []
        for det in det_msg.detections:
            cx = getattr(det.bbox.center, 'x', None)
            cy = getattr(det.bbox.center, 'y', None)
            if cx is None or cy is None:
                cx = det.bbox.center.position.x
                cy = det.bbox.center.position.y
            w = det.bbox.size_x
            h = det.bbox.size_y
            x0 = int(cx - w / 2.0 - margin_px)
            y0 = int(cy - h / 2.0 - margin_px)
            x1 = int(cx + w / 2.0 + margin_px)
            y1 = int(cy + h / 2.0 + margin_px)
            boxes.append((x0, y0, x1, y1))
        return boxes


def load_extrinsic_yaml(path: str):
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    if 'T_lidar_to_camera' in data:
        raw = data['T_lidar_to_camera']
        M = np.array(raw.get('data', raw), float)
        if M.size == 16:
            M = M.reshape(4, 4)
        elif M.size == 12:
            M = np.vstack([M.reshape(3, 4), [0, 0, 0, 1]])
        else:
            raise ValueError('T_lidar_to_camera must be 4x4 or 3x4')
        return M[:3, :3], M[:3, 3].reshape(3, 1)
    if 'R' in data and 'T' in data:
        return np.array(data['R'], float).reshape(3, 3), np.array(data['T'], float).reshape(3, 1)
    if 'rotation' in data and 'translation' in data:
        return np.array(data['rotation'], float).reshape(3, 3), np.array(data['translation'], float).reshape(3, 1)
    raise ValueError('No valid extrinsic keys found.')


def _color_ratio_bgr_roi(img_bgr: np.ndarray, x0: int, y0: int, x1: int, y1: int,
                         targets: set, color_ranges: dict) -> float:
    H, W = img_bgr.shape[:2]
    x0 = max(0, min(W - 1, x0))
    x1 = max(0, min(W - 1, x1))
    y0 = max(0, min(H - 1, y0))
    y1 = max(0, min(H - 1, y1))
    if x1 <= x0 or y1 <= y0:
        return 0.0
    roi = img_bgr[y0:y1, x0:x1]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    masks = []
    for name in targets:
        bounds = color_ranges.get(name)
        if not bounds:
            continue
        lower = np.array(bounds['lower'], dtype=np.uint8)
        upper = np.array(bounds['upper'], dtype=np.uint8)
        masks.append(cv2.inRange(hsv, lower, upper))
    if not masks:
        return 0.0
    mask = masks[0]
    for m in masks[1:]:
        mask = cv2.bitwise_or(mask, m)
    count = float(cv2.countNonZero(mask))
    total = float(mask.size)
    return count / total if total > 0 else 0.0


def main():
    rclpy.init()
    node = ConeFusionNodeCenter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


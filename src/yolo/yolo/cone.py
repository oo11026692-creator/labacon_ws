#!/usr/bin/env python3

import copy
import os
from typing import Dict, List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from yolo_msg.msg import BoundingBox, BoundingBoxArray

from ultralytics import YOLO
import cv2
import numpy as np
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
import time

CLASS_COLOR = {
    "yellow": (0, 255, 255),
    "blue": (255, 0, 0)
}


def _parse_imgsz(value) -> Tuple[int, int]:
    if value is None:
        return (480, 1920)
    if isinstance(value, (int, float)):
        side = max(int(value), 1)
        return (side, side)
    if isinstance(value, (list, tuple)):
        values = [max(int(v), 1) for v in value]
        if len(values) == 0:
            return (480, 1920)
        if len(values) == 1:
            side = values[0]
            return (side, side)
        return values[0], values[1]
    return (480, 1920)


class YoloSegNode(Node):
    def __init__(self):
        super().__init__('yolo_seg_node')
        self.bridge = CvBridge()

        # 공통 파라미터
        self.declare_parameter('image_topic', 'image_raw')
        self.declare_parameter('target_color', 'yellow')
        self.declare_parameter('detection_output_topic', 'bounding_box')
        self.declare_parameter('imgsz', [480, 1920])
        self.declare_parameter('confidence_threshold', 0.25)
        self.declare_parameter('multi_camera_mode', False)
        self.declare_parameter('center_roi_margin_px', 40.0)

        # 멀티 카메라용 파라미터
        self.declare_parameter('left_image_topic', '/camera/left/image_raw')
        self.declare_parameter('center_image_topic', '/camera/center/image_raw')
        self.declare_parameter('right_image_topic', '/camera/right/image_raw')
        self.declare_parameter('sync_queue_size', 10)
        self.declare_parameter('approx_sync_slop', 0.05)
        self.declare_parameter('detection_output_topic_left', '/cone_detections_2d_left')
        self.declare_parameter('detection_output_topic_center', '/cone_detections_2d_center')
        self.declare_parameter('detection_output_topic_right', '/cone_detections_2d_right')
        self.declare_parameter('publish_combined_detection', False)
        self.declare_parameter('combined_detection_output_topic', 'bounding_box')
        self.declare_parameter('frame_id_left', 'camera_left_optical')
        self.declare_parameter('frame_id_center', 'camera_center_optical')
        self.declare_parameter('frame_id_right', 'camera_right_optical')

        # 파라미터 로드
        self.target_color = str(self.get_parameter('target_color').value).lower()
        self.conf_threshold = float(self.get_parameter('confidence_threshold').value)
        imgsz_param = self.get_parameter('imgsz').value
        self.imgsz = _parse_imgsz(imgsz_param)
        self.multi_camera_mode = bool(self.get_parameter('multi_camera_mode').value)
        self.center_roi_margin_px = float(self.get_parameter('center_roi_margin_px').value)

        # YOLOv8 모델 로드
        package_share_directory = get_package_share_directory('yolo')
        model_path = os.path.join(package_share_directory, 'models', 'best.pt')
        self.model = YOLO(model_path)
        self.labels = self.model.names
        self.get_logger().info(f"Loaded YOLO classes: {self.labels}")

        if self.multi_camera_mode:
            self.camera_class_rules = {
                'left': {
                    'allowed': {'yellow'},
                    'enabled': True,
                },
                'center': {
                    'allowed': {'yellow', 'blue'},
                    'enabled': True,
                },
                'right': {
                    'allowed': {'blue'},
                    'enabled': True,
                },
            }
        else:
            self.camera_class_rules = {}

        # 공통 퍼블리셔
        self.yellow_pub = self.create_publisher(PointStamped, 'yellow_cone', 10)
        self.blue_pub = self.create_publisher(PointStamped, 'blue_cone', 10)
        self.pixel_circle_pub = self.create_publisher(PointStamped, 'pixel_circle', 10)

        cv2.namedWindow("Detections", cv2.WINDOW_NORMAL)

        if self.multi_camera_mode:
            self._setup_multi_camera()
        else:
            self._setup_single_camera()

    # ----------------------- 초기화 ----------------------- #
    def _setup_single_camera(self):
        self.image_topic = str(self.get_parameter('image_topic').value)
        self.detection_output_topic = str(self.get_parameter('detection_output_topic').value)
        self.single_frame_id = 'camera_link'

        self.image_sub = self.create_subscription(Image, self.image_topic, self._single_image_callback, 10)
        self.bbox_pub = self.create_publisher(BoundingBoxArray, self.detection_output_topic, 10)
        self.publish_combined = False
        self.combined_bbox_pub = None

        self.get_logger().info(f"Single camera mode: subscribing to {self.image_topic}")

    def _setup_multi_camera(self):
        self.left_topic = str(self.get_parameter('left_image_topic').value)
        self.center_topic = str(self.get_parameter('center_image_topic').value)
        self.right_topic = str(self.get_parameter('right_image_topic').value)

        queue_size = int(self.get_parameter('sync_queue_size').value)
        slop = float(self.get_parameter('approx_sync_slop').value)

        left_pub_topic = str(self.get_parameter('detection_output_topic_left').value)
        center_pub_topic = str(self.get_parameter('detection_output_topic_center').value)
        right_pub_topic = str(self.get_parameter('detection_output_topic_right').value)

        self.frame_ids = {
            'left': str(self.get_parameter('frame_id_left').value),
            'center': str(self.get_parameter('frame_id_center').value),
            'right': str(self.get_parameter('frame_id_right').value),
        }

        self.camera_publishers = {
            'left': self.create_publisher(BoundingBoxArray, left_pub_topic, 10),
            'center': self.create_publisher(BoundingBoxArray, center_pub_topic, 10),
            'right': self.create_publisher(BoundingBoxArray, right_pub_topic, 10),
        }

        self.publish_combined = bool(self.get_parameter('publish_combined_detection').value)
        if self.publish_combined:
            combined_topic = self.get_parameter('combined_detection_output_topic').get_parameter_value().string_value
            self.combined_bbox_pub = self.create_publisher(BoundingBoxArray, combined_topic, 10)
        else:
            self.combined_bbox_pub = None

        # message_filters는 멤버 변수로 잡아둬야 GC되지 않음
        self.left_sub = Subscriber(self, Image, self.left_topic)
        self.center_sub = Subscriber(self, Image, self.center_topic)
        self.right_sub = Subscriber(self, Image, self.right_topic)

        self.sync = ApproximateTimeSynchronizer(
            [self.left_sub, self.center_sub, self.right_sub],
            queue_size=queue_size,
            slop=slop
        )
        self.sync.registerCallback(self._multi_image_callback)

        self.get_logger().info(
            "Multi camera mode enabled. Topics: "
            f"left={self.left_topic}, center={self.center_topic}, right={self.right_topic}"
        )

    # ----------------------- 콜백 ----------------------- #
    def _single_image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        segments = [{
            'name': 'single',
            'x_start': 0,
            'x_end': frame.shape[1],
            'scale': 1.0,
            'orig_width': frame.shape[1],
            'orig_height': frame.shape[0],
            'frame_id': self.single_frame_id,
            'active': True,
            'stamp': msg.header.stamp,
            'source_frame_id': msg.header.frame_id,
        }]

        results = self._run_inference(frame)
        self._process_detections(frame, results, segments, publish_combined=False)

    def _multi_image_callback(self, left_msg: Image, center_msg: Image, right_msg: Image):
        left_frame = self.bridge.imgmsg_to_cv2(left_msg, desired_encoding='bgr8')
        center_frame = self.bridge.imgmsg_to_cv2(center_msg, desired_encoding='bgr8')
        right_frame = self.bridge.imgmsg_to_cv2(right_msg, desired_encoding='bgr8')

        composite_frame, segments = self._compose_frames({
            'left': {
                'image': left_frame,
                'stamp': left_msg.header.stamp,
                'frame_id': left_msg.header.frame_id,
            },
            'center': {
                'image': center_frame,
                'stamp': center_msg.header.stamp,
                'frame_id': center_msg.header.frame_id,
            },
            'right': {
                'image': right_frame,
                'stamp': right_msg.header.stamp,
                'frame_id': right_msg.header.frame_id,
            },
        })

        if not getattr(self, '_logged_composite_shape', False):
            self.get_logger().info(f"Composite frame shape: {composite_frame.shape}")
            self._logged_composite_shape = True

        if not getattr(self, '_saved_debug_frame', False):
            debug_path = '/tmp/composite_debug.jpg'
            try:
                cv2.imwrite(debug_path, composite_frame)
                self.get_logger().info(f"Saved composite debug frame to {debug_path}")
            except Exception as exc:
                self.get_logger().warn(f"Failed to save composite debug frame: {exc}")
            self._saved_debug_frame = True

        results = self._run_inference(composite_frame)
        self._process_detections(composite_frame, results, segments, publish_combined=self.publish_combined)

    # ----------------------- 내부 유틸리티 ----------------------- #
    def _compose_frames(self, frames: Dict[str, Dict[str, object]]) -> Tuple[np.ndarray, List[Dict[str, float]]]:
        scale = 1.0
        order = ['left', 'center', 'right']
        composite_parts = []
        segments: List[Dict[str, float]] = []
        current_x = 0
        for key in order:
            data = frames[key]
            img = data.get('image') if isinstance(data, dict) else data
            if img is None:
                raise RuntimeError(f"{key} frame is None in multi camera mode.")
            h, w, _ = img.shape
            composite_parts.append(img)
            seg = {
                'name': key,
                'x_start': current_x,
                'x_end': current_x + w,
                'scale': scale,
                'orig_width': data['image'].shape[1],
                'orig_height': data['image'].shape[0],
                'frame_id': self.frame_ids[key],
                'active': True,
                'stamp': data.get('stamp'),
                'source_frame_id': data.get('frame_id'),
            }
            segments.append(seg)
            current_x += w

        self._apply_segment_roi_overrides(segments)

        composite = np.hstack(composite_parts)
        return composite, segments

    def _apply_segment_roi_overrides(self, segments: List[Dict[str, float]]) -> None:
        if not self.multi_camera_mode or len(segments) != 3:
            return

        roi_map = {
            'left': {'x_offset': 0,   'width': 640},
            'center': {'x_offset': 640, 'width': 640},
            'right': {'x_offset': 1280, 'width': 640},
        }

        for seg in segments:
            name = seg['name']
            override = roi_map.get(name)
            if not override:
                seg['active'] = False
                continue
            if name == 'center':
                margin = max(0.0, min(float(override['width']) * 0.5, self.center_roi_margin_px))
                x_start = override['x_offset'] + margin
                x_end = override['x_offset'] + override['width'] - margin
                if x_end <= x_start:
                    x_start = override['x_offset']
                    x_end = override['x_offset'] + override['width']
                seg['x_start'] = x_start
                seg['x_end'] = x_end
            else:
                seg['x_start'] = override['x_offset']
                seg['x_end'] = override['x_offset'] + override['width']

    def _run_inference(self, frame: np.ndarray):
        start = time.perf_counter()
        imgsz = self._resolve_imgsz()
        results = self.model.predict(frame, imgsz=imgsz, conf=self.conf_threshold, verbose=False)[0]
        end = time.perf_counter()
        latency = (end - start) * 1000
        self.get_logger().debug(f"YOLOv8-seg Inference Time: {latency:.2f} ms")
        return results

    def _process_detections(
        self,
        frame: np.ndarray,
        results,
        segments: List[Dict[str, float]],
        publish_combined: bool
    ):
        boxes = results.boxes
        if boxes is None or len(boxes) == 0:
            self.get_logger().warn("No detections.")
            self._publish_empty_arrays(segments, publish_combined)
            self._show_debug_image(frame)
            return

        masks = results.masks.data.cpu().numpy() if results.masks is not None else None
        has_masks = masks is not None

        camera_arrays: Dict[str, BoundingBoxArray] = {}
        for seg in segments:
            if seg['name'] not in camera_arrays:
                array = BoundingBoxArray()
                array.header.stamp = seg.get('stamp') or self.get_clock().now().to_msg()
                array.header.frame_id = seg.get('frame_id', 'camera_link')
                camera_arrays[seg['name']] = array

        combined_array: Optional[BoundingBoxArray] = None
        if publish_combined:
            combined_array = BoundingBoxArray()
            if segments:
                combined_array.header.stamp = segments[0].get('stamp') or self.get_clock().now().to_msg()
            else:
                combined_array.header.stamp = self.get_clock().now().to_msg()
            combined_array.header.frame_id = "camera_map"

        draw_frame = frame.copy()
        self.get_logger().debug(f"Detections: {len(boxes)} boxes, masks={'yes' if has_masks else 'no'}")

        for idx, box in enumerate(boxes):
            if has_masks and idx >= len(masks):
                self.get_logger().warn(f"No mask for box {idx}, skipping.")
                continue

            cls_id = int(box.cls[0].item())
            raw_name = self._resolve_class_name(cls_id).lower()
            if raw_name.find('yellow') != -1:
                class_name = 'yellow'
            elif raw_name.find('blue') != -1:
                class_name = 'blue'
            else:
                class_name = raw_name
            conf = float(box.conf[0].item())
            if conf < self.conf_threshold:
                continue

            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
            x_center = (x1 + x2) * 0.5
            segment = self._find_segment(x_center, segments)
            if segment is None:
                continue

            if self.multi_camera_mode:
                rules = self.camera_class_rules.get(segment['name'])
                if rules:
                    if not rules.get('enabled', True):
                        continue
                    allowed = rules.get('allowed')
                    if allowed is not None and class_name not in allowed:
                        continue

            scale = segment['scale']
            x_offset = segment['x_start']
            y_offset = 0  # 세그먼트 간 y offset은 없음

            width = max(x2 - x1, 1.0)
            height = max(y2 - y1, 1.0)

            if has_masks:
                mask = masks[idx]
                mask_resized = cv2.resize(mask, (int(width), int(height)))
                cx_mask, cy_mask = self.get_mask_center(mask_resized, idx)
                cx_local = cx_mask
                cy_local = cy_mask
            else:
                cx_local = width * 0.5
                cy_local = height * 0.5

            cx_inf = x1 + cx_local
            cy_inf = y1 + cy_local

            inv_scale = 1.0 / scale

            x1_orig = float(np.clip((x1 - x_offset) * inv_scale, 0.0, segment['orig_width'] - 1))
            y1_orig = float(np.clip((y1 - y_offset) * inv_scale, 0.0, segment['orig_height'] - 1))
            width_orig = float(max(width * inv_scale, 1.0))
            height_orig = float(max(height * inv_scale, 1.0))
            cx_orig = float(np.clip((cx_inf - x_offset) * inv_scale, 0.0, segment['orig_width'] - 1))
            cy_orig = float(np.clip((cy_inf - y_offset) * inv_scale, 0.0, segment['orig_height'] - 1))

            bbox_msg = BoundingBox()
            bbox_msg.x = int(np.clip(round((x1 - x_offset) * inv_scale), 0, segment['orig_width'] - 1))
            bbox_msg.y = int(np.clip(round((y1 - y_offset) * inv_scale), 0, segment['orig_height'] - 1))
            bbox_msg.width = int(max(round(width * inv_scale), 1))
            bbox_msg.height = int(max(round(height * inv_scale), 1))
            bbox_msg.class_name = class_name
            bbox_msg.confidence = float(conf)
            bbox_msg.center_x = float(cx_orig)
            bbox_msg.center_y = float(cy_orig)
            bbox_msg.pixel_center_x = float(cx_orig)
            bbox_msg.pixel_center_y = float(cy_orig)

            camera_arrays[segment['name']].boxes.append(bbox_msg)
            if combined_array is not None:
                combined_array.boxes.append(copy.deepcopy(bbox_msg))

            # 시각화 (합성 프레임 좌표계 기준)
            color = CLASS_COLOR.get(class_name, (0, 255, 0))
            cv2.rectangle(draw_frame, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
            cv2.putText(draw_frame, f"{class_name}", (int(x1), int(y1) - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
            cv2.circle(draw_frame, (int(cx_inf), int(cy_inf)), 6, color, -1)

            # 중심점 퍼블리시
            self.publish_center_point(class_name, cx_orig, cy_orig, frame_id=segment['frame_id'])

        # 카메라별 배열 퍼블리시 (비어있어도 발행)
        for name, array in camera_arrays.items():
            if self.multi_camera_mode:
                pub = self.camera_publishers.get(name)
                if pub is not None:
                    pub.publish(array)
            else:
                self.bbox_pub.publish(array)

        if publish_combined and self.combined_bbox_pub is not None and combined_array is not None:
            self.combined_bbox_pub.publish(combined_array)

        self._show_debug_image(draw_frame)

    def _publish_empty_arrays(self, segments: List[Dict[str, float]], publish_combined: bool):
        fallback_stamp = self.get_clock().now().to_msg()
        if self.multi_camera_mode:
            published = set()
            for seg in segments:
                name = seg['name']
                if name in published:
                    continue
                published.add(name)
                array = BoundingBoxArray()
                array.header.stamp = seg.get('stamp') or fallback_stamp
                array.header.frame_id = seg.get('frame_id', 'camera_link')
                pub = self.camera_publishers.get(name)
                if pub is not None:
                    pub.publish(array)
        else:
            array = BoundingBoxArray()
            array.header.stamp = segments[0].get('stamp') if segments else fallback_stamp
            array.header.frame_id = self.single_frame_id
            self.bbox_pub.publish(array)

        if publish_combined and self.combined_bbox_pub is not None:
            array = BoundingBoxArray()
            if segments:
                array.header.stamp = segments[0].get('stamp') or fallback_stamp
            else:
                array.header.stamp = fallback_stamp
            array.header.frame_id = "camera_map"
            self.combined_bbox_pub.publish(array)

    def _show_debug_image(self, frame: np.ndarray):
        cv2.imshow("Detections", frame)
        if cv2.waitKey(1) == ord('q'):
            rclpy.shutdown()

    def _resolve_imgsz(self):
        if isinstance(self.imgsz, (list, tuple)) and len(self.imgsz) == 2:
            h, w = self.imgsz
            if h == w:
                return h
            return (h, w)
        if isinstance(self.imgsz, (int, float)):
            return int(self.imgsz)
        return 1920

    def _resolve_class_name(self, cls_id: int) -> str:
        if isinstance(self.labels, dict):
            return self.labels.get(cls_id, str(cls_id))
        if isinstance(self.labels, (list, tuple)):
            if 0 <= cls_id < len(self.labels):
                return str(self.labels[cls_id])
        return str(cls_id)

    def _find_segment(self, x_center: float, segments: List[Dict[str, float]]) -> Optional[Dict[str, float]]:
        for seg in segments:
            if seg['x_start'] <= x_center < seg['x_end'] and seg.get('active', True):
                return seg
        return None

    # ----------------------- 공용 메서드 ----------------------- #
    def get_mask_center(self, mask: np.ndarray, idx: int) -> Tuple[int, int]:
        mask_bin = (mask > 0.5).astype(np.uint8)
        M = cv2.moments(mask_bin)
        if M["m00"] == 0:
            self.get_logger().debug(f"Mask {idx} has zero area.")
            h, w = mask.shape
            return w // 2, h // 2
        cx = int(M["m10"] / M["m00"])
        cy = int(M["m01"] / M["m00"])
        return cx, cy

    def publish_center_point(self, class_name: str, x: int, y: int, frame_id: Optional[str] = None):
        pt = PointStamped()
        pt.header.stamp = self.get_clock().now().to_msg()
        pt.header.frame_id = frame_id if frame_id else "camera_link"
        pt.point.x = float(x)
        pt.point.y = float(y)
        pt.point.z = 0.0

        if class_name == "yellow":
            self.yellow_pub.publish(pt)
        elif class_name == "blue":
            self.blue_pub.publish(pt)

        self.pixel_circle_pub.publish(pt)


def main(args=None):
    rclpy.init(args=args)
    node = YoloSegNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

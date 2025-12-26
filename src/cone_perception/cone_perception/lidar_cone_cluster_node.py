#!/usr/bin/env python3
"""LiDAR-based cone cluster detector.

This node mimics the ACCA workflow: it reads the LiDAR point cloud, performs a
lightweight grid-based clustering, and publishes the cluster centroids as a
geometry_msgs/PoseArray.  The intent is to provide reliable 3D cone candidates
independently of the camera pipeline; the camera fusion nodes will later attach
color labels.
"""

from collections import deque, defaultdict
from dataclasses import dataclass
from typing import Deque, Dict, Iterable, List, Optional, Set, Tuple

import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseArray
from sensor_msgs.msg import PointCloud2
try:
    from sensor_msgs_py import point_cloud2 as pc2
except ImportError as exc:  # pragma: no cover - import guard for clarity
    import sys
    import traceback

    traceback.print_exc()
    print('[lidar_cone_cluster_node] sensor_msgs_py is required. Ensure the package '
          'python3-sensor-msgs is installed and sourced.', file=sys.stderr)
    raise


@dataclass
class GridConfig:
    cell: float
    z_min: float
    z_max: float
    x_min: float
    x_max: float
    y_abs_max: float
    min_points: int


class LidarConeClusterNode(Node):
    """Aggregate LiDAR points into coarse clusters and publish centroids."""

    def __init__(self) -> None:
        super().__init__('lidar_cone_cluster_node')

        self.declare_parameter('pointcloud_topic', '/lidar/points')
        self.declare_parameter('output_topic', '/cone_lidar_clusters')
        self.declare_parameter('cell_size', 0.25)          # metres
        self.declare_parameter('min_cluster_points', 10)
        self.declare_parameter('z_min', -1.0)
        self.declare_parameter('z_max', 1.5)
        self.declare_parameter('x_min', 0.0)
        self.declare_parameter('x_max', 40.0)
        self.declare_parameter('y_abs_max', 8.0)

        self.cfg = GridConfig(
            cell=float(self.get_parameter('cell_size').value),
            min_points=int(self.get_parameter('min_cluster_points').value),
            z_min=float(self.get_parameter('z_min').value),
            z_max=float(self.get_parameter('z_max').value),
            x_min=float(self.get_parameter('x_min').value),
            x_max=float(self.get_parameter('x_max').value),
            y_abs_max=float(self.get_parameter('y_abs_max').value),
        )

        pc_topic = self.get_parameter('pointcloud_topic').value
        out_topic = self.get_parameter('output_topic').value

        self._sub = self.create_subscription(
            PointCloud2,
            pc_topic,
            self._pc_cb,
            10,
        )
        self._pub = self.create_publisher(PoseArray, out_topic, 10)

        self.get_logger().info(
            'LiDAR cone cluster node ready. pointcloud_topic=%s, output_topic=%s, cell=%.2f m, min_points=%d',
            pc_topic,
            out_topic,
            self.cfg.cell,
            self.cfg.min_points,
        )

    # ------------------------------------------------------------------
    def _pc_cb(self, msg: PointCloud2) -> None:
        points = self._extract_points(msg)
        if points.size == 0:
            return

        grid_map = self._build_grid(points)
        clusters = self._cluster_cells(grid_map)
        if not clusters:
            return

        pose_array = PoseArray()
        pose_array.header = msg.header

        for cluster_indices in clusters:
            cluster_pts = points[cluster_indices]
            centroid = cluster_pts.mean(axis=0)
            pose = Pose()
            pose.position.x = float(centroid[0])
            pose.position.y = float(centroid[1])
            pose.position.z = float(centroid[2])
            pose.orientation.w = 1.0
            pose_array.poses.append(pose)

        self._pub.publish(pose_array)

    # ------------------------------------------------------------------
    def _extract_points(self, msg: PointCloud2) -> np.ndarray:
        """Convert PointCloud2 to Nx3 numpy array and apply coarse filtering."""

        cfg = self.cfg
        pts: List[Tuple[float, float, float]] = []
        for x, y, z in pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True):
            if not (np.isfinite(x) and np.isfinite(y) and np.isfinite(z)):
                continue
            if z < cfg.z_min or z > cfg.z_max:
                continue
            if x < cfg.x_min or x > cfg.x_max:
                continue
            if abs(y) > cfg.y_abs_max:
                continue
            pts.append((x, y, z))

        if not pts:
            return np.empty((0, 3), dtype=np.float32)

        return np.asarray(pts, dtype=np.float32)

    # ------------------------------------------------------------------
    def _build_grid(self, points: np.ndarray) -> Dict[Tuple[int, int], List[int]]:
        """Assign points into 2D grid cells (x/y plane)."""

        cell = self.cfg.cell
        ix = np.floor(points[:, 0] / cell).astype(np.int32)
        iy = np.floor(points[:, 1] / cell).astype(np.int32)

        grid: Dict[Tuple[int, int], List[int]] = defaultdict(list)
        for idx, cell_coord in enumerate(zip(ix, iy)):
            grid[cell_coord].append(idx)
        return grid

    # ------------------------------------------------------------------
    def _cluster_cells(self, grid: Dict[Tuple[int, int], List[int]]) -> List[List[int]]:
        """Merge neighbouring grid cells into clusters."""

        if not grid:
            return []

        cfg = self.cfg
        visited: Set[Tuple[int, int]] = set()
        clusters: List[List[int]] = []

        for cell_coord in grid.keys():
            if cell_coord in visited:
                continue

            queue: Deque[Tuple[int, int]] = deque([cell_coord])
            visited.add(cell_coord)
            cluster_indices: List[int] = []

            while queue:
                cx, cy = queue.popleft()
                cluster_indices.extend(grid[(cx, cy)])

                for nx in range(cx - 1, cx + 2):
                    for ny in range(cy - 1, cy + 2):
                        neighbour = (nx, ny)
                        if neighbour in visited or neighbour not in grid:
                            continue
                        visited.add(neighbour)
                        queue.append(neighbour)

            if len(cluster_indices) >= cfg.min_points:
                clusters.append(cluster_indices)

        return clusters


def main(args: Optional[Iterable[str]] = None) -> None:
    rclpy.init(args=args)
    node = LidarConeClusterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except Exception:  # pragma: no cover - log unexpected failures
        import traceback
        traceback.print_exc()
        raise

"""Virtual /head/scan proxy: reprojects a docked rear module's LiDAR (/chest/scan or /abdomen/scan) into HEAD's
laser frame so HEAD can run LoadBox, objects fusion, mission localization, and operator_web without a physical
USB LiDAR on HEAD.

Geometry (REP-103, x forward, y left):
    In a docked train (H-C-A or H-A), each module shares identical LASER_XYZ in its own base_link, so a donor
    module sitting at (dx, dy) in head/base_link (e.g. CHEST at dx = -0.150 m, dy = 0.0 m) observes a world point
    at (x_d, y_d) whose coordinates in head/laser are:

        x_h = x_d + dx
        y_h = y_d + dy

    Returns falling inside the train's own footprint box (including any unpowered C1 sitting on HEAD's roof at
    x_h ≈ 0) are masked out before binning onto the canonical 500-bin [-pi, +pi) layout expected by mascot_mission
    and mascot_skills.

Usage:
    ros2 run mascot_robot head_scan_proxy
    ros2 run mascot_robot head_scan_proxy --ros-args -p source_topics:="['/chest/scan','/abdomen/scan']" \
        -p source_dx:="[-0.15,-0.30]"
"""
import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from mascot_base import robot as R


def reproject_scan(
    ranges,
    angle_min,
    angle_inc,
    dx=-R.DOCK_PITCH,
    dy=0.0,
    n=R.LIDAR_SAMPLES,
    range_min=0.05,
    range_max=12.0,
    mask_x_min=-0.38,
    mask_x_max=0.105,
    mask_y_half=0.115,
    fill_gap_max_m=0.08,
):
    """Transform a donor LaserScan into HEAD's canonical n-bin [-pi, +pi) LaserScan array.

    - Donor sits at (dx, dy) in HEAD's base_link (typically dx = -0.150 for CHEST, -0.300 for ABDOMEN in H-C-A,
      or -0.150 for ABDOMEN in H-A).
    - Points inside [mask_x_min, mask_x_max] x [-mask_y_half, +mask_y_half] in HEAD's frame are discarded so the
      train's own chassis (and HEAD's unpowered LiDAR body if still mounted) never creates ghost obstacles.
    - When multiple rays land in the same output bin, the nearest range wins (conservative for safety).
    - Isolated 1-bin gaps caused by parallax stretching are interpolated only when both neighbours are finite
      and within fill_gap_max_m of each other.
    """
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(len(r), dtype=float)
    valid = np.isfinite(r) & (r >= range_min) & (r <= range_max)

    out = np.full(n, np.inf, dtype=float)
    if not np.any(valid):
        return out

    rv, av = r[valid], a[valid]
    xh = rv * np.cos(av) + float(dx)
    yh = rv * np.sin(av) + float(dy)

    in_self = (xh >= mask_x_min) & (xh <= mask_x_max) & (np.abs(yh) <= mask_y_half)
    keep = ~in_self
    if not np.any(keep):
        return out

    xh, yh = xh[keep], yh[keep]
    rh = np.hypot(xh, yh)
    in_range = (rh >= range_min) & (rh <= range_max)
    if not np.any(in_range):
        return out

    xh, yh, rh = xh[in_range], yh[in_range], rh[in_range]
    ah = np.arctan2(yh, xh)  # [-pi, pi]
    step = 2.0 * math.pi / n
    bins = np.floor((ah + math.pi) / step + 0.5).astype(int) % n
    np.minimum.at(out, bins, rh)

    if fill_gap_max_m > 0.0:
        prev_r = np.roll(out, 1)
        next_r = np.roll(out, -1)
        cand = (~np.isfinite(out)) & np.isfinite(prev_r) & np.isfinite(next_r)
        if np.any(cand):
            idx = np.flatnonzero(cand)
            close = np.abs(prev_r[idx] - next_r[idx]) <= fill_gap_max_m
            fill_idx = idx[close]
            out[fill_idx] = 0.5 * (prev_r[fill_idx] + next_r[fill_idx])

    return out


class HeadScanProxy(Node):
    """Subscribes to rear-module canonical scans (/chest/scan, /abdomen/scan) and publishes /head/scan."""

    def __init__(self):
        super().__init__('head_scan_proxy')
        self.source_topics = list(self.declare_parameter('source_topics', ['/chest/scan', '/abdomen/scan']).value)
        self.source_dx = [float(x) for x in self.declare_parameter('source_dx', [-R.DOCK_PITCH, -R.DOCK_PITCH]).value]
        self.source_dy = [float(x) for x in self.declare_parameter('source_dy', [0.0, 0.0]).value]
        self.output_topic = str(self.declare_parameter('output_topic', '/head/scan').value)
        self.frame_id = str(self.declare_parameter('frame_id', 'head/laser').value)
        self.n = int(self.declare_parameter('samples', R.LIDAR_SAMPLES).value)
        self.stale_s = float(self.declare_parameter('primary_stale_s', 0.6).value)
        self.mask_x_min = float(self.declare_parameter('mask_x_min', -0.38).value)
        self.mask_x_max = float(self.declare_parameter('mask_x_max', 0.105).value)
        self.mask_y_half = float(self.declare_parameter('mask_y_half', 0.115).value)
        self.fill_gap_max_m = float(self.declare_parameter('fill_gap_max_m', 0.08).value)
        self.restamp_local_clock = bool(self.declare_parameter('restamp_local_clock', True).value)

        # Pad dx/dy lists if shorter than source_topics
        while len(self.source_dx) < len(self.source_topics):
            self.source_dx.append(-R.DOCK_PITCH)
        while len(self.source_dy) < len(self.source_topics):
            self.source_dy.append(0.0)

        self.last_rx = [0.0] * len(self.source_topics)
        self.active_idx = None
        self.pub = self.create_publisher(LaserScan, self.output_topic, 5)

        for idx, topic in enumerate(self.source_topics):
            self.create_subscription(
                LaserScan,
                topic,
                lambda m, i=idx: self._on_scan(i, m),
                qos_profile_sensor_data,
            )

        self.get_logger().info(
            f'head_scan_proxy ready: {list(zip(self.source_topics, self.source_dx))} -> {self.output_topic} '
            f'(frame={self.frame_id})'
        )

    def _on_scan(self, idx, m):
        now = time.monotonic()
        self.last_rx[idx] = now

        # Respect priority order: if any higher-priority source (smaller idx) was seen within stale_s, skip lower ones.
        for higher in range(idx):
            if self.last_rx[higher] > 0.0 and (now - self.last_rx[higher]) <= self.stale_s:
                return

        if self.active_idx != idx:
            self.active_idx = idx
            self.get_logger().info(
                f'head_scan_proxy active source: {self.source_topics[idx]} '
                f'(dx={self.source_dx[idx]:+.3f} m, dy={self.source_dy[idx]:+.3f} m)'
            )

        rmin = float(m.range_min) if m.range_min > 0.0 else R.LIDAR_RANGE[0]
        rmax = float(m.range_max) if m.range_max > rmin else R.LIDAR_RANGE[1]
        reproj = reproject_scan(
            m.ranges,
            m.angle_min,
            m.angle_increment,
            dx=self.source_dx[idx],
            dy=self.source_dy[idx],
            n=self.n,
            range_min=rmin,
            range_max=rmax,
            mask_x_min=self.mask_x_min,
            mask_x_max=self.mask_x_max,
            mask_y_half=self.mask_y_half,
            fill_gap_max_m=self.fill_gap_max_m,
        )

        out = LaserScan()
        out.header.stamp = self.get_clock().now().to_msg() if self.restamp_local_clock else m.header.stamp
        out.header.frame_id = self.frame_id
        out.angle_min = -math.pi
        out.angle_max = math.pi - 2.0 * math.pi / self.n
        out.angle_increment = 2.0 * math.pi / self.n
        out.scan_time = m.scan_time
        out.time_increment = m.scan_time / self.n
        out.range_min = rmin
        out.range_max = rmax
        out.ranges = reproj.astype(np.float32).tolist()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = HeadScanProxy()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

"""The C1's scans laid out as the simulator lays them, for the nodes that assume that layout (mascot_mission takes
ranges[k] at -pi + 2 pi k / n from base_link x, counter-clockwise, without reading angle_min or angle_increment).

sllidar_ros2 publishes the C1's angle-compensated bins from angle_min = pi - 359 deg upwards, its device 0 deg at
+180 deg, whichever way the C1 sits on the robot. This node resamples them onto R.LIDAR_SAMPLES bins from -pi, turned
by laser_yaw_deg (the C1's zero against base_link x, set at bring-up: an object straight ahead must read at angle 0 in
/<robot>/scan). Each bin takes the sample nearest its angle, or inf (no return) when the nearest is more than two of
the C1's steps away. The robot driver's own laser_yaw_deg (the laser frame's TF) stays 0: the scan is turned here.

    ros2 run mascot_robot scan_adapter --ros-args -r __ns:=/head -p laser_yaw_deg:=180.0     # scan_raw -> scan
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from mascot_base import robot as R


def canonical(ranges, angle_min, angle_inc, yaw, n=R.LIDAR_SAMPLES, min_range=0.0):
    """A scan's ranges (its own angle_min and angle_increment, either sign, in a laser frame turned yaw rad from
    base_link) on n bins at -pi + 2 pi k / n from base_link x: the nearest sample's range, inf where it is more than
    two steps away or no return (0, nan, inf, or closer than min_range self-mask)."""
    r = np.asarray(ranges, float)
    r = np.where(np.isfinite(r) & (r > max(0.0, float(min_range))), r, np.inf)
    a = np.mod(angle_min + angle_inc * np.arange(len(r)) + yaw + math.pi, 2 * math.pi)   # from -pi, in [0, 2 pi)
    order = np.argsort(a)
    a, r = a[order], r[order]
    a2 = np.concatenate([a[-1:] - 2 * math.pi, a, a[:1] + 2 * math.pi])                  # the ends wrap round
    r2 = np.concatenate([r[-1:], r, r[:1]])
    b = 2 * math.pi / n * np.arange(n)
    i = np.clip(np.searchsorted(a2, b), 1, len(a2) - 1)
    j = np.where(b - a2[i - 1] <= a2[i] - b, i - 1, i)
    return np.where(np.abs(a2[j] - b) <= 2 * abs(angle_inc), r2[j], np.inf)


class ScanAdapter(Node):
    def __init__(self):
        super().__init__('scan_adapter')
        self.yaw = math.radians(self.declare_parameter('laser_yaw_deg', 0.0).value)
        self.n = int(self.declare_parameter('samples', R.LIDAR_SAMPLES).value)
        self.frame = self.declare_parameter('frame_id', '').value
        self.min_range = float(self.declare_parameter('min_range_m', 0.11).value)   # mask <11 cm wire/chassis self-returns
        # Publish RELIABLE (matching sim_bridge.py) so RELIABLE subscribers (objects, mission, load/unload, calibrate)
        # AND BEST_EFFORT subscribers (preflight, RViz) all receive /<robot>/scan. Subscribe scan_raw BEST_EFFORT so
        # sllidar_node works whether it publishes RELIABLE or BEST_EFFORT.
        self.pub = self.create_publisher(LaserScan, 'scan', 5)
        self.create_subscription(LaserScan, 'scan_raw', self._scan, qos_profile_sensor_data)

    def _scan(self, m):
        out = LaserScan()
        out.header.stamp, out.header.frame_id = m.header.stamp, self.frame or m.header.frame_id
        out.angle_min, out.angle_max = -math.pi, math.pi - 2 * math.pi / self.n
        out.angle_increment, out.scan_time = 2 * math.pi / self.n, m.scan_time
        out.time_increment = m.scan_time / self.n        # (taken standing by the mission: no skew to undo)
        out.range_min, out.range_max = max(float(m.range_min), self.min_range), m.range_max
        out.ranges = canonical(m.ranges, m.angle_min, m.angle_increment, self.yaw, self.n, self.min_range).astype(np.float32).tolist()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ScanAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

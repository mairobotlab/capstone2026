"""ROS node: lidar box candidates (mascot_perception.scan) gathered in the odometry frame.

    ros2 run mascot_perception scan_candidates --ros-args -p robot:=head -p "train:=[head,chest,abdomen]"

Subscribes /<robot>/scan and /<robot>/odom; publishes /<robot>/box_candidates (geometry_msgs/PoseArray in
<robot>/odom: the confirmed ones, seen in two scans or more) after every scan. Each candidate is placed with the
odometry pose of the moment its beams were taken: the C1 takes 100 ms to turn once, and a robot turning at 0.5 rad/s
meanwhile would put a box 2 m away 0.1 m off. train: the docked train in a row, head first, whose modules are masked
(robots not docked: just this robot). A docked train turning on the spot slides its wheels sideways, which no encoder
measures: each module's odometry is then off by up to 0.3 m (HEAD and ABDOMEN; 80 mm the middle one). So while docked,
scans taken turning faster than turn_max are not used; one scan sees all around anyway. laser_yaw_deg: the C1's zero
direction, as in the robot config.
"""
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from mascot_base.robot import LASER_XYZ, frame
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from .scan import Tracks, candidates, inside, train_rects


class ScanCandidates(Node):
    def __init__(self, name='scan_candidates', extra=None):
        super().__init__(name)
        P = dict(robot='head', train=['head', 'chest', 'abdomen'], laser_yaw_deg=0.0, max_range=4.0, need=2, turn_max=0.05, **(extra or {}))
        for k, v in P.items():
            self.declare_parameter(k, v)
        self.P = lambda k: self.get_parameter(k).value
        self.robot = self.P('robot')
        self.odom = deque(maxlen=200)
        self.tracks = Tracks(need=int(self.P('need')))
        self.n = 0
        ns = f'/{self.robot}'
        self.create_subscription(Odometry, f'{ns}/odom', self._odom, 50)
        self.create_subscription(LaserScan, f'{ns}/scan', self._scan, 5)
        self.pub = self.create_publisher(PoseArray, f'{ns}/box_candidates', 5)

    def _odom(self, m):
        p = m.pose.pose
        self.odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y,
                          2 * math.atan2(p.orientation.z, p.orientation.w)))

    def pose_at(self, t):
        """Odometry pose at time t, interpolated (held at the ends)."""
        o = np.array(self.odom)
        yaw = np.unwrap(o[:, 3])
        return np.interp(t, o[:, 0], o[:, 1]), np.interp(t, o[:, 0], o[:, 2]), float(np.interp(t, o[:, 0], yaw))

    def scan_points(self, m):
        """The box-sized things in a scan, in the odometry frame, or None (no odometry yet; docked and turning)."""
        if len(self.odom) < 2:
            return None
        t0 = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        t1 = t0 + len(m.ranges) * m.time_increment
        if len(self.P('train')) > 1 and abs(self.pose_at(t1)[2] - self.pose_at(t0)[2]) > self.P('turn_max') * (t1 - t0):
            return None                                                          # docked and turning: odometry unreliable
        rects, pts = train_rects(self.robot, self.P('train')), []
        ly = math.radians(self.P('laser_yaw_deg'))
        for c in candidates(np.array(m.ranges, float), m.angle_min + ly, m.angle_increment, max_range=self.P('max_range')):
            bx, by = c['xy'][0] + LASER_XYZ[0], c['xy'][1] + LASER_XYZ[1]      # laser frame -> base_link (laser_yaw in the angles)
            if inside((bx, by), rects):
                continue                                                         # the docked train itself
            x, y, yaw = self.pose_at(t0 + float(np.mean(c['idx'])) * m.time_increment)
            pts.append((x + math.cos(yaw) * bx - math.sin(yaw) * by, y + math.sin(yaw) * bx + math.cos(yaw) * by))
        return pts

    def _scan(self, m):
        pts = self.scan_points(m)
        if pts is None:
            return
        self.tracks.add(pts, self.n)
        self.tracks.prune(self.n)
        self.n += 1
        out = PoseArray()
        out.header.stamp, out.header.frame_id = m.header.stamp, frame(self.robot, 'odom')
        for t in self.tracks.confirmed():
            p = Pose()
            p.position.x, p.position.y, p.orientation.w = float(t['xy'][0]), float(t['xy'][1]), 1.0
            out.poses.append(p)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ScanCandidates()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

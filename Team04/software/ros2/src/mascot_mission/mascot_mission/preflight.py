"""Before a mission on the real robots (on the laptop, every robot's robot_mission.launch.py up): listens for a few
seconds and says, robot by robot, whether what the mission needs is there, as the simulator would give it:

    scan      ~10 Hz, 500 ranges from -pi (scan_adapter running: sllidar's own layout would misplace every return)
    camera    camera_info ~10 Hz (one per image) with intrinsics (K not zero); not the images themselves: three
              robots' 1280 x 960 rgb8 at 10 Hz (~37 MB/s each) would swamp the hotspot the train agents talk over
    odom/imu  ~50 / ~100 Hz
    ready     the driver's latched /<robot>/ready (gyro bias taken, gate and hook held closed)
    hook      HEAD and CHEST: hook/measured near 0 deg (latched)
    clock     the robot's stamps against this computer's clock: a plan starts at a time every robot must agree on
              (the train agents' lead is 0.5 s), and the mission drops scans it takes for stale
    nodes     the train agents, HEAD's load_box and ABDOMEN's unload actions, and the mission on HEAD (waiting for Start)

    ros2 run mascot_mission preflight                 # exit 0 when everything is there
    ros2 run mascot_mission preflight --ros-args -p members:=[head,abdomen] -p listen_s:=8.0
    ros2 run mascot_mission preflight --ros-args -p require_hook_pot:=false -p no_imu:=chest      # the robots of 12-12
"""
import math
import sys
import time

import numpy as np
import rclpy
from mascot_interfaces.action import LoadBox, Unload
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Imu, JointState, LaserScan
from std_msgs.msg import Bool

MAX_OFFSET_S = 0.1              # a robot's clock this far off this computer's (one way: stamp vs arrival) is not synced


class Preflight(Node):
    def __init__(self):
        super().__init__('preflight')
        self.members = list(self.declare_parameter('members', ['head', 'chest', 'abdomen']).value)
        self.listen_s = float(self.declare_parameter('listen_s', 5.0).value)
        self.sensors_only = bool(self.declare_parameter('sensors_only', False).value)
        self.require_hook_pot = bool(self.declare_parameter('require_hook_pot', True).value)
        self.no_imu = {s.strip() for s in str(self.declare_parameter('no_imu', '').value).split(',') if s.strip()}   # e.g. chest
        self.seen = {}                                # (robot, what): [(arrival, stamp), ...]
        self.last = {}                                  # (robot, what): the last message
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for r in self.members:
            for what, typ, topic, qos in (('scan', LaserScan, 'scan', qos_profile_sensor_data),
                                          ('info', CameraInfo, 'camera/camera_info', qos_profile_sensor_data), ('odom', Odometry, 'odom', 20),
                                          ('imu', Imu, 'imu', qos_profile_sensor_data), ('ready', Bool, 'ready', latched),
                                          ('hook', JointState, 'hook/measured', 10)):
                self.create_subscription(typ, f'/{r}/{topic}', lambda m, r=r, w=what: self._got(r, w, m), qos)

    def _got(self, r, what, m):
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 if hasattr(m, 'header') else None
        self.seen.setdefault((r, what), []).append((time.time(), stamp))
        self.last[(r, what)] = m

    def rate(self, r, what):
        s = self.seen.get((r, what), [])
        return 0.0 if len(s) < 2 else (len(s) - 1) / max(s[-1][0] - s[0][0], 1e-6)

    def offset(self, r):
        """The median (arrival - stamp) over this robot's odometry and IMU: its clock's offset plus the network's delay."""
        d = [a - s for w in ('odom', 'imu') for a, s in self.seen.get((r, w), []) if s]
        return float(np.median(d)) if d else None

    def check(self):
        ok, lines = True, []

        def say(good, text):
            nonlocal ok
            ok &= good
            lines.append(('  ok  ' if good else '  FAIL') + ' ' + text)
        for r in self.members:
            lines.append(f'{r}:')
            sc = self.last.get((r, 'scan'))
            say(sc is not None and self.rate(r, 'scan') > 7 and len(sc.ranges) == 500 and abs(sc.angle_min + math.pi) < 1e-3,
                f'scan {self.rate(r, "scan"):.1f} Hz' + ('' if sc is None else f', {len(sc.ranges)} ranges from {math.degrees(sc.angle_min):.1f} deg'))
            info = self.last.get((r, 'info'))
            say(info is not None and self.rate(r, 'info') > 5 and abs(info.k[0]) > 0,
                f'camera {self.rate(r, "info"):.1f} Hz' + ('' if info is None else
                f', {info.width}x{info.height}, fx {info.k[0]:.0f}' + (' (uncalibrated!)' if abs(info.k[0]) <= 0 else '')))
            if not self.sensors_only:
                say(self.rate(r, 'odom') > 30, f'odom {self.rate(r, "odom"):.1f} Hz')
                if r in self.no_imu:
                    say(True, 'imu none (no_imu: heading from the wheels)')
                else:
                    say(self.rate(r, 'imu') > 60, f'imu {self.rate(r, "imu"):.1f} Hz')
                rd = self.last.get((r, 'ready'))
                say(rd is not None and rd.data, 'ready' if rd is not None and rd.data else 'not ready (driver up? robot still at start-up?)')
                if r in ('head', 'chest') and r != self.members[-1]:
                    if self.require_hook_pot:
                        h = self.last.get((r, 'hook'))
                        say(h is not None and abs(math.degrees(h.position[0])) < 5.0,
                            'hook ' + ('not read' if h is None else f'{math.degrees(h.position[0]):.1f} deg'))
                    else:
                        say(True, 'hook pot skipped (require_hook_pot=false)')
            off = self.offset(r)
            if off is not None or not self.sensors_only:
                say(off is not None and abs(off) < MAX_OFFSET_S, 'clock ' + ('no stamps' if off is None else f'{off * 1000:+.0f} ms against this computer (chrony?)'))
        if self.sensors_only:
            return ok, lines
        names = {n for n, _ in self.get_node_names_and_namespaces()}
        for r in self.members:
            say(f'train_agent_{r}' in names or 'train_agent' in names, f'train_agent_{r}')
        say('mission' in names, 'mission node (on HEAD: robot_mission.launch.py sets:=1)')
        for what, typ, r in (('load_box', LoadBox, self.members[0]), ('unload', Unload, self.members[-1])):
            c = ActionClient(self, typ, f'/{r}/{what}')
            say(c.wait_for_server(timeout_sec=2.0), f'/{r}/{what} action')
        return ok, lines


def main():
    rclpy.init()
    node = Preflight()
    end = time.monotonic() + node.listen_s
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    ok, lines = node.check()
    print('\n'.join(lines))
    print('PREFLIGHT ' + ('OK: start the mission: ros2 topic pub --once /mission/start std_msgs/msg/Empty {}' if ok
                          else 'FAILED: fix the lines marked FAIL first'))
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()

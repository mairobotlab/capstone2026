"""Unload skill: the docked train leaves the boxes in its passage on the floor. Action /<robot>/unload
(mascot_interfaces/Unload), served on the train's rear module (ABDOMEN, its gate at the back).

The boxes lie on the floor inside the passage and move only when a closed gate pushes them: with both gates open the
train runs over them like a tunnel and they stay where they are. So (the user's design, trusted, not sensed: nothing
sees inside the passage):
  1. With gap_m > 0, the rear module's lidar measures what stands straight behind the train (the nearest return within
     tower_aside_m of its axis and tower_reach() of its rear gate: the mission layer brings the train's rear to the
     tower, so that is the tower's face, also when it stands against a wall; v3 MJ: no nearer than tower_window_m short
     of where the goal's tower point, in the mission's map, puts it), and the train runs straight forward or
     back until its rear gate is gap_m from it. With the gates closed the boxes ride along, pushed by a gate. Nothing
     behind: it unloads where it stands and says so.
  2. Both gates open; the train drives forward at speed (0.15 m/s; 0.06 before: 44 of 44 unloaded, nominal and worst,
     no box dragged a millimetre) the passage's length + the longest box + clear_m, so every box, wherever
     it lay in the passage, is left behind, clear of the rear gate's sweep (the gate plate reaches 53 mm behind its
     axle: closed at once, it came down on the box just left, 19 times in 28 in an earlier study).
  3. Both gates close. Unloaded.
The boxes lie where they lay in the passage: between gap_m and gap_m + the passage's length from the tower.
"""
import math
import threading
import time
from collections import deque

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped with tf2)
import tf2_ros
from mascot_base.robot import LASER_XYZ, role
from mascot_base.ros_io import every
from mascot_interfaces.action import Unload
from mascot_interfaces.msg import SkillCode
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64

from .train import run_plan

PASSAGE = {2: 0.2355, 3: 0.3855}     # between the closed gates, two / three robots docked (cargo-passage.json)
LONGEST = {2: 0.215, 3: 0.320}       # the longest box each train carries
REAR_X = -0.075                      # the rear module's back edge (its gate) in its base_link
PARAMS = dict(robot='abdomen', laser_yaw_deg=0.0, clear_m=0.10, speed=0.15, gate_s=0.5, look_s=1.0, tower_reach_m=1.2,
              tower_reach_more_m=0.8, tower_aside_m=0.15, gap_tol_m=0.02, tower_window_m=0.25)
# tower_window_m (v3 MJ, V2_LOG 45): returns nearer than the map's tower face less this are not the tower. MuJoCo 720006
# (two sets, 1.75 m gaps): a chair 0.5-0.6 m behind the gate, the tower 1.9-2.0 m, taken for the tower 4 times in 7: the
# train ran 1.2 m on and laid 3 boxes 3.4-3.5 m from the tower, counted laid. 0.25 m: 3x the worst localisation error
# of that trial (0.078 m); the chair was 1.3 m short.
TOWER_HALF = 0.025                   # the tower's half width (mascot_mission.plan.TOWER_HALF): gap_m is from its face
# gate_s: 1.2 s until 2026-10-15; at 0.5 (the servo turns 90 deg in 0.15 s unloaded) MuJoCo's unloads of twos and threes
# 12/12 (~/mascot_work/scriptopt/gates). On the robots: time the servo under load first.


def tower_reach(gap_m, reach=PARAMS['tower_reach_m'], more=PARAMS['tower_reach_more_m']):
    """How far behind the rear gate Unload looks for the tower (m): tower_reach_m, or gap_m + tower_reach_more_m where
    that is farther. The mission leaves the train with the tower's centre up to gap + its back-up (the passage's slack +
    2 cm: 0.30 m at most) + 0.35 m behind the rear end (plan.backing), so 0.8 m past the gap leaves 0.15 m for where it
    really stopped. The fixed 1.2 m was set at the 0.5 m delivery radius (gaps to 0.4 m: unchanged by this); at the two
    sets' 1.0 m radius (gaps to 0.8 m) it fell short: MuJoCo 2026-11-14, 6 of 16 unloads stood with the tower 1.25 m
    behind, saw nothing, unloaded where they stood and left 7 boxes 1.31-1.44 m from the tower, counted as laid."""
    return max(reach, gap_m + more)


def nearest_behind(r, a, reach, aside, near=0.0):
    """The nearest return straight behind the rear gate in one scan of the rear module's laser (ranges r, m, at angles
    a, rad, the laser's axes as base_link's): within `aside` of the axis and `near`..`reach` of the gate. Its distance
    from the gate (m), or None."""
    r, a = np.asarray(r, float), np.asarray(a, float)
    ok = np.isfinite(r)
    x, y = LASER_XYZ[0] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
    d = REAR_X - x
    d = d[(np.abs(y) < aside) & (d > near) & (d < reach)]
    return float(d.min()) if d.size else None


class UnloadServer(Node):
    def __init__(self):
        super().__init__('unload_server')
        for k, v in PARAMS.items():
            self.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=isinstance(v, (int, float)) and not isinstance(v, bool)))
        self.P = lambda k: self.get_parameter(k).value
        self.robot = self.P('robot')
        self.cg = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.scans = deque(maxlen=30)            # (time, the nearest thing's distance behind the rear gate or None)
        self.reach = self.P('tower_reach_m')     # how far behind the scans look: set from each goal's gap (tower_reach)
        self.near = 0.0                          # and from how near: set from each goal's tower point (tower_window_m)
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.gates, self.pub = {}, {}
        ns = f'/{self.robot}'
        self.create_subscription(LaserScan, f'{ns}/scan', self._scan, 5, callback_group=self.cg)
        self.create_subscription(Odometry, f'{ns}/odom', lambda m: None, 5, callback_group=self.cg)   # the clock's company
        every(self, 0.1, self._send_gates, self.cg)
        ActionServer(self, Unload, f'{ns}/unload', self.execute, callback_group=self.cg)
        self.get_logger().info(f'{ns}/unload ready')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _scan(self, m):
        a = m.angle_min + math.radians(self.P('laser_yaw_deg')) + m.angle_increment * np.arange(len(m.ranges))
        d = nearest_behind(m.ranges, a, self.reach, self.P('tower_aside_m'), self.near)
        with self.lock:
            self.scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, d))

    def _send_gates(self):
        for r, deg in list(self.gates.items()):
            self.publisher(f'/{r}/gate/command').publish(Float64(data=float(deg)))

    def publisher(self, topic):
        if topic not in self.pub:
            self.pub[topic] = self.create_publisher(Float64, topic, 10)
        return self.pub[topic]

    def gate(self, robot, deg):
        self.gates[robot] = deg
        self.publisher(f'/{robot}/gate/command').publish(Float64(data=float(deg)))

    def wait(self, seconds):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            time.sleep(0.02)

    def move(self, run_m, v=None):
        """One run of the train; True when every member did it. Stalled short of the end (the train has not moved
        for a while), what is left is run once more."""
        for k in range(2):
            if abs(run_m) < 0.003:
                return True
            st = run_plan(self, self.members, distance_m=run_m, **({'v_max': v} if v else {}))   # (else the train's own LIMITS)
            if len(st) == len(self.members) and all(s.state == 'done' for s in st.values()):
                return True
            self.why_moved = '; '.join(f'{r}: {s.state} {s.reason}' for r, s in st.items() if s.state != 'done') or 'no answer'
            if k or not st or not all('has not moved' in s.reason for s in st.values() if s.state == 'aborted'):
                return False
            self.get_logger().info(f'the train stalled: {self.why_moved}')
            run_m -= float(np.mean([s.progress for s in st.values()]))
        return False

    def expected_gap(self, p):
        """Where the goal's tower point (the mission's map) puts the tower's face behind the rear gate (m), or None (no
        frame, no transform)."""
        if not p.header.frame_id:
            return None
        q = PointStamped(header=p.header, point=p.point)
        q.header.stamp = rclpy.time.Time().to_msg()                # the latest transform: the tower stands still
        try:
            x = self.tf.transform(q, f'{self.robot}/base_link', timeout=rclpy.duration.Duration(seconds=1.0)).point.x
        except Exception as e:
            self.get_logger().warn(f'tower point not in {self.robot}/base_link: {e}')
            return None
        return REAR_X - x - TOWER_HALF

    def tower_gap(self):
        """Stand still and measure what stands behind: its distance from the rear gate (m, the median over the scans
        of look_s, most of which must see it), or None."""
        self.wait(0.3)
        t0 = self.now()
        self.wait(self.P('look_s'))
        with self.lock:
            scans = [d for t, d in self.scans if t >= t0]
        d = [g for g in scans if g is not None]
        return float(np.median(d)) if len(d) >= max(2, len(scans) // 2 + 1) else None

    def execute(self, goal):
        g = goal.request
        res, fb, log = Unload.Result(), Unload.Feedback(), self.get_logger()
        say = lambda phase: (setattr(fb, 'phase', phase), goal.publish_feedback(fb))
        members = list(g.members)
        why = ('this server unloads the train it ends' if not members or members[-1] != self.robot else
               'the train needs its front gate (head) first' if len(members) < 2 or role(members[0]) != 'head' else '')
        if why:
            res.outcome, res.code = why, SkillCode.REFUSED
            goal.abort()
            return res
        self.members, n = members, min(len(members), 3)
        note = ''
        try:
            if g.gap_m > 0:
                say('position')
                self.reach = tower_reach(g.gap_m, self.P('tower_reach_m'), self.P('tower_reach_more_m'))
                e, w = self.expected_gap(g.tower), self.P('tower_window_m')
                if e is not None:                      # (v3 MJ: not what stands nearer, a chair between: tower_window_m)
                    self.near, self.reach = max(0.0, e - w), max(self.reach, e + w)
                gap = self.tower_gap()                 # (it waits first: only scans taken with this reach count)
                if gap is None:
                    note = ' (nothing seen behind: unloaded where it stood)'
                else:
                    note = f' (the tower {gap * 1000:.0f} mm behind' + (f', the map {e * 1000:.0f})' if e is not None else ')')
                    if abs(gap - g.gap_m) > self.P('gap_tol_m'):
                        if not self.move(g.gap_m - gap):         # back towards it (-) or away (+)
                            res.outcome, res.code = f'the train could not move to the tower: {self.why_moved}', SkillCode.BLOCKED
                            goal.abort()
                            return res
                        note = note[:-1] + f', set to {g.gap_m * 1000:.0f})'
                    log.info(note.strip(' ()'))
            say('open')
            self.gate(members[0], 90.0)
            self.gate(members[-1], 90.0)
            self.wait(self.P('gate_s'))
            say('eject')
            run = PASSAGE[n] + LONGEST[n] + self.P('clear_m')
            if not self.move(run, v=self.P('speed')):
                res.outcome, res.code = f'the train stopped while leaving the boxes: {self.why_moved}', SkillCode.BLOCKED
                goal.abort()
                return res
            say('close')
            self.gate(members[0], 0.0)
            self.gate(members[-1], 0.0)
            self.wait(self.P('gate_s'))
            res.unloaded, res.ejected, res.code = True, int(g.count), SkillCode.OK
            res.outcome = f'unloaded (drove {run * 1000:.0f} mm off the boxes){note}'
            goal.succeed()
            return res
        finally:
            self.near = 0.0
            self.wait(0.5)                                         # the close commands sent a few more times
            self.gates = {}


def main():
    rclpy.init()
    node = UnloadServer()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

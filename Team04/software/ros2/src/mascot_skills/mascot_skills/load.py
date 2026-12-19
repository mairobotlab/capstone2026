"""Load skill: the docked train takes a box into its passage through the front module's gate; a standing box is
tipped over on the way. Action /<robot>/load_box (mascot_interfaces/LoadBox), served on the train's front module.

Before: the docked train (members, head first; the last member, ABDOMEN, carries the other gate) stands facing the
box within about 1 m (the mission layer's navigation). The train moves only by train plans (mascot_skills.train
run_plan: a straight run or a turn on the spot, every member's train_agent at once). It turns about its middle
(turn_x behind the front module), and the front module's own odometry misses that sideways swing (0.3 m after a
three-robot turn), so no move is planned on odometry kept across a turn: after every move the train stands, looks
again, and plans the next move from the camera's fresh view of the box (sightings older than the move are dropped).
  1. Gates: the rear gate closed, the front gate open (90 deg: the open gate's edge meets a standing box 60 mm up,
     and the camera sees past it). With boxes aboard (the goal's aboard_m) the front gate is closed for every run
     backwards and opened again after: a box aboard stays on the floor as the train backs and would leave by the open
     gate.
  2. Look (standing still, look_s): the boxes of that tier's colour (mascot_perception.boxes.detect), each put into
     odometry at its capture, the camera's tilt from the accelerometer; the one near the goal's position.
  3. Line up in front of it, standoff_m from its near end (a lying box: the end nearer the train, along its axis; a
     standing box: straight at it), the moves planned for the train's turning point; look again; within
     max_offset_mm across and max_yaw_deg of its axis, or line up again (align_tries). Only sightings with the box
     wholly in view count (near, a partial view puts it tens of mm off). A correction that would need big turns
     (over max_turns_deg together, or a shift sideways at the standoff) backs up shuffle_back_m first, up to
     `shuffles` times while the box is near (further off it would leave the camera's range): from further back the
     same shift takes smaller turns (a box tipped 0.3 m ahead, lying 36 deg askew: 190 deg of turning on the spot,
     113 deg from 0.35 m further back). A docked train turning far on the spot stalls short of its end on stiff
     gearboxes, and two 90 deg turns to shift 18 mm overshot by 20 mm every time. A move the train's own watch stops
     (stalled, too slow, a member slipping) is looked at and planned again, once.
  4. A standing box is tipped first: the train drives at it at tip_speed until its gate's edge is tip_push_m past the
     box's face, backs off tip_back_m more than it came, and looks: the box now lies, along the push. Only pushed
     within max_face_deg of a face's normal (its faces seen lined up, within 2 deg: the bottom edge on the floor)
     does a box fall straight over (MuJoCo, 144 pushes: within 20 deg, 0.5 deg off the push at most; on a corner it
     falls diagonally, 23-38 deg off, and a box lying at 45 deg does not go into the funnel: driven straight on, two
     of them jammed in its mouth under a gate that could not close); a corner toward the train, or faces unseen, and
     the skill stops REFUSED, the box untouched, its faces in the result: the caller, which has the map, comes along
     a face. It is then lined up with as it lies (3). Still standing (it slid instead: a floor too slippery), it is
     pushed again, up to tip_tries.
     With tip_only the skill stops there (code OK, not loaded): the caller, which has a map, plans the way to the box
     as it lies (next to furniture, the line-up with a box fallen askew had no room, which the caller could not know
     before the box fell).
  5. Drive over it at load_speed (0.12 m/s: 22 of 22 loaded truly, nominal and worst, the drive 40 % shorter than at
     0.06; pushing a standing box at 0.12 instead of tip_speed 0.06 flung a light one out of view and slipped a rear
     module backing off: 2 of 11 failed): its near end's distance + its length + entry_margin_m, so that its near end lies behind
     the gate (the rear gate stops a box that goes further), and close the front gate. Loaded: the skill trusts its
     moves (the user's decision: no sensor tells a box inside the passage from one jammed in its mouth, the camera
     cannot see the gate short of fully open, and a box jammed in the mouth backs up with the train), and the moves are
     proven in simulated trials against the truth.
Nothing sees inside the passage: passage_used_mm is the length of the box just loaded (the caller adds them up).
Every run backwards (a shuffle, backing off a tipped box, between attempts) first asks the rear module's lidar what
stands straight behind (nearest_behind, as Unload does): with less than the run + behind_m there, the run is refused and
the skill ends BLOCKED (backing blind, a shuffle after a tip reached the tower: 2D seed 41). However it ends, the front
gate ends closed: the mission drives on, and a box already aboard slides out of an open front gate as the train backs.
"""
import math
import threading
import time
from collections import deque

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped with tf2)
import tf2_ros
from mascot_base.robot import LASER_XYZ, REST_PITCH_DEG, role
from mascot_base.ros_io import every, rgb_of
from mascot_interfaces.action import LoadBox
from mascot_interfaces.msg import SkillCode
from mascot_perception.boxes import detect_scaled
from mascot_perception.camera import FloorCamera, accel_tilt
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import Float64

from .train import run_plan
from .unload import nearest_behind

LENGTH = {1: 0.110, 2: 0.215, 3: 0.320}
SHUFFLE_T1 = 10.0     # deg: a first turn over this with a run under 0.15 m is a shift sideways, made from further back:
                      # on the spot it swings the train's ends (0.225 m from its middle) round for nothing (a 9 mm run
                      # turned -29.5 and +31.2 deg and swept a table's leg: 2D seed 12; 30 deg before)
CLS = {1: 'tier1', 2: 'tier2', 3: 'tier3'}
FRONT_X = 0.075                      # base_link to the module's front edge
FUNNEL = (20.0, 8.0)                 # mm across, deg twisted: a lying box the passage's mouth takes, with a margin
                                     # (it takes 25 mm, 10 deg: mascot_mission.mission2d TWIST_IN, the funnel test)
PITCH = 0.150                        # docked module pitch
PARAMS = dict(robot='head', mount_rpy_deg=[0.0, 0.0, 0.0], lean_deg=REST_PITCH_DEG, imu_rest_deg=[REST_PITCH_DEG, 0.0],
              camera_hz=4.0, look_s=1.2, near_m=0.35, standoff_m=0.35, max_offset_mm=12.0, max_yaw_deg=6.0, align_tries=5,
              attempts=2, load_speed=0.12, entry_margin_m=0.12, tip_speed=0.06, tip_push_m=0.08, tip_push_aboard_m=0.03,
              tip_back_m=0.25, tip_tries=2,
              gate_s=0.5, shuffle_back_m=0.25, shuffles=2, max_turns_deg=90.0,
              look_range_m=1.2, max_run_m=1.2, behind_m=0.10, ahead_m=0.10, detect_scale=1.0, max_face_deg=15.0)
# gate_s: the gate servo (M5Stack A076-B) turns 90 deg in 0.15 s unloaded; 1.2 s until 2026-10-15. MuJoCo at 0.5: standing
# boxes pushed over face on and loaded, threes 6/6, twos 5/6 (the sixth refused at 16 deg off a face, as at 1.2), 35.8 s
# median (36.5 at 1.2); lying boxes 6/6 (~/mascot_work/scriptopt/gates). On the robots: time the servo under load first.


def nearest_ahead(r, a, reach, aside):
    """The nearest return straight ahead of the front module's front edge in one scan of its laser (ranges r, m, at
    angles a, rad, the laser's axes as base_link's): within `aside` of the axis and `reach` of the edge. Its distance
    from the edge (m), or None (unload.nearest_behind, the other way)."""
    r, a = np.asarray(r, float), np.asarray(a, float)
    ok = np.isfinite(r)
    x, y = LASER_XYZ[0] + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
    d = x - FRONT_X
    d = d[(np.abs(y) < aside) & (d > 0.0) & (d < reach)]
    return float(d.min()) if d.size else None


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def axis_mean(angles):
    """The mean of axis directions (rad, either way along), in [0, pi): the mean of the doubled angles, halved."""
    a = np.asarray(angles, float)
    return math.atan2(np.sin(2 * a).mean(), np.cos(2 * a).mean()) / 2 % math.pi


def plan_to(pose, target_xy, target_h, turn_x):
    """(first turn rad, run m, last turn rad) that take a train at pose (x, y, heading: its front module's base_link)
    to target_xy facing target_h. The train turns about the point turn_x behind that base_link, which a turn does not
    move: so it is that point that is driven to where it must end. A target behind is driven to backwards."""
    x, y, h = pose
    c0 = (x - turn_x * math.cos(h), y - turn_x * math.sin(h))
    c1 = (target_xy[0] - turn_x * math.cos(target_h), target_xy[1] - turn_x * math.sin(target_h))
    dx, dy = c1[0] - c0[0], c1[1] - c0[1]
    run = math.hypot(dx, dy)
    if run < 0.005:
        return wrap(target_h - h), 0.0, 0.0
    t1 = wrap(math.atan2(dy, dx) - h)
    if abs(t1) > math.pi / 2:                                  # behind: back up instead of turning round
        t1, run = wrap(t1 - math.pi), -run
    return t1, run, wrap(target_h - (h + t1))


def entry(center, axis, standing, length, robot_xy, standoff):
    """Where to stand before driving over a box: (base_link x, y, heading, the box's near end x, y). A lying box is
    entered along its axis at the end nearer the robot; a standing one straight from where the robot is (it falls
    away from the train and then lies along its way). standoff: from the robot's front to that near end."""
    cx, cy = center
    if standing or axis is None:
        h = math.atan2(cy - robot_xy[1], cx - robot_xy[0])
        near = (cx - 0.025 * math.cos(h), cy - 0.025 * math.sin(h))           # its near face (50 mm square)
    else:
        u = (math.cos(axis), math.sin(axis))
        ends = [(cx + s * u[0] * length / 2, cy + s * u[1] * length / 2) for s in (1, -1)]
        near = min(ends, key=lambda e: math.dist(e, robot_xy))
        h = math.atan2(cy - near[1], cx - near[0])                               # from that end into the box
    back = standoff + FRONT_X
    return near[0] - back * math.cos(h), near[1] - back * math.sin(h), h, near[0], near[1]


def pick(sightings, near, radius):
    """The sightings of the box near `near` (odometry x, y) out of one look's (time, standing, uncertain, x, y, axis,
    range, whole): those within `radius` of it or, when none are, the group nearest it (after a turn the front
    module's odometry misses the swing, and the box's place with it); the best of them (whole and confirmed, else
    whole, else any). Without `near`: the group round the median."""
    if not sightings:
        return []
    pts = np.array([q[3:5] for q in sightings])
    ref = np.asarray(near, float) if near is not None else np.median(pts, axis=0)
    d = np.linalg.norm(pts - ref, axis=1)
    mine = [q for q, e in zip(sightings, d) if e < radius]
    if not mine:                                                   # the group round the nearest one
        c = pts[int(np.argmin(d))]
        mine = [q for q, p in zip(sightings, pts) if np.linalg.norm(p - c) < radius]
    return [q for q in mine if q[7] and not q[2]] or [q for q in mine if q[7]] or mine


def lined_up(pose, center, axis, standing, near):
    """(mm across, deg off) of the box against the robot's axis at pose: across at the box's near end (a standing
    box: its centre), and the angle between the robot's heading and the box's axis (0 for a standing one)."""
    x, y, h = pose
    px, py = (center if standing or axis is None else near)
    across = -math.sin(h) * (px - x) + math.cos(h) * (py - y)
    off = 0.0 if standing or axis is None else math.degrees(abs(wrap(2 * (axis - h))) / 2)
    return across * 1000, off


def corner_off(face, heading):
    """deg between heading and the nearest normal of a standing box's faces (face: their normal, rad mod pi/2)."""
    return math.degrees(abs(wrap(4 * (face - heading))) / 4)


class LoadServer(Node):
    def __init__(self):
        super().__init__('load_server')
        for k, v in PARAMS.items():
            self.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=isinstance(v, (int, float)) and not isinstance(v, bool)))
        self.P = lambda k: self.get_parameter(k).value
        self.robot = self.P('robot')
        self.cg, self.img_cg = ReentrantCallbackGroup(), MutuallyExclusiveCallbackGroup()
        self.lock = threading.Lock()
        self.K = self.D = None
        self.odom = deque(maxlen=600)            # (time, x, y, yaw): our odometry
        self.acc = deque(maxlen=300)             # (time, ax, ay, az)
        self.seen = []                           # (time, standing, uncertain, x, y, axis or None, range, whole): in odometry
        self.watch, self.t_last = None, -1e9     # the class looked for (None: not looking, no CPU spent)
        self.gates = {}                          # robot -> deg, sent again and again while a goal runs (a hotspot drops some)
        self.behind, self.stood_at = deque(maxlen=50), 0.0   # (time, nearest thing behind the rear gate m or None); when
        self.ahead = deque(maxlen=50)                        # the train last stood still; and ahead of the front edge
        ns = f'/{self.robot}'
        self._img_sub = None                     # subscribed lazily only while a load goal runs (saves ~85% Pi 4 idle CPU)
        self.create_subscription(CameraInfo, f'{ns}/camera/camera_info', self._info, 2, callback_group=self.cg)
        self.create_subscription(Odometry, f'{ns}/odom', self._odom, 20, callback_group=self.cg)
        self.create_subscription(Imu, f'{ns}/imu', self._imu, 50, callback_group=self.cg)
        self.create_subscription(LaserScan, f'/abdomen{self.robot[len(role(self.robot)):]}/scan', self._rear_scan, 5,   # (always last;
                                 callback_group=self.cg)                                                         # its set's: head2 -> abdomen2)
        self.create_subscription(LaserScan, f'{ns}/scan', self._front_scan, 5, callback_group=self.cg)     # (this: first)
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.pub = {}
        every(self, 0.1, self._send_gates, self.cg)
        ActionServer(self, LoadBox, f'{ns}/load_box', self.execute, callback_group=self.cg)
        self.get_logger().info(f'{ns}/load_box ready (camera mount {self.P("mount_rpy_deg")} deg)')

    # ---------------------------------------------------------------- sensing
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _info(self, m):
        self.K, self.D = np.array(m.k, float).reshape(3, 3), np.array(m.d, float)

    def _odom(self, m):
        p = m.pose.pose
        with self.lock:
            self.odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y,
                              2 * math.atan2(p.orientation.z, p.orientation.w)))

    def _imu(self, m):
        with self.lock:
            self.acc.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.linear_acceleration.x,
                             m.linear_acceleration.y, m.linear_acceleration.z))

    def _rear_scan(self, m):
        a = m.angle_min + m.angle_increment * np.arange(len(m.ranges))
        with self.lock:
            self.behind.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, nearest_behind(m.ranges, a, 1.2, 0.15)))

    def _front_scan(self, m):
        a = m.angle_min + m.angle_increment * np.arange(len(m.ranges))
        with self.lock:
            self.ahead.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, nearest_ahead(m.ranges, a, 1.2, 0.15)))

    def room_ahead(self):
        """What stands straight ahead of the front edge (m, within 0.15 m of the axis): as room_behind, with the front
        module's lidar."""
        return self._room(self.ahead)

    def _room(self, q):
        end = self.now() + 0.5
        while True:
            with self.lock:
                d = [g for t, g in q if t >= self.stood_at]
            if len(d) >= 2 or self.now() > end:
                break
            time.sleep(0.02)
        if len(d) < 2:
            return None
        near = [g for g in d if g is not None]
        return float(np.median(near)) if len(near) * 2 > len(d) else math.inf

    def room_behind(self):
        """What stands straight behind the rear gate (m, within 0.15 m of the train's axis): the median of the rear lidar's
        scans begun since the train stood still (two at least: waits up to 0.5 s), inf when most see nothing within
        1.2 m; None without scans."""
        return self._room(self.behind)

    def pose_at(self, t):
        with self.lock:
            if not self.odom:
                return None
            o = min(self.odom, key=lambda q: abs(q[0] - t))
        return o[1:]

    def pose_now(self):
        with self.lock:
            return self.odom[-1][1:] if self.odom else None

    def camera(self, t):
        """The front camera as a floor measuring device at time t: its calibration, and the robot's tilt from the
        accelerometer (the mean of 0.3 s about t) against its reading at rest (imu_rest_deg)."""
        lean, roll = self.P('lean_deg'), 0.0
        with self.lock:
            a = [q[1:] for q in self.acc if abs(q[0] - t) <= 0.15]
        if len(a) >= 5:
            p, r = accel_tilt(*np.mean(a, axis=0))
            rest = self.P('imu_rest_deg')
            if abs(p - rest[0]) < 3.0 and abs(r - rest[1]) < 3.0:
                lean, roll = lean + p - rest[0], r - rest[1]
        return FloorCamera(self.K, self.D, mount_rpy_deg=tuple(self.P('mount_rpy_deg')), lean_deg=lean, roll_deg=roll)

    def _image(self, m):
        cls = self.watch
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if cls is None or self.K is None or t - self.t_last < 1.0 / self.P('camera_hz'):
            return
        o = self.pose_at(t)
        if o is None:
            return
        self.t_last = t
        rgb = rgb_of(m)
        c, s = math.cos(o[2]), math.sin(o[2])
        out = []
        for d in detect_scaled(rgb, self.camera(t), self.P('detect_scale')):
            if d['cls'] != cls:
                continue
            x, y = d['xy']
            ax = (None if d['axis'] is None else (math.atan2(d['axis'][1], d['axis'][0]) + o[2]) % math.pi) \
                if not d['standing'] else (None if d.get('face') is None else (d['face'] + o[2]) % (math.pi / 2))
            out.append((t, bool(d['standing']), bool(d['uncertain']), o[0] + c * x - s * y, o[1] + s * x + c * y, ax,
                        float(d.get('range_m', math.hypot(x, y))), bool(d['whole'])))
        with self.lock:
            self.seen += out

    # ---------------------------------------------------------------- acting
    def publisher(self, topic):
        if topic not in self.pub:
            self.pub[topic] = self.create_publisher(Float64, topic, 10)
        return self.pub[topic]

    def _send_gates(self):
        for r, deg in list(self.gates.items()):
            self.publisher(f'/{r}/gate/command').publish(Float64(data=float(deg)))

    def gate(self, robot, deg):
        self.gates[robot] = deg
        self.publisher(f'/{robot}/gate/command').publish(Float64(data=float(deg)))

    def wait(self, seconds):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            time.sleep(0.02)

    def stopped_clean(self):
        """The last move stopped by the train's own watch, every member heard: stalled, too slow (a turn creeping on
        stiff gearboxes: still some degrees to go after three times its time), or a member moving other than the train
        (a skid caught on a seam); not a dock coming apart or a member gone."""
        return any(k in self.why_moved for k in ('has not moved', 'to go after', ', the train ')) and 'no answer' not in self.why_moved

    def move(self, run_m=0.0, turn_rad=0.0, v=None, ahead=False):
        """One train plan; True when every member did it. A run longer than max_run_m is refused: the box is within
        about 1 m, so a longer one comes from a wrong estimate. Stalled or too slow short of the end (worst-case
        drives pushing a box or turning the train on the spot), what is left is sent once more. ahead: a run forwards
        that should meet nothing (lining up: it ends standoff_m short of the box) first asks the front lidar, as
        backing up asks the rear: with less than the run + ahead_m clear, refused (2D seed 12: a box fallen askew by a
        table, ten shuffles each turned a little more, one run met a leg)."""
        if abs(run_m) > self.P('max_run_m'):
            self.why_moved = f'a run of {run_m:.2f} m refused (over max_run_m)'
            return False
        if ahead and run_m > 0.003:
            room = self.room_ahead()
            if room is None or room < run_m + self.P('ahead_m'):
                self.why_moved = (f'running {run_m * 1000:.0f} mm refused: ' + ('no front scan' if room is None else
                                  f'something {room * 1000:.0f} mm ahead of the front edge'))
                return False
        if run_m < -0.003:
            room = self.room_behind()
            if room is None or room < -run_m + self.P('behind_m'):
                self.why_moved = (f'backing {-run_m * 1000:.0f} mm refused: ' + ('no rear scan' if room is None else
                                  f'something {room * 1000:.0f} mm behind the rear gate'))
                return False
        shut = run_m < -0.003 and self.aboard and self.gates.get(self.robot, 0.0) > 45.0
        if shut:                                       # a box aboard would stay on the floor and leave by the open
            self.gate(self.robot, 0.0)                 # gate: it catches the box and pushes it along instead
            self.wait(self.P('gate_s'))
        try:
            return self._move(run_m, turn_rad, v)
        finally:
            if shut:
                self.gate(self.robot, 90.0)
                self.wait(self.P('gate_s'))
            self.stood_at = self.now()

    def _move(self, run_m, turn_rad, v):
        for k in range(2):
            if abs(run_m) < 0.003 and abs(turn_rad) < math.radians(0.5):
                return True
            st = run_plan(self, self.members, distance_m=run_m, angle_rad=turn_rad, **({'v_max': v} if v else {}))   # (else the train's own LIMITS)
            if len(st) == len(self.members) and all(s.state == 'done' for s in st.values()):
                return True
            self.why_moved = '; '.join(f'{r}: {s.state} {s.reason}' for r, s in st.items() if s.state != 'done') or 'no answer'
            if k or not st or not all(any(w in s.reason for w in ('has not moved', 'to go after')) for s in st.values() if s.state == 'aborted'):
                return False
            self.get_logger().info(f'the train stalled: {self.why_moved}')
            done = float(np.mean([s.progress for s in st.values()]))
            run_m, turn_rad = (run_m - done, 0.0) if run_m else (0.0, turn_rad - done)
        return False

    def look(self, near=None, seconds=None, radius=0.3):
        """Stand still and look: the box's estimate from this look's sightings within look_range_m of the camera (the
        box worked on is within about 1 m: a box of that colour further off is another), picked by pick() round
        `near` (odometry x, y) if given: dict(xy, standing, axis, n, range) or None. (Picking from every sighting
        once put a push 3.9 m long through a box 3 m off, the one tipped not being in view.)"""
        self.wait(0.3)                                             # settled
        t0 = self.now()
        with self.lock:
            self.seen = []
        self.wait(seconds or self.P('look_s'))
        with self.lock:
            s = [q for q in self.seen if q[0] >= t0 and q[6] <= self.P('look_range_m')]
        mine = pick(s, near, radius)
        if not mine:
            return None
        xy = np.median(np.array([q[3:5] for q in mine]), axis=0)
        standing = sum(q[1] for q in mine) * 2 > len(mine)
        axes = [q[5] for q in mine if q[5] is not None and not q[1]]
        faces = np.array([q[5] for q in mine if q[5] is not None and q[1]])     # quadrupled: a face every 90 deg
        face = float(math.atan2(np.sin(4 * faces).mean(), np.cos(4 * faces).mean()) / 4 % (math.pi / 2)) if standing and len(faces) else None
        return dict(xy=(float(xy[0]), float(xy[1])), standing=standing, axis=axis_mean(axes) if axes and not standing else None,
                    face=face, n=len(mine), range=float(np.median([q[6] for q in mine])))

    def _cam_on(self):
        if self._img_sub is None:
            self._img_sub = self.create_subscription(Image, f'/{self.robot}/camera/image_raw', self._image, 2, callback_group=self.img_cg)

    def _cam_off(self):
        if self._img_sub is not None:
            self.destroy_subscription(self._img_sub)
            self._img_sub = None

    # ---------------------------------------------------------------- skill
    def execute(self, goal):
        g = goal.request
        res, fb, log = LoadBox.Result(), LoadBox.Feedback(), self.get_logger()
        say = lambda phase: (setattr(fb, 'phase', phase), goal.publish_feedback(fb))
        members, tier = list(g.members), int(g.tier)
        L = LENGTH.get(tier)
        why = ('this server loads with the train it leads' if not members or members[0] != self.robot else
               'the train needs its rear gate (abdomen) last' if len(members) < 2 or role(members[-1]) != 'abdomen' else
               f'no box of tier {tier}' if L is None else
               'a tier 3 box does not fit a two-robot train' if tier == 3 and len(members) < 3 else '')
        if why:
            res.outcome, res.code = why, SkillCode.REFUSED
            goal.abort()
            return res
        self.members, self.turn_x, self.tip_only = members, PITCH * (len(members) - 1) / 2, bool(g.tip_only)
        self.aboard = float(getattr(g, 'aboard_m', 0.0)) > 0.001     # boxes aboard: the front gate shut for back-ups
        self.box = None
        hint = self.to_odom(g.position)
        self.stood_at = self.now()
        try:
            self._cam_on()
            self.gate(members[-1], 0.0)
            self.gate(self.robot, 90.0)
            self.watch = CLS[tier]
            self.wait(self.P('gate_s'))
            for attempt in range(1, int(self.P('attempts')) + 1):
                res.attempts = attempt
                say('approach')
                why = self.line_up(hint, tier, L, say)
                if not why and g.tip_only and not self.box['standing']:
                    res.outcome, res.code = 'not tipped: it lies already', SkillCode.OK
                    self.report(res)
                    goal.succeed()
                    return res
                if not why and self.box['standing']:
                    why = self.tip(tier, L, say)
                    if not why and g.tip_only:
                        res.outcome, res.code = 'tipped over: it lies', SkillCode.OK
                        self.report(res)
                        goal.succeed()
                        return res
                    if not why and not self.pushed_in_line(L):
                        say('align')
                        why = self.line_up(self.box['xy'], tier, L, say)
                if why:
                    res.outcome, res.code = why
                    log.info(f'attempt {attempt}: {res.outcome}')
                    if res.code in (SkillCode.NOT_FOUND, SkillCode.BLOCKED, SkillCode.REFUSED):
                        break
                    self.move(run_m=-0.25)                           # room to line up again
                    continue
                say('load')
                loaded, res.outcome, res.code = self.drive_over(L, say)
                log.info(f'attempt {attempt}: {res.outcome}')
                if loaded:
                    res.loaded, res.passage_used_mm = True, L * 1000
                    goal.succeed()
                    return res
                if res.code == SkillCode.BLOCKED:
                    break
                self.gate(self.robot, 90.0)
                self.move(run_m=-0.25)
            self.report(res)
            goal.abort()
            return res
        finally:
            self._cam_off()
            self.watch = None
            if self.gates.get(self.robot):                         # (not loaded: failed, or tip_only)
                self.gate(self.robot, 0.0)
                self.wait(self.P('gate_s'))
                res.outcome += ' (the front gate closed)'
            self.gates = {}

    def report(self, res):
        """res.box: where the camera last saw the box, in our odometry (a lying one's axis as the yaw, a standing one's
        faces' normal; orientation all 0: a standing one's faces unseen); untouched (stamp 0) when it never saw it."""
        if self.box is None:
            return
        a = self.box.get('face') if self.box['standing'] else (self.box['axis'] or 0.0)
        res.box.header.frame_id, res.box.header.stamp = f'{self.robot}/odom', self.get_clock().now().to_msg()
        res.box.pose.position.x, res.box.pose.position.y = self.box['xy']
        res.box.pose.position.z = 1.0 if self.box['standing'] else 0.0
        if a is not None:
            res.box.pose.orientation.z, res.box.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        else:
            res.box.pose.orientation.w = 0.0

    def to_odom(self, p):
        """The goal's position in our odometry (via TF), or None."""
        frame = f'{self.robot}/odom'
        if not p.header.frame_id or p.header.frame_id == frame:
            return (p.point.x, p.point.y)
        try:
            q = self.tf.transform(p, frame, timeout=rclpy.duration.Duration(seconds=2.0))
            return (q.point.x, q.point.y)
        except Exception as e:                                    # no transform: look where the camera points
            self.get_logger().warn(f'goal position not in {frame}: {e}')
            return None

    def line_up(self, hint, tier, L, say):
        """Stand standoff_m in front of the box's near end, lined up with it. '' or (why, code)."""
        log = self.get_logger()
        b = self.look(hint)
        if b is None and hint is not None:                           # not in view: face where it should be
            o = self.pose_now()
            turn = wrap(math.atan2(hint[1] - o[1], hint[0] - o[0]) - o[2])
            if abs(turn) > math.radians(10) and self.move(turn_rad=turn):
                b = self.look(hint)
        if b is None:
            return 'never saw the box', SkillCode.NOT_FOUND
        if self.tip_only and not b['standing']:                    # nothing to tip: no moves
            self.box = b
            return ''
        stalls = 0
        for k in range(int(self.P('align_tries'))):
            o = self.pose_now()
            x, y, h, nx, ny = entry(b['xy'], b['axis'], b['standing'], L, o[:2], self.P('standoff_m'))
            across, off = lined_up(o, b['xy'], b['axis'], b['standing'], (nx, ny))
            ahead = (nx - o[0]) * math.cos(o[2]) + (ny - o[1]) * math.sin(o[2]) - FRONT_X
            log.info(f'box {"standing" if b["standing"] else "lying"} {ahead * 1000:.0f} mm ahead, {across:+.0f} mm across, '
                     f'{off:.1f} deg off ({b["n"]} sightings)')
            if abs(across) <= self.P('max_offset_mm') and off <= self.P('max_yaw_deg') and \
                    abs(ahead - self.P('standoff_m')) < 0.08:
                self.box, self.near_ahead = b, ahead
                return ''
            t1, run, t2 = plan_to(o, (x, y), h, self.turn_x)
            moved = True
            for _ in range(int(self.P('shuffles'))):              # a shift sideways: from further back, smaller turns
                if ahead > self.P('standoff_m') + 0.15 or (abs(t1) + abs(t2) <= math.radians(self.P('max_turns_deg')) and
                                                             not (abs(t1) > math.radians(SHUFFLE_T1) and abs(run) < 0.15)):
                    break                                          # (far off, it would go out of view)
                moved = self.move(run_m=-self.P('shuffle_back_m'))
                if not moved:
                    break
                t1, run, t2 = plan_to(self.pose_now(), (x, y), h, self.turn_x)   # a straight run: odometry holds
            if not (moved and self.move(turn_rad=t1) and self.move(run_m=run, ahead=True) and self.move(turn_rad=t2)):
                if stalls or not self.stopped_clean():
                    return f'the train could not move: {self.why_moved}', SkillCode.BLOCKED
                stalls += 1                                        # stopped short (a turn creeping in on a stiff gearbox,
                log.info(f'the train stopped: {self.why_moved}')   # a skid caught on a seam backing): look, plan again, once
            b = self.look(b['xy'])
            if b is None:
                return 'lost the box while lining up', SkillCode.LOST
        return 'could not line up with the box', SkillCode.MISALIGNED

    def pushed_in_line(self, L):
        """After the push the train stands on the fallen box's axis (pushed within max_face_deg of a face it falls
        along the push within 0.5 deg, and the train ran straight): it drives on over it without lining up again while
        the look after the push puts it within FUNNEL (the passage's mouth takes 25 mm across, 10 deg twisted). Lining
        up anew against the look's own scatter (a 0.11 m box: 15-22 mm, 7 deg) shuffled seven times (2D worlds5 6, 12:
        90-105 s); a box lying nearer than the standoff (MuJoCo worlds5 4: 97 mm ahead, 1 mm across, 0.1 deg) failed
        the line-up and trapped the train. Sets near_ahead."""
        b, o = self.box, self.pose_now()
        if b is None or o is None or b['standing'] or b['axis'] is None:
            return False
        _, _, _, nx, ny = entry(b['xy'], b['axis'], False, L, o[:2], self.P('standoff_m'))
        across, off = lined_up(o, b['xy'], b['axis'], False, (nx, ny))
        ahead = (nx - o[0]) * math.cos(o[2]) + (ny - o[1]) * math.sin(o[2]) - FRONT_X
        if abs(across) <= FUNNEL[0] and off <= FUNNEL[1] and 0.03 <= ahead <= self.P('standoff_m') + 0.08:
            self.near_ahead = ahead
            return True
        return False

    def tip(self, tier, L, say):
        """Tip the standing box over and look at it lying. '' (self.box: the lying box) or (why, code). Every push
        starts lined up at the standoff (line_up): a box that slid instead is lined up with again."""
        for k in range(int(self.P('tip_tries'))):
            face, o = self.box.get('face'), self.pose_now()
            if face is None:
                return 'not pushed: its faces unseen (it may fall askew)', SkillCode.REFUSED
            if corner_off(face, o[2]) > self.P('max_face_deg'):
                return f'not pushed: a corner toward the train ({corner_off(face, o[2]):.0f} deg off a face)', SkillCode.REFUSED
            say('tip')
            push = self.near_ahead + self.P('tip_push_aboard_m' if self.aboard else 'tip_push_m')   # (boxes aboard: the
            # gate shuts for the back-off and would catch a box fallen against the front: MuJoCo 43007, 10-31; the
            # skill trial load2x, 36 worlds: second loads 20/27 -> 26/27 at 0.03 m, paired, none worse)
            if not self.move(run_m=push, v=self.P('tip_speed')):
                return f'the train stopped at the box: {self.why_moved}', SkillCode.BLOCKED
            if not self.move(run_m=-(push - self.near_ahead + self.P('tip_back_m'))):
                return f'the train could not back off the box: {self.why_moved}', SkillCode.BLOCKED
            b = self.look(self.box['xy'], radius=0.3 + L / 2)           # fallen, its middle is up to L/2 further on
            if b is None:
                return 'lost the box as it tipped', SkillCode.LOST
            self.get_logger().info(f'after the push the box {"still stands" if b["standing"] else "lies"}')
            self.box = b
            if not b['standing']:
                return ''
            why = self.line_up(b['xy'], tier, L, say)                # it slid: at it again, lined up
            if why:
                return why
        return 'the box would not tip over (it slides: the floor too slippery?)', SkillCode.FAILED

    def drive_over(self, L, say):
        """Drive over the lying box and close the gate. (loaded, outcome, code)."""
        o0 = self.pose_now()
        if not self.move(run_m=self.near_ahead + L + self.P('entry_margin_m'), v=self.P('load_speed')):
            return False, f'the train stopped over the box: {self.why_moved}', SkillCode.BLOCKED
        say('close')
        self.gate(self.robot, 0.0)
        self.wait(self.P('gate_s'))
        travel = 0.0 if o0 is None or self.pose_now() is None else math.dist(o0[:2], self.pose_now()[:2])
        return True, f'loaded (drove {travel * 1000:.0f} mm over it)', SkillCode.OK


def main():
    rclpy.init()
    node = LoadServer()
    ex = MultiThreadedExecutor(num_threads=4)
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

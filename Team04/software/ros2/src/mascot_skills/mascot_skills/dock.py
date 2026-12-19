"""Dock skill: the follower docks behind its leader and latches the leader's hook, from its own camera only.

Action /<robot>/dock (mascot_interfaces/Dock), served on the follower. Start: the follower 0.1-0.3 m behind the leader
and roughly in line (the leader's tag is wholly visible only within about +-10 mm and +-5 deg of its axis; outside,
the robots' own posts hide part of it). Sequence:
  1. the leader opens its hook and holds still (cmd_vel 0 keeps its wheel-speed loop holding);
  2. approach: every sighting of the leader's docking tag (mascot_perception.tags, calibrated camera) is put into our
     odometry frame at its capture time; the leader stands still, so they average into one steady estimate of where it
     is (the tag's centre is precise, the direction its face points is not: the average of the faces' directions,
     weighted to near sightings, kept within 5 deg of every line of sight, as a found tag is seen nearly face on).
     We steer on our fresh odometry against that estimate: pure pursuit onto the leader's axis at 15-40 mm/s, looking
     40 mm ahead along it while more than 50 mm away (lined up before the leader's docking entry, which stops a
     follower more than a few mm off 20 mm short while its wheels slip), 80 mm at the leader (gently), meeting the
     axis at 20 deg at most (the tag stays in view). Not seen yet, or out of sight
     for 80 mm of travel: look around (turn +-12 deg in place; then creep in up to 40 mm and look; then back off
     100 mm and look: the whole tag shows only near the leader's axis, and turning or moving changes where that is).
     A push without the tag in sight is made only within 4 mm / 4 deg of the axis; closer but not lined up, back off
     120 mm and approach again;
  3. drive in on the speed loop until the wheels stop against the leader, and close the hook while pushing;
  4. re-seat: open the hook fully, push in, close while pushing (a claw resting on the catch sleeve is held there by
     friction and would pass the pull test);
  5. pull test: pull back on a duty rising to pull_duty (the speed loop's integrator takes too long to beat gearbox
     friction: pulling on it, a free follower under 25 % friction did not move in 0.6 s and passed as latched);
     latched if the leader's tag drew away less than draw_away_mm at full pull;
  6. seated: held by the pull test is not enough, since a claw resting on the catch sleeve (the follower stopped 4-10 mm
     short, askew, the hook at about 18 deg) holds too: the camera must also read the follower pushed fully in, within
     seat_gap_max_mm and seat_offset_max_mm (MuJoCo: latched 0-2.5 mm and under 1.6 mm across; on the sleeve 4.6 mm
     or more, 2.4 mm or more);
  7. closed: and the hook itself must read closed, from its servo's potentiometer (the leader's /<leader>/hook/measured,
     stamped readings): standing still for hook_read_s after the pull test, the top of the one-sided 99.9 % interval of
     the mean (batch means over 10 slices of the time: readings close together are not independent) plus the
     bound hook_bound_deg on what the readings' scatter cannot show (below 5 deg: the two-point calibration's residual,
     the track's nonlinearity, a servo pushing at stall, noise slower than a slice; checked on each robot at bring-up)
     within hook_closed_max_deg: the hook is then closed beyond doubt. A claw stopped on the catch's edge (6-8 deg, seated and holding the pull test: 2 in 192 worst-case trials
     before) reads open. Before pushing in, the hook must have read open (the bottom of its interval, less the bound,
     at least hook_open_min_deg): a hook or a sensor stuck closed would pass as closed;
  8. not latched: open the hook, back off 120 mm and try again with fresh sightings, up to max_attempts.

Undock (action /<robot>/undock, mascot_interfaces/Undock), the other way round: the leader opens its hook and holds
still with its train; once the hook reads open beyond doubt (as in 7: a claw loaded by a pair held stretched stays
shut, the servo cannot lift it: then the follower pushes in for undock_relieve_s to take the load off and tries
again; still shut, it leaves them latched and reports it, having pulled on nothing), the follower backs away slowly on the speed loop (undock_speed, up to undock_pull_s) and stops
at once when the leader comes along (dragging: see there) or the gap has grown by undock_release_mm; its camera
measures the gap standing still before and after (latched <= 4 mm, released draws well away). Released: it backs
straight away to the clearance and the leader's hook closes again. Not released (a stuck or slow hook): the hook is
told to open again and it tries once more; then it leaves them latched (stretched a few mm), closes the hook and reports it.
A pull stops as soon as the leader comes along: its own odometry moved undock_drag_mm, or ours backed off
undock_drag_travel_mm while the camera saw the gap grow by less than 40 % of that (a dragged leader's wheels slide and
read short: a CHEST-ABDOMEN pair pulling HEAD on a stuck hook drew it 17-20 mm while HEAD's wheels said 9).
The pull is slow (undock_speed 0.012 m/s) because the camera's check lags ~0.3 s, and a leader held still by a gearbox
that sticks slides along rather than rolls, so its own wheels do not see it drawn: at 0.02 m/s a stuck hook drew a
leader up to 12 mm (at 0.012 m/s, 7.7 mm at most in 120 stuck-hook trials).
Trains: leader_train (robots docked to the leader) hold still with it; follower_train (robots docked behind the
follower) drive, push and pull with it. A docked pair turning on the spot turns about a point near its middle
(train_turn_centre_x behind the follower: MuJoCo -68 mm; calibrate on the robots), so its front slides sideways,
which no encoder measures: that slide is added to the odometry the skill steers on.
Parameters: robot, mount_rpy_deg (the camera calibration: tags.floor_tilt + tags.docked_yaw), lean_deg, and the
speeds and duties below; all can be changed live.
"""
import math
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from mascot_base.control import clamp_twist
from mascot_base.robot import DOCK_PITCH, HOOK_OPEN_DEG, REST_PITCH_DEG, TAG_IDS, TAG_XYZ, WHEEL_RADIUS
from mascot_base.ros_io import rgb_of
from mascot_interfaces.action import Dock, Undock
from mascot_interfaces.msg import SkillCode
from nav_msgs.msg import Odometry
from mascot_perception.camera import FloorCamera
from mascot_perception.tags import CONE_DEG, find, leader_at, leader_pose, sighting, wrap
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64, Float64MultiArray

PARAMS = dict(robot='chest', mount_rpy_deg=[0.0, 0.0, 0.0], lean_deg=REST_PITCH_DEG,
              v_max=0.06, v_min=0.025, seat_speed=0.025, pull_duty=0.7, pull_ramp_s=0.4, pull_s=0.5, draw_away_mm=10.0,
              seat_gap_max_mm=3.5, seat_offset_max_mm=2.2, seat_yaw_max_deg=6.0,
              blind_travel_mm=80.0, blind_offset_mm=4.0, blind_yaw_deg=4.0, max_attempts=3, timeout_s=90.0,
              train_turn_centre_x=-0.068, undock_speed=0.012, undock_pull_s=4.0, undock_open_s=1.5, undock_release_mm=10.0, undock_tries=2,
              clearance_mm=100.0, undock_drag_mm=2.0, undock_drag_travel_mm=3.0, undock_relieve_s=0.6,
              hook_bound_deg=2.6, hook_closed_max_deg=5.0, hook_open_min_deg=45.0, hook_read_s=1.0,
              require_hook_pot=True, tag_xyz=list(TAG_XYZ))
APPROACH = {'never saw the tag': SkillCode.NOT_FOUND, 'lost the tag': SkillCode.LOST,   # approach(): why -> result code
            'at the leader but not lined up': SkillCode.MISALIGNED, 'timed out': SkillCode.TIMEOUT,
            'stuck on the floor': SkillCode.BLOCKED}
T999 = {4: 7.173, 5: 5.893, 6: 5.208, 7: 4.785, 8: 4.501, 9: 4.297}   # Student's t, one-sided 99.9 %, by degrees of freedom


def interval(readings, t0, t1, bins=10):
    """(mean, half-width of its one-sided 99.9 % interval) of readings (stamp, value) stamped in [t0, t1), from the
    means of `bins` equal slices of the time (batch means: readings close in time are not independent, and a slice's
    mean is), or None with fewer than 5 slices read."""
    edges = np.linspace(t0, t1, bins + 1)
    means = [float(np.mean(v)) for a, b in zip(edges, edges[1:]) if (v := [x for t, x in readings if a <= t < b])]
    if len(means) < 5:
        return None
    return float(np.mean(means)), T999[len(means) - 1] * float(np.std(means, ddof=1)) / math.sqrt(len(means))


def to_odom(pose, seen):
    """A tags.sighting (tag x, y, face yaw, line-of-sight yaw; our frame) made from odometry pose (x, y, yaw) -> the
    same in odometry."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * seen[0] - s * seen[1], pose[1] + s * seen[0] + c * seen[1], pose[2] + seen[2], pose[2] + seen[3]


def fuse(obs, pose, cone=math.radians(CONE_DEG), tag_xyz=TAG_XYZ):
    """(camera-tag distance, tag x, y, yaw, line-of-sight yaw) sightings in odometry (yaw: tags.leader_pose's) -> the
    leader's base_link (x, y, yaw) seen from odometry pose now. Averaged weighted to near sightings (errors grow as
    range^2); the yaw then kept within cone of every line of sight (the middle, if they disagree by more than two)."""
    w = 1.0 / np.maximum(0.1, [o[0] for o in obs]) ** 4
    tx, ty = float(np.average([o[1] for o in obs], weights=w)), float(np.average([o[2] for o in obs], weights=w))
    face = np.array([o[3] for o in obs])
    yaw = math.atan2(np.average(np.sin(face), weights=w), np.average(np.cos(face), weights=w))
    off = [wrap(o[4] - yaw) for o in obs]
    lo, hi = max(off) - cone, min(off) + cone
    yaw += (lo + hi) / 2 if lo > hi else min(max(0.0, lo), hi)
    lx, ly = leader_at(tx, ty, yaw, tag_xyz=tag_xyz)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = lx - pose[0], ly - pose[1]
    return c * dx + s * dy, -s * dx + c * dy, wrap(yaw - pose[2])


class DockServer(Node):
    def __init__(self):
        super().__init__('dock_server')
        for k, v in PARAMS.items():
            self.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=isinstance(v, (int, float)) and not isinstance(v, bool)))
        self.P = lambda k: self.get_parameter(k).value
        self.robot = self.P('robot')
        self.cg = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.K = None
        self.leader = None                       # the leader of the running goal
        self.est = deque(maxlen=50)              # (time, x, y, yaw): the leader's base_link in our floor frame, per sighting
        self.obs = []                            # (distance, tag x, y, yaw, line-of-sight yaw): sightings in odometry
        self.pulling = False                     # in a pull test: search the whole image
        self.odom = deque(maxlen=400)            # (time, x, y, yaw): our own odometry (a pair's sideways slide added)
        self.raw, self.pose = None, (0.0, 0.0, 0.0)
        self.turn_x = 0.0                        # where we turn about, x in our base_link (0 alone; a pair: its middle)
        self.leader_train, self.follower_train = [], []
        self.hook_deg = None                     # the leader's hook command while a goal runs (resent with the hold)
        self.wheel_vel = self.wheel_pos = (0.0, 0.0)
        self.frames = 0
        ns = f'/{self.robot}'
        self._img_sub = None                     # subscribed lazily only while a dock/undock goal runs (saves ~90% Pi 4 idle CPU)
        self.create_subscription(CameraInfo, f'{ns}/camera/camera_info', self._info, 2, callback_group=self.cg)
        self.create_subscription(JointState, f'{ns}/joint_states', self._joints, 10, callback_group=self.cg)
        self.create_subscription(Odometry, f'{ns}/odom', self._odom, 20, callback_group=self.cg)
        self.cmd = self.create_publisher(Twist, f'{ns}/cmd_vel', 10)
        self.duty = self.create_publisher(Float64MultiArray, f'{ns}/wheel_duty', 10)
        self.pub = {}
        ActionServer(self, Dock, f'{ns}/dock', self.execute, callback_group=self.cg)
        ActionServer(self, Undock, f'{ns}/undock', self.execute_undock, callback_group=self.cg)
        self.others = {}                         # the leaders' own odometry (x, y): did the leader move?
        self.hook_meas = {r: deque(maxlen=500) for r in TAG_IDS}   # (stamp, deg open +): each leader's hook potentiometer
        for r in TAG_IDS:
            if r != self.robot:
                self.create_subscription(Odometry, f'/{r}/odom', lambda m, r=r: self.others.__setitem__(
                    r, (m.pose.pose.position.x, m.pose.pose.position.y)), 10, callback_group=self.cg)
                self.create_subscription(JointState, f'/{r}/hook/measured', lambda m, r=r: self._hook_reading(r, m), 50,
                                         callback_group=self.cg)
        self.get_logger().info(f'{ns}/dock ready (camera mount {self.P("mount_rpy_deg")} deg, '
                               f'require_hook_pot={self.P("require_hook_pot")})')

    # ---------------------------------------------------------------- sensing
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _info(self, msg):
        self.K, self.D = np.array(msg.k, float).reshape(3, 3), np.array(msg.d, float)    # the lens's distortion too

    def _joints(self, msg):
        v, q = dict(zip(msg.name, msg.velocity)), dict(zip(msg.name, msg.position))
        self.wheel_vel = (v.get('wheel_left_joint', 0.0), v.get('wheel_right_joint', 0.0))
        self.wheel_pos = (q.get('wheel_left_joint', 0.0), q.get('wheel_right_joint', 0.0))

    def _hook_reading(self, r, msg):
        with self.lock:
            self.hook_meas[r].append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, math.degrees(msg.position[0])))

    def hook_now(self, seconds):
        """Stand still for `seconds` and read the leader's hook (interval(): mean deg, half-width), or None. The
        readings are stamped on the leader and cross the network: late ones are waited for, up to 2.5 s (an outage
        holds them)."""
        t0 = self.now()
        self.run(seconds, lambda: self.drive(0.0, 0.0))
        t1, q = self.now(), self.hook_meas[self.leader]
        self.run(2.5, lambda: self.drive(0.0, 0.0), until=lambda: bool(q) and q[-1][0] >= t1)
        with self.lock:
            return interval(list(q), t0, t1)

    def hook_closed(self, hk):
        return hk is not None and hk[0] + hk[1] + self.P('hook_bound_deg') <= self.P('hook_closed_max_deg')

    def hook_open(self, hk):
        return hk is not None and hk[0] - hk[1] - self.P('hook_bound_deg') >= self.P('hook_open_min_deg')

    def _odom(self, msg):
        p = msg.pose.pose
        raw = (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))
        with self.lock:
            if self.raw is None:
                self.pose = raw
            else:                                    # the wheels' step, plus the sideways slide of turning about turn_x
                c, s = math.cos(self.raw[2]), math.sin(self.raw[2])
                dx, dy = raw[0] - self.raw[0], raw[1] - self.raw[1]
                fwd, side = c * dx + s * dy, -s * dx + c * dy - self.turn_x * wrap(raw[2] - self.raw[2])
                c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
                self.pose = (self.pose[0] + c * fwd - s * side, self.pose[1] + s * fwd + c * side, raw[2])
            self.raw = raw
            self.odom.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, *self.pose))

    def odom_at(self, t):
        """Our odometry pose at time t (the nearest sample), or None."""
        with self.lock:
            if not self.odom:
                return None
            return min(self.odom, key=lambda o: abs(o[0] - t))[1:]

    def window(self, cam, o, shape):
        """Pixel box (x0, y0, x1, y1) around where the sightings so far put the tag, seen from odometry pose o, or None."""
        with self.lock:
            obs = list(self.obs)
        if not obs or o is None:
            return None
        txyz = tuple(float(v) for v in self.P('tag_xyz'))
        x, y, yaw = fuse(obs, o, tag_xyz=txyz)
        c, s = math.cos(yaw), math.sin(yaw)
        tag = (x + c * txyz[0] - s * txyz[1], y + s * txyz[0] + c * txyz[1], txyz[2])
        u, v = cam.pixel([tag])[0]
        if not (np.isfinite(u) and np.isfinite(v)):
            return None
        r = 40 + 1.5 * cam.K[0, 0] * 0.0113 / max(0.05, math.hypot(tag[0] - cam.c[0], tag[1] - cam.c[1]))   # tag 11.3 mm
        x0, y0, x1, y1 = int(max(0, u - r)), int(max(0, v - r)), int(min(shape[1], u + r)), int(min(shape[0], v + r))
        return (x0, y0, x1, y1) if x1 - x0 > 40 and y1 - y0 > 40 else None

    def _image(self, msg):
        if self.leader is None or self.K is None:
            return                                               # no goal running: spend no CPU
        tid = TAG_IDS[self.leader]
        gray = cv2.cvtColor(rgb_of(msg), cv2.COLOR_RGB2GRAY)
        cam = FloorCamera(self.K, self.D, mount_rpy_deg=tuple(self.P('mount_rpy_deg')), lean_deg=self.P('lean_deg'))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        o = self.odom_at(t)
        box, c = (None if self.pulling else self.window(cam, o, gray.shape)), None   # where the tag should be: a fraction
        if box is not None:
            x0, y0, x1, y1 = box
            c = find(gray[y0:y1, x0:x1], want=tid).get(tid)
            c = None if c is None else c + (x0, y0)
        self.frames += 1
        if c is None and (box is None or self.frames % 5 == 0):   # the whole image: nothing to go on yet, or now and then
            c = find(gray, want=tid).get(tid)
        if c is None:
            return
        txyz = tuple(float(v) for v in self.P('tag_xyz'))
        s, p = sighting(c, cam), leader_pose(c, cam, tag_xyz=txyz)
        if s is None or p is None:
            return
        with self.lock:
            self.est.append((t, *p))
            if o is not None:                                    # in odometry
                self.obs.append((math.hypot(s[0] - cam.c[0], s[1] - cam.c[1]), *to_odom(o, (s[0], s[1], p[2], s[3]))))

    def leader_now(self):
        """The leader's pose in our frame now (all sightings averaged, seen from our current odometry pose), or None."""
        with self.lock:
            obs, o = list(self.obs), (self.odom[-1][1:] if self.odom else None)
        txyz = tuple(float(v) for v in self.P('tag_xyz'))
        return None if not obs or o is None else fuse(obs, o, tag_xyz=txyz)

    def pose_now(self):
        with self.lock:
            return self.odom[-1][1:] if self.odom else None

    def latest(self, max_age):
        """Mean of the leader poses seen within max_age s (images are stamped at capture), or None."""
        with self.lock:
            t = self.now()
            e = [x for x in self.est if t - x[0] <= max_age]
        return None if not e else np.mean(np.array(e)[:, 1:], axis=0)

    def gap_samples(self, since):
        with self.lock:
            return [x[1] for x in self.est if x[0] >= since]

    def samples(self, since):
        """(x, y, yaw) of the leader per frame taken since `since`."""
        with self.lock:
            return [x[1:] for x in self.est if x[0] >= since]

    # ---------------------------------------------------------------- acting
    def publisher(self, topic, typ):
        if topic not in self.pub:
            self.pub[topic] = self.create_publisher(typ, topic, 10)
        return self.pub[topic]

    def connect(self, wall_s=3.0):
        """Publishers to both trains matched before use: a message sent before discovery is lost (the first hook command)."""
        pubs = [self.publisher(f'/{r}/cmd_vel', Twist) for r in [self.leader, *self.leader_train, *self.follower_train]]
        pubs += [self.publisher(f'/{self.leader}/hook/command', Float64), self.cmd, self.duty]
        pubs += [self.publisher(f'/{r}/wheel_duty', Float64MultiArray) for r in self.follower_train]
        end = time.monotonic() + wall_s
        while time.monotonic() < end and not all(p.get_subscription_count() for p in pubs):
            time.sleep(0.02)
        return all(p.get_subscription_count() for p in pubs)

    def drive(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = clamp_twist(v, w)
        self.cmd.publish(t)
        for r in self.follower_train:                # a docked pair: the same speed and turn rate for both
            self.publisher(f'/{r}/cmd_vel', Twist).publish(t)

    def push(self, duty):
        """A raw duty on our wheels and our train's (both wheels the same)."""
        m = Float64MultiArray(data=[duty, duty])
        self.duty.publish(m)
        for r in self.follower_train:
            self.publisher(f'/{r}/wheel_duty', Float64MultiArray).publish(m)

    def hold_leader(self):
        for r in [self.leader, *self.leader_train]:
            self.publisher(f'/{r}/cmd_vel', Twist).publish(Twist())
        if self.hook_deg is not None:                             # the hook command too, again and again: a hotspot
            self.publisher(f'/{self.leader}/hook/command', Float64).publish(Float64(data=self.hook_deg))   # drops some

    def hook(self, deg):
        self.hook_deg = float(deg)
        self.publisher(f'/{self.leader}/hook/command', Float64).publish(Float64(data=self.hook_deg))

    def run(self, seconds, act=None, until=None):
        """Keep acting at 20 Hz (and the leader holding) for seconds of sim time or until until() is true."""
        end = self.now() + seconds
        while self.now() < end and rclpy.ok():
            self.hold_leader()
            if act:
                act()
            if until and until():
                return True
            time.sleep(0.02)
        return False

    def _cam_on(self):
        if self._img_sub is None:
            self._img_sub = self.create_subscription(Image, f'/{self.robot}/camera/image_raw', self._image, 2, callback_group=self.cg)

    def _cam_off(self):
        if self._img_sub is not None:
            self.destroy_subscription(self._img_sub)
            self._img_sub = None

    # ---------------------------------------------------------------- skill
    def execute(self, goal):
        g = goal.request
        res = Dock.Result()
        if g.leader not in TAG_IDS or g.follower != self.robot:
            res.outcome, res.code = f'this server docks {self.robot} behind head or chest', SkillCode.REFUSED
            goal.abort()
            return res
        self.leader_train, self.follower_train = list(g.leader_train), list(g.follower_train)
        self.turn_x = self.P('train_turn_centre_x') if self.follower_train else 0.0
        self.leader = g.leader
        self.est.clear()
        with self.lock:
            self.obs.clear()                                     # an earlier goal's sightings, placed with the odometry
        # of their time (the Undock before this Dock in an M2 mission: the leader's tag, or the one it was docked to),
        # are not where the leader is now: fused with new ones they aimed the approach wrong (MuJoCo M2: "at the leader
        # by the estimate (-86 mm)" at the split; at the merge, from a 2 mm, 0.5 deg start, "lost the tag", 0.68 m off)
        fb = Dock.Feedback()
        log = self.get_logger()
        try:
            self._cam_on()
            if not self.connect():
                log.warn(f'{self.leader} is not listening (cmd_vel / hook/command)')
            log.info(f'docking behind {self.leader}')
            self.hook(HOOK_OPEN_DEG)
            self.run(0.5)
            for attempt in range(1, int(self.P('max_attempts')) + 1):
                res.attempts = attempt
                why = self.approach(goal, fb, self.now() + self.P('timeout_s') / int(self.P('max_attempts')))
                if why:
                    log.info(f'attempt {attempt}: {why}')
                    res.outcome, res.code = why, APPROACH[why]
                    if why in ('at the leader but not lined up', 'stuck on the floor', 'timed out'):
                        self.back_off(goal, fb)                   # too close to turn: make room (keeps the sightings:
                                                                  # a slip at the entry shifts them along, not across)
                    continue
                need_pot = bool(self.P('require_hook_pot'))
                if need_pot:
                    with self.lock:                                   # told to open since the start: its readings during
                        hk = interval(list(self.hook_meas[self.leader]), self.now() - 1.3, self.now() - 0.3)   # the approach
                    if not self.hook_open(hk):                        # (arrived by now), else stand and read: stopping
                        hk = self.hook_now(0.5)                       # before the push costs it its way (see seat)
                    if not self.hook_open(hk):                        # stuck closed, it would read closed after the push
                        res.outcome = (f'no reading from {self.leader}\'s hook' if hk is None else
                                       f'{self.leader}\'s hook reads {hk[0]:.1f} deg, told to open: the servo or its sensor is at fault')
                        res.code = SkillCode.HARDWARE
                        log.warn(res.outcome)
                        goal.abort()
                        return res
                seat = self.seat()
                with self.lock:
                    self.obs.clear()                              # the push slipped the wheels (the pull test uses est)
                held, drawn, _ = self.pull_test(goal, fb)
                seated = (abs(seat[0]) <= self.P('seat_gap_max_mm') and abs(seat[1]) <= self.P('seat_offset_max_mm')
                          and abs(seat[2]) <= self.P('seat_yaw_max_deg'))     # NaN (no frames) is not seated
                t_read = self.now()                               # the camera's and the hook's word at the same time:
                if need_pot:
                    hk = self.hook_now(self.P('hook_read_s'))     # standing still, the hook read closed and the camera
                    closed = self.hook_closed(hk)                 # closed on nothing, read closed)
                else:
                    self.run(self.P('hook_read_s'), lambda: self.drive(0.0, 0.0))
                    hk, closed = None, True                       # no ADS1115 pot: verify latch via pull test + camera seat
                g = self.gap_samples(t_read)                      # still seeing the follower within the play (a pair on a
                gap_now = (float(np.median(g)) - DOCK_PITCH) * 1000 if len(g) >= 2 else float('nan')   # seam broke away late
                together = gap_now < self.P('draw_away_mm')       # in its pull test: drew 3.7 mm, then 45 mm; the hook,
                latched = held and seated and closed and together
                res.hook_deg, res.hook_deg_high = ((float('nan'),) * 2 if hk is None else
                                                   (hk[0], hk[0] + hk[1] + self.P('hook_bound_deg')))
                hook_txt = (f'the hook {res.hook_deg:.1f} deg (up to {res.hook_deg_high:.1f})'
                            if need_pot else 'hook pot skipped (camera+pull)')
                log.info(f'attempt {attempt}: pushed in to {seat[0]:.1f} mm, {seat[1]:+.1f} mm across, {seat[2]:+.1f} deg (camera); '
                         f'pull test drew away {drawn:.2f} mm; then {gap_now:.1f} mm and {hook_txt} -> '
                         f'{"latched" if latched else "not latched" if held else "free"}'
                         f'{"" if seated or not held else " (not seated: a claw on the catch sleeve holds too)"}'
                         f'{"" if closed or not held else " (the hook not closed beyond doubt)"}'
                         f'{"" if together or not held else " (drew away after the pull test)"}')
                res.pull_draw_away_mm = float(drawn)
                res.seat_gap_mm, res.seat_offset_mm, res.seat_yaw_deg = (float(v) for v in seat)
                if latched:
                    res.latched, res.outcome, res.code = True, 'latched', SkillCode.OK
                    goal.succeed()
                    return res
                res.code = SkillCode.FAILED if not held or seated else SkillCode.MISALIGNED
                if held and not together:                         # the latch did not hold after all
                    res.outcome = (f'drew away after the pull test ({gap_now:.0f} mm)' if not math.isnan(gap_now) else
                                   'the tag not seen after the pull test')
                    res.code = SkillCode.FAILED
                    self.hook(HOOK_OPEN_DEG)
                    self.back_off(goal, fb)
                    continue
                res.outcome = (f'hook did not hold (drew away {drawn:.0f} mm)' if not held else
                               'not pushed fully in (camera)' if not seated else
                               f'hook not closed beyond doubt ({res.hook_deg:.1f} deg, up to {res.hook_deg_high:.1f})')
                self.hook(HOOK_OPEN_DEG)
                self.back_off(goal, fb)
            goal.abort()
            return res
        finally:
            self._cam_off()
            self.drive(0.0, 0.0)
            self.leader, self.turn_x, self.hook_deg = None, 0.0, None

    def gap_now(self, seconds=0.5):
        """The gap to the leader (m) from the frames of the last `seconds`, the robots standing still, or None."""
        t0 = self.now()
        self.run(seconds, lambda: self.drive(0.0, 0.0))
        g = self.gap_samples(t0)
        return float(np.median(g)) - DOCK_PITCH if len(g) >= 2 else None

    def execute_undock(self, goal):
        g = goal.request
        res, fb, log = Undock.Result(), Undock.Feedback(), self.get_logger()
        if g.leader not in TAG_IDS or g.follower != self.robot:
            res.outcome, res.code = f'this server undocks {self.robot} from head or chest', SkillCode.REFUSED
            goal.abort()
            return res
        self.leader_train, self.follower_train = list(g.leader_train), list(g.follower_train)
        self.leader = g.leader
        self.est.clear()
        with self.lock:
            self.obs.clear()                                     # an earlier goal's sightings would aim the window wrong
        clearance = (g.clearance_mm or self.P('clearance_mm')) / 1000
        say = lambda phase, gap=None: (setattr(fb, 'phase', phase), setattr(fb, 'gap_mm', float((gap or 0.0) * 1000)), goal.publish_feedback(fb))
        try:
            self._cam_on()
            if not self.connect():
                log.warn(f'{self.leader} is not listening (cmd_vel / hook/command)')
            say('check')
            gap0 = self.gap_now(0.8)
            for _ in range(2):                                   # frames may be slow to come at first: look a little longer
                if gap0 is None:
                    gap0 = self.gap_now(0.8)
            if gap0 is None or abs(gap0) > 0.015:
                res.outcome = 'not docked behind the leader' if gap0 is not None else 'cannot see the leader\'s tag'
                res.code = SkillCode.REFUSED if gap0 is not None else SkillCode.NOT_FOUND
                goal.abort()
                return res
            lead0 = self.others.get(self.leader)
            moved = lambda: 0.0 if lead0 is None or self.leader not in self.others else math.dist(lead0, self.others[self.leader])
            released = False
            need_pot = bool(self.P('require_hook_pot'))
            for attempt in range(1, int(self.P('undock_tries')) + 1):
                res.attempts = attempt
                say('open', gap0)
                self.hook(HOOK_OPEN_DEG)
                self.run(self.P('undock_open_s'), lambda: self.drive(0.0, 0.0))   # longer than an outage and a spike: a
                                                                                  # hook opening late relaxes the pair
                if need_pot:
                    hk = self.hook_now(0.5)
                    res.hook_deg = float('nan') if hk is None else hk[0]
                    if not self.hook_open(hk):                    # a claw loaded by a pair held stretched: push in to
                        log.info(f'undock attempt {attempt}: the hook reads '   # take the load off it, and try again
                                 f'{"nothing" if hk is None else f"{hk[0]:.1f} deg"}, not open: push in')
                        self.run(self.P('undock_relieve_s'), lambda: self.drive(self.P('seat_speed'), 0.0))
                        self.drive(0.0, 0.0)
                        opened = False
                        continue
                else:
                    res.hook_deg = float('nan')
                opened = True
                g_ = self.gap_now(0.5)                            # again, the hook open: a latched pair held stretched
                ref = gap0 if g_ is None else g_                  # within the catch's play may settle a few mm when it opens
                v, m0, p0, t_pull = self.P('undock_speed'), moved(), self.pose_now(), self.now()

                seen = [0.0, 0]                                   # newest frame used, checks in a row that said dragging

                def dragging():
                    """The leader comes along: its own odometry moved undock_drag_mm, or we have backed off at least
                    undock_drag_travel_mm by ours and that much more than the camera saw the gap grow, and the gap by
                    less than half as far (a free hook's gap keeps up; the camera's p90 3 mm noise this close tripped
                    the difference alone on free hooks in a slow pull's many checks) (the median of
                    the frames of the last 0.4 s, at least three, each against our odometry when it was taken: a longer
                    window lags, and at a few frames a second six frames let a stuck hook drag HEAD 11 mm), on two
                    checks in a row with a new frame between. Latched, that excess is how far the leader was drawn once the catch's 3.3 mm
                    play is taken up; released, it stays near zero, give or take a frame's noise (p90 3 mm this close;
                    checked a dozen times a second, a single check would trip on it) and the gearbox play our encoders
                    read when the drive reverses. A dragged leader's wheels slide and read short: a pair pulling HEAD
                    drew it 17-20 mm while HEAD's wheels said 9."""
                    if moved() - m0 > self.P('undock_drag_mm') / 1000:
                        return True
                    with self.lock:
                        frames = [x[:2] for x in self.est if x[0] >= max(t_pull, self.now() - 0.4)]
                    back = lambda o: -((o[0] - p0[0]) * math.cos(p0[2]) + (o[1] - p0[1]) * math.sin(p0[2]))  # backwards
                    pts = [(back(o), x - DOCK_PITCH - ref) for tf, x in frames if (o := self.odom_at(tf)) is not None and p0 is not None]
                    lim = self.P('undock_drag_travel_mm') / 1000
                    mb = np.median([b for b, _ in pts]) if pts else 0.0
                    now_dragging = (len(pts) >= 3 and mb >= lim and np.median([b - g for b, g in pts]) >= lim
                                    and np.median([g for _, g in pts]) < 0.5 * mb)   # latched: the gap stops at the
                                                                                     # play; free: it keeps up
                    if not frames or frames[-1][0] == seen[0]:
                        return False                              # no new frame since the last check
                    seen[0], seen[1] = frames[-1][0], (seen[1] + 1 if now_dragging else 0)
                    return seen[1] >= 2

                def free():
                    e = self.latest(0.3)
                    return e is not None and (e[0] - DOCK_PITCH - ref) * 1000 >= self.P('undock_release_mm')
                why = []
                self.run(self.P('undock_pull_s'), lambda: self.drive(-v, 0.0),
                         until=lambda: (dragging() and not why.append('the leader came along')) or (free() and not why.append('free')))
                self.drive(0.0, 0.0)
                p_end = self.pose_now()
                travel = 0.0 if p0 is None or p_end is None else -((p_end[0] - p0[0]) * math.cos(p0[2]) + (p_end[1] - p0[1]) * math.sin(p0[2]))
                with self.lock:
                    self.obs.clear()                             # pulling on a latched hook slips the wheels
                gap1 = self.gap_now(0.8)
                drawn = None if gap1 is None else gap1 - ref
                log.info(f'undock attempt {attempt}: pulled ({why[0] if why else "out of time"}, backed {travel * 1000:.1f} mm by odometry), '
                         f'the gap grew {drawn * 1000 if drawn is not None else float("nan"):.1f} mm, the leader moved {moved() * 1000:.1f} mm')
                if drawn is not None and drawn * 1000 >= 0.6 * self.P('undock_release_mm'):   # latched stretches <= 4 mm
                    released = True
                    break
                p1 = self.pose_now()                              # still latched: the leader came back with us; drive
                back = 0.0 if p0 is None or p1 is None else math.dist(p0[:2], p1[:2])   # in as far again before a retry,
                if attempt < int(self.P('undock_tries')) and back > 0.001:             # so the drags do not add up
                    self.run(3.0, lambda: self.drive(v, 0.0), until=lambda: math.dist(self.pose_now()[:2], p1[:2]) >= back)
                    self.drive(0.0, 0.0)
                if attempt < int(self.P('undock_tries')) and not need_pot:             # relieve any load on the claw
                    self.run(self.P('undock_relieve_s'), lambda: self.drive(self.P('seat_speed'), 0.0))
                    self.drive(0.0, 0.0)
            if not released:                                      # leave it latched as it is (a push back in would shove
                say('reseat')                                     # a single leader along: the hook holds them together)
                self.hook(0.0)
                self.run(0.5)
                res.code = SkillCode.FAILED if opened else SkillCode.HARDWARE   # read open yet not seen released: the
                                                                  # drag check also trips on slip (1 in 24); never read open: stuck
                res.outcome = ('the hook did not release' if opened else 'the hook did not open (not pulled)' if not math.isnan(res.hook_deg)
                               else f'no reading from {self.leader}\'s hook (not pulled)')
                res.leader_moved_mm = float(moved() * 1000)
                g_ = self.gap_now(0.5)
                res.gap_mm = float('nan') if g_ is None else float(g_ * 1000)
                goal.abort()
                return res
            say('back_off')
            end = self.now() + 3 * clearance / 0.03 + 3.0
            last = [self.now()]
            p_off = self.pose_now()

            def far():
                x = self.latest(0.4)
                if x is not None:
                    last[0] = self.now()
                return x is not None and x[0] - DOCK_PITCH >= clearance
            ok = self.run(end - self.now(), lambda: self.drive(-0.03, 0.0), until=far)
            self.drive(0.0, 0.0)
            p_end = self.pose_now()
            off = 0.0 if p_off is None or p_end is None else math.dist(p_off[:2], p_end[:2])
            say('close')
            self.hook(0.0)                                    # read closed before saying so (the hook stays closed while
            if need_pot:
                hk, t_close = None, self.now() + 3.0          # the train drives): a slow servo and a hotspot outage left
                while rclpy.ok() and self.now() < t_close and not self.hook_closed(hk):   # it at 17-51 deg when the
                    hk = self.hook_now(0.5)                   # skill said separated
                closed = self.hook_closed(hk)
            else:
                self.run(0.6, lambda: self.drive(0.0, 0.0))
                hk, closed = None, True
            g_ = self.gap_now(0.5)
            res.gap_mm = float('nan') if g_ is None else float(g_ * 1000)
            res.leader_moved_mm = float(moved() * 1000)
            # released and seen (or backed by its wheels) as far as clearance: apart, though the last look after the
            # hook closed saw no tag (MuJoCo calibration world 101: FAILED said latched, the mission drove the two as
            # one train, they met and ABDOMEN tipped); a last look that sees them closer still counts
            res.separated = bool((ok or off >= clearance) and (g_ is None or g_ >= clearance - 0.02))
            res.outcome = ('separated' if closed else f'separated, but the hook does not read closed '
                           f'({"no reading" if hk is None else f"{hk[0]:.1f} deg"})') if res.separated else \
                'backed off but the gap was not seen'
            res.code = (SkillCode.OK if closed else SkillCode.HARDWARE) if res.separated else SkillCode.FAILED
            (goal.succeed if res.separated else goal.abort)()
            return res
        finally:
            self._cam_off()
            self.drive(0.0, 0.0)
            self.leader, self.hook_deg = None, None

    def feedback(self, goal, fb, phase, est=None):
        fb.phase = phase
        if est is not None:
            fb.gap_mm, fb.offset_mm = float((est[0] - DOCK_PITCH) * 1000), float(est[1] * 1000)
        goal.publish_feedback(fb)

    def look_around(self, t_end, room=None):
        """Turn slowly to +-12 deg and back (odometry heading), then creep in 40 mm (less when the estimate leaves less
        room to the leader) and turn again, then back off 100 mm and turn again, until a sighting. True when seen."""
        seen = lambda: self.latest(0.3) is not None
        start = self.pose_now()
        if start is None:
            return False

        def turn_to(yaw):
            while rclpy.ok() and self.now() < t_end:
                self.hold_leader()
                if seen():
                    return True
                err = (yaw - self.pose_now()[2] + math.pi) % (2 * math.pi) - math.pi
                if abs(err) < math.radians(1):
                    return False
                self.drive(0.0, math.copysign(0.2, err))
                time.sleep(0.02)
            return False

        def move(dist):
            p0, t_stop = self.pose_now(), min(t_end, self.now() + abs(dist) / self.P('v_min') + 2.0)   # blocked: give up
            while rclpy.ok() and self.now() < t_stop and math.dist(p0[:2], self.pose_now()[:2]) < abs(dist):
                self.hold_leader()
                if seen():
                    return True
                self.drive(math.copysign(self.P('v_min'), dist), 0.0)
                time.sleep(0.02)
            return False
        h0 = start[2]
        ahead = 0.04 if room is None else min(0.04, room - 0.01)
        for step in [0.0] + [ahead] * (ahead > 0.005) + [-0.10]:  # here; up to 40 mm in; then back 100 mm
            if step and move(step):
                break
            if any(turn_to(h0 + math.radians(a)) for a in (12, -12, 0)):
                break
        self.drive(0.0, 0.0)
        return seen() or self.latest(1.0) is not None

    def approach(self, goal, fb, t_end):
        """Drive onto the leader's axis until 4 mm short. '' or why not.
        Slip: the sightings are placed with our odometry, so wheels that turn while the robot does not move (a skid on a
        tile's seam lifting a drive wheel) walk the estimate in: a follower said "at the leader" 9-190 mm short. Every
        0.1 s the odometry's travel over the last second is set against how much nearer the camera saw the leader come;
        wheels that turned 15 mm while it came less than 40 % of that nearer are slipping: stop, and place the leader
        afresh from new sightings. Three slips without coming 10 mm nearer: stuck on the floor."""
        log = self.get_logger()
        t0 = self.now()
        last_seen = None                                          # our odometry pose at the last sighting
        moved = lambda p: 0.0 if p is None or self.pose_now() is None else math.dist(p[:2], self.pose_now()[:2])
        trail, travel, last, slips = deque(maxlen=40), 0.0, self.pose_now(), []   # (time, travel, camera gap); gaps at slips
        best, t_best = math.inf, t0                               # the nearest the estimate has put us, and when
        while rclpy.ok() and self.now() < t_end:
            self.hold_leader()
            e = self.leader_now()
            if self.latest(0.5) is not None:
                last_seen = self.pose_now()
            p, now = self.pose_now(), self.now()
            if p is not None and last is not None:
                travel += math.dist(p[:2], last[:2])
            last = p
            if not trail or now - trail[-1][0] >= 0.1:
                d = self.latest(0.3)
                trail.append((now, travel, None if d is None else d[0] - DOCK_PITCH))
                old = next((q for q in trail if now - q[0] <= 1.0), None)
                if old is not None and now - old[0] >= 0.9 and old[2] is not None and trail[-1][2] is not None \
                        and travel - old[1] > 0.015 and old[2] - trail[-1][2] < 0.4 * (travel - old[1]):
                    slips.append(trail[-1][2])
                    log.info(f'slipping: the wheels went {(travel - old[1]) * 1000:.0f} mm in 1 s, the leader came '
                             f'{(old[2] - trail[-1][2]) * 1000:.0f} mm nearer: placing it afresh')
                    if len(slips) >= 3 and slips[0] - slips[-1] < 0.01:
                        self.drive(0.0, 0.0)
                        return 'stuck on the floor'
                    with self.lock:
                        self.obs.clear()                          # placed with the odometry that slipped
                    trail.clear()
                    self.drive(0.0, 0.0)
                    t0 = self.now() - 1.0                         # new sightings within 0.5 s, before looking around
                    best, t_best = math.inf, self.now()
                    continue
            if e is None:                                         # not seen yet: wait, then look around
                if self.now() - t0 < 1.5:
                    self.drive(0.0, 0.0)
                    time.sleep(0.02)
                    continue
                if not self.look_around(t_end):
                    return 'never saw the tag'
                log.info('found the tag by looking around')
                best, t_best = math.inf, self.now()
                continue
            x, y, yaw = e                                         # the leader, in our frame
            gp = x - DOCK_PITCH                                   # how far we are from docked
            self.feedback(goal, fb, 'approach', e)
            in_sight = self.latest(0.5) is not None
            if not in_sight and moved(last_seen) > self.P('blind_travel_mm') / 1000:
                self.drive(0.0, 0.0)
                if not self.look_around(t_end, room=gp):
                    return 'lost the tag'
                log.info('saw the tag again by looking around')
                last_seen = self.pose_now()
                best, t_best = math.inf, self.now()
                continue
            if gp < best - 0.003:
                best, t_best = gp, now
            elif gp < 0.03 and now - t_best > 4.0:                # near and no nearer for 4 s: held at its entry, off
                self.drive(0.0, 0.0)                              # its axis (arrived 10-14 mm short at 5-7 deg and
                log.info(f'no nearer than {best * 1000:.0f} mm in 4 s: held at the entry')   # pushed 30 s at it)
                return 'at the leader but not lined up'
            if gp < 0.004:
                d = self.latest(0.3)
                if d is not None and d[0] - DOCK_PITCH > gp + 0.008:   # the camera sees it farther: the odometry slipped
                    log.info(f'at the leader by the estimate ({gp * 1000:.1f} mm), the camera sees {(d[0] - DOCK_PITCH) * 1000:.1f} mm: '
                             'placing it afresh')
                    with self.lock:
                        self.obs.clear()
                    t0 = self.now() - 1.0
                    best, t_best = math.inf, self.now()
                    continue
                if not in_sight and (abs(y) * 1000 > self.P('blind_offset_mm') or abs(math.degrees(yaw)) > self.P('blind_yaw_deg')):
                    return 'at the leader but not lined up'
                log.info(f'at the leader: {gp * 1000:.1f} mm, {y * 1000:+.1f} mm across, {math.degrees(yaw):+.1f} deg '
                         f'({len(self.obs)} sightings{"" if in_sight else ", tag out of sight"}): push')
                return ''
            c, s = math.cos(yaw), math.sin(yaw)                   # ourselves in the leader's frame
            fy, fyaw = -(-s * x + c * y), -yaw
            fy += DOCK_PITCH / 2 * math.sin(fyaw)                 # our front, not our axle, onto the leader's axis: the
            # tag's place is seen to 0.4 mm but its yaw only to 3-4 deg, and that yaw puts our axle off the axis by
            # 4 mm per degree-and-a-half at the entry (the tag is 75 mm + the gap ahead of the axle), our front by
            # the gap alone: followers steering their axle on arrived 14-25 mm across and were held at the entry
            L = max(0.04, 0.08 - 0.8 * gp)                        # line up while far (40 mm), gently near the leader (80)
            v = min(self.P('v_max'), max(self.P('v_min'), 0.5 * gp)) if in_sight else self.P('v_min')   # blind: creep
            al = max(-0.35, min(0.35, math.atan2(-fy, L))) - fyaw  # meet the axis at 20 deg at most: the tag stays in view
            self.drive(v, 2 * v * math.sin(al) / L)
            time.sleep(0.02)
        return 'timed out'

    def stalled(self):
        """Both wheels turning at under a third of what seat_speed asks."""
        w = self.P('seat_speed') / WHEEL_RADIUS / 3
        return abs(self.wheel_vel[0]) < w and abs(self.wheel_vel[1]) < w

    def seat(self):
        """Drive in on the speed loop until the wheels stop against the leader, close the hook while pushing; then
        re-seat once. Returns (gap mm, across mm, yaw deg) the camera reads while still pushing in, the hook closed. A speed command, not a duty: the loop raises the duty until the wheels turn, whatever the gearbox
        friction or the battery (a fixed duty 0.4 under 25 % gearbox friction never moved, and the claw closed on the
        catch sleeve 3-7 mm short); against the leader it pushes with all it has."""
        v = self.P('seat_speed')
        act = lambda: self.drive(v, 0.0)
        w0 = self.wheel_pos                                       # under way first: a gearbox that sticks takes the
        turned = lambda: sum(a - b for a, b in zip(self.wheel_pos, w0)) / 2   # loop ~0.5-1 s to free (stopped 0.1 s
        self.run(2.0, act, until=lambda: turned() > 0.1)          # after a fixed 0.5 s, 4 mm short: the claw closed on
        t0 = self.now()                                           # the sleeve), and from rest its encoders first turn
                                                                  # through the gearbox's play (up to 0.05 rad) with the
                                                                  # wheels still: a pair then read "stopped" 3.7 mm short
        stopped = self.run(3.0, act, until=self.stalled)
        self.get_logger().info(f'pushed {"until the wheels stopped" if stopped else "3 s without stopping"} ({self.now() - t0:.1f} s); close, re-seat')
        self.hook(0.0)
        self.run(0.6, act)
        self.hook(HOOK_OPEN_DEG)                                  # re-seat: open fully, push in, close while pushing
        self.run(0.5, act)
        self.hook(0.0)
        self.run(0.3, act)
        t1 = self.now()
        self.run(0.7, act)                                        # pushed in, the hook closed: how far in are we?
        s = np.array(self.samples(t1)).reshape(-1, 3)
        self.run(0.3, lambda: self.drive(0.0, 0.0))
        if len(s) < 2:
            return (float('nan'),) * 3
        return (np.median(s[:, 0]) - DOCK_PITCH) * 1000, np.median(s[:, 1]) * 1000, math.degrees(np.median(s[:, 2]))

    def pull_test(self, goal, fb):
        """Pull back on a raw duty rising from 0.3 to pull_duty over pull_ramp_s, then held for pull_s, and compare the
        camera's gap standing before with the frames of the last 0.3 s at full pull (latched: within the catch's play,
        under 4 mm; free: far beyond draw_away_mm). A duty, not the speed loop: its integrator takes long to beat
        gearbox friction, and a free follower that has not moved yet passes as latched. Returns (latched, drawn mm,
        (seated gap mm, across mm, yaw deg) from the frames before)."""
        self.feedback(goal, fb, 'pull_test')
        self.pulling = True           # the wheels spin against the hook: odometry (and wheel heading, CHEST without an
        try:                          # IMU) runs off, so no window from it (CHEST saw 0 tags in its pull) and no sightings
            return self._pull_test()  # placed with it afterwards
        finally:
            self.pulling = False
            with self.lock:
                self.obs.clear()

    def _pull_test(self):
        t0 = self.now()
        self.run(1.8, lambda: self.drive(0.0, 0.0), until=lambda: len(self.samples(t0)) >= 2)
        before = np.array(self.samples(t0)).reshape(-1, 3)
        d0, d1, ramp = 0.3, self.P('pull_duty'), self.P('pull_ramp_s')
        t1 = self.now()
        self.run(ramp, lambda: self.push(-(d0 + (d1 - d0) * min(1.0, (self.now() - t1) / ramp))))
        t2 = self.now()
        self.run(self.P('pull_s'), lambda: self.push(-d1))
        during = self.gap_samples(max(t2, self.now() - 0.8))
        self.run(0.3, lambda: self.push(0.0))
        self.run(0.2, lambda: self.drive(0.0, 0.0))
        nan3 = (float('nan'),) * 3
        if len(before) < 2 or not during:
            self.get_logger().warn(f'pull test: too few tag sightings ({len(before)} before, {len(during)} during)')
            return False, float('nan'), nan3
        drawn = (np.median(during) - np.median(before[:, 0])) * 1000
        seat = ((np.median(before[:, 0]) - DOCK_PITCH) * 1000, np.median(before[:, 1]) * 1000, math.degrees(np.median(before[:, 2])))
        return bool(drawn < self.P('draw_away_mm')), drawn, seat

    def back_off(self, goal, fb):
        self.feedback(goal, fb, 'back_off')
        self.run(4.0, lambda: self.drive(-0.03, 0.0))            # 120 mm: room to line up again
        self.run(0.3, lambda: self.drive(0.0, 0.0))


def main():
    rclpy.init()
    node = DockServer()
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

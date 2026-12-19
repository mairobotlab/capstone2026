"""The docked train as one body: every member runs the same motion plan on its own, at the same time.

Docked, the robots are held together only by hooks; each still has its own Pi, motors and sensors. Sending each one its
velocity over the network makes them disagree whenever a message is late: a hotspot's 0.2-0.8 s outage left some
modules turning after the others had stopped (the train overshot a 90 deg turn by 2-7 deg and stretched its docks to the
end of the latch's play). So a motion is a plan (mascot_interfaces/TrainPlan: a straight run or a turn on the spot,
with its speed limits and a start time) sent once; each member's train_agent drives it from the start time, and the
network only has to carry the plan and, 20 times a second, what each member says (TrainStatus).

The members are one rigid body with a motor at each wheel: any member insisting on its own idea of where the train is
fights the others through the docks. Wheels a percent off their size make each member's odometry differ by millimetres
per metre, and gyros differ by their scale error (uncalibrated, up to 3 %: 5 deg between two members after 90 deg,
which drew a dock 5.8 mm). So every member steers by the same measure of how far the train has gone: the mean of the
members' progress, each as it last said it plus what this member has moved since the moment that one measured it (its
status stamp; the robots' clocks agree, as the plan's start time needs), so a status held by an outage costs nothing
(paired with when it arrived instead, one held 0.8 s made the train's progress lag 64 mm). The mean, not the first
member's alone: wheels of different sizes still pull at each other, and the one that slips reads long while the one
dragged reads short (steering by one member, 2-robot trains with worst-case wheels, 2 % off, ended runs 6-8 % short);
the gyros' scale errors, of either sign, partly cancel too. A member without an IMU (no_imu: the real CHEST, its IMU
holds the I2C bus) measures a turn by its wheels, which slip in a docked turn (the end members slide sideways, the
wheels spin): CHEST read 62.6 deg where the train had turned about 40. On a turn its measure is left out of the mean
(unless no member has an IMU), and it is not stopped for differing from the train: it drives on the others' measure.

Each member drives the planned speed, capped so it can still brake to a stop where the train is to end up
(sqrt(2 x acceleration x what is left, less what the drives run on for react_s)), and holds once within
stop_tol_m / stop_tol_deg: by the distance left, not by the clock. A docked train turning on the spot is torque-limited
(its end members slide sideways): three robots with worst-case motors (gearbox friction, a low battery) turn at
0.06-0.13 rad/s at full duty, and take up to 2 s to break free. A clock-driven plan they could not keep to ended its
turns 2 deg late or early and its runs 5 % short; this one goes as fast as the train can and stops where it should.
Holding brakes at once (the base drops a move's stored effort when a hold begins).

A member says it is ready once it has heard every other member about the plan, and starts only if by the start time
every other member has said it is ready: otherwise the plan stops before anyone moves (a train started by some of its
members drags the others; with a one-phase start, a member whose hotspot link held what the others said stood still
while they, having heard it, started). A member that hears a plan after its start refuses it. While the plan runs,
a member stops it for everyone (state aborted; it eases off over stop_s) when
  - the train has not moved stall_m / stall_deg for stall_run_s / stall_turn_s (something holds it; a turn takes up to
    2 s to break free),
  - the member has moved diverge_m / diverge_deg other than the train (it is dragged, or jammed),
  - the plan has taken three times as long as planned and 10 s more (planned at no faster than WATCH, the limits used
    before: worst drives turn a docked three at 0.06-0.13 rad/s whatever a plan asks, and judged at the plan's own
    0.5 rad/s, a 90 deg turn still 19 deg short after 22 s was stopped),
  - it is a follower and its camera sees its leader's tag drawn more than gap_max_mm further than before the start (a
    dock stretching: the latch's play is 3.3 mm; against its own reading at rest, since a reading this close is off
    by a millimetre or two),
  - another member stops it, or has said nothing for silent_max_s (its computer or battery gone: longer than a
    hotspot outage).

    ros2 run mascot_skills train_agent --ros-args -p robot:=chest -p "mount_rpy_deg:=[0.3,-0.1,0.4]"
    run_plan(node, [head, chest, abdomen], distance_m=0.3)          # from a skill: send a plan, wait for the result

In simulation, messages from the other robots can arrive as over a hotspot (net_* parameters: late, lost, held in an
outage); on the robots these are zero.
"""
import bisect
import heapq
import itertools
import math
import time

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from mascot_base.control import clamp_twist
from mascot_base.robot import DOCK_PITCH, REST_PITCH_DEG, TAG_IDS
from mascot_base.ros_io import every, rgb_of
from mascot_interfaces.msg import TrainPlan, TrainStatus
from mascot_perception.camera import FloorCamera
from mascot_perception.tags import find, leader_pose
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Empty, Float64MultiArray

NET = ('latency_s', 'jitter_s', 'drop', 'spike', 'spike_s', 'outage_every_s', 'outage_s')


def trapezoid(total, v_max, a_max):
    """Position and speed along a trapezoidal (or triangular) profile covering |total|: (T, f(t) -> (s, v))."""
    d, sgn = abs(total), 1.0 if total >= 0 else -1.0
    ta = v_max / a_max
    if a_max * ta * ta >= d:                                # never reaches v_max: a triangle
        ta = math.sqrt(d / a_max)
        v_top, tc = a_max * ta, 0.0
    else:
        v_top, tc = v_max, (d - a_max * ta * ta) / v_max
    T = 2 * ta + tc

    def f(t):
        t = min(max(t, 0.0), T)
        if t < ta:
            s, v = 0.5 * a_max * t * t, a_max * t
        elif t < ta + tc:
            s, v = 0.5 * a_max * ta * ta + v_top * (t - ta), v_top
        else:
            r = T - t
            s, v = d - 0.5 * a_max * r * r, a_max * r
        return sgn * s, sgn * v
    return T, f


WATCH = (0.08, 0.1, 0.15, 0.15)
JOIN_S = 0.45       # s after the last member began holding a motion's end that every member starts the next one of the
                    # plan (it has to have heard every member's hold by then: statuses 20 a second, MuJoCo's answers
                    # under load p95 0.2-0.44 s; at 0.3 one member of three heard the last hold 0.4 s late in 1 of 31
                    # joins); a member that hears the last hold over LATE_S after that stops the plan
LATE_S = 0.1
JOIN_TOL = (0.003, math.radians(1.0))   # m, rad past its own end a member also holds once every other member holds it:
                    # the members' reckonings differ (0.2-0.3 deg at a turn's end), and one held short of its end by
                    # the others' brakes cannot move the train on (a 120 deg turn, its last member stuck 1.5 s)


def motions(plan):
    """A plan's motions in turn: [(distance m, angle rad)], each a run, or a turn where its distance is 0."""
    return [(plan.distance_m, plan.angle_rad)] + list(zip(plan.then_distance_m, plan.then_angle_rad))


def watch_time(goal, turn, v_max, a_max, w_max, dw_max):
    """A plan's time for the too-slow watch: its trapezoid at its own limits or WATCH's, whichever are slower."""
    return trapezoid(goal, *((min(w_max, WATCH[2]), min(dw_max, WATCH[3])) if turn else (min(v_max, WATCH[0]), min(a_max, WATCH[1]))))[0]


def at(hist, ts):
    """The value at time ts in hist [(t, value), ...] (ascending t), between samples linearly; before the first sample
    (we had not started) 0, after the last the last."""
    i = bisect.bisect_left(hist, (ts,))
    if i == 0:
        return 0.0 if not hist or ts < hist[0][0] else hist[0][1]
    if i == len(hist):
        return hist[-1][1]
    (ta, va), (tb, vb) = hist[i - 1], hist[i]
    return va + (vb - va) * (ts - ta) / (tb - ta) if tb > ta else vb      # a slow simulation repeats a clock value


def speed(left, tau, rate, v_max, a_max, creep, react_s, smooth=False):
    """The speed to drive with `left` still to go (negative: past the end), `tau` s after the start, moving at `rate`:
    the planned speed, capped so the train can still brake to the end, never below creep (breaking free takes it).
    smooth: capped by the run-on at the command itself (u react_s + u^2 / 2a = left), not at the measured rate: the
    rate's cap drops the command to creep whenever the train moves near the end and raises it once it has stopped (a
    docked three took ~1 s over its last 25 mm in 0.3 s jerks, MuJoCo 2026-10-15). Only for an end loose enough that
    the members, each holding on its own reckoning, all get there: on a smooth approach they hold at different moments,
    and a 180 deg turn's last member, its others held first, stopped 0.2-1 deg short of its 0.2 deg end, stuck."""
    if smooth:
        cap = a_max * (math.sqrt(react_s * react_s + 2.0 * abs(left) / a_max) - react_s)
    else:
        cap = math.sqrt(2.0 * a_max * max(abs(left) - abs(rate) * react_s, 0.0))
    return math.copysign(max(creep, min(v_max, a_max * tau + creep, cap)), left)


class NetEmu:
    """Messages from the other robots as a hotspot delivers them (simulation tests): late, jittered, some lost, all held
    through an outage and then delivered in order. With every parameter zero it passes them straight on."""

    def __init__(self, node, p, seed):
        self.node, self.p, self.rng = node, p, np.random.default_rng(seed)
        self.heap, self.seq, self.last_due, self.outage_end = [], itertools.count(), 0.0, -1.0
        self.next_outage = self.rng.exponential(p['outage_every_s']) if p['outage_every_s'] else math.inf
        if any(p.values()):
            every(node, 0.005, self._release)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def wrap(self, callback):
        if not any(self.p.values()):
            return callback

        def late(msg):
            p, t = self.p, self.now()
            if self.rng.random() < p['drop']:
                return
            due = t + max(0.0, p['latency_s'] + self.rng.normal(0.0, p['jitter_s']))
            if self.rng.random() < p['spike']:
                due += p['spike_s']
            while p['outage_every_s'] and self.next_outage <= due:
                start = self.next_outage
                self.outage_end = start + p['outage_s']
                self.next_outage = start + p['outage_s'] + self.rng.exponential(p['outage_every_s'])
            if self.outage_end - p['outage_s'] <= due < self.outage_end:
                due = self.outage_end
            self.last_due = max(self.last_due, due)
            heapq.heappush(self.heap, (self.last_due, next(self.seq), callback, msg))
        return late

    def _release(self):
        t = self.now()
        while self.heap and self.heap[0][0] <= t:
            _, _, cb, msg = heapq.heappop(self.heap)
            cb(msg)


def train_measure(said, turn, no_imu):
    """How far the train has gone: the mean of its members' progress (robot: m or rad); on a turn, of the members with
    an IMU when there are any (no_imu: those turning by their wheels). Returns (progress, whether by IMUs alone)."""
    gyro = [v for r, v in said.items() if not (turn and r in no_imu)]
    return float(np.mean(gyro or list(said.values()))), bool(gyro) and turn and len(gyro) < len(said)


class TrainAgent(Node):
    def __init__(self):
        super().__init__('train_agent')
        P = dict(robot='head', mount_rpy_deg=[0.0, 0.0, 0.0], lean_deg=REST_PITCH_DEG, react_s=0.3,
                 stop_tol_m=0.001, stop_tol_deg=0.2, creep_mps=0.01, creep_radps=0.02,
                 stall_m=0.005, stall_deg=1.0, stall_run_s=1.5, stall_turn_s=4.0, diverge_m=0.03, diverge_deg=15.0,
                 stop_s=0.3, gap_max_mm=8.0, settle_s=0.1, silent_max_s=1.5,
                 camera_hz=5.0, net_seed=0, no_imu='', **{f'net_{k}': 0.0 for k in NET})
        for k, v in P.items():
            self.declare_parameter(k, v)
        self.P = lambda k: self.get_parameter(k).value
        self.robot = self.P('robot')
        self.no_imu = {s.strip() for s in str(self.P('no_imu')).split(',') if s.strip()}   # members turning by their wheels
        ns = f'/{self.robot}'
        self.net = NetEmu(self, {k: float(self.P(f'net_{k}')) for k in NET}, int(self.P('net_seed')))
        self.plan, self.state, self.reason = None, 'idle', ''
        self.heard = {}                         # member: when it last spoke about the running plan
        self.said = {}                          # member: the state it last said for the running plan
        self.said_at = {}                       # member: (its progress as it last said, when it measured it, of which
                                                # of the plan's motions)
        self.held_at = {}                       # member: (which motion, when it began holding its end)
        self.moves, self.seg, self.seg_start = [], 0, 0.0   # the plan's motions, which one runs, since when
        self.hist = []                          # (t, our progress) over the last 3 s: ours when another member measured
        self.pose, self.rate, self.p0, self.T, self.T_watch = None, 0.0, None, 0.0, 0.0
        self.progress = self.remaining = 0.0
        self.mark = (0.0, 0.0)                  # (when, the train's progress) at its last real move: stall watch
        self.t_hold = None                      # when we reached the end and began to hold
        self.gaps, self.gap0, self.K, self.D, self.last_frame = [], None, None, None, 0.0
        self.hold_until = self.t_stop = 0.0
        self.last_u = self.u_stop = (0.0, 0.0)
        self.cmd = self.create_publisher(Twist, f'{ns}/cmd_vel', 10)
        self.cmd_drive = self.create_publisher(Float64MultiArray, f'{ns}/cmd_drive', 10)
        self.pub = self.create_publisher(TrainStatus, '/train/status', 20)
        self.create_subscription(TrainPlan, '/train/plan', self.net.wrap(self._plan), 10)
        self.create_subscription(TrainStatus, '/train/status', self.net.wrap(self._status), 50)
        self.create_subscription(Odometry, f'{ns}/odom', self._odom, 20)
        self.halted = False                     # the operator's Stop: plans refused until /train/resume
        self.create_subscription(Empty, '/train/stop', self._halt, 10)
        self.create_subscription(Empty, '/train/resume', lambda _: setattr(self, 'halted', False), 10)
        self.create_subscription(CameraInfo, f'{ns}/camera/camera_info', self._info, 2)
        self._img_cg = MutuallyExclusiveCallbackGroup()   # its own thread: finding the tag must never hold up the drive
        self._img_sub = None                              # subscribed lazily only when a follower runs a plan (saves ~75% Pi 4 idle CPU)
        self.last_tick = None
        every(self, 0.02, self._tick)
        every(self, 0.05, self._say)
        self.get_logger().info(f'{ns} train agent ready')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------------------------------------------------------- inputs
    def _odom(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))
        turn = self.plan is not None and self.moves[self.seg][0] == 0.0
        self.rate = m.twist.twist.angular.z if turn else m.twist.twist.linear.x

    def _info(self, m):
        self.K, self.D = np.array(m.k, float).reshape(3, 3), np.array(m.d, float)

    def leader(self):
        """The robot we follow in the running plan's train, or None (we lead it)."""
        if self.plan is None or self.robot not in self.plan.members:
            return None
        i = list(self.plan.members).index(self.robot)
        return self.plan.members[i - 1] if i > 0 else None

    def _image(self, m):
        lead = self.leader()
        if self.state not in ('waiting', 'ready', 'running') or lead is None or self.K is None or self.now() - self.last_frame < 1 / self.P('camera_hz'):
            return
        self.last_frame = self.now()
        gray = cv2.cvtColor(rgb_of(m), cv2.COLOR_RGB2GRAY)
        c = find(gray, want=TAG_IDS[lead]).get(TAG_IDS[lead])
        if c is None:
            return
        p = leader_pose(c, FloorCamera(self.K, self.D, mount_rpy_deg=tuple(self.P('mount_rpy_deg')), lean_deg=self.P('lean_deg')))
        if p is not None:
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.gaps = [g for g in self.gaps if t - g[0] < 0.6] + [(t, (p[0] - DOCK_PITCH) * 1000)]

    def _cam_on(self):
        if self._img_sub is None:
            self._img_sub = self.create_subscription(Image, f'/{self.robot}/camera/image_raw', self._image, 2,
                                                     callback_group=self._img_cg)

    def _cam_off(self):
        if self._img_sub is not None:
            self.destroy_subscription(self._img_sub)
            self._img_sub = None

    def _plan(self, m):
        if self.robot not in m.members or (self.plan is not None and m.id == self.plan.id):
            return
        self.plan, self.state, self.reason, self.gaps, self.gap0 = m, 'waiting', '', [], None
        self.progress = self.remaining = 0.0
        self.heard, self.said, self.said_at, self.t_hold, self.hist = {self.robot: self.now()}, {}, {}, None, []
        self.moves, self.seg, self.held_at = motions(m), 0, {}
        self.seg_start = m.start.sec + m.start.nanosec * 1e-9
        self._times()
        say = lambda d, a: 'turn %.1f deg' % math.degrees(a) if d == 0.0 else 'run %.3f m' % d
        self.get_logger().info(f'plan {m.id}: {", then ".join(say(*v) for v in self.moves)} in {self.T:.1f} s at best (the first), '
                               f'members {list(m.members)}')
        if self.halted:
            self.stop('aborted', 'halted by the operator')
        elif self.now() > m.start.sec + m.start.nanosec * 1e-9:
            self.stop('aborted', f'{self.robot} heard the plan after its start')
        else:
            if self.leader() is not None:
                self._cam_on()
            self.ready()                                            # says so at once: the start waits for the answers

    def _halt(self, _):
        """The operator's Stop (/train/stop, std_msgs/Empty): the running plan stopped for everyone, easing off as any
        stop, and every plan refused until /train/resume."""
        self.halted = True
        self.get_logger().warn(f'/{self.robot}: halted by the operator')
        if self.plan is not None and self.state in ('waiting', 'ready', 'running'):
            self.stop('aborted', 'halted by the operator')

    def ready(self):
        """Waiting, and every member heard about the plan: ready. Either way, say it at once (not at the next status, up
        to 50 ms later: the plan's start waits for these answers, 0.4-0.6 s at a hotspot's worst)."""
        if self.state == 'waiting' and all(r in self.heard for r in self.plan.members):
            self.state = 'ready'
        self._say()

    def _status(self, m):
        if self.plan is None or m.plan_id != self.plan.id or m.robot == self.robot or m.robot not in self.plan.members:
            return                                  # (another set's plan may have the same id: ids are ms of sim time)
        new = m.robot not in self.heard
        self.heard[m.robot] = self.now()
        self.said[m.robot] = m.state
        self.said_at[m.robot] = (m.progress, m.stamp.sec + m.stamp.nanosec * 1e-9, m.segment)
        if m.held.sec or m.held.nanosec:
            self.held_at[m.robot] = (m.segment, m.held.sec + m.held.nanosec * 1e-9)
        if m.state == 'aborted' and self.state in ('waiting', 'ready', 'running'):
            self.stop('aborted', f'{m.robot} stopped: {m.reason}')
        elif new and self.state == 'waiting':
            self.ready()

    # ---------------------------------------------------------------- acting
    def stop(self, state, reason=''):
        """Done or stopped: ease off over stop_s (a docked train stopped dead pries at its docks), hold a moment, then
        let the driver time out."""
        self._cam_off()
        self.state, self.reason = state, reason
        self.t_stop, self.u_stop = self.now(), self.last_u
        self.hold_until = self.t_stop + self.P('stop_s') + 1.0
        if state == 'aborted':
            self.get_logger().warn(f'plan {self.plan.id} stopped: {reason}')
        self._say()

    def drive(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = clamp_twist(v, w)
        self.last_u = (t.linear.x, t.angular.z)
        self.cmd.publish(t)

    def drive_to(self, kind, u, gx, gy, g_yaw, accel):
        """A plan's move: speed u (m/s, or rad/s for a turn, kind 1) and where it ends in our odometry (the line through
        (gx, gy) across heading g_yaw; a turn: heading g_yaw), for the base to brake to on its own (mascot_base cmd_drive)."""
        v, w = clamp_twist(0.0 if kind else u, u if kind else 0.0)
        self.last_u = (v, w)
        self.cmd_drive.publish(Float64MultiArray(data=[float(kind), w if kind else v, float(gx), float(gy), float(g_yaw), float(accel)]))

    def _tick(self):
        t = self.now()
        if self.state == 'running' and self.last_tick is not None and t - self.last_tick > 0.2:
            self.get_logger().warn(f'{t - self.last_tick:.2f} s since the last tick (the driver stops at 0.5 s)')
        self.last_tick = t
        if self.state in ('idle', 'done', 'aborted'):
            if t < self.hold_until:
                k = max(0.0, 1.0 - (t - self.t_stop) / self.P('stop_s'))
                v0, w0 = self.u_stop
                self.drive(v0 * k, w0 * k)
            return
        pl = self.plan
        start = pl.start.sec + pl.start.nanosec * 1e-9
        if self.state in ('waiting', 'ready'):
            if t < start or self.pose is None:
                return
            unready = [r for r in pl.members if r != self.robot and self.said.get(r) not in ('ready', 'running')]
            if self.state != 'ready' or unready:
                return self.stop('aborted', f'not ready by the start: {", ".join(unready) or self.robot}')
            self.state, self.p0, self.gap0, self.mark = 'running', self.pose, self.gap(), (t, 0.0)   # the dock at rest
        tau = t - self.seg_start
        dist, ang = self.moves[self.seg]
        turn = dist == 0.0
        x, y, yaw = self.pose
        x0, y0, yaw0 = self.p0
        if turn:
            self.progress = self.progress + (((yaw - yaw0) - self.progress + math.pi) % (2 * math.pi) - math.pi)   # unwrapped
        else:
            self.progress = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
        self.hist = [h for h in self.hist if t - h[0] < 3.0] + [(t, self.progress)]
        said = {self.robot: self.progress, **{r: p + self.progress - at(self.hist, ts) if k == self.seg else self.progress
                                              for r, (p, ts, k) in self.said_at.items()}}   # (one not heard on this
        train, by_imu = train_measure(said, turn, self.no_imu)                                # motion yet: with us)
        goal = ang if turn else dist
        sg = 1.0 if goal >= 0 else -1.0
        self.remaining = sg * (goal - train)
        tol_m = pl.stop_tol_m if pl.stop_tol_m > 0.0 else self.P('stop_tol_m')     # (the mission's own runs: looser)
        tol = math.radians(self.P('stop_tol_deg')) if turn else tol_m
        if self.t_hold is None and abs(self.remaining) <= tol:
            self.t_hold = t                                         # there: hold from now on (a gyro's bias drifts on)
        elif (self.t_hold is None and self.seg < len(self.moves) - 1 and abs(self.remaining) <= tol + JOIN_TOL[turn]
              and all(self.held_at.get(r, (-1,))[0] == self.seg for r in pl.members if r != self.robot)):
            self.t_hold = t                                         # every other member holds it: so do we
        if self.t_hold is not None:
            u = 0.0
        elif turn:
            u = sg * speed(self.remaining, tau, self.rate, pl.w_max, pl.dw_max, self.P('creep_radps'), self.P('react_s'))
        else:
            u = sg * speed(self.remaining, tau, self.rate, pl.v_max, pl.a_max, self.P('creep_mps'), self.P('react_s'),
                           smooth=pl.stop_tol_m > 0.0)       # (the mission's runs, 5 mm: members' reckonings differ ~1)
        # where this member's move ends, in its own odometry: as far on from where it is as the train still has to go
        # (the base stops there by itself, every 20 ms, should this tick's successor come late)
        own = self.progress + sg * self.remaining
        if turn:
            self.drive_to(1, u, 0.0, 0.0, yaw0 + own, pl.dw_max)
        else:
            self.drive_to(0, u, x0 + own * math.cos(yaw0), y0 + own * math.sin(yaw0), yaw0, pl.a_max)
        step, stall_s = (math.radians(self.P('stall_deg')), self.P('stall_turn_s')) if turn else (self.P('stall_m'), self.P('stall_run_s'))
        if abs(train - self.mark[1]) >= step:
            self.mark = (t, train)
        unit = (lambda a: f'{math.degrees(a):.1f} deg') if turn else (lambda d: f'{d * 1000:.0f} mm')
        if self.t_hold is None and t - self.mark[0] > stall_s:
            return self.stop('aborted', f'the train has not moved {unit(step)} in {stall_s:.1f} s')
        if (not (turn and self.robot in self.no_imu and by_imu)
                and abs(self.progress - train) > (math.radians(self.P('diverge_deg')) if turn else self.P('diverge_m'))):
            return self.stop('aborted', f'{self.robot} moved {unit(self.progress)}, the train {unit(train)}')
        if tau > 3 * self.T_watch + 10.0:
            return self.stop('aborted', f'still {unit(self.remaining)} to go after {tau:.0f} s')
        silent = [r for r in pl.members if r != self.robot and t - self.heard.get(r, t) > self.P('silent_max_s')]
        if silent:
            return self.stop('aborted', f'no word from {", ".join(silent)} for {self.P("silent_max_s"):.1f} s')
        gap = self.gap()
        if gap is not None and self.gap0 is not None and gap - self.gap0 > self.P('gap_max_mm'):
            return self.stop('aborted', f'dock to {self.leader()} drawn {gap - self.gap0:.1f} mm')
        if self.t_hold is not None and self.seg < len(self.moves) - 1:
            return self._join(t)
        if self.t_hold is not None and t - self.t_hold > self.P('settle_s'):
            self.stop('done')

    def _join(self, t):
        """Holding the end of one of the plan's motions with more to come: every member starts the next at JOIN_S after
        the last of them began holding (each has heard every member's hold by then, and all start together), or stops
        the plan: it heard the last hold over LATE_S after that (the others have gone on), or not every member's hold
        within silent_max_s."""
        held = [self.t_hold] + [h for r, (k, h) in self.held_at.items() if r != self.robot and k == self.seg]
        if len(held) < len(self.plan.members):
            if t - self.t_hold > self.P('silent_max_s'):
                self.stop('aborted', f'not every member held the end of motion {self.seg} within {self.P("silent_max_s"):.1f} s')
            return
        t_next = max(held) + JOIN_S
        if t > t_next + LATE_S:
            return self.stop('aborted', f'{self.robot} heard every member hold motion {self.seg} {t - t_next:.2f} s late')
        if t >= t_next:
            self.seg, self.seg_start, self.p0, self.t_hold = self.seg + 1, t_next, self.pose, None
            self.progress = self.remaining = 0.0
            self.hist, self.mark = [], (t, 0.0)
            self._times()

    def _times(self):
        """The running motion's time at best (T) and for the too-slow watch (T_watch)."""
        m, (dist, ang) = self.plan, self.moves[self.seg]
        turn = dist == 0.0
        self.T = trapezoid(ang if turn else dist, m.w_max if turn else m.v_max, m.dw_max if turn else m.a_max)[0]
        self.T_watch = watch_time(ang if turn else dist, turn, m.v_max, m.a_max, m.w_max, m.dw_max)

    def gap(self):
        """The median of the last 0.6 s of the camera's dock gap readings (mm), or None."""
        return float(np.median([g for _, g in self.gaps])) if len(self.gaps) >= 2 else None

    def _say(self):
        if self.plan is None:
            return
        m = TrainStatus(plan_id=self.plan.id, robot=self.robot, state=self.state, progress=float(self.progress),
                        remaining=float(self.remaining), reason=self.reason)
        g = self.gap()
        m.dock_gap_mm = float('nan') if g is None else g
        m.stamp = self.get_clock().now().to_msg()
        m.segment = self.seg
        if self.t_hold is not None:
            m.held = Time(sec=int(self.t_hold), nanosec=int((self.t_hold % 1) * 1e9))
        self.pub.publish(m)


LEAD_S = 0.5
STARTS = dict(plans=0, long=0, failed=0, ready=[])   # every try sent: how many, with the long lead, failed at their
                                                     # start; ready: s from sending it to every member's 'ready'

def adaptive_lead(lead_s, window=30, least=8):
    """A first try's lead from how long the last plans took to have every member ready (STARTS['ready']: a start
    missed counts as its lead + 0.2 s): their 90th percentile + 0.15 s, within lead_s and 3 x lead_s; lead_s until
    `least` plans have answered. (Before: lead_s, or 3 x lead_s while a third of recent starts failed: in MuJoCo with
    four trials on the machine every member was ready after 0.22-0.48 s, starts failed and 35-87 % of the plans then
    waited 1.5 s. Never under lead_s: at 0.3 s more starts failed, and a member that had set off before it heard the
    others stop left the retried run up to 14 mm long.)"""
    r = STARTS['ready'][-window:]
    if len(r) < least:
        return lead_s
    return min(3 * lead_s, max(lead_s, float(np.percentile(r, 90)) + 0.15))

LIMITS = {1: (0.5, 0.3, 0.5, 0.5), 2: (0.5, 0.3, 0.5, 0.5), 3: (0.5, 0.3, 0.5, 0.5)}
# By how many robots move: run m/s, m/s^2, turn rad/s, rad/s^2; a unit goes as fast as these or its motors allow.
# 2026-10-18: requested straight-line ceiling 0.5 m/s; acceleration and turn limits unchanged. Skills that pass
# v_max explicitly retain their own speed. The MuJoCo validation below used the previous 0.25 m/s ceiling;
# stopping accuracy, train agreement and mission timing at 0.5 m/s still need physical-simulation validation. MuJoCo
# (~/mascot_work/skillsfast/probe; 22 moves, 0.05-1.2 m each way and 5-180 deg, in 4 worlds): docked twos and threes
# ended their runs within 17 mm (1.2 m) and turns within 0.8 deg at these, docks drawn 1.0 mm at most, as at the
# 0.08 m/s and 0.15 rad/s used before (a docked three turns at ~0.44 rad/s; a run takes 1.05 x its profile + 1.9 s, a
# turn 1.14 x + 1.5 s). A robot on its own went at 0.08 m/s and 0.15 rad/s until 2026-10-14: faster, its speed loop
# ran on past the end (runs up to 72 mm off at 0.15 m/s, turns 8 deg at 0.3 rad/s, one went back and forth about its
# end for 20 s). Since its base holds the end point itself (RobotIO cmd_drive: the speed capped to what stops there),
# it keeps these too: MuJoCo, a lone CHEST, the 22 moves x 4 worlds (diagU/n1 n1_drv1): 88 of 88 done, runs within
# 18.6 mm (median 1.9), turns within 0.24 deg (median 0.10). (The mission's own turns go faster: mission.TURN_LIMITS.)


def run_plan(node, members, distance_m=0.0, angle_rad=0.0, v_max=None, a_max=None, w_max=None, dw_max=None, lead_s=LEAD_S,
             plan_id=None, spin=None, tries=3, stop_tol_m=0.0, then=()):
    """Send a plan to the train and wait until every member has ended it (done, aborted, or silent 1.5 s: gone), or 2 s
    after it stopped when a member never had it. lead_s: how far ahead the start is: the plan and every member's answer
    to it take 0.1-0.2 s; a member that hears the plan after its start refuses it and nobody moves. A plan that nobody
    answered, that stopped before anyone moved (every member's progress zero), or at its start (a member not ready by
    then, or hearing it late), is sent again under a new id for what is left of it, up to `tries` times in all, the
    start 3 x lead_s ahead (1.5 s: longer than an outage, 0.8 s): an outage can hold the plan and the answers to it
    longer than the lead, and a delay one way only lets a member that heard everyone ready start and move a few mm
    before it hears the others stop. The first try starts as far ahead as recent plans took to be answered
    (adaptive_lead): a hotspot holding 5 % of its messages 0.3 s each failed nearly every 0.5 s start (the answers
    took 0.6 s), a machine short of CPU a third of them, while 1.5 s every time had been 14 % of a mission. node: an rclpy node
    on the train's clock; spin(seconds) spins it (default: sleep, when something else spins it). stop_tol_m: a run
    ends within this of its distance (0: the agents' own, 1 mm, as the skills need; the mission's runs: a few mm, the
    last mm at creep speed cost ~0.3 s a run). then: motions made after this one in the same plan, [(distance m, angle
    rad)] (each a run, or a turn where its distance is 0): no stop, answer and start between them, only JOIN_S (the
    plan's end is the last one's; a plan stopped on a later one is not sent again).
    Returns {robot: TrainStatus}, the last each member said about the last plan sent."""
    lim = LIMITS[min(len(members), 3)]
    v_max, a_max, w_max, dw_max = (lim[i] if x is None else x for i, x in enumerate((v_max, a_max, w_max, dw_max)))
    for k in range(tries):
        pid = None if plan_id is None else plan_id * tries + k
        lead = adaptive_lead(lead_s) if not k else 3 * lead_s
        last = _run_once(node, members, distance_m, angle_rad, v_max, a_max, w_max, dw_max, lead, pid, spin, stop_tol_m, then)
        stopped = [s for s in last.values() if s.state == 'aborted']
        still = all(abs(s.progress) < 1e-3 and s.segment == 0 for s in last.values())   # (not on a later motion)
        at_start = all('by the start' in s.reason or 'after its start' in s.reason for s in stopped) and \
            all(s.state != 'done' for s in last.values())
        failed = not (last and not (stopped and (still or at_start)))   # (no answer at all: nobody had the plan)
        STARTS['plans'] += 1
        STARTS['long'] += lead > lead_s
        if stopped and at_start:                       # a member not ready by then: it took longer than this lead
            STARTS['failed'] += 1
            STARTS['ready'].append(lead + 0.2)
        if not failed:
            break
        moved = float(np.mean([s.progress for s in last.values()])) if last else 0.0
        if distance_m == 0.0:
            angle_rad -= moved
        else:
            distance_m -= moved
    return last


def _run_once(node, members, distance_m, angle_rad, v_max, a_max, w_max, dw_max, lead_s, plan_id, spin, stop_tol_m=0.0,
              then=()):
    pub = getattr(node, '_train_plan_pub', None) or node.create_publisher(TrainPlan, '/train/plan', 10)
    node._train_plan_pub = pub
    wait = spin or time.sleep
    t_match = time.monotonic() + 3.0                        # a new publisher: the members' subscriptions found first
    while pub.get_subscription_count() < len(members) and time.monotonic() < t_match:   # (discovery under load took
        wait(0.05)                                          # longer than the three sends: nobody had the plan)
    last = {}
    if not getattr(node, '_train_status_sub', None):
        node._train_last, node._train_heard = {}, {}

        def said(m):
            node._train_last[m.robot] = m
            node._train_heard[m.robot] = t = node.get_clock().now().nanoseconds * 1e-9
            if m.state in ('ready', 'running'):
                node._train_ready.setdefault((m.plan_id, m.robot), t)
        node._train_ready = {}
        node._train_status_sub = node.create_subscription(TrainStatus, '/train/status', said, 50)
    # (nothing cleared: every look-up is by this plan's id, and units of one node (the mission's, M2) run plans at once:
    # one unit's start cleared another's 'ready' times, whose members' next 'running' then counted as ready, seconds
    # late, and the lead went to 3 x lead_s for every unit (MuJoCo M2 trials: 65-94 % of plans, ready p95 3.5-4.7 s))
    now = node.get_clock().now().nanoseconds * 1e-9
    start = now + lead_s
    pid = plan_id if plan_id is not None else int(now * 1000) % 2 ** 31
    m = TrainPlan(id=pid, members=list(members), distance_m=float(distance_m), angle_rad=float(angle_rad), v_max=float(v_max),
                  a_max=float(a_max), w_max=float(w_max), dw_max=float(dw_max), stop_tol_m=float(stop_tol_m),
                  then_distance_m=[float(d) for d, _ in then], then_angle_rad=[float(a) for _, a in then])
    m.start = Time(sec=int(start), nanosec=int((start % 1) * 1e9))
    watch = sum(watch_time(a if d == 0.0 else d, d == 0.0, v_max, a_max, w_max, dw_max)   # the members give up 2 s
                for d, a in [(distance_m, angle_rad)] + list(then))                       # before (each motion)
    end = start + 3 * watch + 12.0 + (JOIN_S + 2.0) * len(then)
    for _ in range(3):                                      # sent three times: a lost plan leaves a member behind
        pub.publish(m)
        wait(0.02)
    stopped = None                                          # when we first heard the plan stopped
    while (now := node.get_clock().now().nanoseconds * 1e-9) < end:
        last = {r: s for r, s in node._train_last.items() if s.plan_id == pid and r in members}
        ended = all(s.state in ('done', 'aborted') or now - node._train_heard[r] > 1.5 for r, s in last.items())   # or gone
        if len(last) == len(members) and ended:
            break
        if stopped is None and any(s.state == 'aborted' for s in last.values()):
            stopped = now
        if stopped is not None and ended and now - stopped > 2.0:     # a member that never had the plan stays silent
            break
        wait(0.02)
    ready = [node._train_ready.pop((pid, r), None) for r in members]
    if all(t is not None for t in ready):
        STARTS['ready'].append(max(ready) - (start - lead_s))
    return last


def main():
    rclpy.init()
    node = TrainAgent()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():                  # stopped (SIGINT), a message still arriving finds the context gone
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

"""ROS node: the M1 mission (mission.Mission) on one docked train.

    python -m mascot_mission.mission_node --ros-args -p "members:=[head,chest,abdomen]" -p sets:=1

sets: how many sets the mission has (v2 P9, count-free: each unit's prior of the box count; the robots are never told
how many boxes there are -- v1's boxes:=<n>).

The map frame is members[0]'s base_link where the mission starts (the train stands docked). Subscribes every member's
/<m>/scan and /<m>/odom, and /<members[0]>/objects (mascot_perception objects: what its camera named, in its odom
frame); moves the train with mascot_skills.train.run_plan (every member drives the same plan); calls LoadBox
(/<members[0]>/load_box) and Unload (/<members[-1]>/unload). Publishes TF map -> <m>/odom for every member (from
where the mission last found the train, so a skill can take goals in the map frame), /mission/map (OccupancyGrid) and
/mission/event (std_msgs/String, JSON: every note the mission makes, and 'end' with why it ended).
The mission runs in the main thread; the node spins in another. survey:=true: find everything, go where each skill
would start, load nothing (mission.Mission survey).
"""
import array
import faulthandler
import json
import math
import os
import signal
import threading
import time
from contextlib import contextmanager

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from mascot_base.robot import frame, quaternion_from_rpy
from mascot_base.ros_io import every as _every, transform
from mascot_interfaces.msg import Objects
from mascot_skills.train import run_plan
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from tf2_ros import TransformBroadcaster

from mascot_mission.grid import RING, Grid
from mascot_mission.localize import compose, relative
from mascot_mission.sim2d import PITCH
from mascot_mission.mission import TURN_LIMITS, Mission
from mascot_mission.perceive2d import CAMERA
from mascot_mission.plan import FACE_ERR, TOWER_HALF


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def every(node, period, callback):
    """node.create_timer(period, callback) without Humble's wake-ups for nothing under simulated time; the same as
    mascot_base.ros_io.every (branch speed-fix), which replaces it once merged. Humble's rcl_wait takes a ROS-time
    timer's time to its next call (simulated s) as a wall timeout, and the simulated clock stands still between /clock
    messages, so in a simulation slower than real time this node's executor woke ~1000 times a wall second for nothing
    (0.29 CPU, measured 2026-10-08). Under use_sim_time the clock's own updates check it instead. Once the clock passes
    its due time, the executor calls it, after the clock has moved. Missed periods are skipped, and a clock going back
    starts it again, as rcl's timer does."""
    if not node.get_parameter('use_sim_time').value:
        return node.create_timer(period, callback)
    gc, due, period = node.create_guard_condition(callback), [None], round(period * 1e9)

    def moved(_):
        now = node.get_clock().now().nanoseconds
        if due[0] is None or now < due[0] - period:
            due[0] = now + period
        elif now >= due[0]:
            due[0] += period * ((now - due[0]) // period + 1)
            gc.trigger()
    gc.jump = node.get_clock().create_jump_callback(       # kept here: the clock holds no reference to it
        JumpThreshold(min_forward=Duration(nanoseconds=1), min_backward=Duration(nanoseconds=-1)), post_callback=moved)
    return gc


MOVE_TOL_M = 0.005   # the mission's runs end within 5 mm (the skills' within 1 mm): it plans every leg again from where
                     # the scans place it, and the last mm at creep speed cost ~0.3 s a run
NAME_FAR = 1.3       # m from the camera a new thing it named may lie (the objects node names within 1.0: boxes.NEAR)
HELD_S = 0.07        # s the train has stood still when run_plan returns done: the members say done after holding still
                     # their settle_s (0.1 s), so the scans and looks begun since are taken standing (waiting for ones
                     # begun after it returned cost 0.1-0.3 s a stand)


class TrainROS:
    """The mission's train (mission.Mission) over ROS. lock (M2, RosWorld): the planning lock, let go while its robots
    move, its scans and looks are awaited and its skills run, so other units plan meanwhile."""

    def __init__(self, node, members, settle_s=0.0, scan_wait_s=3.0, look_frames=3, look_wait_s=1.5, lock=None):
        from mascot_interfaces.action import LoadBox, Unload           # built with the skills' interfaces
        from mascot_interfaces.msg import SkillCode
        self.LoadBox, self.Unload = LoadBox, Unload
        self.codes = {getattr(SkillCode, k): k for k in dir(SkillCode) if k.isupper()}
        self.node, self.members, self.settle_s, self.scan_wait_s = node, list(members), settle_s, scan_wait_s
        self.scan, self.odo, self.objs, self.moved_at = {}, {}, None, 0.0
        self.look_frames, self.look_wait_s, self.fresh = look_frames, look_wait_s, 0
        self.lock, self.moving = lock, False
        self.spent = dict(move=0.0, scans=0.0, look=0.0, skill=0.0, lock=0.0)   # node-clock s in each (lock: waiting
                                                      # for the planning lock, M2, another unit planning; the rest: planning)
        self.count = dict(move=0, scans=0, look=0, skill=0, step=0)   # how many of each (step: the mission's decisions)
        self.subs, self.life = [], [self.now(), None]   # (made, closed: node clock)
        for m in self.members:
            self.subs.append(node.create_subscription(LaserScan, f'/{m}/scan', lambda msg, m=m: self.scan.__setitem__(m, msg), 5))
            self.subs.append(node.create_subscription(Odometry, f'/{m}/odom', lambda msg, m=m: self.odo.__setitem__(m, msg), 20))
        self.subs.append(node.create_subscription(Objects, f'/{self.members[0]}/objects', self._objects, 5))
        self.load_client = ActionClient(node, LoadBox, f'/{self.members[0]}/load_box')
        self.unload_client = ActionClient(node, Unload, f'/{self.members[-1]}/unload')

    def close(self):
        """This unit is no more (docked into another, or undocked into two). Its subscriptions and clients are left as
        they are, unread: rclpy Humble's executor takes a message outside the try/finally that ends its callback
        group's execution, so a subscription destroyed while a message for it waits leaves a mutually exclusive group
        busy for good (the node's default one: no clock, no odometry; MuJoCo M2 139 at the merge, 41 and 127 at the
        start) or, in a reentrant group, kills the spinning thread (~/mascot_work/speed/repro_group_lock.py: 2-5
        destroys under 2 kHz of messages). A mission makes about ten units."""
        self.life[1] = self.now()

    @contextmanager
    def released(self):
        if self.lock is None:
            yield
            return
        self.lock.release()
        try:
            yield
        finally:
            t = self.now()
            self.lock.acquire()
            self.spent['lock'] += self.now() - t

    def idle(self, t):
        """M2: none of its motions or skills under way."""
        return not self.moving

    def turn(self):
        pass                                          # (M2: real time; the planning lock orders the units)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def spend(self, s):
        self.count['step'] += 1                       # real time passes on its own

    def wait(self, s):
        """Stand still s seconds of the node's clock, the planning lock let go (others plan and move meanwhile)."""
        end = self.now() + s
        with self.released():
            while self.now() < end:
                time.sleep(0.05)

    def pose(self, m):
        o = self.odo[m].pose.pose
        return (o.position.x, o.position.y, yaw_of(o.orientation))

    def odom(self):
        """members[0]'s pose by odometry, from its middle member's: the train turns about its middle, which a turn
        barely moves (CHEST 53-80 mm in 90 deg), while HEAD swings aside where its wheels cannot tell (0.3 m after a
        turn: mascot_skills.load); docked, members[0] is PITCH ahead per member. (In the middle member's odom frame:
        the mission takes only its changes.) Every member's odometry is kept with it (snap) for the TF. None in 120 s
        of wall time: RuntimeError (MuJoCo M2 seed 41 on sfd: the node's executor stopped taking messages at the start
        and the mission waited here for 47 min, saying nothing)."""
        wall = time.monotonic() + 120.0
        while not all(m in self.odo for m in self.members):
            if time.monotonic() > wall:
                faulthandler.dump_traceback(all_threads=True)          # where every thread stands, to the log (sfb
                raise RuntimeError(f'no odometry from {[m for m in self.members if m not in self.odo]} in 120 s')   # 127 too)
            time.sleep(0.05)
        self.snap = {m: self.pose(m) for m in self.members}
        k = len(self.members) // 2
        return compose(self.snap[self.members[k]], (PITCH * k, 0.0, 0.0))

    def _objects(self, msg):
        """The objects node's table after each steady look (camera_hz): counted once taken after the train settled."""
        self.objs = msg
        if seconds(msg.header.stamp) >= self.moved_at + self.settle_s:
            self.fresh += 1

    def move(self, kind, v, then=()):
        self.moving, t0, last = True, self.now(), {}
        moves = [(kind, v)] + list(then)
        try:
            with self.released():
                last = run_plan(self.node, self.members, distance_m=v if kind == 'run' else 0.0,
                                angle_rad=v if kind == 'turn' else 0.0, stop_tol_m=MOVE_TOL_M,
                                then=[(x, 0.0) if k == 'run' else (0.0, x) for k, x in then],
                                **(dict(zip(('w_max', 'dw_max'), TURN_LIMITS)) if any(k == 'turn' for k, _ in moves) else {}))
        finally:
            self.moving = False
        held = HELD_S if last and all(s.state == 'done' for s in last.values()) else 0.0   # (stopped: it eases off)
        self.moved_at = self.now() - held
        self.fresh = int(self.objs is not None and seconds(self.objs.header.stamp) >= self.moved_at + self.settle_s)
        self.spent['move'] += self.moved_at - t0
        self.count['move'] += 1

    def scans(self):
        """Every member's scan begun after the train stood still (a C1 turns once in 0.1 s; the members say a move
        done after holding still settle_s, 0.1 s: one begun HELD_S before run_plan returned is taken standing), waiting
        scan_wait_s of the node's clock (sim time in a trial: a simulation short of CPU runs slow, not late); 120 s
        of wall time at most."""
        t0, t1 = self.moved_at + self.settle_s, self.now()
        end, wall = max(t0, self.now()) + self.scan_wait_s, time.monotonic() + 120.0
        with self.released():
            while self.now() < end and time.monotonic() < wall:
                if all(m in self.scan and seconds(self.scan[m].header.stamp) > t0 for m in self.members):
                    break
                time.sleep(0.02)
        self.spent['scans'] += self.now() - t1
        self.count['scans'] += 1
        return {m: np.asarray(self.scan[m].ranges, float) for m in self.members       # a stale one (taken moving) never
                if m in self.scan and seconds(self.scan[m].header.stamp) > t0}         # (the localizer does without it)

    def look(self, kb, est, sight=None, wait=True):
        """What the camera named since the train stood (a box's tier and whether it stands, the tower), into kb at
        where it is relative to the train now, placed through est; not where sight(xy) says another unit is in the way
        (Mission.in_sight). Only what it saw since: a thing seen before the last motion sits in the odom frame as the
        odometry had it then (a turn's wheels slip up to 0.3 m).
        It first waits (look_wait_s of the node's clock at most) for the node's looks taken after the train settled:
        look_frames of them when something not yet named stands where the camera names things (0.25-1.0 m, within
        its 54 deg), one otherwise. The node names a box after 2 votes and an obstacle after 3 empty looks, and it
        looks only when the robot is steady: reading the table at once had left 87% of G1's MuJoCo inspects unnamed.
        wait False (Mission.worth_a_look): none waited for, what the node has seen since is taken."""
        need = 1 if wait else 0
        for k in kb.objects if wait else ():
            if k['kind'] in ('unknown', 'unnamed', 'obstacle') and k.get('source') == 'lidar':
                dx, dy = k['xy'][0] - est[0], k['xy'][1] - est[1]
                if 0.25 <= math.hypot(dx, dy) <= 1.05 and abs((math.atan2(dy, dx) - est[2] + math.pi) % (2 * math.pi) - math.pi) <= math.radians(27):
                    need = self.look_frames
                    break
        t1 = self.now()
        end, wall = t1 + self.look_wait_s, time.monotonic() + 30.0
        with self.released():
            while self.fresh < need and self.now() < end and time.monotonic() < wall:
                time.sleep(0.02)
        self.spent['look'] += self.now() - t1
        self.count['look'] += 1
        o = self.objs
        if o is None or seconds(o.header.stamp) < self.moved_at:
            return
        here = self.pose(self.members[0])
        for ob in o.objects:
            if ob.kind == 'obstacle' and ob.camera_looks > 0 and seconds(ob.last_seen) >= self.moved_at:
                rel = relative(here, (ob.x, ob.y, 0.0))            # looked at, no box colour: our unknown there too
                xy = compose(est, (rel[0], rel[1], 0.0))[:2]
                k = kb.near(xy, gate=0.08)
                if k is not None and k['kind'] == 'unknown' and (sight is None or sight(xy)):
                    k['kind'] = 'obstacle'
                continue
            if ob.kind not in ('box', 'tower') or ob.camera_looks == 0 or seconds(ob.last_seen) < self.moved_at:
                continue
            rel = relative(here, (ob.x, ob.y, 0.0))
            xy = compose(est, (rel[0], rel[1], 0.0))[:2]
            if sight is not None and not sight(xy):
                continue
            k = kb.near(xy, gate=0.10, kind=ob.kind)
            if k is None and math.hypot(rel[0] - CAMERA[0], rel[1] - CAMERA[1]) > NAME_FAR:
                self.node.get_logger().warn(f'{ob.kind} {ob.id} {math.hypot(*rel[:2]):.2f} m away, at '
                                            f'({xy[0]:.2f}, {xy[1]:.2f}), matches nothing known: left out')
                continue                                           # (a thing named before, kept up by the lidar: far,
                                                                   # it adds to one known; it is new only where its
                                                                   # place drifted off that one. MuJoCo worlds5 1: a
                                                                   # box 9 m off, out of the arena: 'all found', the
                                                                   # last one never looked for, 46 'load: no way')
            if k is not None and k.get('tipped'):                  # LoadBox's own look placed it lying; the node's
                continue                                           # votes and lidar place are from when it stood
            if k is None and ob.kind == 'box' and kb.vacated(xy):  # where a box was loaded from: the node's own
                continue                                           # track of it, named again (MuJoCo worlds5 8: a
                                                                   # standing tier 1 there after its load, A's way
                                                                   # into the merge blocked)
            if k is None:
                k = dict(id=kb.next_id, xy=xy, kind='unknown', tier=0, standing=ob.standing, looks=0, source='camera')
                kb.objects.append(k)
                kb.next_id += 1
            if k['kind'] in ('unknown', 'obstacle', 'unnamed', ob.kind):      # (an obstacle: a look before saw
                n = k['looks'] if k['kind'] == ob.kind else 0                  # no colour on it, a face in shade)
                k['xy'] = tuple((np.asarray(k['xy']) * n + xy) / (n + 1)) if n else tuple(xy)
                k.update(kind=ob.kind, tier=int(ob.tier), standing=bool(ob.standing), pid=int(ob.id))
                yaw = float(getattr(ob, 'yaw', float('nan')))          # a lying box's axis in <robot>/odom, 0..pi;
                if not math.isnan(yaw) and ob.standing:                # a standing one's faces, 0..pi/2: into the
                    if not k.get('face_skill'):                        # map, the mean of quadrupled angles (LoadBox's
                        yaw = (yaw - here[2] + est[2]) % (math.pi / 2)     # own, lined up, kept)
                        c, s = k.get('face_cs', (0.0, 0.0))
                        k['face_cs'] = (c + math.cos(4 * yaw), s + math.sin(4 * yaw))
                        k['face'] = (math.atan2(k['face_cs'][1], k['face_cs'][0]) / 4) % (math.pi / 2)
                        k['face_err'] = FACE_ERR['seen']
                elif not math.isnan(yaw):                              # (Object.yaw): into the map
                    yaw = (yaw - here[2] + est[2]) % math.pi
                    c, s = k.get('axis_cs', (0.0, 0.0))                # the mean of doubled angles: either end
                    k['axis_cs'] = (c + math.cos(2 * yaw), s + math.sin(2 * yaw))
                    k['yaw'] = (math.atan2(k['axis_cs'][1], k['axis_cs'][0]) / 2) % math.pi
                k['looks'] += 1

    def _act(self, client, goal):
        self.moving, t0, self.result = True, self.now(), None      # (skill_box: this action's result, none if refused)
        try:
            with self.released():
                if not client.wait_for_server(timeout_sec=10.0):
                    return 'COMMS'
                done = threading.Event()
                box = {}
                fut = client.send_goal_async(goal)
                fut.add_done_callback(lambda f: box.update(h=f.result()) or done.set())
                done.wait()
                h = box['h']
                if not h.accepted:
                    return 'REFUSED'
                done.clear()
                h.get_result_async().add_done_callback(lambda f: box.update(r=f.result().result) or done.set())
                done.wait()
        finally:
            self.moving = False
        self.moved_at, self.fresh, self.result = self.now(), 0, box['r']
        self.spent['skill'] += self.moved_at - t0
        self.count['skill'] += 1
        return self.codes.get(box['r'].code, 'FAILED')

    def point(self, xy):
        p = PointStamped()
        p.header.frame_id = self.node.map_frame
        p.header.stamp = self.node.get_clock().now().to_msg()
        p.point.x, p.point.y = float(xy[0]), float(xy[1])
        return p

    def load_box(self, box, tip_only=False, aboard=0.0):
        g = self.LoadBox.Goal(members=self.members, object_id=int(box.get('pid', 0)), position=self.point(box['xy']),
                              tier=int(box['tier']), standing=bool(box['standing']) and not box.get('tipped'), tip_only=tip_only,
                              aboard_m=float(aboard))
        return self._act(self.load_client, g)

    def skill_attempts(self):
        """LoadBox's attempts at the box, the last time (0: no result)."""
        r = getattr(self, 'result', None)
        return int(getattr(r, 'attempts', 0)) if r is not None else 0

    def skill_box(self, est):
        """Where LoadBox's camera last saw the box it did not load, through est (members[0]'s pose, map): (x, y, axis,
        standing) in the map (a standing box: its faces' normal, mod pi/2; None: its faces unseen), or None."""
        b = getattr(self, 'result', None)
        b = None if b is None else getattr(b, 'box', None)
        if b is None or (b.header.stamp.sec == 0 and b.header.stamp.nanosec == 0):
            return None
        rel = relative(self.pose(self.members[0]), (b.pose.position.x, b.pose.position.y, 0.0))
        xy = compose(est, (rel[0], rel[1], 0.0))[:2]
        here, q, standing = self.pose(self.members[0]), b.pose.orientation, b.pose.position.z > 0.5
        if q.w == 0.0 and q.z == 0.0:
            return xy[0], xy[1], None, standing
        return xy[0], xy[1], (yaw_of(q) - here[2] + est[2]) % math.pi, standing

    def unload(self, tower, gap):
        """gap: the tower's centre behind the rear end when the gate opens; Unload's gap_m is from the tower's side."""
        g = self.Unload.Goal(members=self.members, tower_id=int(tower.get('pid', 0)), tower=self.point(tower['xy']), count=0,
                             gap_m=float(max(0.0, gap - TOWER_HALF)))
        code = self._act(self.unload_client, g)
        self.blind = code == 'OK' and 'nothing seen behind' in getattr(self.result, 'outcome', '')   # (unload.py's note:
        return code                                   # it left the boxes where it stood; Mission._deliver)


class RosWorld:
    """M2 on the robots (m2.run_d3's world): units as TrainROS over subsets of the robots, Undock and Dock as the
    followers' actions, and one planning lock: a unit plans holding it, and lets go while its robots move, its scans and
    looks are awaited or a skill runs (TrainROS.released): the units plan one at a time and move at once."""

    def __init__(self, node, on_note=None):
        from mascot_interfaces.action import Dock, Undock           # built with the skills' interfaces
        self.node, self.Dock, self.Undock, self.on_note = node, Dock, Undock, on_note
        self.log, self.lock, self.clients = [], threading.Lock(), {}
        self.made = []                                # every unit's train (their spent and count, for the events)

    def unit(self, members):
        self.made.append(TrainROS(self.node, members, lock=self.lock))
        return self.made[-1]

    def note(self, t, what, **kw):
        self.log.append(dict(t=round(t, 1), what=what, **kw))
        if self.on_note:
            self.on_note(self.log[-1])

    def client(self, action, robot):
        if (action, robot) not in self.clients:
            self.clients[(action, robot)] = ActionClient(self.node, self.Dock if action == 'dock' else self.Undock,
                                                         f'/{robot}/{action}')
        return self.clients[(action, robot)]

    def undock(self, train, follower, clearance=0.10):
        """Undock at follower's joint: (the leader's unit, the follower's), or None (still latched: the skill says so).
        Apart whenever the skill says separated, whatever its code (HARDWARE: the hook does not read closed after): the
        two are not one train any more, and driving them as one met them (MuJoCo calibration world 101)."""
        i = train.members.index(follower)
        lead, fol = train.members[:i], train.members[i:]
        goal = self.Undock.Goal(leader=lead[-1], follower=follower, leader_train=lead[:-1], follower_train=fol[1:],
                                clearance_mm=clearance * 1000.0)
        code = train._act(self.client('undock', follower), goal)
        separated = code == 'OK' or bool(getattr(train.result, 'separated', False))
        self.note(train.now(), 'UNDOCK', lead=lead, fol=fol, code=code, separated=separated)
        if not separated:
            return None
        train.close()
        return self.unit(lead), self.unit(fol)

    def dock(self, lead, fol):
        """Dock fol's unit behind lead's: (code, the docked unit or None)."""
        goal = self.Dock.Goal(leader=lead.members[-1], follower=fol.members[0], leader_train=lead.members[:-1],
                              follower_train=fol.members[1:])
        self.note(fol.now(), 'DOCKING', lead=lead.members, fol=fol.members)     # (a judge: the two will touch)
        code = fol._act(self.client('dock', fol.members[0]), goal)
        self.note(fol.now(), 'DOCK', lead=lead.members, fol=fol.members, code=code)
        if code != 'OK':
            return code, None
        lead.close()
        fol.close()
        return 'OK', self.unit(lead.members + fol.members)

    def after(self, train, *others):
        pass                                          # (real time: one after the other as it is)

    @contextmanager
    def together(self, trains):
        self.lock.release()                           # the units' threads take it in turn
        try:
            yield
        finally:
            self.lock.acquire()

    def begin(self, train):
        self.lock.acquire()

    def done(self, train):
        self.lock.release()


def v2_selected(kind, sets, radio):
    """v2 P9 (B2): a per-condition selection of the v2 dev map (research/fastsim_v2/results/v2: 'named' -> named.json, the
    selected comparison rule; 'apart' -> apart_selected.json, H1apart's theta), condition (sets, radio m; one set: radio
    unlimited, its only condition). The folder: MASCOT_FASTSIM/results/v2, else research/fastsim_v2 beside this package.
    v3 MJ: MASCOT_SELECTED=v3 reads results/v3 (V3_DESIGN_KO.md 1.6), every set count at its own radio (v3: one set has
    1, 2, 3 m and unlimited too)."""
    import json
    from pathlib import Path
    fast = os.environ.get('MASCOT_FASTSIM') or Path(__file__).resolve().parents[5] / 'research/fastsim_v2'
    v3 = os.environ.get('MASCOT_SELECTED', 'v2') == 'v3'                       # v3 MJ
    f = Path(fast) / ('results/v3' if v3 else 'results/v2') / {'named': 'named.json', 'apart': 'apart_selected.json'}[kind]
    return json.loads(f.read_text())[f"{sets},{math.inf if sets == 1 and not v3 else float(radio):g}"]


def rule_choose(name, first=True, sets=1, radio=math.inf):
    """m2.run_planned's choose as a rule of the v2 fast simulator (research/fastsim_v2 planned.py; explore_train.RULES,
    research/v2_20261123/checks/dev_map.py), from what the set knows alone. first: this set is the mission's first (M1:
    the robots head, chest, abdomen; trials.plan_sets' set in no namespace); sets, radio: the condition (MASCOT_RULE=named).
      P0       never split (planned.fixed('HCA'))
      S1       split once: H-A + C when first asked (the start), then hold (planned.split_once)
      H1none   hold from the docked start (planned.hold)
      H1split  the first set H-A + C at the start, then hold; the other sets hold (planned.first_split)
      H1apart  the first set H + C + A at the start, and apart while the set's seen share is under theta, then hold; the
               other sets hold; the share reaching theta is a decision point of its own (choose.event; planned.apart,
               theta: v2_selected('apart'))
      FIXsplit the first set H-A + C, the others H-C-A, kept: choose.fixed, no merge of a stuck carrier either
               (planned.first_kept(1), Planned.fixed)
      named    the condition's selected rule (v2_selected('named'): one set H1apart, two sets FIXsplit)
    hold: m2.hold (planned.hold, REGROUP 'known': the redock rule -- H-A + C with tier 3 only known: H-C-A; apart: the
    nearest composition carrying a box known; staying not offered: H-A + C). 'The start' is the first ask, run_planned's
    (the simulator's env.t == 0)."""
    from mascot_mission.m2 import hold
    if name == 'named':
        name = v2_selected('named', sets, radio)
    asked = []
    if name == 'P0':
        def choose(snap):
            return 'HCA'
    elif name in ('S1', 'H1none', 'H1split'):
        def choose(snap):
            asked.append(snap.team)
            start = len(asked) == 1 and 'HA+C' in snap.options and (name == 'S1' or name == 'H1split' and first)
            return 'HA+C' if start else hold(snap)
    elif name == 'H1apart':
        theta = float(v2_selected('apart', sets, radio)[0])

        def choose(snap):
            asked.append(snap.team)
            apart = first and 'H+C+A' in snap.options and (len(asked) == 1 or snap.team == 'H+C+A' and snap.seen < theta)
            return 'H+C+A' if apart else hold(snap)
        choose.event = lambda team: first and team.first.seen_share() >= theta
        choose.theta = theta
    elif name == 'FIXsplit':
        def choose(snap):
            return 'HA+C' if first else 'HCA'
        choose.fixed = True
    else:
        raise ValueError(f'MASCOT_RULE {name!r}: P0, S1, H1none, H1split, H1apart, FIXsplit or named')
    choose.rule = name
    return choose


class TeamLink:
    """Two sets in one world (simulation, 10-31): what this set says of itself on team_topic and what it hears of the
    others. Every second, in the world frame (this set's map is its HEAD's start, `origin`): each unit's robots, its
    body as Mission.footprint has it (where it stands, its motion under way) and what it goes for, the boxes it knows
    (named, aboard, laid) and the tower. The other sets' bodies are kept clear of and masked from the lidar and the
    camera always (m2.Team.foreign: a safety layer; the fast simulator models no collisions); what they know is merged
    only within radio range of them (radio_m, the fast simulator's comm_range: any two robots that near), as the fast
    simulator's contacts merge it: boxes named, boxes aboard or laid (not to bring), the tower."""

    GROW = 0.05            # m another set's body is grown by, beyond OTHER_GROW: two maps, each localized apart
    THEIRS = 0.45          # m: a box another set tells of this near one of this set's is that one (11-14: two sets place
                           # one standing box 0.24-0.44 m apart, each from its own lidar and camera; within SAME, 0.25 m,
                           # it became a second box here, each record in the way of the other's load, the other set's
                           # claim on it and its loading of it never matched: 175 'load: no way' in one mission). Boxes
                           # stand 0.61 m apart (worldgen), as for perceive2d's VACATED and LAID_GATE

    def __init__(self, node, origin, radio, topic):
        self.node, self.origin, self.radio = node, tuple(origin), (math.inf if radio < 0 else radio)
        self.name = node.get_namespace()
        self.heard, self.met, self.lock = {}, {}, threading.Lock()     # set -> its last message; when last in range
        self.contact = {}                                               # set -> its message when last in range
        self.pub = node.create_publisher(String, topic, 10)
        node.create_subscription(String, topic, self._heard, 10)
        _every(node, 1.0, self._say)

    def _world(self, p):
        return compose(self.origin, p)

    def _map(self, p):
        return relative(self.origin, p)

    def _say(self):
        try:
            self._send()
        except Exception as e:                        # (read while the mission's thread changes it: next second)
            self.node.get_logger().warning(f'team link: {e!r}')

    def _send(self):
        team = self.node.team
        if team is None or team.first is None:
            return
        units = []
        for m in list(team.live):
            units.append(dict(members=list(m.members), body=[[*self._world(f[:3]), f[3], f[4]] for f in m.footprint()],
                              robots=[list(self._world(compose(m.loc.pose, m.loc.rel[i]))[:2]) for i in range(len(m.members))],
                              target=None if m.target is None else list(self._world((*m.target[:2], 0.0))[:2])))
        kb = team.first.kb
        boxes = [dict(xy=list(self._world((*o['xy'], 0.0))[:2]), tier=o['tier'], state=o.get('state'), standing=bool(o.get('standing', True)),
                      came=list(self._world((*o['loaded_from'], 0.0))[:2]) if 'loaded_from' in o else None)
                 for o in list(kb.objects) if o['kind'] == 'box' and (o.get('state') in ('aboard', 'laid') or (o.get('state') is None and o.get('looks')))]
        tw = kb.tower()
        self.pub.publish(String(data=json.dumps(dict(set=self.name, t=round(self.node.train.now(), 2), units=units, boxes=boxes,
                                                     tower=None if tw is None else list(self._world((*tw['xy'], 0.0))[:2])))))

    def _heard(self, msg):
        d = json.loads(msg.data)
        if d['set'] != self.name:
            with self.lock:
                self.heard[d['set']] = d

    def foreign(self):
        """The other sets' bodies in this map (grown), and what they know merged in when within radio range (called at a
        unit's turn, in the mission's thread: the objects change only there)."""
        with self.lock:
            heard = dict(self.heard)
        team, out = self.node.team, []
        mine = [self._world(compose(m.loc.pose, m.loc.rel[i]))[:2] for m in list(team.live) for i in range(len(m.members))]
        for name, d in heard.items():
            for u in d['units']:
                out += [(*self._map(b[:3]), b[3] + 2 * self.GROW, b[4] + 2 * self.GROW) for b in u['body']]
            near = any(math.dist(p, q) <= self.radio for u in d['units'] for q in u['robots'] for p in mine)
            if near and self.met.get(name) != d['t']:
                self.met[name], self.contact[name] = d['t'], d
                self.merge(team.first.kb, d)
        return out

    def merge(self, kb, d):
        """Another set's boxes and tower into this set's objects (perceive2d.Knowledge)."""
        from mascot_mission.perceive2d import LAID_GATE, SAME
        mine = lambda xy, states: min((o for o in kb.objects if o['kind'] == 'box' and o.get('state') in states
                                       and math.dist(o['xy'], xy) < self.THEIRS), key=lambda o: math.dist(o['xy'], xy), default=None)
        for b in d['boxes']:
            xy = self._map((*b['xy'], 0.0))[:2]
            came = None if b['came'] is None else self._map((*b['came'], 0.0))[:2]
            if b['state'] is None:
                o = mine(xy, (None,)) or kb.near(xy, gate=SAME)
                if o is None and not kb.vacated(xy):
                    kb.objects.append(dict(id=kb.next_id, xy=tuple(xy), kind='box', tier=b['tier'], standing=b['standing'], looks=1,
                                           source='radio'))
                    kb.next_id += 1
                elif o is not None and o['kind'] in ('unknown', 'obstacle'):     # (a thing here their camera named a box:
                    o.update(kind='box', tier=b['tier'], standing=b['standing'], looks=max(1, o.get('looks', 0)))   # theirs)
            elif came is not None:
                o = mine(came, (None, 'aboard'))
                if o is not None and o.get('state') is None:
                    o['state'], o['loaded_from'] = 'aboard', tuple(o['xy'])     # (theirs: no longer where it was found)
                if b['state'] == 'laid':
                    if o is not None:
                        o['state'], o['xy'] = 'laid', tuple(xy)
                    elif not any(q.get('state') == 'laid' and math.dist(q['xy'], xy) < LAID_GATE for q in kb.objects):
                        kb.objects.append(dict(id=kb.next_id, xy=tuple(xy), kind='box', tier=b['tier'], standing=False, looks=1,
                                               source='radio', state='laid', loaded_from=tuple(came)))
                        kb.next_id += 1
        for o in kb.objects:                          # what they go for now (their units' targets): not this set's to load
            if o.get('claimed') == d['set']:          # (the fast simulator's claims, passed at contact)
                del o['claimed']
        for u in d['units']:
            if u['target'] is not None:
                o = mine(self._map((*u['target'], 0.0))[:2], (None,))
                if o is not None:
                    o['claimed'] = d['set']
        if d['tower'] is not None and kb.tower() is None:
            kb.objects.append(dict(id=kb.next_id, xy=tuple(self._map((*d['tower'], 0.0))[:2]), kind='tower', tier=0, standing=True,
                                   looks=1, source='radio'))
            kb.next_id += 1


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission')
        for k, v in dict(members=['head', 'chest', 'abdomen'], sets=1, radius=0.5, map_half_m=6.5, limit_s=3600.0,
                         survey=False, floor_rule=True, adaptive_gap=True, spread=2.0, dump='', one_per_trip=False,
                         trace=False, d3=False, planned=False, wait_start=False, map_frame='map', team='', radio_m=-1.0,
                         team_topic='/team/units', arena='').items():
            self.declare_parameter(k, v)
        P = lambda k: self.get_parameter(k).value
        self.map_frame = str(P('map_frame'))          # (two sets: each its own map, its HEAD's start; team: that start
        self.link = None                              # in the world 'x,y,heading rad' -> TeamLink; radio_m < 0: any range)
        if P('team'):
            self.link = TeamLink(self, [float(v) for v in str(P('team')).split(',')], float(P('radio_m')), str(P('team_topic')))
        self.train = TrainROS(self, P('members'))
        self.mission, self.dumped = None, set()
        self.args = dict(members=P('members'), sets=int(P('sets')), radius=float(P('radius')),   # (v2 P9: no box count)
                         limit=float(P('limit_s')), half=float(P('map_half_m')), survey=bool(P('survey')), floor=bool(P('floor_rule')),
                         adaptive=bool(P('adaptive_gap')), spread=float(P('spread')), dump=str(P('dump')),
                         one=bool(P('one_per_trip')), trace=bool(P('trace')), d3=bool(P('d3')) or bool(P('planned')),
                         planned=bool(P('planned')), arena=None)
        if P('arena') and self.link is not None:      # v2 P9 (B2): the arena 'x side,y side' (world, centred on its origin;
            sx, sy = (float(v) for v in str(P('arena')).split(','))   # a v2 mission input) in this set's map: Mission(arena)
            self.args['arena'] = (*relative(self.link.origin, (0.0, 0.0, 0.0)), sx, sy)
        self.tf = TransformBroadcaster(self)
        self.pub_map = self.create_publisher(OccupancyGrid, 'mission/map', 1)     # (relative: a second set's node runs
        self.pub_event = self.create_publisher(String, 'mission/event', 50)       # in its own namespace, /m2)
        self.pub_pose, self.last_pose = self.create_publisher(PoseStamped, 'mission/pose', 10), None   # (its estimate:
        # members[0]'s base_link in the map, each time it changes: a trial judges it against the truth)
        every(self, 0.1, self._tf)
        every(self, 1.0, self._map)
        self.go, self.halt, self.wait_start = threading.Event(), False, bool(P('wait_start'))   # the operator's Start / Stop:
        self.create_subscription(Empty, 'mission/start', lambda _: self.go.set(), 10)           # on the robots the mission
        self.create_subscription(Empty, '/train/stop', lambda _: self._halt(), 10)          # waits for Start; a Stop
                                                                                            # ends it (the train halts)
        self.map_to_odom, self.team = {}, None

    def _halt(self):
        """The operator's Stop: no decision after it, in every unit (M2's scout loop looks at team.stop)."""
        self.halt = True
        if self.team is not None:
            self.team.stop = True

    def start(self):
        """Once every member's scans and odometry come (60 s at most), and the operator's Start when wait_start (the robots
        are READY at power-up and move only once told), run the mission; returns why it ended."""
        if self.wait_start:
            self.get_logger().info('waiting for /mission/start')
            while not self.go.wait(0.5):
                if not rclpy.ok():
                    return 'shut down before the start'
            self.get_logger().info('started by the operator')
        end = time.monotonic() + 60.0
        while time.monotonic() < end and not all(m in self.train.scan and m in self.train.odo for m in self.train.members):
            time.sleep(0.1)
        a = self.args
        if a['d3']:
            return self.start_d3()
        m = Mission(self.train, a['members'], sets=a['sets'], radius=a['radius'], limit=self.train.now() + a['limit'],
                    grid=Grid(half=a['half']), survey=a['survey'], floor_rule=a['floor'],   # the arena may reach 6 m
                    adaptive_gap=a['adaptive'], spread=a['spread'], one_per_trip=a['one'], arena=a['arena'])   # past the start
        m.on_note = self.event
        m.halted = lambda: self.halt
        self.mission = m
        if a['trace']:                                # every scan the map takes in (returns that count: under RING),
            self.traced = []                          # with the sim time: to trace a mapped thing to its scans
            upd = m.loc.grid.update

            def traced(origins, hits):
                o, h = np.asarray(origins, np.float32), np.asarray(hits, np.float32)
                keep = np.linalg.norm(h - o, axis=1) < RING
                self.traced.append((self.train.now(), o[keep], h[keep]))
                return upd(origins, hits)
            m.loc.grid.update = traced
            m.box_trace, self.leg_trace = [], []
            m.nav.on_leg = lambda e: self.leg_trace.append(dict(t=round(self.train.now(), 1), **e))
        why = m.run()
        if a['dump']:                                 # what the mission knew at the end, to look into afterwards
            self.dump(a['dump'])                      # (before 'end': the trial stops the node once it hears it)
        self.event(dict(t=round(self.train.now(), 1), what='end', why=why))
        return why

    def start_d3(self):
        """M2 (m2.run_d3): the docked train splits into H-A (carries) and C (scouts), docks again for a tier 3 box; or,
        planned, the team compose.choose picks, again at every event (m2.run_planned: the scripted planner, B0)."""
        from mascot_mission.m2 import START_CLEAR, Team, b0_choose, run_d3, run_planned
        a = self.args
        world = self.world = RosWorld(self, on_note=self.event)
        world.lock.acquire()
        self.train.close()                            # (the units' trains are the world's)
        team = Team(world, sets=a['sets'], kw=dict(radius=a['radius'], limit=self.train.now() + a['limit'], grid=Grid(half=a['half']),
                                                   floor_rule=a['floor'], adaptive_gap=a['adaptive'], spread=a['spread'],
                                                   one_per_trip=a['one'], arena=a['arena']))   # (v2 P9: sets, not the box count)
        team.on_add = lambda m: (setattr(m, 'on_note', self.event), setattr(m, 'halted', lambda: self.halt))
        self.team = team
        if self.link is not None:
            team.foreign, team.link = self.link.foreign, self.link
        m = team.add(world.unit(list(a['members'])), (0.0, 0.0, 0.0))
        self.mission = m
        s = m.scans()
        m.loc.correct(s)
        m.perceive(s)
        for i in range(len(a['members'])):            # the docked start: the floor round it is clear (m2.START_CLEAR)
            m.swept |= m.loc.grid.disc(compose(m.loc.pose, m.loc.rel[i])[:2], START_CLEAR)
        if a['planned'] and os.environ.get('MASCOT_STAGED_V2'):  # v2 P9: the v2 learned arm (research/fastsim_v2/p9/
            import sys                                           # bridge_v2.py; MASCOT_STAGED_V2: its numpy heads,
            sys.path.insert(0, os.path.join(os.environ['MASCOT_FASTSIM'], 'p9'))   # np_v2.py export): composition,
            import bridge_v2                                     # exploration, skill use and looking on, at the fast
            from mascot_mission.compose import estimate          # simulator's decision points (m2.events)
            lay = json.loads(open(os.environ['MASCOT_LEARNED_LAYOUT']).read())   # (its mission inputs only)
            head = a['members'][0]
            T = self.link.origin if self.link is not None else tuple(lay['robots'][bridge_v2.NAMES[head]])
            st = bridge_v2.Staged(team, os.environ['MASCOT_STAGED_V2'], lay, head, radio=self.link.radio if self.link is not None
                                  else math.inf, radius=a['radius'], T=T)
            out = os.environ.get('MASCOT_STAGED_LOG') or os.path.dirname(a['dump'])
            if out:
                os.makedirs(out, exist_ok=True)
                st.path = os.path.join(out, f'staged_{head}.npz')
            why, last, split, ends = run_planned(team, m, st.choose, estimate)
            if out:
                st.save(st.path)
            self.event(dict(t=round(self.train.now(), 1), what='staged', npz=os.environ['MASCOT_STAGED_V2'],
                            decisions=[[x['kind'], x['t'], x['unit'], x['j'], len(x['names']), x['ms']] for x in st.log],
                            **({'carry_beyond': st.allocator.beyond} if hasattr(st.allocator, 'beyond') else {})))   # (v3 MJ)
        elif a['planned'] and os.environ.get('MASCOT_STAGED'):   # the staged model (research log 8.68): its three learned
            import sys                                           # decisions (composition, exploration, skill use) in B0's
            sys.path.insert(0, os.environ['MASCOT_FASTSIM'])     # code, on what this set knows (staged_bridge.OwnMirror)
            import staged_bridge
            from mascot_mission.compose import estimate
            lay = json.loads(open(os.environ['MASCOT_LEARNED_LAYOUT']).read())   # (its mission inputs only: OWN)
            head = a['members'][0]
            T = self.link.origin if self.link is not None else tuple(lay['robots'][staged_bridge.NAMES[head]])
            st = staged_bridge.Staged(team, os.environ['MASCOT_STAGED'], lay, head, radio=self.link.radio if self.link is not None
                                      else math.inf, radius=a['radius'], T=T)
            out = os.environ.get('MASCOT_STAGED_LOG') or os.path.dirname(a['dump'])   # (every decision, its features: the
            if out:                                                                   # replay with torch; saved as they
                os.makedirs(out, exist_ok=True)                                       # are taken: the trial stops this
                st.path = os.path.join(out, f'staged_{head}.npz')                     # node once its judge is content)
            why, last, split, ends = run_planned(team, m, st.choose, estimate)
            if out:
                st.save(st.path)
            self.event(dict(t=round(self.train.now(), 1), what='staged', npz=os.environ['MASCOT_STAGED'],
                            decisions=[[x['kind'], x['t'], x['unit'], x['j'], len(x['names']), x['ms']] for x in st.log]))
        elif a['planned'] and os.environ.get('MASCOT_LEARNED_HEAD'):   # option C: B0's run_planned, the learned head
            import sys                                                # choosing the team at B0's events
            sys.path.insert(0, os.environ['MASCOT_FASTSIM'])
            import sim2sim
            from sim import HERE as FAST
            from mascot_mission.compose import estimate
            lay = json.loads(open(os.environ['MASCOT_LEARNED_LAYOUT']).read())
            spec = json.loads((FAST / 'systems/mascot.json').read_text())
            h = os.environ['MASCOT_LEARNED_HEAD']         # (rule:NAME: a rule of the fast simulator's planned instead)
            choose = sim2sim.learned_choose(team, h[5:] if h.startswith('rule:') else sim2sim.load_head(h), spec, lay,
                                            T=tuple(lay['robots'][sim2sim.NAMES[a['members'][0]]]), set_head=a['members'][0])
            why, last, split, ends = run_planned(team, m, choose, estimate)
            self.event(dict(t=round(self.train.now(), 1), what='learned_head', choices=[list(map(str, d)) for d in choose.log]))
        elif a['planned'] and os.environ.get('MASCOT_LEARNED'):   # sim2sim: the learned team policy in B0's place
            import sys
            sys.path.insert(0, os.environ['MASCOT_FASTSIM'])
            import sim2sim
            import policy as learned_policy
            from sim import HERE as FAST
            lay = json.loads(open(os.environ['MASCOT_LEARNED_LAYOUT']).read())
            spec = json.loads((FAST / 'systems/mascot.json').read_text())
            learned = sim2sim.Learned(learned_policy.load(os.environ['MASCOT_LEARNED']),
                                      sim2sim.Mirror(lay, spec, T=tuple(lay['robots']['M1:H'])), team)
            why, last = sim2sim.run_learned(team, m, learned)
            split, ends = any(d[2] == 'FORM' for d in learned.log), {}
            self.event(dict(t=round(self.train.now(), 1), what='learned', decisions=[list(map(str, d)) for d in learned.log]))
        elif a['planned'] and os.environ.get('MASCOT_RULE'):   # a fixed rule in compose.choose's place (11-14, the MuJoCo
            from mascot_mission.compose import estimate          # evaluation's rule arms; no mirror, nothing read)
            rule = rule_choose(os.environ['MASCOT_RULE'], first=a['members'][0] == 'head', sets=a['sets'],   # (v2 P9 B2: the set's
                               radio=self.link.radio if self.link is not None else math.inf)   # place and condition)
            self.event(dict(t=round(self.train.now(), 1), what='rule', rule=rule.rule, theta=getattr(rule, 'theta', None)))
            why, last, split, ends = run_planned(team, m, rule, estimate)
        elif a['planned']:
            from mascot_mission.compose import estimate
            why, last, split, ends = run_planned(team, m, b0_choose, estimate)   # (v2 P9: B0 as v2 has it, m2.b0_choose)
        else:
            why, last, split, ends = run_d3(team, m)
        self.mission = last or m
        if a['dump']:
            self.dump(a['dump'])
        self.event(dict(t=round(self.train.now(), 1), what='end', why=why, split=split, ends=ends))
        return why

    def dump(self, path):
        """What the mission knows now (map, objects, floor known clear, pose), as plan.Planner needs it. A dump that
        cannot be written (no room on a robot's card) is only logged: the mission goes on."""
        m = self.mission
        g = m.loc.grid
        try:
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            np.savez_compressed(path, lo=g.lo, seen=g.seen, hits=g.hits, near=g.near, looked=m.looked, swept=m.swept,
                                tried=m.tried, pose=np.array(m.loc.pose), pivot=np.array(m.nav.pivot()), rel=np.array(m.loc.rel),
                                objects=np.array(m.objects(), float).reshape(-1, 3), origin=g.origin, res=g.res,
                                kb=json.dumps(m.kb.objects, default=float), log=json.dumps(m.log, default=float),
                                **self.trace_arrays())
        except OSError as e:
            self.get_logger().warning(f'no dump at {path}: {e}')

    def trace_arrays(self):
        tr = getattr(self, 'traced', None)
        if not tr:
            return {}
        return dict(trace_t=np.array([t for t, _, _ in tr]), trace_n=np.array([len(o) for _, o, _ in tr]),
                    trace_o=np.concatenate([o for _, o, _ in tr]), trace_h=np.concatenate([h for _, _, h in tr]),
                    box_trace=json.dumps(self.mission.box_trace or [], default=float),
                    leg_trace=json.dumps(getattr(self, 'leg_trace', []), default=float))

    def event(self, entry):
        if entry['what'] in ('load', 'unload', 'end') and getattr(self, 'train', None) is not None:   # (the time so far
            trains = [self.train] + (self.world.made if getattr(self, 'world', None) else [])        # in moves, scans,
            entry = dict(entry, spent={k: round(sum(t.spent[k] for t in trains), 1) for k in self.train.spent},   # looks,
                         count={k: sum(t.count[k] for t in trains) for k in self.train.count})   # skills; M2: all units')
            units = {}                                # each unit by its robots' initials: its life, and in what
            for t in trains[1:]:
                u = units.setdefault(''.join(m[0].upper() for m in t.members), dict(life=0.0, steps=0, **{k: 0.0 for k in t.spent}))
                u['life'] += (t.life[1] if t.life[1] is not None else t.now()) - t.life[0]
                u['steps'] += t.count['step']
                for k, v in t.spent.items():
                    u[k] += v
            if units:
                entry['units'] = {n: {k: round(v, 1) for k, v in u.items()} for n, u in units.items()}
        if entry['what'] in ('load', 'unload', 'end'):   # how the train's starts went (run_plan: every try sent)
            from mascot_skills.train import STARTS
            r = np.array(STARTS['ready']) if STARTS['ready'] else np.zeros(1)
            entry = dict(entry, starts=dict(plans=STARTS['plans'], long=STARTS['long'], failed=STARTS['failed'],
                                            ready_p50=round(float(np.median(r)), 3), ready_p95=round(float(np.percentile(r, 95)), 3),
                                            ready_max=round(float(r.max()), 3)))
        data = json.dumps(entry, default=float)                                               # skills)
        self.pub_event.publish(String(data=data))
        self.get_logger().info(data)
        key = (entry['what'], entry.get('box', entry.get('obj')))
        if self.args['dump'] and entry['what'].endswith('no way') and key not in self.dumped:   # the first of each:
            self.dumped.add(key)                                                                 # to look into later
            self.dump(self.args['dump'].replace('.npz', f"_{entry['what'].split(':')[0]}_{key[1]}_{entry['t']:.0f}.npz"))

    def _tf(self):
        """map -> <m>/odom: where the mission last had each member, less where its odometry had it then (both change
        together, when the mission carries its pose over a motion or corrects it; in between the transform holds).
        M2: every unit's members; /mission/pose is HEAD's unit's."""
        units = list(self.team.live) if self.team is not None else ([self.mission] if self.mission is not None else [])
        stamp = self.get_clock().now().to_msg()
        out = []
        for m in units:
            snap = getattr(m.train, 'snap', None)
            if snap is None:
                continue
            if m.members[0] == self.args['members'][0] or self.team is None:
                self.pose_out(m, stamp)
            for i, r in enumerate(m.members):
                if r not in snap:
                    continue
                base = compose(m.loc.pose, m.loc.rel[i])
                T = compose(base, relative(snap[r], (0.0, 0.0, 0.0)))      # map <- base <- odom
                out.append(transform(stamp, self.map_frame, frame(r, 'odom'), (T[0], T[1], 0.0), quaternion_from_rpy(0.0, 0.0, T[2])))
        if out:
            self.tf.sendTransform(out)

    def pose_out(self, m, stamp):
        if m.loc.pose != self.last_pose:
            self.last_pose = p = m.loc.pose
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = stamp, self.map_frame
            msg.pose.position.x, msg.pose.position.y = float(p[0]), float(p[1])
            q = quaternion_from_rpy(0.0, 0.0, p[2])
            msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q
            self.pub_pose.publish(msg)

    def _map(self):
        m = self.team.first if self.team is not None else self.mission
        if m is None:
            return
        g = m.loc.grid
        msg = OccupancyGrid()
        msg.header.frame_id, msg.header.stamp = self.map_frame, self.get_clock().now().to_msg()
        msg.info.resolution, msg.info.width, msg.info.height = float(g.res), g.n, g.n
        msg.info.origin.position.x, msg.info.origin.position.y = float(g.origin[0]), float(g.origin[1])
        cells = np.where(g.things(), 100, np.where(g.seen, 0, -1)).astype(np.int8)
        msg.data = array.array('b', cells.T.tobytes())                # row-major, x fastest (an array: a list's
                                                                      # every cell is checked in Python, 0.1-0.2 s)
        self.pub_map.publish(msg)


def main():
    faulthandler.register(signal.SIGUSR1, all_threads=True)      # kill -USR1: every thread's stack to the log
    rclpy.init()
    signal.signal(signal.SIGTERM, signal.default_int_handler)   # systemd's stop as Ctrl-C: rclpy's own handler only
    node = MissionNode()                                         # ends the context, not this thread's mission
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    try:
        why = node.start()
        node.get_logger().info(f'mission ended: {why}')
    except KeyboardInterrupt:
        pass
    except Exception as e:                            # said, and the trial hears it as the end
        node.event(dict(t=round(node.train.now(), 1), what='end', why=f'error: {type(e).__name__}: {e}'))
        raise
    finally:
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

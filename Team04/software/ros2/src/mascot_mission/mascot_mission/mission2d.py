"""M1 in the 2D world: mission.Mission driving a docked H-C-A train in sim2d/trainsim, with a camera model and
STAND-INS for the skills that make the real skills' moves with the skills' own geometry and parameters
(mascot_skills.load: entry, plan_to, lined_up, PARAMS; mascot_skills.unload: nearest_behind, PARAMS), on the 2D
world's truth where a skill uses its own camera or lidar up close. Judged on the truth, which the mission never reads.

  LoadBox (load.py): rear gate closed, front open; looks for the box within 1.2 m of the camera (not in view: turns
    to where the mission said it is); lines up standoff_m from its near end (turn, run, turn about the train's
    middle; near the box, turns adding up to over 90 deg or a sideways correction first back up 0.25 m, up to twice),
    looking again after each, up to align_tries, to 12 mm and
    6 deg; pushes a standing box over (it falls away from the train, askew by up to how far its base stood turned
    from the train's axis) and lines up with it again; drives over it (near end + length + 0.12 m) and closes the
    gate. A failed attempt backs up 0.25 m; 2 attempts. A box driven over beyond what the passage takes (15 mm across
    + 10 mm the funnel gives; twisted over TWIST_IN; not wholly in when the gate closes) jams in its mouth: it is left
    lying just ahead of where the train's front stopped, and the skill says OK (trusted, not sensed). Every run
    backwards first asks the rear lidar (nearest_behind): with less than the run + behind_m clear, it is refused (in a
    line-up or a tip: BLOCKED). A failed load closes the front gate.
  Unload (unload.py): the rear lidar's nearest return within 0.15 m of the axis and tower_reach() of the rear gate
    (nearest_behind on the rear module's 2D scans, its zero error calibrated), the median of a look; one straight run
    until that is gap_m behind (within 2 cm: none); both gates open; the passage + the longest box + 0.10 m forward.
  The boxes in the passage (Passage) stay on the floor unless a closed gate, or a box it pushes, meets them; Unload
    leaves them where they lie (dragged 0-5 mm along: MuJoCo's unload trials, 0.6 mm at most).
Time (MuJoCo, nominal): a run or a turn k x its trapezoid at the unit's LIMITS (a skill's slow run at its speed) + c
(motion_s, MOTION); SCAN_S per stand, LOOK_S per look waited for, look_s + 0.3 s per skill look, gate_s per gate,
mission.PLAN_S per decision.
"""
import math
import threading
from contextlib import contextmanager

import numpy as np
from mascot_skills.load import FRONT_X, FUNNEL, PARAMS as LOAD, SHUFFLE_T1, corner_off, entry, lined_up, nearest_ahead, plan_to
from mascot_skills.train import LIMITS, trapezoid
from mascot_skills.unload import LONGEST, PARAMS as UNLOAD, PASSAGE as SKILL_PASSAGE, nearest_behind, tower_reach

from mascot_mission.judge import aboard
from mascot_mission.localize import compose, relative
from mascot_mission.mission import PASSAGE, REAR_GATE, TURN_LIMITS, Mission
from mascot_mission.perceive2d import CAMERA, Camera2D, face_error
from mascot_mission.plan import TOWER_HALF, UNLOAD_GAP, Body, axis_toward, wrap
from mascot_mission.sim2d import BOX_LEN, PITCH, World2D, body_hits, train_poses
from mascot_mission.trainsim import TrainSim

MEMBERS = ('head', 'chest', 'abdomen')
# Historical timing fit: changing train.LIMITS changes the profile but does not recalibrate these coefficients.
# The 0.5 m/s ceiling selected on 2026-10-18 needs a new MuJoCo fit before 2D times are used as measured evidence.
MOTION = {1: (0.986, 1.52, 0.997, 1.17),   # a unit of n modules: run_plan's call to return in MuJoCo, k x the motion's
          2: (1.028, 1.86, 1.068, 1.25),   # trapezoid + c s, runs (k, c) and turns (k, c): least squares over 4 worlds x
          3: (0.987, 1.56, 1.138, 1.51)}   # 22 moves, 0.05-1.2 m and 5-180 deg, nominal, every try (the 0.5 s lead, the
                                           # answers, retries, the settle; a docked train turns slower than its profile).
                                           # A three's runs: the mission's (5 mm, the smooth end), 8 worlds, 95 runs
                                           # (~/mascot_work/scriptopt/speed sm2_n3_t5*; 1.052, 1.85 before)
NAV_TURN = {1: (1.042, 1.71), 2: (1.230, 1.27), 3: (1.858, 0.77)}   # the mission's own turns, at mission.TURN_LIMITS
                                           # (k, c as MOTION's: the n*_v40 probes, every try; a docked three turns no
                                           # faster than ~0.45 rad/s, hence its k)
JOINED_S = 0.6                             # s a motion made as the next of the same train plan saves (no settle,
                                           # answer and lead: run_plan then=): MuJoCo, a docked three's turn-then-run
                                           # pairs (~/mascot_work/scriptopt/speed pair_probe), 26 on 4 worlds, median
SCAN_S, LOOK_S = 0.02, 0.65                # s a stand's scans, and its look when waited for (MuJoCo worlds5 4, plan,
                                           # 136 stands: scans begun as the train held still, 0.015 s; looks 0.65 s.
                                           # Before (scans begun after run_plan returned): 552 stands, 0.71 s in all)
DANGER = ('wall', 'tower', 'obs')
TWIST_IN = 10.0             # deg a box driven over twisted still goes in: the funnel straightens it (cargo-passage.json's
                            # side-wall limits, 5.3-17 deg, are for a box already inside; the skills' MuJoCo trials loaded
                            # every tier lined up to their 6 deg, and the funnel test took boxes in twisted 0-60 deg)


def motion_s(n, kind, v, speed=None, nav=False):
    """How long a unit of n modules takes for a run of v m (at speed: a skill's slow one) or a turn of v rad (nav: the
    mission's own, at mission.TURN_LIMITS)."""
    v_max, a_max, w_max, dw_max = LIMITS[min(n, 3)]
    k_run, c_run, k_turn, c_turn = MOTION[min(n, 3)]
    if kind == 'run':
        return k_run * trapezoid(v, speed or v_max, a_max)[0] + c_run
    if nav:
        (k_turn, c_turn), (w_max, dw_max) = NAV_TURN[min(n, 3)], TURN_LIMITS
    return k_turn * trapezoid(v, w_max, dw_max)[0] + c_turn


class Passage:
    """The boxes in a 3-train's passage, rear to front, each [box, p]: p its rear end's distance from the closed rear
    gate's inner face. They stay on the floor unless a closed gate, or a box it pushes, meets them: a run forwards
    brings the rear gate up behind them, a run backwards the front gate; a turn turns them with the train."""

    def __init__(self, length=PASSAGE):
        self.boxes, self.length = [], length

    def run(self, d):
        s = 0.0 if d > 0 else self.length
        for b in (self.boxes if d > 0 else reversed(self.boxes)):
            L = BOX_LEN[b[0]['tier']]
            b[1] = max(s, b[1] - d) if d > 0 else min(s - L, b[1] - d)
            s = b[1] + L if d > 0 else b[1]

    def used(self):
        return sum(BOX_LEN[b[0]['tier']] for b in self.boxes)


class Train2D:
    """The mission's train (mission.Mission) in the 2D world: the docked H-C-A (M1), or one unit of an Arena2D (M2:
    members, where the first stands, its clock; the world, the camera's truth and what was laid are the arena's)."""

    def __init__(self, w, rng, slide=0.08, reach=1.0, log=None, members=MEMBERS, arena=None, head=None, t=0.0):
        self.w, self.rng, self.members, self.arena = w, rng, list(members), arena
        self.W = World2D.from_world(w, robot_poses={}) if arena is None else arena.W
        self.body = Body(len(self.members))
        r = w['robots']
        self.head0 = (r['head']['x'], r['head']['y'], math.radians(r['head']['heading_deg'])) if head is None else tuple(head)
        self.sim = TrainSim(self.W, self.members, self.head0, self.body, rng, slide=slide,
                            cones={m: r[m].get('lidar_cone_deg', 0.0) for m in self.members},
                            zeros={m: r[m].get('lidar_yaw_error_deg', 0.0) for m in self.members})
        self.cam = Camera2D(self.W, w, rng, reach=reach) if arena is None else arena.cam
        self.t, self.pose, self.passage = t, (0.0, 0.0, 0.0), Passage(self.body.passage)
        self.rng_rear = np.random.default_rng([int(w.get('seed', 0)), 77])   # LoadBox's rear checks: their own noise
        self.box = self.last_box = None
        self.laid_true = [] if arena is None else arena.laid_true
        self.log = [] if log is None else log

    def idle(self, t):
        """M2: nothing of this unit's under way at time t (its clock, at the end of what it did last, not past t)."""
        return self.t <= t

    def turn(self):
        """M2: wait for this unit's turn to act (Arena2D.sched: the units' clocks in order)."""
        if self.arena is not None and self.arena.sched is not None and self in self.arena.sched.units:
            self.arena.sched.at(self)

    def now(self):
        return self.t

    def spend(self, s):
        self.turn()
        self.t += s

    def wait(self, s):
        """Stand still s seconds (others act meanwhile)."""
        self.spend(s)

    def odom(self):
        return self.pose

    def move(self, kind, v, by='navigation', speed=None, then=()):
        """then: motions [(kind, v)] made after this one in the same train plan, each JOINED_S sooner than on its own."""
        for i, (k, x) in enumerate([(kind, v)] + list(then)):
            self.motion(k, x, by, speed)
            if i:
                self.t -= JOINED_S

    def motion(self, kind, v, by='navigation', speed=None):
        self.turn()
        self.t += motion_s(len(self.members), kind, v, speed, nav=by == 'navigation')
        n, h0 = len(self.sim.hits), self.sim.head
        self.pose = compose(self.pose, self.sim.move(kind, v))
        if kind == 'run':
            self.passage.run(relative(h0, self.sim.head)[0])
        if len(self.sim.hits) > n:                   # what it touched, and which motion did it (the trial's truth)
            self.log.append(dict(t=round(self.t, 1), what='HIT', by=by, kind=kind, v=round(float(v), 3),
                                 tags=sorted({t for _, ts in self.sim.hits[n:] for t in ts})))

    def scans(self):
        self.turn()
        self.t += SCAN_S
        return self.sim.scans()

    def look(self, kb, est, sight=None, wait=True):
        self.t += LOOK_S if wait else 0.0
        self.cam.look(self.sim.head, kb, est=est, sight=sight)

    # ---- LoadBox (mascot_skills.load) ------------------------------------------------------------------------------
    def truth(self, tag):
        i = next((i for i, t in enumerate(self.cam.truth) if t[4] == tag and tag not in self.cam.gone), None)
        return (None, None) if i is None else (i, self.cam.truth[i])

    def skill_look(self, tag):
        """LoadBox's look: the box in view (its centre or an end, nothing in front) within look_range_m of the camera,
        where the camera places it: whole in view, the median of a look's sightings (5 mm); in part, 20 mm; its axis
        to 2 deg. dict(xy, standing, axis) in the true frame (the skill's odometry, consistent between looks), or
        None."""
        self.t += LOAD['look_s'] + 0.3
        i, e = self.truth(tag)
        if e is None:
            return None
        _, xy, tier, standing, _, yaw = e
        head = self.sim.head
        if math.dist(compose(head, (*CAMERA, 0.0))[:2], xy) > LOAD.get('look_range_m', 1.2):
            return None
        h = BOX_LEN[tier] / 2 - 0.02
        pts = [xy] if standing else [xy] + [(xy[0] + s * h * math.cos(yaw), xy[1] + s * h * math.sin(yaw)) for s in (1, -1)]
        vis = [self.cam.visible(head, q, tag) for q in pts]
        if not any(vis) or self.cam.dark(head, xy, tag):          # (what the objects node sees no colour on, LoadBox
            return None                                            # does not see either: MuJoCo seed 64)
        sd, g = 0.005 if all(vis) else 0.02, self.rng.normal
        r = math.dist(compose(head, (*CAMERA, 0.0))[:2], xy)          # (its faces: perceive2d.face_error)
        return dict(xy=(xy[0] + g(0, sd), xy[1] + g(0, sd)), standing=standing,
                    axis=None if standing else (yaw + g(0, math.radians(2.0))) % math.pi,
                    face=(yaw + face_error(self.rng, r)) % (math.pi / 2) if standing else None)

    def line_up(self, tag, hint, L, tip_only=False):
        """load.py line_up: stand standoff_m before the box's near end, lined up with it. '' or a SkillCode name."""
        b = self.skill_look(tag)
        if b is None and hint is not None:
            h = self.sim.head
            turn = wrap(math.atan2(hint[1] - h[1], hint[0] - h[0]) - h[2])
            if abs(turn) > math.radians(10.0):
                self.move('turn', turn, 'LoadBox')
                b = self.skill_look(tag)
        if b is None:
            return 'NOT_FOUND'
        if tip_only and not b['standing']:                            # nothing to tip: no moves
            self.box = b
            return ''
        turn_x = 0.150 * (len(self.members) - 1) / 2
        for _ in range(LOAD['align_tries']):
            o = self.sim.head
            x, y, h, nx, ny = entry(b['xy'], b['axis'], b['standing'], L, o[:2], LOAD['standoff_m'])
            across, off = lined_up(o, b['xy'], b['axis'], b['standing'], (nx, ny))
            ahead = (nx - o[0]) * math.cos(o[2]) + (ny - o[1]) * math.sin(o[2]) - FRONT_X
            if abs(across) <= LOAD['max_offset_mm'] and off <= LOAD['max_yaw_deg'] and abs(ahead - LOAD['standoff_m']) < 0.08:
                self.box, self.near_ahead = b, ahead
                return ''
            t1, run, t2 = plan_to(o, (x, y), h, turn_x)
            for _ in range(LOAD['shuffles']):                         # near the box, big turns from further back
                if ahead > LOAD['standoff_m'] + 0.15 or (abs(t1) + abs(t2) <= math.radians(LOAD['max_turns_deg']) and
                                                         not (abs(t1) > math.radians(SHUFFLE_T1) and abs(run) < 0.15)):
                    break
                if not self.back(LOAD['shuffle_back_m']):
                    return 'BLOCKED'
                t1, run, t2 = plan_to(self.sim.head, (x, y), h, turn_x)
            if abs(run) > LOAD.get('max_run_m', 1.2):
                return 'BLOCKED'
            for kind, v in (('turn', t1), ('run', run), ('turn', t2)):
                if abs(v) >= (math.radians(0.5) if kind == 'turn' else 0.003):
                    if kind == 'run' and v < 0:
                        if not self.back(-v):
                            return 'BLOCKED'
                        continue
                    if kind == 'run' and not self.ahead_clear(v):
                        return 'BLOCKED'
                    self.move(kind, v, 'LoadBox')
            b = self.skill_look(tag)
            if b is None:
                return 'LOST'
        return 'MISALIGNED'

    def pushed_in_line(self, L):
        """load.py pushed_in_line: lined up already by the push itself (the fallen box within FUNNEL); sets near_ahead."""
        b, o = self.box, self.sim.head
        if b is None or b['standing'] or b['axis'] is None:
            return False
        _, _, _, nx, ny = entry(b['xy'], b['axis'], False, L, o[:2], LOAD['standoff_m'])
        across, off = lined_up(o, b['xy'], b['axis'], False, (nx, ny))
        ahead = (nx - o[0]) * math.cos(o[2]) + (ny - o[1]) * math.sin(o[2]) - FRONT_X
        if abs(across) <= FUNNEL[0] and off <= FUNNEL[1] and 0.03 <= ahead <= LOAD['standoff_m'] + 0.08:
            self.near_ahead = ahead
            return True
        return False

    def tip(self, tag, L):
        """load.py tip: push the standing box over from the standoff, back off, look; REFUSED, untouched, with its
        faces unseen or the push over max_face_deg off their normal (as LoadBox measured them lined up). It falls
        away from the train, its near end where its far face stood: within 20 deg of a face's normal (phi) along the
        push, 0.5 deg off at most (MuJoCo, 144 pushes: diagU fall.py); further, turned off it by a share of phi (the
        skills' MuJoCo load trials, 48 standing boxes: at 45 deg, tier 1 21-31 deg off, tier 2 13-15, tier 3 up to 21).
        '' or a SkillCode name."""
        i, (_, xy, tier, _, _, _) = self.truth(tag)
        h = self.sim.head[2]
        face = self.box.get('face')
        if face is None or corner_off(face, h) > LOAD['max_face_deg']:
            self.t += LOAD['look_s']
            return 'REFUSED'
        base = math.radians(self.w['boxes'][int(tag[3:])]['heading_deg']) if tag.startswith('box') else h
        phi = (base - h + math.pi / 4) % (math.pi / 2) - math.pi / 4
        a = h + (self.rng.uniform(-1.0, 1.0) * math.radians(0.5) if abs(phi) <= math.radians(20.0) else
                 phi * self.rng.uniform(0.0, {1: 0.75, 2: 0.35, 3: 0.6}[tier]) + self.rng.normal(0.0, math.radians(2.0)))
        self.W.remove(tag)                                             # the gate meets it: it falls as the train goes
        self.move('run', self.near_ahead + LOAD['tip_push_m'], 'LoadBox', speed=LOAD['tip_speed'])
        backed = self.back(LOAD['tip_push_m'] + LOAD['tip_back_m'])
        c = (xy[0] + (0.025 + L / 2) * math.cos(a), xy[1] + (0.025 + L / 2) * math.sin(a))
        under = body_hits(self.W, c[0], c[1], a, L, 0.05)
        if under:                                                      # it would fall onto something: noted (the 2D
            self.log.append(dict(t=round(self.t, 1), what='FALL_HIT', tag=tag, tags=sorted(under),   # world lays it
                                 askew=round(math.degrees(wrap(a - h)), 1)))                        # flat anyway)
        self.W.put_lying_box(tag, c[0], c[1], a, tier)
        self.cam.truth[i] = ('box', c, tier, False, tag, a % math.pi)
        if not backed:
            return 'BLOCKED'
        b = self.skill_look(tag)
        if b is None:
            return 'LOST'
        self.box = b
        return ''

    def drive_over(self, tag, L):
        """load.py drive_over: its near end + its length + entry_margin_m, the front gate closed after. The box goes
        into the passage, or jams in its mouth (the module's docstring); 'OK' either way (the skill cannot tell)."""
        i, (_, xy, tier, _, _, yaw) = self.truth(tag)
        h = self.sim.head
        u = float(axis_toward(yaw, h[2]))
        ne = (xy[0] - L / 2 * math.cos(u), xy[1] - L / 2 * math.sin(u))            # its near end, truly
        near = (ne[0] - h[0]) * math.cos(h[2]) + (ne[1] - h[1]) * math.sin(h[2]) - FRONT_X
        across = -(ne[0] - h[0]) * math.sin(h[2]) + (ne[1] - h[1]) * math.cos(h[2])
        twist = math.degrees(abs(wrap(u - h[2])))
        self.W.remove(tag)
        box = dict(tag=tag, tier=tier)
        self.passage.boxes.append([box, self.body.length + near - REAR_GATE])
        self.move('run', self.near_ahead + L + LOAD['entry_margin_m'], 'LoadBox', speed=LOAD['load_speed'])
        self.t += LOAD['gate_s']
        p = self.passage.boxes[-1][1]
        if abs(across) <= 0.025 and twist <= TWIST_IN and p + L <= self.passage.length + 0.005:
            self.cam.gone.add(tag)
            return 'OK'
        self.passage.boxes.pop()                                       # jammed in the mouth, pushed along
        f = compose(self.sim.head, (FRONT_X + 0.01 + L / 2, 0.0, 0.0))
        self.W.put_lying_box(tag, f[0], f[1], f[2], tier)
        self.cam.truth[i] = ('box', f[:2], tier, False, tag, f[2] % math.pi)
        self.log.append(dict(t=round(self.t, 1), what='JAM', tag=tag, across=round(across, 3), twist=round(twist, 1),
                             far_end=round(p + L, 3)))
        return 'OK'

    def load_box(self, box, tip_only=False, aboard=0.0):
        """load.py execute. tip_only: a standing box tipped over (or found lying) ends there, 'OK', not loaded.
        aboard: the passage boxes aboard take (LoadBox shuts the front gate for its runs backwards: back)."""
        self.turn()
        self.box = self.last_box = None
        self.attempts = 0
        tag, tier = box.get('tag'), int(box['tier'])
        if tier == 3 and len(self.members) < 3:                        # (load.py: a tier 3 box does not fit a two-robot
            return 'REFUSED'                                           # train)
        i, e = self.truth(tag)
        if e is None or e[2] != tier:                                  # it looks for that tier's colour
            return 'NOT_FOUND'
        L = BOX_LEN[tier]
        if self.passage.used() + L > self.passage.length + 1e-9:
            return 'FULL'
        self.t += LOAD['gate_s']
        code = 'FAILED'
        for self.attempts in range(1, LOAD['attempts'] + 1):
            code = self.line_up(tag, box['xy'], L, tip_only)
            if not code and tip_only and self.box['standing']:
                code = self.tip(tag, L)
            if not code and tip_only:
                break
            if not code and self.box['standing']:
                code = self.tip(tag, L) or ('' if self.pushed_in_line(L) else self.line_up(tag, self.box['xy'], L))
            if not code:
                return self.drive_over(tag, L)
            if code in ('NOT_FOUND', 'BLOCKED', 'REFUSED'):
                break
            self.back(0.25)                                            # room to line up again (refused: tried as it is)
        self.last_box = self.box                                       # (load.py report)
        self.t += LOAD['gate_s']                                       # the front gate closed
        return code or 'OK'

    def skill_attempts(self):
        """mission_node.TrainROS.skill_attempts: LoadBox's attempts at the box, the last time."""
        return getattr(self, 'attempts', 0)

    def skill_box(self, est):
        """mission_node.TrainROS.skill_box: where LoadBox last saw the box it did not load, (x, y, axis) through est
        (the mission's pose of members[0]), or None."""
        b = self.last_box
        if b is None:
            return None
        rel = relative(self.sim.head, (b['xy'][0], b['xy'][1], 0.0))
        xy = compose(est, (rel[0], rel[1], 0.0))[:2]
        a = b.get('face') if b['standing'] else (b['axis'] or 0.0)     # (a standing box: its faces, None unseen)
        return xy[0], xy[1], None if a is None else (a - self.sim.head[2] + est[2]) % math.pi, b['standing']

    def ahead_clear(self, d):
        """load.py move(ahead=True): a run forwards of d m lining up, refused unless the front lidar sees d + ahead_m
        clear straight ahead (nearest_ahead, the median of a look; nothing within its reach: clear)."""
        front = self.members[0]
        self.sim.place_robots()
        got = []
        for _ in range(3):
            r = self.W.scan(front, self.W.robots[front], self.rng_rear, cone_deg=self.sim.cones.get(front, 0.0),
                            zero_deg=self.sim.zeros.get(front, 0.0))
            a = -math.pi + 2 * math.pi / len(r) * np.arange(len(r)) + math.radians(self.sim.zeros.get(front, 0.0))
            got.append(nearest_ahead(r, a, 1.2, 0.15))
        near = [v for v in got if v is not None]
        room = float(np.median(near)) if len(near) * 2 > len(got) else None
        if room is not None and room < d + LOAD['ahead_m']:
            self.log.append(dict(t=round(self.t, 1), what='AHEAD_REFUSED', d=round(d, 3), room=round(room, 3)))
            return False
        return True

    def back(self, d):
        """load.py move backwards: run d m back unless the rear lidar sees less than d + behind_m clear straight behind
        (nearest_behind; nothing within its reach: clear). True when it ran."""
        room = self.behind(scans=3, rng=self.rng_rear)
        if room is not None and room < d + LOAD['behind_m']:
            self.log.append(dict(t=round(self.t, 1), what='BACK_REFUSED', d=round(d, 3), room=round(room, 3)))
            return False
        if self.passage.boxes:                                         # boxes aboard: the front gate shut and opened
            self.t += 2 * LOAD['gate_s']                               # again (the passage's run backwards has it)
        self.move('run', -d, 'LoadBox')
        return True

    # ---- Unload (mascot_skills.unload) -----------------------------------------------------------------------------
    def behind(self, scans=10, rng=None, reach=UNLOAD['tower_reach_m']):
        """unload.py tower_gap: the median over a look (10 scans) of the nearest return behind the rear gate, or None.
        rng: the scans' noise (default the world's)."""
        rear = self.members[-1]
        self.sim.place_robots()
        d = []
        for _ in range(scans):
            r = self.W.scan(rear, self.W.robots[rear], rng or self.rng, cone_deg=self.sim.cones.get(rear, 0.0),
                            zero_deg=self.sim.zeros.get(rear, 0.0))
            a = -math.pi + 2 * math.pi / len(r) * np.arange(len(r)) + math.radians(self.sim.zeros.get(rear, 0.0))
            d.append(nearest_behind(r, a, reach, UNLOAD['tower_aside_m']))
        got = [v for v in d if v is not None]
        return float(np.median(got)) if len(got) >= len(d) // 2 + 1 else None

    def unload(self, tower, gap=UNLOAD_GAP):
        self.turn()
        gap_m = max(0.0, gap - TOWER_HALF)
        self.blind = False                                           # (unload.py: nothing behind, left where it stood)
        if gap_m > 0:
            self.t += 0.3 + UNLOAD['look_s']
            d = self.behind(reach=tower_reach(gap_m))
            self.blind = d is None
            if d is not None and abs(d - gap_m) > UNLOAD['gap_tol_m']:
                self.move('run', gap_m - d, 'Unload')
        self.t += UNLOAD['gate_s']
        rear = compose(self.sim.pivot(), (-self.body.length / 2, 0.0, 0.0))
        lay = [(b[0], compose(rear, (REAR_GATE + b[1] + BOX_LEN[b[0]['tier']] / 2 + self.rng.uniform(0.0, 0.005), 0.0, 0.0)))
               for b in self.passage.boxes]                          # where they lie, left behind as the train goes
        self.passage.boxes = []
        n = len(self.members)
        self.move('run', SKILL_PASSAGE[n] + LONGEST[n] + UNLOAD['clear_m'], 'Unload', speed=UNLOAD['speed'])
        for o, p in lay:
            yaw, tag = p[2] + self.rng.normal(0.0, math.radians(1.0)), 'laid:' + o['tag']
            self.W.put_lying_box(tag, p[0], p[1], yaw, o['tier'])
            self.cam.truth.append(('box', p[:2], o['tier'], False, tag, yaw % math.pi))
            self.laid_true.append((o['tag'].split(':')[-1], p[:2]))      # the box's own tag
        self.t += UNLOAD['gate_s']
        return 'OK'


class Sched:
    """Units acting at once in the 2D world, one at a time in the order of their clocks (a conservative discrete-event
    clock): a unit about to act (a motion, a scan, a skill, time spent) waits while another is behind it; ties go to
    the unit added first. Only the unit whose turn it is runs, so a run is deterministic."""

    def __init__(self, units):
        self.cv, self.units, self.running = threading.Condition(), list(units), None

    def _next(self):
        return min(self.units, key=lambda u: (u.t, self.units.index(u))) if self.units else None

    def at(self, u):
        with self.cv:
            if self.running is None or self.running is u:
                self.running = self._next()
                self.cv.notify_all()
            self.cv.wait_for(lambda: self.running is u)

    def leave(self, u):
        with self.cv:
            self.units.remove(u)
            if self.running is u or self.running is None:
                self.running = self._next()
            self.cv.notify_all()


UNDOCK_S, DOCK_S = 11.0, 16.0           # the skills' MuJoCo trials (48 each, nominal): undock 10.9-11.1 s, dock 15.5-16.6 s
CLEARANCE = 0.10                        # Undock backs the follower away to this (mascot_skills.dock clearance_mm)
DOCK_VALID = (0.10, 0.25, 0.008, 5.0)   # Dock's start as validated (gap from the leader's rear m, offset m, yaw deg:
                                        # mascot_skills.trials dock_world; 192/192 nominal)
DOCK_ASSUMED = (0.06, 0.35, 0.04, 10.0)  # taken to work as well (the skill looks round and steers onto the leader's axis,
                                        # meeting it at 20 deg at most): NOT validated, each such dock is noted


class Arena2D:
    """The 2D world with the robots in units that go their own ways (M2): one World2D, one camera truth, what was laid;
    the units (Train2D), their clocks kept in order while they act at once (sched), Undock and Dock stand-ins."""

    def __init__(self, w, rng, slide=0.08, reach=1.0, log=None):
        self.w, self.rng, self.slide, self.reach = w, rng, slide, reach
        self.W = World2D.from_world(w, robot_poses={})
        self.cam = Camera2D(self.W, w, rng, reach=reach)
        self.laid_true, self.log = [], [] if log is None else log
        self.units, self.every, self.sched = [], [], None              # units now, every unit there has been

    def unit(self, members, head, t=0.0):
        u = Train2D(self.w, self.rng, self.slide * (len(members) - 1) / 2, self.reach, self.log, members, self, head, t)
        u.sim.peers = lambda u=u: [v.sim for v in self.units if v is not u]
        self.units.append(u)
        self.every.append(u)
        return u

    def note(self, t, what, **kw):
        self.log.append(dict(t=round(t, 1), what=what, **kw))

    def after(self, train, *others):
        """The unit acts only once the others are done (its clock on to theirs)."""
        train.t = max([train.t] + [o.t for o in others])

    @contextmanager
    def together(self, trains):
        """The units act at once, in the order of their clocks (each a thread; done() when it ends)."""
        self.sched = Sched(trains)
        try:
            yield
        finally:
            self.sched = None

    def begin(self, train):
        """A unit's thread starts (its turns come through sched)."""

    def done(self, train):
        self.sched.leave(train)

    def undock(self, u, follower, clearance=CLEARANCE):
        """mascot_skills.dock execute_undock: the follower and those docked behind it back straight away from the
        leader to `clearance`; the leader's side holds still. Returns (the leader's unit, the follower's unit)."""
        assert not u.passage.boxes, 'undocking a train with boxes aboard'
        i, t = u.members.index(follower), u.t + UNDOCK_S
        self.units.remove(u)
        lead = self.unit(u.members[:i], u.sim.head, t)
        fol = self.unit(u.members[i:], compose(u.sim.head, (-i * PITCH, 0.0, 0.0)), t)
        peers, fol.sim.peers = fol.sim.peers, lambda: [v.sim for v in self.units if v is not fol and v is not lead]
        n = len(fol.sim.hits)                                          # (docked, it touches the leader: the dock)
        fol.sim.move('run', -clearance)
        fol.sim.peers = peers
        self.hit(t, 'Undock', fol, n)
        self.note(t, 'UNDOCK', lead=lead.members, fol=fol.members)
        return lead, fol

    def hit(self, t, by, u, n):
        """What a stand-in's own motion touched (u.sim.hits since n), as Train2D.move notes it."""
        if len(u.sim.hits) > n:
            self.note(t, 'HIT', by=by, tags=sorted({x for _, ts in u.sim.hits[n:] for x in ts}))

    def dock(self, lead, fol):
        """mascot_skills.dock execute: the follower (and those docked behind it) drives in behind the leader, its
        camera on the leader's tag, and latches; the leader's side holds still. Returns (code, the docked unit)."""
        t0 = max(lead.t, fol.t)
        rear = compose(lead.sim.head, (-(len(lead.members) - 1) * PITCH - 0.075, 0.0, 0.0))
        rel = relative(rear, compose(fol.sim.head, (0.075, 0.0, 0.0)))      # its front in the leader's rear frame
        gap, off, yaw = -rel[0], rel[1], math.degrees(abs(rel[2]))
        within = lambda e: e[0] <= gap <= e[1] and abs(off) <= e[2] and yaw <= e[3]
        valid = within(DOCK_VALID)
        self.note(t0, 'DOCK', lead=lead.members, fol=fol.members, gap=round(gap, 3), off=round(off, 4),
                  yaw=round(yaw, 1), validated=valid)
        if not valid and not within(DOCK_ASSUMED):
            lead.t = fol.t = t0 + 3 * DOCK_S                            # it looks round, backs off, gives up
            return 'NOT_FOUND', None
        to = compose(lead.sim.head, (-len(lead.members) * PITCH, 0.0, 0.0))   # the follower's base_link, docked
        peers, n = fol.sim.peers, len(fol.sim.hits)
        fol.sim.peers = lambda: [v.sim for v in self.units if v is not fol and v is not lead]
        p0, p1 = fol.sim.pivot(), compose(to, (-fol.body.head_offset(), 0.0, 0.0))
        for f in np.linspace(0.0, 1.0, max(2, int(math.dist(p0[:2], p1[:2]) / 0.01) + 1)):
            fol.sim._check((p0[0] + f * (p1[0] - p0[0]), p0[1] + f * (p1[1] - p0[1]), p0[2] + f * wrap(p1[2] - p0[2])), 'dock')
        fol.sim.peers = peers
        self.hit(t0, 'Dock', fol, n)
        self.units.remove(lead), self.units.remove(fol)
        return 'OK', self.unit(lead.members + fol.members, lead.sim.head, t0 + DOCK_S + max(0.0, gap - 0.10) / 0.03)


def run_2d(w, seed, slide=0.08, limit=3600.0, reach=1.0, radius=0.5, adaptive_gap=False, spread=0.0, floor_rule=False,
           one_per_trip=False):
    """One M1 mission in world w; judged on the truth: dict(ok, why, t, delivered, n, far, danger, bumped, log)."""
    log = []
    train = Train2D(w, np.random.default_rng(seed), slide, reach, log)
    m = Mission(train, MEMBERS, start=train.head0, radius=radius, adaptive_gap=adaptive_gap,   # (v2 P9: no box count)
                reach=reach, limit=limit, log=log, spread=spread, floor_rule=floor_rule, one_per_trip=one_per_trip)
    T, n = (w['tower']['x'], w['tower']['y']), len(w['boxes'])

    def delivered():                                 # the boxes delivered, on the truth (the harness's, not the mission's)
        robots = train_poses(train.sim.head, MEMBERS)
        last = dict(train.laid_true)                 # where each box was laid last
        aboard_now = {b[0]['tag'].split(':')[-1] for b in train.passage.boxes}
        return {tag for tag, p in last.items() if tag not in aboard_now and math.dist(p, T) <= radius
                and not any(aboard(p, q) for q in robots.values())}
    m.done = lambda: len(delivered()) == n           # v2 P9: the trial stops on the truth, as the v2 simulator ends on
    why = m.run()                                    # real delivery (before: the mission's own count of n laid)
    good = delivered()
    hits = {}
    for _, tags in train.sim.hits:
        for tag in tags:
            hits[tag] = hits.get(tag, 0) + 1
    danger = sorted(t for t in hits if t.startswith(DANGER))
    return dict(ok=len(good) == len(w['boxes']) and not danger, why=why, t=round(train.t, 1), delivered=len(good),
                n=len(w['boxes']), far=[round(math.dist(p, T), 3) for _, p in train.laid_true], danger=danger,
                bumped=sorted(t for t in hits if not t.startswith(DANGER)), log=log, mission=m, train=train)

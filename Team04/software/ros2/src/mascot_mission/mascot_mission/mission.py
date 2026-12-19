"""M1: one docked train finds every box, loads it and lays it by the tower. The engineered layers (localize, plan,
navigate) and the robots' own lidar candidate code (perceive2d.Knowledge), over whatever reaches the train:

    train.move(kind, v, then=())  one run_plan motion ('run' m | 'turn' rad); returns when the train stands; then:
                              motions [(kind, v)] made after it in the same plan, no stop between them
    train.odom()              members[0]'s odometry pose (x, y, yaw) in its odom frame
    train.scans()             every member's ranges (angle_min -pi, increment 2 pi / n), taken standing
    train.look(kb, est, sight, wait=True)  the camera's identifications into kb (perceive2d.Knowledge), put into the map
                              through est, where the mission believes members[0] is; sight(xy) (M2): False where the
                              line of sight to xy crosses another unit (its parts are not taken for boxes); wait: for a
                              look taken standing here (else what it has)
    train.load_box(box, tip_only=False, aboard=0.0)  LoadBox on a box of kb: a SkillCode name ('OK', 'MISALIGNED',
                              'FULL', ...); tip_only: a standing box only tipped over ('OK': it lies, not loaded);
                              aboard: the passage the boxes already aboard take (LoadBox shuts the front gate backing)
    train.skill_box(est)      where LoadBox's camera last saw a box it did not load: (x, y, axis, standing) in the map
                              (standing: its faces' normal, None unseen), or None; train.skill_attempts(): its attempts
    train.unload(tower, gap)  Unload at the tower of kb, the gate opened with the tower gap m behind the rear end
    train.now()               seconds; train.spend(s): time the mission layer spends thinking (the 2D world's clock;
                              real time on the robots)

mission2d.Train2D is the 2D world (trainsim, a camera model, stand-ins for the skills); a ROS node gives the robots.
Decisions (decide): carrying and nothing found fits: deliver; something found fits: load the nearest; anything left to
look at (v2 P9, count-free: the robots are not told how many boxes there are; was: the tower or boxes missing by the
count): look at what the lidar found, else sweep the floor with the camera; else deliver what is aboard; nothing left
to do: 'all laid'.
"""
import functools
import itertools
import math

import numpy as np
from scipy import ndimage
from scipy.signal import fftconvolve

from mascot_mission.grid import Grid
from mascot_mission.localize import Localizer, compose, relative
from mascot_mission.navigate import Navigator
from mascot_mission.perceive2d import CAMERA, Knowledge
from mascot_mission.plan import (ANGLE, BACKUP, FACE_ERR, FACE_FAR, LINE_ERR, LOAD_BACK, SHUFFLE_BACK, SHUFFLES, UNLOAD_GAP, Body, Planner,
                                  backing, backing_align, body_discs, delivery_bearings, facing, facing_align, leaving,
                                  unload_gap, viewing, viewing_align, viewing_any, wrap)
from mascot_mission.sim2d import BOX_LEN, LASER_X, rects_overlap

PASSAGE = 0.3855          # box length a 3-train's passage takes (loaded and carried in MuJoCo: 1+1+1, 1+2, 3)
FACE_KEYS = ('face', 'face_cs', 'face_err', 'face_skill', 'face_aim')   # a standing box's faces in the knowledge (moved: gone)
GIVE_UP = 6               # LoadBox failures and refusals at one box after which it stays set aside (Mission.progress)
                          # (11-22: and as many plans with no way to load it: MuJoCo 11-15, 40-166 'load: no way' at one
                          # record, each cleared by the next look's progress(), until the time limit or 'stuck')
KEEP_ASKEW = {1: math.radians(35.0), 2: math.radians(20.0), 3: math.radians(25.0)}   # a box a failed load may have
                          # pushed over, unseen since, is kept clear this far off the push either way: as far as boxes
                          # fell pushed at any angle (the skills' MuJoCo load trials, 48 standing boxes: 31, 15, 21 deg)
                          # though LoadBox now pushes square enough to fall straight (plan.ASKEW): it may have slid
FRONT_GATE = 0.407        # the closed front gate's inner face ahead of the train's rear end (HEAD's front edge less 43 mm)
REAR_GATE = FRONT_GATE - PASSAGE   # the closed rear gate's inner face ahead of the rear end
OTHER_GROW = 0.05         # another unit's body grown by this: its pose and ours, each a few cm off
ISOLATED = 0.40           # m: nothing else known this near a box or the tower (boxes stand 0.5 m off walls and furniture,
                          # 0.61 m apart, 1 m off the tower: all 126 of the G1 rule worlds'); 4 % of the furniture's legs
                          # (a chair's stand 0.36 m apart)
REVIEW_S = 120.0          # s after which a lone thing that had no view is tried again (Mission._explore_step)
SHORT_RUN, LONG_RUN = 0.6, 2.0   # m a run goes between stands: while a box may be unfound, as far as the last look saw
                          # the floor (Navigator max_run); every box found, nothing on it the lidar misses: on (each
                          # stand's motion costs 1.5-1.9 s more, its stand 0.7: 0.6 m legs made 3 m take ~39 s, 12 s
                          # driven)
SHADE_APART = math.radians(120.0)   # a face in shade shows no colour from a sector of bearings this wide (MuJoCo's
                          # detector; perceive2d.Camera2D.dark): a look this far from every one that saw none is out of it
TURN_LIMITS = (1.0, 1.0)  # rad/s, rad/s^2 of the mission's own turns (the skills keep train.LIMITS): MuJoCo, the 22 moves x
                          # 4 worlds (~/mascot_work/scriptopt/speed n*_v40): lone, twos and threes ended their turns
                          # within 0.47, 1.01 and 0.64 deg, docks drawn 1.05 mm at most; a docked three turns no faster
                          # (its motors) but starts sooner (it sits until the ramped command overcomes its wheels' scrub,
                          # duty 0.6-0.75): its turns 0.2-1.0 s shorter on the same worlds
COUNT_PRIOR = {1: 7.5, 2: 11.5, 3: 16.0}   # v2 P9 (count-free): the prior mean of the box count by the number of sets
                          # in the mission, the mean of the v2 problem's count range (research/fastsim_v2/worlds.V2: 5-10,
                          # 8-15, 12-20; sim.Env.prior_n), known to every unit before the mission; the count itself is not
PRIOR_W = 0.1             # v2 P9: the prior's weight, as a share of the floor (research/fastsim_v2/sim.PRIOR_W)
LIDAR_REG = 4.0           # v2 P9: m from a lidar within which it registers a box-like thing (mascot_perception.scan.
                          # candidates' max_range, as Knowledge.add_scans calls it): the lidar's part of seen_share
LIDAR_RANGE = 3.0         # v2 P9 (B2): m a stand's lidar sweep reaches in the v2 seen share, the fast simulator's own
                          # (research/fastsim_v2/systems/mascot.json sensing.lidar_range_m; b0sense: scans at stands)
LIDAR_HITS = 2            # v2 P9: scans after which a box there would be registered (research/fastsim_v2/sim.LIDAR_HITS;
                          # the robots' own lidar tracks confirm a thing on its 2nd detection, Knowledge.add_scans)
CARRY_S = 120.0           # v2 P9: s a train carrying may look on for one more box, from when the first box now aboard
                          # was loaded (research/fastsim_v2/rules.CARRY_S; Mission.carry_on)
PLAN_S = 4.5              # s a decision takes: its planning, localization and perception (the 2D world's clock). MuJoCo
                          # M1, nominal, 4 trials at once: the node's time not spent in moves, scans, looks and skills,
                          # 4.46 s a decision (127 in 8 worlds); the same code takes ~1.4 s a decision in the 2D world on
                          # an idle machine (in MuJoCo, /clock wakes every node 200 times a second)


@functools.lru_cache(maxsize=None)
def _trips_after(kinds, counts, used, passage):
    """Passage loads begun after the current one (`used` m of it taken) for the boxes left (counts per length in
    kinds), next fit, over every order of them."""
    best = None if any(counts) else 0
    for i, L in enumerate(kinds):
        if counts[i]:
            c = counts[:i] + (counts[i] - 1,) + counts[i + 1:]
            n = 1 + _trips_after(kinds, c, L, passage) if used + L > passage + 1e-9 else _trips_after(kinds, c, used + L, passage)
            best = n if best is None else min(best, n)
    return best


def fewest_trips(lengths, passage=PASSAGE):
    """The fewest passage loads the box lengths pack into (next fit over every order: exact). Counted by the boxes of
    each length, as orders of equal lengths are one order (10-31: every permutation of ten known boxes took 1.5 s a
    decision; of fifteen it would not end)."""
    if not lengths:
        return 0
    kinds = tuple(sorted(set(lengths)))
    return min(len(lengths), 1 + _trips_after(kinds, tuple(lengths.count(L) for L in kinds), 0.0, passage))


def worth_loading(fits, rest, used, passage=PASSAGE):
    """Of the boxes that fit what is aboard (`used` m of the passage), those in a load that leaves the rest of the
    known boxes to the fewest trips: every trip lays a line of boxes by the tower and the lines crowd it (M1's limit
    at 0.5 m); nearest-first packed 1+1, 2, 2 where 1+2, 1+2 does."""
    lengths = [BOX_LEN[o['tier']] for o in rest]
    best, pick = None, set()
    for k in range(1, len(rest) + 1):
        for S in itertools.combinations(range(len(rest)), k):
            if used + sum(lengths[i] for i in S) > passage + 1e-9:
                continue
            n = fewest_trips([lengths[i] for i in range(len(rest)) if i not in S], passage)
            if best is None or n < best:
                best, pick = n, set(S)
            elif n == best:
                pick |= set(S)
    ids = {id(rest[i]) for i in pick}
    return [o for o in fits if id(o) in ids]


def dark_arc(o):
    """The narrowest arc of bearings holding every look that saw no colour on o (rad; 0 for one look or none)."""
    b = sorted(a % (2 * math.pi) for a in list(o.get('dark_from', ())) + list(o.get('views', ())))
    if len(b) < 2:
        return 0.0
    return 2 * math.pi - max([q - p for p, q in zip(b, b[1:])] + [b[0] + 2 * math.pi - b[-1]])


def lying_discs(xy, yaw, L):
    """What the planner keeps clear of a box lying along yaw (Mission.objects): discs over its length."""
    return [(xy[0] + u * math.cos(yaw), xy[1] + u * math.sin(yaw), 0.055)
            for u in (np.arange(-L / 2 + 0.03, L / 2 - 0.03 + 1e-9, 0.04) if L > 0.06 else [0.0])]


@functools.lru_cache(maxsize=None)
def laid_halfangle(lay, back, tiers, gap):
    """How far off a laid line's bearing (rad) a later delivery of a `back`-train may back in, as the planner itself
    has it: plan.delivery_bearings by a tower on an open map with only that line, of `tiers` in loading order laid by
    a `lay`-train as Mission.lay lays them from `gap` (the last loaded against its front gate). The geometry by hand
    before kept 2-9 deg too little (the body's and the boxes' discs, body_clear's need, the clearance's half cell): 2D
    worlds5cal 113, the fifth box had no bearing left. 3-train: tier 1, 2, 3 alone 33, 39, 46 deg; 1+1 46, 1+2 60
    (2+1 73)."""
    s, objs = Body(lay).front_gate, []
    for t in reversed(tiers):
        s -= BOX_LEN[t]
        objs += lying_discs((gap + s + BOX_LEN[t] / 2, 0.0), 0.0, BOX_LEN[t])
    g = Grid(half=1.5)
    g.seen[:] = True
    P = Planner(g, Body(back))
    P.search((1.2, 1.2, 0.0), lambda p, X, Y, A: np.zeros(X.shape, bool), objs)   # (its maps)
    free = np.flatnonzero(delivery_bearings(P, (0.0, 0.0), UNLOAD_GAP, n=360))
    return math.radians(min(min(i, 360 - i) for i in free)) if len(free) else math.pi


def lay_n(tiers, n):
    """The modules of the train that lays a line of `tiers` where an n-train carries the rest: a tier 3 box only the
    three docked carry (M2: they dock again for it)."""
    return 3 if 3 in tiers else n


def arcs_take(free, widths):
    """Whether lines of these half-angles (rad) fit the free bearings (bool, evenly round the tower), each pair of
    lines the wider one's half-angle apart (whichever is laid first): laid widest first round from each free bearing in
    turn, every next one on the first free bearing its predecessor's half-angle on, and the first the widest's
    half-angle past the last. Lines on two free arcs keep that apart too: the arcs' blocked gap counts (2D worlds5cal
    113: two tier 3 lines, 46 deg each, taken on arcs 30 deg apart; the last box had no bearing). ponytail: greedy
    from each start; sound (a yes holds), a few placements it may miss."""
    w = sorted(widths, reverse=True)
    n = len(free)
    if not w:
        return True
    k = [int(math.ceil(x / (2 * math.pi / n) - 1e-9)) for x in w]   # half-angles in bearing steps
    nxt = np.full(2 * n + 1, 3 * n)                   # the first free bearing at or after j (unwrapped; 3n: none)
    for j in range(2 * n - 1, -1, -1):
        nxt[j] = j if free[j % n] else nxt[j + 1]
    for s in np.flatnonzero(free):
        pos = s
        for x in k[:-1]:                              # (the next line its predecessor's half-angle on)
            pos = nxt[min(pos + x, 2 * n)]
        if pos - s < n and s + n - pos >= k[0]:       # (all within a turn, the widest's half-angle back to the first)
            return True
    return False


def given_up(o):
    """A box set aside for good: LoadBox failed at or refused it, or the planner found no way to load it, GIVE_UP times."""
    return o.get('fails', 0) + o.get('refused', 0) >= GIVE_UP or o.get('no_way', 0) >= GIVE_UP


def fallen_unseen(o):
    """A box a failed load may have pushed over (Mission.load), not seen since."""
    return o.get('fallen') is not None and not o.get('looks') and o.get('state') is None


class Mission:
    def __init__(self, train, members, start=(0.0, 0.0, 0.0), radius=0.5, adaptive_gap=False, reach=1.0,
                 half_fov_deg=24.0, limit=3600.0, log=None, grid=None, spread=0.0, floor_rule=False, survey=False,
                 one_per_trip=False, share=None, name=None, sets=1, arena=None):
        """start: members[0]'s pose in the map frame (the docked start fixes the map). radius: the delivery criterion.
        adaptive_gap: Unload may open the gates as far from the tower as keeps every box of the load within radius - 5
        cm (gap_max); otherwise UNLOAD_GAP. reach, half_fov_deg: HEAD's
        camera, as far and as wide as it names things. grid: the map (default Grid(): 4 m each way from the map
        origin, enough when the origin is the arena's centre; 6.5 m when it is where the train starts). spread: s per
        5 deg of free delivery bearings a delivery spoils while more are to come (plan.backing); 0: the nearest.
        floor_rule: runs only over floor the camera looked at or the train has stood on (a standing tier-1 box under
        up-tilted scan cones, a lying box: the lidar misses both; a train backing up blind hit one).
        survey: find everything as the mission would, then only go to where LoadBox would start for each box and Unload
        for the tower (a 'visit' note each), loading nothing: the navigation and perception, before the skills exist.
        one_per_trip: deliver every box before loading the next (LoadBox backs up with its front gate open, and a box
        already in the passage slides out: until the skill closes it when backing with cargo).
        share: another unit's Mission whose map, objects and floor records this unit shares (M2: the robots split into
        units that go their own ways); name: this unit's, in its notes. others (set_others): the other units.
        sets: how many sets the mission has (v2 P9, count-free: the prior of the box count, COUNT_PRIOR; v1 took the
        box count, n_boxes, which no robot knows in v2). arena: (x, y, heading, side x, side y), the arena's rectangle in
        the map frame, when the mission is told it (v2 P9 B2: a v2 mission input, as the fast simulator's units know the
        arena's walls; seen_share); None: not told."""
        self.one_per_trip, self.box_trace = one_per_trip, None
        self.tip_only = True                          # LoadBox only tips a standing box where it has no room to load it
        self.train, self.members, self.limit = train, list(members), limit
        self.radius, self.adaptive_gap, self.spread, self.floor_rule = radius, adaptive_gap, spread, floor_rule
        self.survey, self.on_note = survey, None      # on_note(entry): every note as it is made (a node publishes it)
        self.halted = None                            # halted(): True once the operator stopped the robots (a node sets it)
        self.done = None                              # v2 P9: done(): True once every box is delivered on the truth -- the
        #                                               2D harness's stop (mission2d.run_2d, m2.run_m2_2d), as the v2
        #                                               simulator ends on real delivery; never set on the robots
        self.t_load = None                            # v2 P9: when the first box now aboard was loaded (carry_on, CARRY_S)
        self.reach, self.half = reach, math.radians(half_fov_deg)
        self.body = Body(len(self.members))
        self.loc = Localizer(self.members, start, grid if share is None else share.loc.grid)
        self.kb = Knowledge() if share is None else share.kb   # v2 P9 (count-free): no box count
        self.prior_n = COUNT_PRIOR[sets] if share is None else share.prior_n   # v2 P9: the count prior's mean (unfound)
        self.arena = arena if share is None else share.arena                   # v2 P9 (B2): seen_share's floor
        self.nav = Navigator(self.loc, self.body, self.move, self.scans, on_stand=self.travel_stand,
                             seen_floor=self.known_floor if floor_rule else None)
        self.nav.long_run = LONG_RUN                  # (runs on a way through, over floor known clear: Navigator.run_cap)
        g = self.loc.grid
        if share is None:
            self.stands = None if arena is None else np.zeros(g.lo.shape, np.uint8)   # v2 P9 (B2): stands that swept
            #                                            each cell (LIDAR_RANGE, up to LIDAR_HITS: the v2 seen share)
            self.looked = np.zeros(g.lo.shape, bool)     # floor the camera has seen
            self.tried = np.zeros(g.lo.shape, np.uint8)  # sweeps that aimed at a cell (an occluded one is given up after 2)
            self.swept = np.zeros(g.lo.shape, bool)      # floor the train's body has covered: nothing lies there unseen
        else:
            self.looked, self.tried, self.swept, self.stands = share.looked, share.tried, share.swept, share.stands
        self.name, self.others, self.last, self.busy, self.going = name, None, None, None, None
        self.target, self.keep_off = None, None      # (M2) what it is going for; keep_off(): [(x, y, r)] others claim
        self.peers, self.exploring = None, False      # (M2) peers(): [(the others' pivot xy, whether exploring)]
        self.cover(self.loc.pose)
        self.carried, self.log = [], [] if log is None else log
        self.odom0 = train.odom()

    # ---- the train: motions, stands, perception -------------------------------------------------------------------
    def odom_delta(self):
        """members[0]'s motion since last asked, in its frame of then (odometry: what the localizer carries)."""
        now = self.train.odom()
        d, self.odom0 = relative(self.odom0, now), now
        return d

    def move(self, kind, v, then=()):
        """then: the run made right after this turn in the same train plan, [('run', m)] (Navigator.run_after)."""
        before = self.loc.pose
        self.last = self.nav.pivot()                  # (others keep clear of the way it went, and goes: going)
        self.going = [(kind, v)] + list(then)
        try:
            self.train.move(kind, v, then=then)
        finally:
            self.going = None
        moved = d = self.odom_delta()
        after = compose(before, d)                    # the floor it passed over (believed; runs: every 5 cm)
        if then:                                      # turned on the spot about the pivot, then ran: the run from the
            h = self.body.head_offset()               # pivot turned by all of the heading change
            p = compose(before, (-h, 0.0, 0.0))
            for f in np.linspace(0.0, 1.0, max(1, int(abs(d[2]) / math.radians(15.0))) + 1):
                self.cover(compose((p[0], p[1], p[2] + f * d[2]), (h, 0.0, 0.0)))
            before = compose((p[0], p[1], p[2] + d[2]), (h, 0.0, 0.0))
            kind, v, d = 'run', then[-1][1], relative(before, after)
        n = max(1, int(abs(v) / 0.05)) if kind == 'run' else max(1, int(abs(d[2]) / math.radians(15.0)))
        for f in np.linspace(0.0, 1.0, n + 1):
            self.cover(compose(before, (f * d[0], f * d[1], f * d[2])))
        self.cover(after)
        return moved

    def known_floor(self):
        """The floor rule's floor known clear: the camera looked there or the body covered it, and the gaps between no
        box fits in. A box stands on 5 x 5 cm (lies 5 cm wide), so at any yaw it touches a whole 2 x 2 block of cells;
        the camera's rays and the map's erasures leave single cells out (MuJoCo seed 110: one 2 cm beside the train,
        where the box it then loaded had stood, and the planner's discs, bulging 2.2 cm past the sides between their
        centres, took backing out the way it came for going deeper into unseen floor: no way out after the load).
        Every box found (none a failed load may have pushed over unseen): nothing the lidar misses lies on the floor, so
        all of it is known clear (2D worlds5 12: the trips after the last box was found took up to 3x the same trips
        with the floor known; ponytail: the task's floor holds boxes only; low things of other kinds would need it).
        v2 P9 (count-free): 'every box found' is now the search over (searched: nothing left to look at), as v2's
        rules read searched() where v1 read all_found()."""
        if self.searched() and not any(fallen_unseen(o) for o in self.kb.objects):
            return np.ones(self.looked.shape, bool)
        unknown = ~(self.looked | self.swept)
        return ~ndimage.binary_opening(unknown, structure=np.ones((2, 2), bool))

    def searched(self):
        """v2 P9 (count-free; research/fastsim_v2 rules.searched, sim.Env.searched): nothing is left for the set to look
        at as it knows -- the last explore_step (of any unit of the set: they share the knowledge) found no floor to
        sweep and no thing to look at again within its tries, and nothing new was registered since (kb.next_id).
        Replaces all_found() (every box found by the count kb.n, which no robot knows in v2). Approximation: the
        simulator makes its candidates afresh each decision; here a thing set aside (skip) and freed again by
        progress() counts only at the next explore_step, which every decision with nothing else to do makes."""
        return self.kb.searched_at is not None and self.kb.searched_at == self.kb.next_id

    def seen_share(self):
        """v2 P9 (count-free; sim.Env.seen_share): the share of the set's free floor (the lidar's map: seen, nothing
        standing there) where its sensing would have registered a box -- looked at by a camera, under a body, or
        within LIDAR_REG of a body's track and seen by a lidar. Approximation: the simulator counts per cell the
        lidar scans that swept it (Knowledge.swept, LIDAR_HITS); the robots keep no such count, so the lidar's part
        is the mapped floor within LIDAR_REG of the floor the bodies covered (swept), occlusion only as far as some
        lidar has seen the cell from somewhere, and only once the set has made LIDAR_HITS scans (its lidar tracks
        register nothing before: at the start the estimate is the prior's, as the simulator's). Once a decision
        (cached as free_bearings). v2 P9 (B2): told the arena (self.arena), the simulator's share -- its floor every cell
        of the arena not mapped as a thing and not given up (aimed at twice, unseen: the simulator's dead), the lidar's
        part the floor some lidar mapped within LIDAR_RANGE of LIDAR_HITS of the set's travel stands or more (sweep: the
        simulator's swept, a scan at each stand of a unit's travel, 3 m). Untold, as phase A: on the floor the lidar mapped, near the track
        after any two scans -- most of the floor at once (2D dev world 0: 0.82 at 12 s, H1apart's theta 0.5 reached at
        25-54 s on dev worlds 0-2; the simulator's 0.54 at 82 s, theta reached at 111-145 s)."""
        key = (self.train.now(), len(self.log))
        c = self.__dict__.get('_share')
        if c is None or c[0] != key:
            g = self.loc.grid
            seen = self.looked | self.swept
            if self.arena is not None:                # (v2 P9 B2: the simulator's floor and lidar part)
                free = self.arena_floor() & ~g.things() & ~((self.tried >= 2) & ~self.looked)
                seen = seen | (self.stands >= LIDAR_HITS) & g.seen
            else:
                free = g.seen & ~g.things()
                if sum(u['scan_no'] for u in self.kb.units.values()) >= LIDAR_HITS:
                    seen = seen | (ndimage.distance_transform_edt(~self.swept) * g.res <= LIDAR_REG)
            c = self._share = (key, float((seen & free).sum() / max(1, free.sum())))
        return c[1]

    def arena_floor(self):
        """v2 P9 (B2): the map cells inside the arena (self.arena), once."""
        if self.__dict__.get('_arena') is None:
            g, (x, y, h, sx, sy) = self.loc.grid, self.arena
            c = g.origin[0] + (np.arange(g.n) + 0.5) * g.res
            X, Y = np.meshgrid(c, g.origin[1] + (np.arange(g.n) + 0.5) * g.res, indexing='ij')
            u, v = (X - x) * math.cos(h) + (Y - y) * math.sin(h), -(X - x) * math.sin(h) + (Y - y) * math.cos(h)
            self._arena = (np.abs(u) <= sx / 2) & (np.abs(v) <= sy / 2)
        return self._arena

    def unfound(self):
        """v2 P9 (count-free; sim.Env.unfound, decision (c) and review fix C1): how many boxes the set has not found,
        estimated; 0 once its search is over. The Gamma-Poisson posterior mean of the count, (registered + prior_n
        PRIOR_W) / (seen_share + PRIOR_W), less those named. registered: the boxes named, and the things the lidar
        or a camera gave that no look has named yet ('unknown'), each counted with the share of the things resolved
        that were boxes, (named + 1) / (named + resolved empty + 2). Approximation: resolved empty = lidar things a
        look named an obstacle or could not name (mostly table legs, the simulator's suspects; a box in shade too,
        which the simulator keeps unresolved). A box seen again by the tower (at_tower: laid already) is not named
        twice. Replaces n - named (lines_to_come, m2.snapshot)."""
        if self.searched():
            return 0
        objs = self.kb.objects
        named = sum(o['kind'] == 'box' and o.get('state') != 'at_tower' for o in objs)
        pend = sum(o['kind'] == 'unknown' for o in objs)
        empty = sum(o['kind'] in ('obstacle', 'unnamed') and o.get('source') == 'lidar' for o in objs)
        reg = named + pend * (named + 1.0) / (named + empty + 2.0)
        return max(0, int(round((reg + self.prior_n * PRIOR_W) / (self.seen_share() + PRIOR_W) - named)))

    def cover(self, head):
        """Mark the floor under the body with members[0] at `head` as covered."""
        g = self.loc.grid
        piv = compose(head, (-self.body.head_offset(), 0.0, 0.0))
        r = math.hypot(self.body.length, self.body.width) / 2
        i0, j0 = g.index((piv[0] - r, piv[1] - r))
        i1, j1 = g.index((piv[0] + r, piv[1] + r)) + 1
        i0, j0, i1, j1 = max(i0, 0), max(j0, 0), min(i1, g.n), min(j1, g.n)
        I, J = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
        dx, dy = g.origin[0] + (I + 0.5) * g.res - piv[0], g.origin[1] + (J + 0.5) * g.res - piv[1]
        c, s = math.cos(piv[2]), math.sin(piv[2])
        inside = (np.abs(c * dx + s * dy) <= self.body.length / 2) & (np.abs(-s * dx + c * dy) <= self.body.width / 2)
        self.swept[I[inside], J[inside]] = True

    def scans(self):
        return self.train.scans()

    # ---- other units (M2) -----------------------------------------------------------------------------------------
    def set_others(self, others):
        """others(): the other units' bodies as they believe them, [(pivot x, y, heading, length, width)]: where each
        stands and the way its last motion went (it may still be under way). Kept clear of (objects); their returns
        are neither mapped nor lidar candidates (their lidar housings would map as legs where they once stood); the
        camera sees no floor behind them."""
        self.others = others
        self.loc.drop = self.on_others
        self.nav.may_retrace = lambda kind, v: self.motion_clear(kind, -v)
        self.nav.motion_ok = self.motion_clear

    def footprint(self, t=None):
        """This unit for another whose clock reads t: its body where it stands (believed), and while anything of its may
        still be under way (train.idle: in 2D its clock ahead of t), the motion it is making, the way its last went, or
        where a skill may sweep."""
        p = self.nav.pivot()
        out = [(p[0], p[1], p[2], self.body.length, self.body.width)]
        if t is not None and self.train.idle(t):
            return out
        q = p
        for kind, v in self.going or ():              # motions under way (on the robots others plan meanwhile): a turn
            n = max(2, int(abs(v) / 0.05) + 1 if kind == 'run' else int(abs(v) / math.radians(15.0)) + 1)   # and the
            out += [(q[0] + f * v * math.cos(q[2]), q[1] + f * v * math.sin(q[2]), q[2], self.body.length, self.body.width)
                    if kind == 'run' else (q[0], q[1], q[2] + f * v, self.body.length, self.body.width)   # run after it
                    for f in np.linspace(0.0, 1.0, n)]
            q = (q[0], q[1], q[2] + v) if kind == 'turn' else (q[0] + v * math.cos(q[2]), q[1] + v * math.sin(q[2]), q[2])
        if self.busy is not None:                     # a skill under way: all it may sweep along its axis
            out += [(p[0] + u * math.cos(p[2]), p[1] + u * math.sin(p[2]), p[2], self.body.length, self.body.width)
                    for u in np.arange(self.busy[0], self.busy[1] + 1e-9, 0.05)]
        if self.last is not None:
            q = self.last
            n = max(2, int(math.dist(p[:2], q[:2]) / 0.05) + 1, int(abs(wrap(p[2] - q[2])) / math.radians(15.0)) + 1)
            for f in np.linspace(0.0, 1.0, n)[:-1]:
                out.append((q[0] + f * (p[0] - q[0]), q[1] + f * (p[1] - q[1]), q[2] + f * wrap(p[2] - q[2]),
                            self.body.length, self.body.width))
        return out

    def motion_clear(self, kind, v, start=None):
        """The motion (kind, v) from where it stands (or from start, a pivot) keeps the body off the other units as
        they are now (grown): for a motion not planned at this unit's turn, after others moved (M2: a retrace, C
        trapped backed into H-A where A had run up, seed 126; look_along's run after its turns met C that had come
        meanwhile, seed 147)."""
        p, L, W = self.nav.pivot() if start is None else start, self.body.length, self.body.width
        if kind == 'run':
            path = [compose(p, (f * v, 0.0, 0.0)) for f in np.linspace(0.0, 1.0, int(abs(v) / 0.02) + 2)]
        else:
            path = [(p[0], p[1], p[2] + f * v) for f in np.linspace(0.0, 1.0, int(abs(math.degrees(v)) / 3) + 2)]
        return not any(rects_overlap(q, L + 2 * OTHER_GROW, W + 2 * OTHER_GROW, o[:3], o[3], o[4])
                       for q in path for o in self.others())

    def in_sight(self, xy):
        """Nothing of another unit lies between this unit's camera and xy (map). A camera cannot see through a robot, so
        what it names through one is a part of that robot. In MuJoCo M2 seed 20, C, backed off H's rear after the
        split, named that rear a lying tier-2 box on the floor 0.16 m before H (60 looks), and A, running up behind H,
        named it twice more: the carrier tried to load it 3 times, NOT_FOUND."""
        c = compose(self.loc.pose, (*CAMERA, 0.0))
        line = ((c[0] + xy[0]) / 2, (c[1] + xy[1]) / 2, math.atan2(xy[1] - c[1], xy[0] - c[0]))
        return not any(rects_overlap(line, math.dist(c[:2], xy), 0.01, o[:3], o[3], o[4]) for o in self.others())

    def on_others(self, pts, grow=OTHER_GROW):
        """True where points (k, 2), map frame, fall on another unit's body (grown)."""
        pts = np.asarray(pts, float).reshape(-1, 2)
        out = np.zeros(len(pts), bool)
        for x, y, a, L, W in self.others():
            c, s = math.cos(a), math.sin(a)
            u, v = (pts[:, 0] - x) * c + (pts[:, 1] - y) * s, -(pts[:, 0] - x) * s + (pts[:, 1] - y) * c
            out |= (np.abs(u) <= L / 2 + grow) & (np.abs(v) <= W / 2 + grow)
        return out

    def masked(self, scans):
        """The scans without the returns that fall on other units (from where this one is localized)."""
        out = {}
        for i, m in enumerate(self.members):
            if scans.get(m) is None:
                continue
            r = np.array(scans[m], float)
            p = compose(self.loc.pose, self.loc.rel[i])
            a = -math.pi + 2 * math.pi / len(r) * np.arange(len(r)) + p[2]
            ok = np.flatnonzero(np.isfinite(r))
            lx, ly = p[0] + LASER_X * math.cos(p[2]), p[1] + LASER_X * math.sin(p[2])
            r[ok[self.on_others(np.stack([lx + r[ok] * np.cos(a[ok]), ly + r[ok] * np.sin(a[ok])], 1))]] = np.inf
            out[m] = r
        return out

    def others_cells(self):
        """The map cells other units cover (grown)."""
        g = self.loc.grid
        out = np.zeros(g.lo.shape, bool)
        for x, y, a, L, W in self.others():
            R = math.hypot(L, W) / 2 + OTHER_GROW
            (i0, j0), (i1, j1) = np.maximum(g.index((x - R, y - R)), 0), np.minimum(g.index((x + R, y + R)) + 1, g.n)
            if i1 <= i0 or j1 <= j0:
                continue
            I, J = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
            on = self.on_others(np.stack([g.origin[0] + (I.ravel() + 0.5) * g.res, g.origin[1] + (J.ravel() + 0.5) * g.res], 1))
            out[I.ravel()[on], J.ravel()[on]] = True
        return out

    def perceive(self, scans):
        """Standing: lidar candidates, a look with HEAD's camera, the floor it saw."""
        loc, kb = self.loc, self.kb
        if self.others is not None:
            scans = self.masked(scans)
        kb.add_scans(scans, {m: compose(loc.pose, loc.rel[i]) for i, m in enumerate(self.members)}, self.members)
        kinds = {id(o): o['kind'] for o in kb.objects}
        self.train.look(kb, loc.pose, None if self.others is None else self.in_sight, wait=self.worth_a_look())
        c = compose(loc.pose, (*CAMERA, 0.0))
        for o in kb.objects:                          # named an obstacle by this look: no colour seen from here (a box
            if o['kind'] == 'obstacle' and kinds.get(id(o), 'obstacle') != 'obstacle':   # or the tower with its face
                o.setdefault('dark_from', []).append(math.atan2(c[1] - o['xy'][1], c[0] - o['xy'][0]))   # in shade)
        laid, tower = [o for o in kb.objects if o.get('state') == 'laid'], kb.tower()
        for o in kb.objects:                         # lidar returns off a box this train laid
            if o['kind'] == 'unknown' and any(math.dist(o['xy'], q['xy']) < BOX_LEN[q['tier']] / 2 + 0.06 for q in laid):
                o['kind'] = 'laid'
            elif o['kind'] == 'unknown' and o.get('source') == 'lidar' and loc.grid.reach(o['xy']) > 0.25:
                o['kind'] = 'structure'               # part of something large in the map (a wall broken by dropouts)
            elif (o['kind'] == 'box' and not o.get('state') and not o.get('blind') and tower is not None
                  and math.dist(o['xy'], tower['xy']) < self.radius):
                o['state'] = 'at_tower'               # delivered already (boxes are laid to 0.49 m): a box laid here,
                                                      # seen off where it was reckoned (Knowledge.near), is not loaded
                                                      # again nor counted
        ij = self.covered(loc.pose, loc.grid.things() if self.others is None else loc.grid.things() | self.others_cells())
        self.looked[ij[:, 0], ij[:, 1]] = True
        if self.stands is not None and not self.stands.any():   # v2 P9 (B2): the set's first stand sweeps (b0sense: the
            self.sweep()                                         # start's scan)

    def travel_stand(self, scans):
        """The navigator's stand after each run and turn of a travel: v2 P9 (B2) its lidar sweep (sweep), then perceive."""
        if self.stands is not None:
            self.sweep()
        self.perceive(scans)

    def sweep(self):
        """v2 P9 (B2): a stand's lidar sweep in the v2 seen share, as the fast simulator scans (b0sense: at the start and
        at the end of each run and turn of a unit's travel, LIDAR_RANGE round the unit; not at the stands of a skill, an
        undock or a dock, where the simulator's units do not scan): the floor within LIDAR_RANGE of HEAD counts one more
        scan, up to LIDAR_HITS."""
        np.minimum(self.stands + self.loc.grid.disc(self.loc.pose[:2], LIDAR_RANGE), LIDAR_HITS, out=self.stands)

    def worth_a_look(self):
        """Whether a stand waits for the camera's look: while a box may be unfound (to find it; the floor rule's floor
        ahead), or with a box still to load or the tower where the camera names things (its place and faces, as the
        train comes to it). Otherwise nothing a look could tell matters (MuJoCo worlds5 4: 0.65 s a stand waited).
        v2 P9 (count-free): 'a box may be unfound' = the search not over (searched)."""
        if not self.searched():
            return True
        c = compose(self.loc.pose, (*CAMERA, 0.0))
        return any(math.hypot(o['xy'][0] - c[0], o['xy'][1] - c[1]) <= 1.05
                   and abs(wrap(math.atan2(o['xy'][1] - c[1], o['xy'][0] - c[0]) - c[2])) <= math.radians(30.0)
                   for o in self.kb.objects if o['kind'] == 'tower' or (o['kind'] == 'box' and o.get('state') is None))

    def stand(self, motion='turn'):
        """After a skill: carry the pose over what it moved, re-localize, perceive."""
        self.loc.moved(self.odom_delta())
        s = self.scans()
        self.loc.correct(s, motion)
        self.perceive(s)

    def skill_done(self, before, back=0.0):
        """After a skill moved the train (its own moves, whatever came of them): re-localize, perceive, and mark the
        floor it drove over as covered, straight from where it stood (`back` m behind that first: Unload's back-up) to
        where it stands: the floor rule would not let it back out of a tight spot the way it came (a load's drive
        over the box ended 4 cm from a table's leg: forward blocked, no room to turn, behind it 'unseen'). Notes how
        far the scans moved the pose the odometry gave (the skill's turns: CHEST's odometry, 5-8 cm a turn)."""
        self.loc.moved(self.odom_delta())
        self.last = compose(before, (-self.body.head_offset(), 0.0, 0.0))
        self.nav.trail.clear()                        # what the navigator could retrace led to where the skill began
        s = self.scans()
        self.note('relocalized', **self.loc.correct(s, 'skill'))
        self.perceive(s)
        a, b = compose(before, (-back, 0.0, 0.0)), self.loc.pose
        for f in np.linspace(0.0, 1.0, max(1, int(math.dist(a[:2], b[:2]) / 0.05)) + 1):
            self.cover((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), b[2]))

    def covered(self, head, blocked):
        """The grid cells a look from `head` (members[0]'s pose) saw on the floor: within reach and the field of view,
        not behind anything."""
        g = self.loc.grid
        c = compose(head, (*CAMERA, 0.0))
        n = int(self.reach / g.res)
        out = []
        for a in np.linspace(-self.half, self.half, 49):
            d = np.arange(1, n + 1) * g.res
            ij = g.index(np.stack([c[0] + d * math.cos(head[2] + a), c[1] + d * math.sin(head[2] + a)], 1))
            ij = ij[g.inside(ij)]
            stop = np.flatnonzero(blocked[ij[:, 0], ij[:, 1]])
            out.append(ij[:stop[0] + 1] if len(stop) else ij)
        return np.vstack(out)

    def objects(self, grow=OTHER_GROW, others=True):
        """What the planner keeps clear of besides the map: boxes and the tower the camera found (standing tier-1 and
        lying boxes are under the scan plane), the boxes laid by the tower (lying where Mission.lay reckoned them, or
        where the camera saw them since). The camera places them within 11-27 mm (the train's own error comes on
        top): 3 cm more than the box around a found one. A box a failed load may have pushed over, not seen since:
        all it can cover lying (Mission.load)."""
        out = []
        for o in self.kb.objects:
            if o['kind'] != 'box' or o.get('state') == 'aboard':
                continue
            L, yaw = BOX_LEN.get(o['tier'], 0.32), o.get('yaw', float('nan'))
            if fallen_unseen(o):                      # its near end where its far face stood, up to KEEP_ASKEW off
                f, a = o['fallen'], KEEP_ASKEW.get(o['tier'], KEEP_ASKEW[1])   # the push
                for s in np.linspace(-a, a, 5):
                    for u in np.arange(0.0, L + 0.06, 0.04):
                        out.append((o['xy'][0] + u * math.cos(f + s), o['xy'][1] + u * math.sin(f + s), 0.055))
            elif o.get('standing', True):
                out.append((*o['xy'], 0.065))         # half its diagonal 35 mm + 3 cm
            elif math.isnan(yaw):                     # lying, its axis not measured: all it can cover
                out.append((*o['xy'], L / 2 + 0.04))
            else:                                     # lying along its axis: discs over its length
                out += lying_discs(o['xy'], yaw, L)
        out += [(*o['xy'], 0.06) for o in self.kb.objects if o['kind'] == 'tower']
        for x, y, a, L, W in (self.others() if self.others is not None and others else ()):   # other units' bodies
            out += body_discs(x, y, a, L, W, grow)
        if self.keep_off is not None:                 # what others are going for (from outside it)
            p = self.nav.pivot()
            out += [z for z in self.keep_off() if math.dist(z[:2], p[:2]) > z[2] + self.body.turn_r]
        return out

    def note(self, what, **kw):
        if self.name is not None:
            kw = dict(unit=self.name, **kw)
        kw.setdefault('at', [round(float(v), 3) for v in self.nav.pivot()[:2]])   # (where the unit stood: the
        self.log.append(dict(t=round(self.train.now(), 1), what=what, **kw))      # planner's time model is fitted on it)
        if self.on_note:
            self.on_note(self.log[-1])

    # ---- the mission ----------------------------------------------------------------------------------------------
    def run(self):
        """Until nothing is left to do (v2 P9, count-free: 'all laid' = the search over and no box known still to
        bring; before: n boxes laid by the tower), stuck, or out of time: returns why."""
        s = self.scans()
        self.loc.correct(s)
        self.perceive(s)
        for _ in range(2000):
            why = self.step()
            if why:
                return why
        return 'too many steps'

    def step(self):
        """One decision and what it does; why it ends ('' to go on)."""
        if self.halted is not None and self.halted():
            return 'stopped by the operator'
        if self.train.now() >= self.limit:
            return 'time limit'
        if self.done is not None and self.done():    # v2 P9: the 2D harness's truth (never the robots'); v1 ended here
            return 'all delivered (truth)'           # on kb.all_laid(), n boxes laid by the count
        if self.survey and self.kb.tower() is not None and self.kb.tower().get('visited'):
            return 'surveyed'
        self.train.spend(PLAN_S)                     # planning
        self.nav.max_run = LONG_RUN if self.searched() else SHORT_RUN   # (runs the camera has not looked along: short;
        act = self.decide()                                             #  v2 P9: searched, was all_found)
        if act is None:
            return self.why if self.why == 'all laid' else 'stuck: ' + self.why   # (v2 P9: nothing left to do)
        act()
        return ''

    def decide(self):
        if self.survey:
            return self.decide_survey()
        kb = self.kb
        used = sum(BOX_LEN[o['tier']] for o in self.carried)
        todo = [o for o in kb.objects if o['kind'] == 'box' and not o.get('state')]
        mine = [o for o in todo if BOX_LEN[o['tier']] <= self.body.passage + 1e-9]   # what it can carry (H-A: tiers 1, 2)
        fits = [o for o in mine if BOX_LEN[o['tier']] <= self.body.passage - used + 1e-9 and not o.get('skip') and not fallen_unseen(o)
                and not o.get('claimed')]             # (two sets: a box another set goes for, as last heard: mission_node.TeamLink)
        fits = [] if self.one_per_trip and self.carried else worth_loading(fits, [o for o in mine if not o.get('skip') and not o.get('claimed')],
                                                                           used, self.body.passage)
        tower = kb.tower()
        if self.carried and fits and tower is not None:   # a box more aboard only while the tower keeps room for the
            fits = [o for o in fits if self.bundle_ok(tower, o)]   # lines to come (the user's rule, 10-14)
        if tower is not None and tower.get('no_way', 0) >= 4:  # the map grew four times over and still no way: tell
            self.why = 'tower not reachable (carrying)'       # the operator rather than sweep till the time runs out
            return None
        if self.carried and tower is not None and not fits and not tower.get('skip'):
            if self.carry_on() and self.explore_step():   # room for a box still to be found: look on with this one
                return lambda: None                       # aboard, rather than deliver and come back for it
            return lambda: self.deliver(tower)
        if fits:
            here = self.loc.pose[:2]
            fresh = [o for o in fits if o.get('fails', 0) < 3]  # one LoadBox failed on 3 times waits while boxes may
            if not fresh and self.explore_step():     # still be found (MuJoCo seed 110: a box that slid 5 times took
                return lambda: None                   # 2500 s, two unfound). v2 P9 (count-free): while anything is
            #                                           left to look at (explore_step; was: the tower or a box missing
            #                                           by the count kb.n)
            return lambda: self.load(min(fresh or fits, key=lambda o: math.dist(o['xy'], here)))
        if self.explore_step():                       # v2 P9 (count-free): look on while anything is left to look at
            return lambda: None                       # (rules.searched; was: the tower or a box missing by the count,
            #                                           or a box not given up). A box given up for good is still no
            #                                           reason to look on (MuJoCo final world 20: a ghost failed 6
            #                                           times and kept H-A sweeping floor patches 800 s): the search
            #                                           ends with the floor and the things, whatever is set aside
        if self.carried and tower is not None and not tower.get('skip'):
            return lambda: self.deliver(tower)
        last = [o for o in mine if o.get('skip') and o.get('standing', True) and not o.get('tipped')
                and not o.get('last_resort') and not fallen_unseen(o)]
        if self.tip_only and last and not self.carried:  # nothing else to do but standing boxes no approach reaches: tip
            o = min(last, key=lambda o: math.dist(o['xy'], self.loc.pose[:2]))   # one over (Mission._load), the last
            o['last_resort'] = True                      # resort: a box may yet be reached as more of the map is seen
            o.pop('skip', None)                          # (2D seed 20 would tip one the base loaded later, +7 % time)
            return lambda: self.load(o)
        self.why = ('tower not found' if tower is None    # v2 P9 (count-free): no 'boxes not found' (no count says so);
                    else 'tower not reachable (carrying)' if self.carried     # nothing left to look at and no box
                    else 'boxes found but not reachable' if mine              # known still to bring: 'all laid', the
                    else 'only boxes too long for this train' if todo else 'all laid')   # mission's end (step)
        return None

    def decide_survey(self):
        """Find the tower and every box; go where LoadBox starts for each box, the nearest first; then where Unload
        starts at the tower."""
        kb, here = self.kb, self.loc.pose[:2]
        boxes, tower = kb.boxes('box'), kb.tower()
        if self.explore_step():                       # v2 P9 (count-free): everything found = nothing left to look at
            return lambda: None                       # (was: the tower and n boxes named)
        if tower is None:
            self.why = 'tower not found'
            return None
        left = [o for o in boxes if not o.get('visited') and not o.get('skip')]
        if left:
            return lambda: self.visit(min(left, key=lambda o: math.dist(o['xy'], here)))
        if not tower.get('skip'):
            return lambda: self.visit(tower)
        if self.explore_step():
            return lambda: None
        self.why = 'not reachable: ' + ', '.join(str(o['id']) for o in boxes + [tower] if not o.get('visited'))
        return None

    def visit(self, o):
        if o['kind'] == 'box':
            L = BOX_LEN[o['tier']]
            update = lambda: (facing(o['xy'], L), facing_align(o['xy'], self.body))
        else:
            update = lambda: (backing(o['xy'], UNLOAD_GAP, self.gap_max() if self.carried else UNLOAD_GAP), backing_align(o['xy'], self.body))
        res = self.nav.go(None, None, self.objects, update=update)
        if res['ok']:
            o['visited'] = True
            self.progress()
        else:
            o['skip'] = True
        self.note('visit' if res['ok'] else 'visit: no way', obj=o['id'], kind=o['kind'], tier=o.get('tier', 0),
                  xy=[round(float(v), 3) for v in o['xy']], why=res['why'])

    def progress(self):
        """Something changed (a box aboard or laid, more map): what could not be reached may be reachable now (but a
        box LoadBox failed at or refused GIVE_UP times: 2D seed 20, a box dark from the only sides it could be pushed
        from, 26 NOT_FOUND until the mission gave up)."""
        for o in self.kb.objects:
            if not given_up(o):
                o.pop('skip', None)

    def load(self, box):
        self.target = box['xy']
        try:
            self._load(box)
        finally:
            self.target = None

    def _load(self, box):
        L = BOX_LEN[box['tier']]
        axis = lambda: (None if box.get('standing', True) and not box.get('tipped') or math.isnan(box.get('yaw', float('nan')))
                        else box['yaw'])
        face = lambda: box.get('face') if box.get('standing', True) and not box.get('tipped') else None   # (its faces seen)
        def goal(avoid, tip_only=False, faces=True):
            if self.box_trace is not None:            # (a trace: the box as the goal saw it, each leg)
                self.box_trace.append(dict(t=round(self.train.now(), 1), box=box['id'], xy=[round(float(v), 3) for v in box['xy']],
                                           standing=bool(box.get('standing', True)), yaw=box.get('yaw'), avoid=len(avoid)))
            f = face() if faces else None
            far = FACE_FAR if faces and f is None and axis() is None else 0.85   # (faces unseen: seen from there first)
            return (leaving(facing(box['xy'], L, far=far, axis=axis(), avoid=avoid, tip_only=tip_only, face=f,
                                   aim=box.get('face_aim', 0.0))),
                    facing_align(box['xy'], self.body, axis()))
        res = self.nav.go(None, None, self.objects, update=lambda: goal(box.get('unseen_from', ())))      # the skill turns
        if not res['ok'] and face() is not None and not box.get('face_skill'):   # its faces as the objects node saw
            res = self.nav.go(None, None, self.objects, update=lambda: goal(box.get('unseen_from', ()), faces=False))
            # them leave no line: as if unseen (further off than they ever were in MuJoCo): LoadBox measures them
        if not res['ok'] and box.get('unseen_from'):  # nowhere else to come from: where it saw nothing, once more
            res = self.nav.go(None, None, self.objects, update=lambda: goal(()))
        tip = False
        if not res['ok'] and self.tip_only and axis() is None and box.get('last_resort'):   # (decide: stuck else)
            res = self.nav.go(None, None, self.objects, update=lambda: goal(box.get('unseen_from', ()), tip_only=True))
            tip = res['ok']                           # no room to line up with it fallen askew (by furniture, a wall:
                                                      # 2D seeds 12, 180): tip it over only, then come to it lying
        if not res['ok']:
            box['skip'] = True
            box['no_way'] = box.get('no_way', 0) + 1
            self.note('load: no way', box=box['id'], why=res['why'])
            return
        before, stood, at = self.loc.pose, box.get('standing', True), tuple(box['xy'])   # (as it was: skill_done looks)
        self.busy = (-LOAD_BACK - SHUFFLES * SHUFFLE_BACK, math.dist(self.nav.pivot()[:2], box['xy']) + L + 0.5)
        aboard = sum(BOX_LEN[o['tier']] for o in self.carried)
        code = self.train.load_box(box, tip_only=True, aboard=aboard) if tip else self.train.load_box(box, aboard=aboard)
        self.busy = None
        f = face()                                    # (the faces as believed when the skill began, and its line off
        seen = {} if f is None else dict(face_off=round(math.degrees(abs(wrap(4 * (before[2] - f))) / 4), 1),   # them)
                                         face_err=round(math.degrees(box.get('face_err') or 0.0), 1))
        self.note('load', box=box['id'], tier=box['tier'], code=code, xy=[round(float(v), 3) for v in at],
                  standing=bool(stood), **seen, **({'tip_only': True} if tip else {}))
        if code == 'NOT_FOUND':                       # LoadBox saw nothing where the camera named it: its face in shade
            box.setdefault('unseen_from', []).append(math.atan2(before[1] - box['xy'][1], before[0] - box['xy'][0]))
            # from here (MuJoCo seed 64: three tries from one side, 5 mm from where it stood); the next from elsewhere
        if code == 'REFUSED' and stood:               # not pushed, untouched: a corner toward the train (its faces as
            seen = self.train.skill_box(self.loc.pose)   # LoadBox measured them: the next line along one), or its faces
            box['refused'] = box.get('refused', 0) + 1     # unseen from here (the next from elsewhere)
            if seen is not None and seen[2] is not None:     # (each refusal: lines nearer a normal, plan.LINE_ERR)
                box.update(face=seen[2] % (math.pi / 2), face_err=FACE_ERR['skill'], face_skill=True,
                           face_aim=LINE_ERR * box['refused'])
            else:
                box.setdefault('unseen_from', []).append(math.atan2(before[1] - box['xy'][1], before[0] - box['xy'][0]))
            box['skip'] = box['refused'] >= 3
            self.skill_done(before)
            return
        self.skill_done(before)
        if tip and code == 'OK':                      # it lies now, where LoadBox's own camera last saw it (the objects
            seen = self.train.skill_box(self.loc.pose)   # node's votes and lidar place are from when it stood)
            self.loc.grid.erase(at, 0.08)             # (where it stood: its returns would close an end of it, as below)
            if seen is None:                          # (it always says: a box it never saw it would not have tipped)
                box.update(fallen=math.atan2(at[1] - before[1], at[0] - before[0]), moved=True, looks=0)
            else:
                box.update(xy=seen[:2], yaw=seen[2] or 0.0, standing=False, tipped=True, moved=True)
                for k in ('fallen', 'axis_cs') + FACE_KEYS:
                    box.pop(k, None)
            self.progress()
            return
        if code == 'OK':
            box.update(state='aboard', loaded_from=at, blind=False)   # (Knowledge.vacated: its lidar track there is no new thing)
            for g in self.kb.ghosts(box):
                self.note('ghost', box=g['id'], of=box['id'], xy=[round(float(v), 3) for v in g['xy']])
            if not self.carried:                      # v2 P9: the first box aboard (carry_on's CARRY_S runs from here)
                self.t_load = self.train.now()
            self.carried.append(box)
            if self.kb.tower() is not None:
                self.kb.tower().pop('no_way', None)
            self.loc.grid.erase(box['xy'], 0.08)
            self.progress()
        else:                                         # it may have moved it (pushed over, pushed): the next
            box['fails'] = box.get('fails', 0) + 1    # sighting, within 0.20 m (Knowledge.near), places it afresh
            box['skip'] = box['fails'] >= 3
            untouched = code == 'NOT_FOUND' and self.train.skill_attempts() <= 1   # (it never saw it: never pushed it)
            seen = self.train.skill_box(self.loc.pose) if stood and not untouched else None
            if seen is not None and not seen[3]:      # pushed over, LoadBox's camera saw it lying (its back-up refused after
                self.loc.grid.erase(at, 0.08)         # the tip, 2D seed 12 in a pocket: as 'fallen' unseen, kept clear
                box.update(xy=seen[:2], yaw=seen[2] or 0.0, standing=False, tipped=True, moved=True)   # as far as it
                for k in ('fallen', 'axis_cs') + FACE_KEYS:   # might have gone, no way was left to it): it lies there
                    box.pop(k, None)
                return
            if stood and code not in ('FULL', 'REFUSED', 'COMMS') and not untouched:   # (NOT_FOUND too: a later attempt's) pushed
                box['fallen'] = math.atan2(at[1] - before[1], at[0] - before[0])   # over this way, perhaps, and
                # unseen: in shade, it lies where the lidar cannot see and the camera does not name it (seed 169 in
                # 2D: backed into it twice). Kept clear and looked at before loading.
                self.loc.grid.erase(at, 0.08)         # where it stood (the fan covers it): lying, the lidar could never
                # clear its returns there, which closed both ends of it lying (seed 169); standing, it maps it again.
                # Where and how it stood before the skill: skill_done's look may have seen it lying already (seed 118
                # in 2D: its standing returns stayed, a thing at its end and later under the train)
            if not untouched:                         # (untouched: where and how it stood, its faces, still hold)
                box.update(moved=True, looks=0)
                for k in ('axis_cs',) + FACE_KEYS:                   # (pushed, it may stand turned)
                    box.pop(k, None)

    def carry_on(self):
        """Carrying, nothing known fits: look on for a box still to be found that may ride along, rather than deliver
        now and come back (a box found so is a trip fewer; one that does not fit costs a trip to the tower and back,
        as delivering first would). Boxes bundled (not one_per_trip), alone (M1: a unit of several changes teams with
        nothing aboard), a tier 2 box still fitting the passage (a box not found is any tier alike: 2 in 3 then
        ride along; with room for a tier 1 only, 1 in 3: the trips saved and the trips back even out), and the tier 1
        that would ride along fitting the tower's room. v2 P9 (count-free; rules._carry_on): at most CARRY_S after
        the first box now aboard was loaded (a lone train would otherwise carry it until it had seen all the floor);
        'a box still to be found' is the search not over, which the caller's explore_step tells (before: fewer boxes
        found than the count kb.n)."""
        if self.one_per_trip or (self.others is not None and self.others()) or \
                (self.t_load is not None and self.train.now() - self.t_load >= CARRY_S):
            return False
        if self.body.passage - sum(BOX_LEN[o['tier']] for o in self.carried) < BOX_LEN[2] - 1e-9:
            return False
        tower = self.kb.tower()
        return tower is not None and self.bundle_ok(tower)

    def line_halfangle(self, tiers, back=None, lay=None):
        """How far off a laid line's bearing (rad) a later delivery of a `back`-train (default this one) may back in
        (laid_halfangle): the line of `tiers` (in loading order, the last against the front gate: lay) lies where
        gap_max opens the gates of the train that lays it (lay, default lay_n)."""
        lay = lay or lay_n(tiers, self.body.n)
        g = max(UNLOAD_GAP, self.radius - 0.05 - Body(lay).front_gate + BOX_LEN[tiers[-1]] / 2) if self.adaptive_gap else UNLOAD_GAP
        return laid_halfangle(lay, back or self.body.n, tuple(tiers), round(g, 4))

    def free_bearings(self, tower, n=None):
        """plan.delivery_bearings for an n-train (default this one) as the map is now (walls, furniture, the boxes
        laid): once a decision (nothing moves meanwhile)."""
        n = n or self.body.n
        key = (self.train.now(), len(self.log), id(tower))
        cache = self.__dict__.setdefault('_free', {})
        if cache.get(n, (None,))[0] != key:
            P = Planner(self.loc.grid, self.body if n == self.body.n else Body(n))
            P.search(self.nav.pivot(), lambda p, X, Y, A: np.zeros(X.shape, bool), self.objects())   # (its maps)
            cache[n] = (key, delivery_bearings(P, tower['xy'], UNLOAD_GAP))
        return cache[n][1]

    def tower_room(self, tower, lines, n=None):
        """Whether the delivery bearings free now take `lines` (each a list of tiers) one after another, each laid
        keeping the next line_halfangle off its bearing (arcs_take): for the three docked once a tier 3 line is among
        them (M2: H-A reserved for its own body, and the three docked, longer, found no bearing for the last tier 3
        box, 2D worlds5cal 113). n: the train that lays the lines of tiers 1-2 (default this one; 3: as the three
        docked would lay them all, m2.snapshot)."""
        lay = [lay_n(t, n or self.body.n) for t in lines]
        back = max(lay)
        return arcs_take(self.free_bearings(tower, back), [self.line_halfangle(t, back, k) for t, k in zip(lines, lay)])

    def lines_to_come(self, but=None):
        """The lines still to be laid after the boxes aboard: every box known and not aboard (but `but`), alone, and
        those not found yet (tier 2 for them). v2 P9 (count-free): as many as the set estimates (unfound; ring.
        lines_to_come in research/fastsim_v2), not n less those named."""
        unfound = self.unfound()
        return ([[o['tier']] for o in self.kb.objects if o['kind'] == 'box' and not o.get('state') and o is not but]
                + [[2]] * unfound)

    def delivery_within(self, tower):
        """The bearings this delivery may lay its line along: those after which the lines still to come fit the
        tower's room (arcs_take); None when none does or none is to come (then any). 2D worlds5: a tower 0.6-1.3 m off
        a wall keeps half its bearings; lines laid where the way was cheapest, 35-52 deg apart, left the fifth box
        none (9 of the 22 first runs). The lines to come are reserved for the train that lays them (tower_room)."""
        lines = self.lines_to_come()
        if not lines:
            return None
        n = max(lay_n(t, self.body.n) for t in lines)
        rest = [self.line_halfangle(t, n) for t in lines]
        free, later = self.free_bearings(tower), self.free_bearings(tower, n)
        b = np.arange(len(free)) * 2 * np.pi / len(free)
        w = self.line_halfangle([o['tier'] for o in self.carried], n)
        ok = np.zeros(len(free), bool)
        for i in np.flatnonzero(free):
            ok[i] = arcs_take(later & ~(np.abs(wrap(b - b[i])) < w - 1e-9), rest)
        return ok if ok.any() else None

    def bundle_ok(self, tower, box=None):
        """One box more aboard (the user's rule, 10-14: bundle only where the tower is known to keep room): `box`, a
        known one, or None: one still to be found (a tier 1, the least that fits). The lines to come with it aboard
        (this load, then every other box known or not found yet, alone; tier 2 for those) fit the tower's free
        bearings; or they would not without it either (two lines take more room than one)."""
        load = [o['tier'] for o in self.carried]
        rest = self.lines_to_come(but=box)
        if box is None and [2] in rest:               # (the one found rides along; v2 P9: the estimate may be 0 while
            rest.remove([2])                          #  the search goes on, as research/fastsim_v2 ring.bundle_ok)
        tier = 1 if box is None else box['tier']
        return (self.tower_room(tower, [load + [tier]] + rest)
                or not self.tower_room(tower, [load, [2 if box is None else tier]] + rest))

    def gap_max(self):
        """How far from the tower Unload may open the gates: the boxes, pushed against the front gate (plan.backing),
        lie from FRONT_GATE backwards; the last loaded, against the gate, is the farthest: its centre within radius -
        5 cm (the skill sets its gap to about 2 cm; a box left behind drags a little with the train)."""
        if not self.adaptive_gap:
            return UNLOAD_GAP
        return max(UNLOAD_GAP, self.radius - 0.05 - self.body.front_gate + BOX_LEN[self.carried[-1]['tier']] / 2)

    def deliver(self, tower):
        self.target = tower['xy']
        try:
            self._deliver(tower)
        finally:
            self.target = None

    def _deliver(self, tower):
        more = bool(self.lines_to_come())             # deliveries to come (v2 P9, count-free: boxes known still to
        #                                               bring or estimated unfound; was n less those laid or aboard)
        g1 = self.gap_max()                           # as far out as the radius lets them lie first: boxes laid by
        load = sum(BOX_LEN[o['tier']] for o in self.carried)
        backup = max(BACKUP, self.body.passage - load + 0.02)                                          # (plan.backing)
        within = self.delivery_within(tower) if more else None   # (where the lines to come still fit)
        for look in range(2):                         # the tower block the next train's rear corners from 90 deg
            for g0, w in [(g, w) for w in ((within, None) if within is not None else (None,))   # away
                          for g in sorted({max(UNLOAD_GAP, g1 - 0.06), UNLOAD_GAP}, reverse=True)]:
                res = self.nav.go(None, None, self.objects, update=lambda: (backing(tower['xy'], g0, g1, backup, spread=self.spread if more else 0.0,
                                                                                    within=w),
                                                                            backing_align(tower['xy'], self.body)))
                if res['ok']:
                    break
            if res['ok'] or look or not self.look_at_tower(tower):
                break
        if not res['ok']:
            tower['skip'] = True
            tower['no_way'] = tower.get('no_way', 0) + 1       # in a row, nothing loaded or laid since (see progress)
            self.note('deliver: no way', why=res['why'])
            return
        D = math.dist(self.rear()[:2], tower['xy'])
        gap, before = float(unload_gap(D, g0, g1, backup)), self.loc.pose
        self.busy = (-max(0.0, D - gap) - 0.05, self.body.unload_run + 0.05)
        code = self.train.unload(tower, gap)
        self.busy = None
        self.note('unload', boxes=[o['id'] for o in self.carried], code=code, gap=round(gap, 3))
        self.skill_done(before, back=max(0.0, D - gap))
        if code == 'OK':
            tower.pop('no_way', None)
            blind = getattr(self.train, 'blind', False) and tower.get('blind', 0) < 3
            if blind:                                 # Unload saw nothing behind and left them where it stood: not by
                tower['blind'] = tower.get('blind', 0) + 1   # the tower (MuJoCo 11-14/15: 9 boxes 1.06-1.44 m off a
                self.note('unload: blind', boxes=[o['id'] for o in self.carried])   # 1.0 m radius counted laid): on
            self.lay(blind)                           # the floor where reckoned, to be loaded again (3 times at most,
            self.carried, self.t_load = [], None      # then as before)
            self.progress()
        else:
            tower['fails'] = tower.get('fails', 0) + 1
            tower['skip'] = tower['fails'] >= 3

    def look_at_tower(self, tower):
        """A delivery found no way: where one would fit, the floor its back-up goes over blind may not have been
        looked at (the train came to the tower from another side). Look at the tower from where deliveries fit (their
        bearings, delivery_bearings, the floor rule aside). True if it looked."""
        if not self.floor_rule:
            return False
        P = Planner(self.loc.grid, self.body)
        P.search(self.nav.pivot(), lambda p, X, Y, A: np.zeros(X.shape, bool), self.objects())    # (its maps)
        fit = delivery_bearings(P, tower['xy'], UNLOAD_GAP)
        if not fit.any():
            return False
        res = self.nav.go(None, None, self.objects, update=lambda: (leaving(viewing(tower['xy'], within=fit)),
                                                                    facing_align(tower['xy'], self.body)))
        if res['ok'] and res['legs'] == 0:
            self.stand()
        self.note('look at tower', ok=res['ok'], bearings=int(fit.sum()), why=res['why'])
        return res['ok']

    def rear(self):
        """The train's rear end (believed), heading as the train."""
        return compose(self.loc.pose, (-self.body.head_offset() - self.body.length / 2, 0.0, 0.0))

    def lay(self, blind=False):
        """Where Unload laid the boxes: where the passage was when the gates opened, every box pushed against the
        closed front gate by the skill's back-up (plan.backing), the last loaded against it. Found from where the
        train stands now (localized), back along the straight run it made since (UNLOAD_RUN: a run's odometry is good
        to 2-3 %). The boxes' records move there, lying along the train's axis, to be looked at afresh: the camera
        finds them there again (Knowledge.near), and the planner keeps clear of them (objects)."""
        rear = compose(self.rear(), (-self.body.unload_run, 0.0, 0.0))
        s = self.body.front_gate
        for o in reversed(self.carried):
            L = BOX_LEN[o['tier']]
            s -= L
            o.update(state=None if blind else 'laid', xy=tuple(compose(rear, (s + L / 2, 0.0, 0.0))[:2]), standing=False,
                     yaw=rear[2] % math.pi, looks=0, blind=blind)
            o.pop('axis_cs', None)

    def lone(self, o):
        """Nothing else known within ISOLATED of o (not a chair's leg), nor two lidar things square to each other from
        it as a table's other legs stand: one across its width, one along its length (worldgen's tables, 1.0-1.6 x
        0.5-0.8 m with the legs at the corners: leg to leg 0.40-0.74 and 0.90-1.54 m; 98 % of their legs have nothing
        within ISOLATED). ponytail: worldgen's sizes; a real table of other sizes passes as lone, and costs a look."""
        if any(math.dist(o['xy'], q['xy']) <= ISOLATED for q in self.kb.objects if q is not o and q.get('state') != 'aboard'):
            return False
        v = [np.subtract(q['xy'], o['xy']) for q in self.kb.objects
             if q is not o and q.get('source') == 'lidar' and q['kind'] in ('unknown', 'obstacle', 'unnamed')]
        d = [math.hypot(*u) for u in v]
        return not any(abs(float(np.dot(v[i], v[j]))) <= math.sin(math.radians(15.0)) * d[i] * d[j]
                       for i in range(len(v)) if 0.35 <= d[i] <= 0.85 for j in range(len(v)) if 0.85 < d[j] <= 1.65)

    def mine(self, xy):
        """Nearer this unit than every other unit exploring too (M2: they split what there is to look at, rather than
        go to look at the same things; MuJoCo M2 seed 84: both units looked at 4 of the same things)."""
        if self.peers is None:
            return True
        d = math.dist(self.nav.pivot()[:2], xy)
        return all(d <= math.dist(q, xy) for q, exploring in self.peers() if exploring)

    def voronoi(self):
        """The map cells nearer this unit than every other unit exploring too, or None (nobody else exploring)."""
        peers = [q for q, exploring in self.peers() if exploring] if self.peers is not None else []
        if not peers:
            return None
        g = self.loc.grid
        X, Y = np.meshgrid(g.origin[0] + (np.arange(g.n) + 0.5) * g.res, g.origin[1] + (np.arange(g.n) + 0.5) * g.res, indexing='ij')
        p = self.nav.pivot()
        d = np.hypot(X - p[0], Y - p[1])
        out = np.ones(X.shape, bool)
        for q in peers:
            out &= d <= np.hypot(X - q[0], Y - q[1])
        return out

    def explore_step(self):
        self.exploring = True
        try:
            went = self._explore_step()
        finally:
            self.exploring = False
        self.kb.searched_at = None if went else self.kb.next_id   # v2 P9 (count-free): the search's end (searched)
        return went

    def _explore_step(self):
        """Look at the nearest thing the lidar found and the camera has not named; else go where the camera would see
        0.25 m2 or more of floor it has not seen; else, while a box or the tower is still missing, look once more
        from elsewhere at each box-sized thing the camera saw no colour on (a face in shade: MuJoCo's detector so
        missed a tier-3 box and a tower, each looked at twice; another side is lit otherwise); else patches of floor
        down to 0.04 m2 (seed 41 in 2D: a box named an obstacle waited 1000 s behind them); else the box-sized things
        again, up to 4 looks each (a leg is box-sized too). False: nothing left to look at. M2: what is nearer another
        unit exploring too is left to it while this one has its own (mine, voronoi)."""
        unknown = [o for o in self.kb.objects if (o['kind'] == 'unknown' and o.get('tries', 0) < 2 or fallen_unseen(o)
                                                  and o.get('relooks', 0) < 4) and not o.get('skip') and o.get('no_view', 0) < 3]
        own = [o for o in unknown if self.mine(o['xy'])]
        if own:
            return self.inspect_any(own)
        if unknown and self.sweep_step(mine=True):
            return True
        if unknown:
            return self.inspect_any(unknown)
        kb = self.kb
        # v2 P9 (count-free): no count says whether a box or the tower is still missing (was: the tower unknown or
        # fewer boxes named than kb.n), so the looks at box-sized things go on until none is left within its tries,
        # as research/fastsim_v2 rules._inspect(more=True) while not searched. The tries stay the robots' own (4: the
        # simulator's SEARCH_TRIES 6 is its stand-in for them, unchanged from v1's 6)
        missing = True
        boxlike = [o for o in kb.objects if o['kind'] in ('obstacle', 'unnamed') and o.get('source') == 'lidar'
                   and o.get('tries', 0) < 4 and not o.get('skip') and self.loc.grid.reach(o['xy']) < 0.10]
        suspects = [o for o in boxlike if o.get('no_view', 0) < 3]
        once = [o for o in suspects if o.get('tries', 0) < 2]
        now = self.train.now()                        # a lone one with no view a while ago is tried again: another unit,
        lone = [o for o in boxlike if (o.get('no_view', 0) < 3 or o['no_view'] < 9 and now - o.get('no_view_t', -1e9) > REVIEW_S)
                and dark_arc(o) < SHADE_APART and self.lone(o) and self.mine(o['xy'])]   # or the zone a carrier works in,
        # may have stood in the way (2D worlds5 13: a box named an obstacle, no view three times while H-A loaded 0.9 m
        # from it, then left out: the two units looked for it 670 s)
        if missing and lone:                          # alone, box-sized, no colour from one side only: a box or the tower
            return self.inspect_any(lone, apart=(math.degrees(SHADE_APART), 60.0))   # with a face in shade, likelier than
            # anything in floor not looked at yet (2D cur_r2: 8 of M1's 9 longest searches, +600-1400 s, swept 35-71
            # times before looking at such a thing again, from the same side twice)
        if self.sweep_step(mine=True, small=not (missing and once)) or self.sweep_step(mine=False, small=not (missing and once)):
            return True
        if missing and suspects:
            return self.inspect_any(once or suspects, apart=60.0)
        return False

    def inspect_any(self, objs, apart=30.0):
        """Go where HEAD's camera sees one or more of objs, the cheapest way there (the planner's time, not the
        distance: going round things), each from apart_deg or more away from where it looked at it before; every one
        in view then counts the look. No bonus for seeing more at once: things in a cluster are mostly the legs of a
        chair or a table, and going for them first put off the box that stood alone (2D seeds 31, 71: +74 %, +31 %).
        apart: one value or several, tried in turn while no way is found (a box 0.6 m off two walls, dark from the open
        side: 2D seed 41)."""
        goals = [(o['xy'], list(o.get('views', ())) + list(o.get('unseen_from', ())) + list(o.get('dark_from', ()))) for o in objs]
        for a in (apart if isinstance(apart, tuple) else (apart,)):
            res = self.nav.go(None, None, self.objects, update=lambda: (leaving(viewing_any(goals, apart_deg=a, each_s=0.0)),
                                                                        viewing_align([g[0] for g in goals], self.body)))
            if res['ok']:
                break
        if not res['ok']:
            for o in objs:
                o['skip'] = True
                o['no_view_t'] = self.train.now()
                o['no_view'] = o.get('no_view', 0) + 1   # (skip goes with any progress: counted, so that one with no
            self.note('inspect', objs=[o['id'] for o in objs], ok=False, why=res['why'])   # view left is not tried
            return True                                  # again and again: 2D seed 20, 239 times until the time limit)
        if res['legs'] == 0:
            self.stand()
        h = self.loc.pose                            # looked from here: the next look at each from elsewhere
        off = lambda o: abs(wrap(math.atan2(o['xy'][1] - h[1], o['xy'][0] - h[0]) - h[2]))
        seen = [o for o in objs if 0.45 <= math.dist(h[:2], o['xy']) <= 0.90 and off(o) <= math.radians(20.0)]
        # (framed as the goal frames one: a thing only glimpsed at the edge of the view does not count a try, nor its
        # bearing one to come from elsewhere next: 2D M2 seed 205, a thing glimpsed so from every side had no way left
        # to be looked at, and the box it was never found)
        seen = seen or [min(objs, key=off)]          # (a pose a few cm off the goal's may leave all of them just
        # outside: the one nearest the middle counts, so that a thing the camera cannot get in view is not gone for
        # again and again)
        for o in seen:
            o['tries'] = o.get('tries', 0) + 1
            o.setdefault('views', []).append(math.atan2(h[1] - o['xy'][1], h[0] - o['xy'][0]))
            if fallen_unseen(o):                     # where it may lie, from where LoadBox saw it
                o['relooks'] = o.get('relooks', 0) + 1
            if o['kind'] == 'unknown' and o['tries'] >= 2:
                o['kind'] = 'unnamed'                # the camera could not name it: an obstacle in the map
        self.progress()
        for o in seen:
            self.note('inspect', obj=o['id'], ok=True, kind=o['kind'], why='', tier=o.get('tier', 0),
                      xy=[round(float(v), 3) for v in o['xy']])
        return True

    def inspect(self, o, apart=30.0):
        """Go where HEAD's camera sees o, from apart_deg or more away from where it looked at it before."""
        avoid = list(o.get('views', ())) + list(o.get('unseen_from', ()))     # (where LoadBox saw nothing too)
        res = self.nav.go(None, None, self.objects, update=lambda: (leaving(viewing(o['xy'], avoid=avoid, apart_deg=apart)),
                                                                    facing_align(o['xy'], self.body)))
        if res['ok']:
            if res['legs'] == 0:
                self.stand()
            o['tries'] = o.get('tries', 0) + 1
            h = self.loc.pose                        # looked from here: the next look from elsewhere
            o.setdefault('views', []).append(math.atan2(h[1] - o['xy'][1], h[0] - o['xy'][0]))
            if o['kind'] == 'unknown' and o['tries'] >= 2:
                o['kind'] = 'unnamed'                # the camera could not name it: an obstacle in the map
            self.progress()
        else:
            o['skip'] = True
        self.note('inspect', obj=o['id'], ok=res['ok'], kind=o['kind'], why=res['why'])
        return True

    def sweep_step(self, mine=True, small=True):
        """Go where the camera sees 0.25 m2 or more of floor not looked at; else (small) 0.04 m2. mine: of the floor
        nearer this unit than any other exploring (voronoi; all of it when nobody else explores). Whether it went."""
        part = self.voronoi() if mine else None
        if not mine and self.peers is None:
            return False                              # (one unit: the first try had all of it)
        for need in ((400, 60) if small else (400,)):  # cells of 2.5 cm: 0.25 m2, then 0.04 m2
            goal = self.sweep_goal(need, part)
            if goal is None:
                continue
            res = self.nav.go(leaving(goal), None, self.objects)
            if res['ok']:
                if res['legs'] == 0:
                    self.stand()
                self.aimed()
                self.note('sweep', need=need, legs=res['legs'])
                self.progress()
                return True
            self.note('sweep: no way', need=need, why=res['why'])
        return False

    def sweep_goal(self, need, part=None):
        """Goal: a state whose camera would see `need` or more floor cells not yet looked at (the lidar's free floor;
        occlusion left to the look itself; part: of these cells only). None if no cell anywhere is worth it."""
        g = self.loc.grid
        todo = (g.seen & ~g.things() & ~self.looked & (self.tried < 2) & (True if part is None else part)).astype(np.float32)
        if todo.sum() < need:
            return None
        gain = [fftconvolve(todo, k[::-1, ::-1], mode='same') for k in self.wedges()]
        cx, cy = self.body.head_offset() + CAMERA[0], CAMERA[1]

        def test(p, X, Y, A):
            k = int(np.argmin(np.abs(wrap(ANGLE - A.flat[0]))))
            x = X + cx * np.cos(A) - cy * np.sin(A)
            y = Y + cx * np.sin(A) + cy * np.cos(A)
            ij = g.index(np.stack([x, y], -1))
            ok = g.inside(ij)
            out = np.zeros(X.shape, bool)
            out[ok] = gain[k][ij[ok][:, 0], ij[ok][:, 1]] >= need
            return out
        return test

    def wedges(self):
        if not hasattr(self, '_wedges'):
            g, R = self.loc.grid, int(self.reach / self.loc.grid.res)
            u, v = np.meshgrid(np.arange(-R, R + 1), np.arange(-R, R + 1), indexing='ij')
            d, b = np.hypot(u, v) * g.res, np.arctan2(v, u)
            self._wedges = [((d <= self.reach) & (d > 0) & (np.abs(wrap(b - a)) <= self.half)).astype(np.float32) for a in ANGLE]
        return self._wedges

    def aimed(self):
        """The cells this look's wedge covers, occluded or not, count one try (a cell hidden from here twice is left)."""
        g = self.loc.grid
        c = compose(self.loc.pose, (*CAMERA, 0.0))
        R = int(self.reach / g.res)
        ij0 = g.index(c[:2])
        I, J = np.meshgrid(np.arange(ij0[0] - R, ij0[0] + R + 1), np.arange(ij0[1] - R, ij0[1] + R + 1), indexing='ij')
        ok = (I >= 0) & (I < g.n) & (J >= 0) & (J < g.n)
        x, y = g.origin[0] + (I + 0.5) * g.res - c[0], g.origin[1] + (J + 0.5) * g.res - c[1]
        ok &= (np.hypot(x, y) <= self.reach) & (np.abs(wrap(np.arctan2(y, x) - c[2])) <= self.half)
        self.tried[I[ok], J[ok]] = np.minimum(self.tried[I[ok], J[ok]] + 1, 250)

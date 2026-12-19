"""M2: the robots split into units that go their own ways, and dock again (software/docs/M2-Split-Merge-Design-KO.md,
strategy D3).

From the docked H-C-A: H|C undock (C-A backs off), C|A undock (A backs off), C steps aside, A runs up and docks behind
H. H-A carries the tier 1 and 2 boxes (its passage takes 0.2355 m) and looks for more when it has none to carry; C
scouts with its own camera (what the lidar found, the floor not yet seen) and parks out of the way once everything is
found. A tier 3 box (0.32 m) needs the three docked: when H-A has nothing left it can carry, H|A undock, A steps aside,
C docks behind H and A behind C, and the H-C-A goes on as in M1. When C has no room to step aside at the start, the
train goes on docked (M1).

Every unit is a mission.Mission over its members, sharing one map, one list of objects and the floor records; each keeps
clear of the others' bodies (Mission.set_others). The world: mission2d.Arena2D (the units act at once, in the order of
their clocks); the robots through ROS later.
"""
import math
import threading
from dataclasses import dataclass

import numpy as np

from mascot_mission import compose as b0          # (B0's team chooser; `compose` here is localize's pose compose)
from mascot_mission.judge import aboard
from mascot_mission.localize import compose, relative
from mascot_mission.mission import OTHER_GROW, PLAN_S, Mission
from mascot_mission.grid import Grid  # v2 P9 (run_m2_2d: the map for larger arenas)
from mascot_mission.mission2d import CLEARANCE, DANGER, MEMBERS, Arena2D
from mascot_mission.plan import PASSAGE_OF, Body, Planner, body_discs, leaving, seen_behind, turn_free, wrap
from mascot_mission.sim2d import BOX_LEN, PITCH, rects_overlap, train_poses

ASIDE = 0.30       # C's pivot this far from the way between H and A is out of A's way (their half width 0.12, C's half
                   # diagonal 0.14, 4 cm: exact bodies, the split's own checks)
MERGE_ASIDE = 0.45  # A's pivot this far from the way C comes in at the merge: C's approach keeps NEED from A's body
                    # grown as the planner grows other units' (OTHER_GROW and the discs' 2.7 cm: 0.39 m; seed 20, 0.30)
STAGE = 0.40       # the follower's front this far behind the leader's rear before its last approach
RUN_UP = 0.17      # Dock from the follower's front this far behind the leader's rear (validated 0.10-0.25 m)
DOCK_TRIES = 3     # Docks at most per join: a failed one (each tries 3 times itself) is not the end of the mission
RETRY = ('NOT_FOUND', 'MISALIGNED', 'TIMEOUT', 'FAILED', 'LOST')   # (MuJoCo M2: 84's split Dock MISALIGNED, 3.7 mm
                                                                   # seated where 3.5 is allowed; the mission ended)
WAIT = 10.0        # s the carrier waits for what the scout finds when it has nothing to do (and the scout, hemmed in
BOXED_TRIES = 12   # by another unit, for it to move on: up to BOXED_TRIES times)
ZONE = 1.3         # m round what the carrier goes for (a box: LoadBox lines up, tips and backs up within ~1.3 m of it;
                   # the tower: Unload) that the scout keeps off (seed 5: C exploring there, no goal for H-A, 4 times)
START_CLEAR = 0.45  # the docked start: nothing on the floor within this of a module's centre (the operator places the
                    # train so; worldgen keeps everything 0.46 m away: 0.16 m footprints, 0.30 m apart)
NEED = 0.02        # a scripted motion keeps this from what is known (as the skills' own: plan.Planner.body_clear)
MERGE_BACK = 0.40  # at the merge A backs off from H this far (Undock's 0.10 and 0.30 more): room to turn and go
PRESTAGE = 0.45    # m off H-A's axis C waits beside the gap A's back-off leaves at the merge, while H-A goes (prestage)
MERGE_AXIS = 0.78  # or, waiting on the axis, its front this far behind H's rear while C comes in from the side to its
                   # staging (C turning there: 0.475 + its turn 0.16 + margin 0.05 + A grown 0.05) and then runs up
                   # straight behind H-C (MuJoCo M2 seed 84: aside, it took 52 s to come back onto the axis)
A_BACK = 0.12      # at the split A backs off this much more than Undock (its rear corners stay 0.42 m from where its
                   # centre started): C, 5 cm back, turns 8-10 cm clear of H and A
NOWHERE = (1e9, 1e9, 0.0)


def name(members):
    return ''.join(m[0].upper() for m in members)


class Team:
    """The units the robots form now, each a Mission; the first owns the map, the objects and the floor records that
    the others share."""

    def __init__(self, world, kw, sets=1):
        # v2 P9 (count-free): the number of sets in the mission (each unit's count prior, Mission(sets)), never the box
        # count (v1: Team(world, n, kw))
        self.world, self.sets, self.kw = world, sets, kw
        self.first, self.live, self.stop, self.on_add = None, [], False, None   # on_add(m): each new unit's Mission
        self.members = None           # the set's robots, docked as at the start (head first)
        self.foreign = None           # (two sets, 10-31) foreign(): the other sets' bodies [(pivot x, y, heading, L, W)]
                                      # in this team's map, from what they say (mission_node: /team/units)
        self.done = None              # v2 P9: done(): every box delivered on the truth -- the 2D harness's stop
                                      # (run_m2_2d), given to every unit (Mission.done); never set on the robots

    def add(self, train, start):
        m = Mission(train, train.members, start=start, log=self.world.log, share=self.first,
                    name=name(train.members), sets=self.sets, **self.kw)
        m.done = self.done
        if self.first is None:
            self.first, self.members = m, list(train.members)
        if self.foreign is not None or m is not self.first:
            m.set_others(lambda m=m: self.others(m))
        m.peers = lambda m=m: [(o.nav.pivot()[:2], o.exploring) for o in self.live if o is not m]
        self.live.append(m)
        if self.on_add is not None:
            self.on_add(m)
        return m

    def others(self, m):
        """The other units' footprints for m, at m's turn: it plans and moves at one time on the units' clock (planned
        before its turn, its move met another that had moved meanwhile: seed 31, units touching)."""
        m.train.turn()
        return ([f for o in self.live if o is not m for f in o.footprint(m.train.now())]
                + (self.foreign() if self.foreign is not None else []))

    def retire(self, *ms):
        for m in ms:
            self.live.remove(m)

    def laid(self):
        """Every box delivered, by the 2D harness's truth (done); v2 P9 (count-free): the robots cannot know it (was
        kb.all_laid(), n laid by the count), so on the robots never."""
        return self.done is not None and self.done()


def stand(m):
    """A new unit's first stand: localize (as after a skill), perceive."""
    s = m.scans()
    m.note('relocalized', **m.loc.correct(s, 'skill'))
    m.perceive(s)


def aside(h, a, d=ASIDE):
    """Goal: the pivot d or more from the way between pivots h and a."""
    (x0, y0), (x1, y1) = h[:2], a[:2]
    ex, ey = x1 - x0, y1 - y0

    def test(p, X, Y, A):
        t = np.clip(((X - x0) * ex + (Y - y0) * ey) / (ex * ex + ey * ey), 0.0, 1.0)
        return np.hypot(X - x0 - t * ex, Y - y0 - t * ey) >= d
    return test


def rear(m):
    """A unit's rear end (believed), heading as the unit."""
    return compose(m.loc.pose, (-(len(m.members) - 1) * PITCH - 0.075, 0.0, 0.0))


def staging(lead, fol, r=None):
    """Goal and heading for the follower unit before its last approach: its front STAGE behind the leader's rear (r:
    that rear, default where the leader stands), on its axis (6 cm either way, along and across), heading within 14 deg
    of the leader's and free to turn onto it (the planner's 16 headings lie 18.4 or 26.6 deg apart: 12 deg missed every
    one of them, seed 139)."""
    r = rear(lead) if r is None else r
    d = STAGE + 0.075 + fol.body.head_offset()
    tx, ty, c, s = r[0] - d * math.cos(r[2]), r[1] - d * math.sin(r[2]), math.cos(r[2]), math.sin(r[2])

    def test(p, X, Y, A):
        u, v = (X - tx) * c + (Y - ty) * s, -(X - tx) * s + (Y - ty) * c
        ok = (np.abs(u) <= 0.06) & (np.abs(v) <= 0.06) & (np.abs(wrap(A - r[2])) <= math.radians(14.0))
        for i in np.flatnonzero(ok):                  # the last turn onto its heading clear (left out where it is not,
            a0 = A.flat[i]                            # it stood 99 deg off: seed 41)
            ok.flat[i] = p.turn_clear(p.clr, X.flat[i], Y.flat[i], a0, a0 + wrap(r[2] - a0))
        return ok
    return test, lambda x, y, a: r[2]


def dock(team, lead, fol):
    """Bring the follower before the leader and Dock: staging, then the last approach (approach) and Dock (join). The
    docked unit's Mission, or None."""
    test, align = staging(lead, fol)
    res = fol.nav.go(test, align, fol.objects)
    if not res['ok']:
        fol.note('dock: no way', lead=lead.name, why=res['why'])
        return None
    if not approach(lead, fol):
        return None
    return join(team, lead, fol)


def approach(lead, fol):
    """The follower onto the leader's axis 0.10 m short (a turn and a run; none within 2 cm of it), turned onto it, and
    straight on to RUN_UP behind it (a goal window that small the planner's 5 cm lattice may miss: seeds 20, 64;
    arriving turned, its front corner came too near the leader). Each motion checked (clear) and planned from where
    the follower stands, localized. Whether it got there."""
    r, off = rear(lead), 0.075 + fol.body.head_offset()
    others = [(lead.nav.pivot(), len(lead.members))]
    mid = compose(r, (-(RUN_UP + 0.10 + off), 0.0, 0.0))

    def go(kind, v):
        if kind == 'turn' and abs(v) < math.radians(0.5) or kind == 'run' and abs(v) < 0.003:
            return True
        if not clear(fol, fol.body, fol.nav.pivot(), kind, v, others):
            fol.note('dock: no way', lead=lead.name, why=f'the last approach is not clear ({kind} {v:+.3f})')
            return False
        fol.nav.step(kind, v, record=False)          # (scripted: not to be retraced, others may stand there next)
        return True
    p = fol.nav.pivot()
    if math.dist(p[:2], mid[:2]) > 0.02:
        if not go('turn', float(wrap(math.atan2(mid[1] - p[1], mid[0] - p[0]) - p[2]))):
            return False
        if not go('run', math.dist(fol.nav.pivot()[:2], mid[:2])):
            return False
    if not go('turn', float(wrap(r[2] - fol.nav.pivot()[2]))):
        return False
    p = fol.nav.pivot()                               # straight on along the axis, to RUN_UP
    return go('run', relative(p, compose(r, (-(RUN_UP + off), 0.0, 0.0)))[0])


def clear(m, body, pose, kind, v, others=()):
    """A scripted motion of `body` from pivot `pose` (believed) keeps NEED from what m knows (its map, its objects),
    1 cm from the bodies `others` [(pivot, n modules)] (exact: they stand still where Undock left them, measured by its
    camera) besides a turn's slide, and, backwards, stays over floor known clear."""
    P = Planner(m.loc.grid, body)
    P.search(pose, lambda p, X, Y, A: np.zeros(X.shape, bool), m.objects(), None, m.known_floor())
    x, y, a = (np.array([q]) for q in pose)
    if kind == 'turn':
        ok = turn_free(P, x, y, a, np.array([v]), need=NEED)[0]
        path = [(pose[0], pose[1], pose[2] + f * v) for f in np.linspace(0.0, 1.0, int(abs(math.degrees(v))) + 2)]
        grow = 0.01 + P.wander(v)
    else:
        ok = P.body_clear(x, y, a, min(v, 0.0), max(v, 0.0), ignore=NOWHERE, need=NEED)[0]
        ok = ok and (v >= 0 or seen_behind(P, x, y, a, -v)[0])
        path = [compose(pose, (f * v, 0.0, 0.0)) for f in np.linspace(0.0, 1.0, int(abs(v) / 0.01) + 2)]
        grow = 0.01
    return bool(ok) and not any(rects_overlap(q, body.length + 2 * grow, body.width + 2 * grow, o, Body(n).length,
                                              Body(n).width) for q in path for o, n in others)


def goes_on(m, c, ha):
    """C, out at pivot c, can get to where it can turn, H-A docked at pivot ha as the planner keeps clear of it (else
    it is trapped there: mid-arena, seed 126, it had to retrace into H-A)."""
    two = Body(2)
    objs = m.objects() + body_discs(*ha, two.length, two.width, OTHER_GROW)
    res = Planner(m.loc.grid, Body(1)).search(c, lambda p, X, Y, A: p.can_turn(X, Y, A), objs, None, m.known_floor())
    return res['ok']


def join(team, lead, fol):
    """Dock, up to DOCK_TRIES times: after a failed one the follower, localized where the skill left it, backs straight
    off to 0.20 m more than RUN_UP if it is nearer, and comes in again (approach). The docked unit's Mission, or None."""
    for k in range(DOCK_TRIES):
        code, t = team.world.dock(lead.train, fol.train)
        fol.note('dock', lead=lead.name, code=code, attempt=k + 1)
        if code == 'OK':
            team.retire(lead, fol)
            m = team.add(t, lead.loc.pose)
            stand(m)                                  # (the push may have turned the leader: MuJoCo M2 41, H-C taken
            return m                                  # 3.9 deg off, A's approach 35 mm off its axis, its Dock never saw the tag)
        if code not in RETRY or k + 1 == DOCK_TRIES:
            return None
        stand(fol)
        off = 0.075 + fol.body.head_offset()
        back = RUN_UP + 0.20 + relative(rear(lead), compose(fol.nav.pivot(), (off, 0.0, 0.0)))[0]
        if back > 0.003:
            if not clear(fol, fol.body, fol.nav.pivot(), 'run', -back, [(lead.nav.pivot(), len(lead.members))]):
                fol.note('dock: no way', lead=lead.name, why=f'no room to back off for another Dock ({-back:+.3f})')
                return None
            fol.nav.step('run', -back, record=False)
        if not approach(lead, fol):
            return None
    return None


def split(team, m0, three=False):
    """D3's split from the docked H-C-A, within the start's clear floor (START_CLEAR): H|C and C|A undock, A backs off
    A_BACK more, C 0.05 m; C turns 90 deg to a side and runs 0.35 m out; A runs up the axis to RUN_UP behind H and
    docks. Every motion is checked first against what the map holds. (H-A's Mission, C's), or None: no room (still
    docked), or a failed step (the units as they are: the caller gives up). three: A does not dock, the three go their
    own ways: (H's Mission, C's, A's)."""
    world, one = team.world, Body(1)
    h = m0.loc.pose                                   # HEAD: the axis the others are on
    at = lambda d: compose(h, (d, 0.0, 0.0))
    c1, c2, a1, a2 = at(-0.25), at(-0.30), at(-0.50), at(-0.50 - A_BACK)
    side = None
    if clear(m0, one, a1, 'run', -A_BACK, [(h, 1), (c1, 1)]) and clear(m0, one, c1, 'run', -0.05, [(h, 1), (a2, 1)]):
        for s in (1.0, -1.0):
            c3 = (c2[0], c2[1], c2[2] + s * math.pi / 2)
            c4 = compose(c3, (0.35, 0.0, 0.0))
            if (clear(m0, one, c2, 'turn', s * math.pi / 2, [(h, 1), (a2, 1)]) and clear(m0, one, c3, 'run', 0.35, [(h, 1), (a2, 1)])
                    and clear(m0, one, a2, 'run', 0.50 + A_BACK - 0.15 - RUN_UP, [(h, 1), (c4, 1)])
                    and goes_on(m0, c4, compose(h, (-0.075, 0.0, 0.0)))):
                side = s
                break
    if side is None:
        m0.note('split: no room')
        return None
    got = world.undock(m0.train, m0.members[1])
    if got is None:                                   # (on the robots: the hook did not let go, still docked)
        m0.note('split: undock failed')
        return None
    th, tca = got
    got = world.undock(tca, m0.members[2])
    if got is None:                                   # C-A still docked: back behind H, and on docked
        code, t = world.dock(th, tca)
        team.retire(m0)
        if code == 'OK':
            team.add(t, h)
        m0.note('split: undock failed', docked_again=code == 'OK')
        return None
    tc, ta = got
    team.retire(m0)
    mh, mc, ma = team.add(th, h), team.add(tc, c1), team.add(ta, a1)
    stand(mh), stand(mc), stand(ma)
    ma.nav.step('run', -A_BACK, record=False)       # (scripted moves are not retraced: A runs up where C was,
    for kind, v in (('run', -0.05), ('turn', side * math.pi / 2), ('run', 0.35)):   # seed 126: C backed into it)
        mc.nav.step(kind, v, record=False)
    if three:
        mh.note('split', side=side, three=True)
        return mh, mc, ma
    world.after(ta, tc)                               # it runs up once C is out of its way
    gap = -relative(rear(mh), compose(ma.loc.pose, (0.075, 0.0, 0.0)))[0]
    ma.nav.step('run', gap - RUN_UP, record=False)
    mha = join(team, mh, ma)
    if mha is not None:
        mha.note('split', side=side)
    return None if mha is None else (mha, mc)


def explore(team, m, carrier=None, until=None):
    """C scouts until nothing is left to look at or the carrier is done; off what the carrier goes for (ZONE).
    until(): told to stop (checked before each step). v2 P9 (count-free): no 'all found' (the tower and n boxes named
    by the count) -- the search ends when nothing is left to look at (planned._scout: until searched)."""
    waits = 0
    while not team.stop and not team.laid() and m.train.now() < m.limit:
        if until is not None and until():
            return 'told to stop'
        zones = m.keep_off() if m.keep_off is not None else []
        if any(math.dist(m.nav.pivot()[:2], z[:2]) <= z[2] + m.body.turn_r for z in zones):
            park(m, carrier, avoid=[z[:2] for z in zones])        # in its way: out of it first
        m.train.spend(PLAN_S)
        if m.explore_step():
            waits = 0
        elif waits < BOXED_TRIES and boxed_in(m):         # another unit's body or its way hems it in: it moves on soon
            m.note('boxed in: waiting', others=len(m.others()))
            m.train.wait(WAIT)
            waits += 1
        else:
            return 'nothing left to look at'
    return 'stopped'


def boxed_in(m, near=0.5):
    """Another unit's body, or the way it goes or went (Mission.footprint), lies within `near` of this unit's: its
    plans may fail for that alone (2D/MuJoCo worlds5 5: C, 0.35 m out beside A's run up to H at the split, had no way
    anywhere, gave up scouting and stood for the whole mission while H-A searched alone, 1206-1428 s)."""
    p, L, W = m.nav.pivot(), m.body.length, m.body.width
    return any(rects_overlap(p, L + 2 * near, W + 2 * near, o[:3], o[3], o[4]) for o in (m.others() if m.others else ()))


PARK_FROM = 1.8    # m the scout keeps, if it can, from the boxes still to be moved, the tower and the carrier (LoadBox
                   # lines up and backs up blind 1-1.5 m round a box)
PARK_S = 300.0     # s a parking place is worth per metre nearer than that
STAGE_NEAR = 1.0   # m from a box only the three can carry that C waits within, once it has nothing to look at: the merge
STAGE_S = 40.0     # comes there (MuJoCo M2 seed 84: parked out of the way, it took 99 s to come to H at 0.08 m/s); s a
STAGE_OFF = 0.8    # metre further costs; and no nearer than STAGE_OFF (LoadBox lines up with it within ~0.7 m)
STAGE_ROOM = 0.5   # m of room round C's pivot where it waits for the merge (2D world 20: staged 0.27 m off two walls,
                   # PARK_FROM from everything else, H-A merging beside it walled it in)
MERGE_C_S = 37.0   # s (the planner's: a train's time there is ~3x its real) a metre C has to come to the merge costs
MERGE_BOX_S = 12.5  # s a metre from the merge to the box the three then go for costs (the planner's own rate)


def park(m, carrier=None, avoid=()):
    """Out of the way: where it can turn, as far as it is worth going (PARK_S, PARK_FROM) from the boxes still to be
    moved, the tower, the carrier and the places `avoid`."""
    kb = m.kb
    spots = [o['xy'] for o in kb.objects if o['kind'] == 'box' and not o.get('state')] + list(avoid)
    spots += [kb.tower()['xy']] if kb.tower() is not None else []
    spots += [carrier.nav.pivot()[:2]] if carrier is not None else []

    def test(p, X, Y, A):
        cost = np.zeros(X.shape)
        for x, y in spots:
            cost += PARK_S * np.maximum(0.0, PARK_FROM - np.hypot(X - x, Y - y))
        return cost
    res = m.nav.go(leaving_cost(test), None, m.objects)
    m.note('park', ok=res['ok'], legs=res['legs'], why=res['why'])


def stage(m, carrier, box):
    """Out of the carrier's way (park's costs, but for `box`, one only the three can carry) and near that box: the
    merge comes there (merge_spot), so C, alone and slow (0.08 m/s), has little left to come."""
    kb = m.kb
    spots = [o['xy'] for o in kb.objects if o['kind'] == 'box' and not o.get('state') and o is not box]
    spots += [kb.tower()['xy']] if kb.tower() is not None else []
    spots += [carrier.nav.pivot()[:2]]
    bx, by = box['xy']

    def test(p, X, Y, A):
        cost = np.zeros(X.shape)
        for x, y in spots:
            cost += PARK_S * np.maximum(0.0, PARK_FROM - np.hypot(X - x, Y - y))
        d = np.hypot(X - bx, Y - by)
        walls = PARK_S * np.maximum(0.0, STAGE_ROOM - p.sample(p.clr, X, Y))   # not walled in: H-A comes near it to
        return cost + PARK_S * np.maximum(0.0, STAGE_OFF - d) + STAGE_S * np.maximum(0.0, d - STAGE_NEAR) + walls   # merge
    res = m.nav.go(leaving_cost(test), None, m.objects)
    m.note('stage', box=box['id'], ok=res['ok'], legs=res['legs'], why=res['why'])


def leaving_cost(cost):
    """plan.leaving for a goal given as seconds to add: only where the unit can turn 45 deg one way or the other."""
    def test(p, X, Y, A):
        c = np.asarray(cost(p, X, Y, A), float).copy()
        ok = np.isfinite(c)
        if ok.any():
            ok[ok] = p.can_turn(X[ok], Y[ok], A[ok])
        c[~ok] = np.inf
        return c
    return test


def run_units(team, carrier, scout, until=None):
    """H-A carries while C scouts, at once (world.together). Returns why each ended. until(): stop both (checked by
    the carrier before each of its steps; then 'told to stop')."""
    world, out, scouting = team.world, {}, [True]
    scout.keep_off = lambda: [(*carrier.target, ZONE)] if carrier.target is not None else []

    def carry():
        moved_for = set()
        try:
            world.begin(carrier.train)
            carrier.train.turn()
            while True:
                if until is not None and not carrier.carried and until():
                    out['carrier'] = 'told to stop'
                    return
                n = len(world.log)
                why = carrier.step()
                no_way = [e for e in world.log[n:] if e.get('unit') == carrier.name and e['what'] in ('load: no way', 'deliver: no way')]
                if no_way and not scouting[0] and not team.stop:      # the scout, idle, may be in the way: once a target,
                    e = no_way[-1]                                      # it goes further off
                    key = e.get('box', 'tower')
                    o = next((o for o in carrier.kb.objects if o['id'] == key), None) if key != 'tower' else carrier.kb.tower()
                    if o is not None and key not in moved_for:
                        moved_for.add(key)
                        world.after(scout.train, carrier.train)
                        park(scout, carrier, avoid=[o['xy']])
                        carrier.progress()
                if (why.startswith('stuck') or why == 'all laid') and scouting[0] and 'too long' not in why:
                    carrier.train.spend(WAIT)         # nothing to do: what the scout finds may give it something
                    continue                          # (v2 P9: 'all laid' too -- the team is idle only once every
                    #                                    unit is, sim.Env._team_idle; was: n laid by the count, the end)
                if why:
                    out['carrier'] = why
                    return
        except BaseException as e:                    # (re-raised below)
            out['error'] = e
        finally:
            team.stop = True
            world.done(carrier.train)

    def look():
        try:
            world.begin(scout.train)
            scout.train.turn()
            out['scout'] = explore(team, scout, carrier, until=lambda: team.stop)
            if not team.stop:
                big = [o for o in scout.kb.objects if o['kind'] == 'box' and not o.get('state')
                       and BOX_LEN[o['tier']] > carrier.body.passage + 1e-9]
                if big:                               # a merge to come: wait near what it is for
                    stage(scout, carrier, min(big, key=lambda o: math.dist(o['xy'], carrier.nav.pivot()[:2])))
                else:
                    park(scout, carrier)
        except BaseException as e:
            out['error'] = e
        finally:
            scouting[0] = False
            world.done(scout.train)
    with world.together([carrier.train, scout.train]):
        threads = [threading.Thread(target=f, daemon=True) for f in (carry, look)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
    if 'error' in out:
        raise out['error']
    return out


def run_explorers(team, units, until=None):
    """Every unit explores at once (world.together), each leaving to the others what is nearer them (Mission.mine),
    until everything is found, nothing is left to look at, or until() (checked before each step). Why each ended."""
    world, out = team.world, {}

    def look(m):
        try:
            world.begin(m.train)
            m.train.turn()
            out[m.name] = explore(team, m, until=until)
        except BaseException as e:                    # (re-raised below)
            out['error'] = e
        finally:
            world.done(m.train)
    with world.together([m.train for m in units]):
        threads = [threading.Thread(target=look, args=(m,), daemon=True) for m in units]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
    if 'error' in out:
        raise out['error']
    return out


def regroup(team, mh, ma):
    """H and A, apart, dock again as H-A: H goes where there is room (merge_spot: the way behind it clear for A, the
    less A, alone and slow, has to come the better: merge_cost), A comes behind it and docks. H-A's Mission, or None."""
    a_in = lambda spot: way_in(team, ma, compose(spot, (-PITCH / 2, 0.0, 0.0)), (mh,), [(spot, 1)])   # (H's rear)
    res = meet(mh, lambda avoid: merge_cost(ma.nav.pivot(), None, avoid), a_in)
    mh.note('regroup spot', ok=res['ok'], why=res['why'])
    if not res['ok']:
        return None
    team.world.after(ma.train, mh.train)              # A comes once H stands there
    return dock(team, mh, ma)


def regroup3(team, mh, mc, ma):
    """H, C and A, apart, dock again as H-C-A (a box only the three can carry, or the rest as M1): H goes where there
    is room (merge_spot), the less C, alone, has to come and the nearer such a box the better (merge_cost), C comes
    behind H and docks, then A behind H-C. One docking cycle less than regroup and then merge (2D medians: regroup
    130 s, merge 200 s). H-C-A's Mission, or None."""
    big = [o for o in mh.kb.objects if o['kind'] == 'box' and not o.get('state') and BOX_LEN[o['tier']] > PASSAGE_OF[2] + 1e-9]
    box = min(big, key=lambda o: math.dist(o['xy'], mc.nav.pivot()[:2]))['xy'] if big else None
    def both_in(spot):                                # C behind H, then A behind H-C (H-C's pivot PITCH / 2 behind H's)
        hc = compose(spot, (-PITCH / 2, 0.0, 0.0))
        return (way_in(team, mc, compose(spot, (-PITCH / 2, 0.0, 0.0)), (mh,), [(spot, 1)])
                and way_in(team, ma, compose(spot, (-3 * PITCH / 2, 0.0, 0.0)), (mh, mc), [(hc, 2)]))
    res = meet(mh, lambda avoid: merge_cost(mc.nav.pivot(), box, avoid), both_in)
    mh.note('regroup spot', ok=res['ok'], why=res['why'], three=True)
    if not res['ok']:
        return None
    team.world.after(mc.train, mh.train)              # C comes once H stands there
    mhc = dock(team, mh, mc)
    if mhc is None:
        return None
    team.world.after(ma.train, mhc.train)             # A, once H-C is docked
    return dock(team, mhc, ma)


def merge_spot(p, X, Y, A):
    """Where H-A can stand for the merge: A backs off MERGE_BACK over floor known clear, the way behind it, as wide as
    H-A, is clear 0.5 m beyond that for C to come in behind H, and to one side of it there is room for A to stand
    MERGE_ASIDE off that way."""
    ok = p.body_clear(X, Y, A, -(MERGE_BACK + 0.5), 0.0, ignore=NOWHERE, need=0.05)
    if ok.any():
        ok[ok] = seen_behind(p, X[ok], Y[ok], A[ok], MERGE_AXIS + 0.02)
    if ok.any():
        one = Planner(p.grid, Body(1))
        one.known_now = p.known_now
        x, y, a = X[ok], Y[ok], A[ok]
        back = p.body.length / 2 + MERGE_BACK                      # A's place beside the way, abreast of where it backed to
        room = np.zeros(len(x), bool)
        for sgn in (1.0, -1.0):
            sx = x - np.cos(a) * back - np.sin(a) * sgn * MERGE_ASIDE
            sy = y - np.sin(a) * back + np.cos(a) * sgn * MERGE_ASIDE
            room |= one.body_clear(sx, sy, a, -0.15, 0.15, ignore=NOWHERE, need=0.05)
        ok[ok] = room
    return ok


def merge_cost(c, box, avoid=()):
    """merge_spot, the cheaper the less C (pivot c) has to come to H's rear (it is alone and slow) and the nearer
    the box the three then go for (xy, or None); not within 0.4 m of the spots `avoid` (C had no way in there)."""
    def test(p, X, Y, A):
        ok = merge_spot(p, X, Y, A)
        for x, y in avoid:
            ok &= np.hypot(X - x, Y - y) >= 0.4
        half = p.body.length / 2
        cost = MERGE_C_S * np.hypot(X - half * np.cos(A) - c[0], Y - half * np.sin(A) - c[1])
        if box is not None:
            cost = cost + MERGE_BOX_S * np.hypot(X - box[0], Y - box[1])
        return np.where(ok, cost, np.inf)
    return test


def way_in(team, fol, rear, gone, bodies=()):
    """Whether unit `fol` can come from where it stands to its staging behind `rear` (the leader's rear end, x, y,
    heading, as it will be): the units `gone` (the leader, ...) not where they stand but `bodies` [(pivot, n modules)]
    where they will be, grown 5 cm more (a unit ends a few cm off where it was planned: world 20, 3 cm closed C's way),
    every other unit as it stands; runs keep twice the least room (a turn slid C 2.3 cm into a gap that had left it
    2 cm, world 20 k0). A spot to meet at must leave it one (2D world 20: C staged 0.27 m off two walls, H-A merged
    0.48 m from it; world 110 k2: A walled in since the split, H's regroup spot left it no way)."""
    test, align = staging(None, fol, rear)
    objs = fol.objects(others=False) + [d for o in team.live if o is not fol and o not in gone
                                        for x, y, a, L, W in o.footprint(fol.train.now())
                                        for d in body_discs(x, y, a, L, W, OTHER_GROW)]
    for piv, n in bodies:
        b = Body(n)
        objs += body_discs(*piv, b.length, b.width, OTHER_GROW + 0.05)
    P = Planner(fol.loc.grid, fol.body, fol.nav.margin, tight=2 * 0.03)
    return P.search(fol.nav.pivot(), test, objs, align, fol.known_floor())['ok']


def meet(m, cost_of, ok, tries=3):
    """Unit m goes where it meets the others (leaving(cost_of(avoid))), not where ok(spot) is not (no way in for whoever
    comes, way_in): such spots are avoided as planned before it goes, and as it ends up there (the navigator plans again
    every leg: world 139 k2, H ended 0.22 m from the spot planned and A had no way). The navigator's last result."""
    bad, _ = meet_plan(m, cost_of, ok, tries)
    return meet_go(m, cost_of, ok, bad, tries)


def meet_plan(m, cost_of, ok, tries=3):
    """meet's plan before it goes: (the spots with no way in, the search's last result)."""
    bad, pre = [], None
    for _ in range(tries):
        pre = Planner(m.loc.grid, m.body, m.nav.margin).search(m.nav.pivot(), leaving(cost_of(bad)), m.objects(), None,
                                                                 m.known_floor())
        if not pre['ok'] or ok(pre['states'][-1]):
            break
        bad.append(tuple(pre['states'][-1][:2]))
    return bad, pre


def meet_go(m, cost_of, ok, bad, tries=3):
    """meet's going, the spots in `bad` avoided."""
    res = None
    for _ in range(tries):
        res = m.nav.go(leaving(cost_of(bad)), None, m.objects)
        if not res['ok'] or ok(m.nav.pivot()):
            break
        bad.append(tuple(m.nav.pivot()[:2]))
    if bad:
        m.note('meeting: no way in', spots=[[round(float(v), 2) for v in q] for q in bad])
    return res


def prestage(mha, mc, states):
    """While H-A goes to the merge spot (the last of `states`, its planned way), C goes beside the gap A's back-off
    will leave behind H: PRESTAGE off H-A's axis abreast of its staging, either side, clear of H-A's way, of H-A where it
    will stand and of A's back-off. After the undock its way in is then a few motions, not all of its way (MuJoCo: 30-63
    s from the undock to C docking, C coming from where it waited). Noted; none such: C comes from where it is."""
    x, y, a = states[-1]
    d = STAGE + 0.075 + mc.body.head_offset()         # C's staging: its pivot this far behind H's rear (H-A's pivot)
    gx, gy = x - d * math.cos(a), y - d * math.sin(a)
    two, one = Body(2), Body(1)
    keep = [q for s in states[::2] + [states[-1]] for q in body_discs(*s, two.length, two.width, OTHER_GROW + 0.05)]
    back = compose((x, y, a), (-(PITCH / 2 + (CLEARANCE + MERGE_AXIS) / 2), 0.0, 0.0))   # A's centre backs off from
    # PITCH / 2 + CLEARANCE to PITCH / 2 + MERGE_AXIS behind H-A's pivot (merge: undocked, then MERGE_AXIS - CLEARANCE)
    keep += body_discs(*back, MERGE_AXIS - CLEARANCE + one.length, one.width, OTHER_GROW + 0.05)

    def test(p, X, Y, A):
        ok = np.zeros(X.shape, bool)
        for sgn in (1.0, -1.0):
            ok |= np.hypot(X - (gx - math.sin(a) * sgn * PRESTAGE), Y - (gy + math.cos(a) * sgn * PRESTAGE)) <= 0.10
        if ok.any():
            ok[ok] = p.can_turn(X[ok], Y[ok], A[ok])
        return ok
    res = mc.nav.go(test, None, lambda: mc.objects() + keep)
    mc.note('prestage', ok=res['ok'], legs=res['legs'], why=res['why'])
    return res


def merge(team, mha, mc):
    """The three docked again (for what H-A cannot carry): H-A goes where there is room (merge_spot), the less C has
    to come and the nearer what they go for the better (merge_cost), H|A undock, A backs off and goes aside, C docks
    behind H and A behind H-C. The H-C-A's Mission, or None."""
    world = team.world
    big = [o for o in mha.kb.objects if o['kind'] == 'box' and not o.get('state') and BOX_LEN[o['tier']] > mha.body.passage + 1e-9]
    box = min(big, key=lambda o: math.dist(o['xy'], mc.nav.pivot()[:2]))['xy'] if big else None
    def c_in(spot):                                   # H stays (H-A's rear less A is H-A's pivot), A backs onto the
        h = compose(spot, (PITCH / 2, 0.0, 0.0))          # axis, or stands aside
        a = compose(spot, (-(MERGE_AXIS + PITCH / 2), 0.0, 0.0))
        return way_in(team, mc, spot, (mha,), [(h, 1), (a, 1)]) or way_in(team, mc, spot, (mha,), [(h, 1)])
    cost_of = lambda avoid: merge_cost(mc.nav.pivot(), box, avoid)
    bad, pre = meet_plan(mha, cost_of, c_in)
    got = {}
    if pre is not None and pre['ok']:                 # C beside where it comes in while H-A goes there (prestage)
        def go_ha():
            try:
                world.begin(mha.train)
                got['ha'] = meet_go(mha, cost_of, c_in, bad)
            except BaseException as e:                # (re-raised below)
                got['error'] = e
            finally:
                world.done(mha.train)

        def go_c():
            try:
                world.begin(mc.train)
                prestage(mha, mc, pre['states'])
            except BaseException as e:
                got['error'] = e
            finally:
                world.done(mc.train)
        with world.together([mha.train, mc.train]):
            threads = [threading.Thread(target=f, daemon=True) for f in (go_ha, go_c)]
            for t in threads:
                t.start()
            for t in threads:
                t.join()
        if 'error' in got:
            raise got['error']
        res = got['ha']
    else:
        res = meet_go(mha, cost_of, c_in, bad)
    mha.note('merge spot', ok=res['ok'], why=res['why'])
    if not res['ok']:
        return None
    a0 = compose(compose(mha.loc.pose, mha.loc.rel[1]), (-CLEARANCE, 0.0, 0.0))
    got = world.undock(mha.train, mha.members[-1])
    if got is None:
        mha.note('merge: undock failed')
        return None
    th, ta = got
    team.retire(mha)
    mh, ma = team.add(th, mha.loc.pose), team.add(ta, a0)
    stand(mh), stand(ma)
    ma.nav.step('run', -(MERGE_AXIS - CLEARANCE), record=False)   # on the axis: C comes in from the side
    world.after(mc.train, ma.train)                   # C comes in once A is out of its way (it waited, staged)
    mhc = dock(team, mh, mc)
    if mhc is None:                                   # no way in from the side: A aside, C along the axis, as before
        r = rear(mh)
        res = ma.nav.go(leaving(aside(r, compose(r, (-0.9, 0.0, 0.0)), MERGE_ASIDE)), None, ma.objects)
        ma.note('step aside', ok=res['ok'], why=res['why'])
        if not res['ok']:
            return None
        world.after(mc.train, ma.train)
        mhc = dock(team, mh, mc)
        if mhc is None:
            return None
    world.after(ma.train, mhc.train)                  # A, once H-C is docked
    return dock(team, mhc, ma)


def run_d3(team, m, lazy=False, three=False, dock_all=False):
    """D3 from the docked H-C-A's Mission m (its first stand made): split, H-A carries while C scouts, the three dock
    again for what H-A cannot carry, and on as H-C-A. lazy: on docked (M1) until a box H-A can carry is known,
    something is still to be found (else a scout has nothing to do) and nothing is aboard, and split then (where there
    is room; else tried again before each step). three: the three apart look for everything first; dock_all: then
    they dock again as H-C-A (regroup3), which carries every box, bundled as its passage takes them. Returns (why it
    ended, the last unit's Mission or None, whether it split, why each of H-A and C ended)."""
    if lazy:
        pair, why, kb = None, '', m.kb
        while not why:
            missing = not m.searched()                # v2 P9 (count-free): the search not over (was: the tower or n
            #                                           boxes not named by the count)
            if missing and not m.carried and any(o['kind'] == 'box' and not o.get('state')
                                                 and BOX_LEN[o['tier']] <= PASSAGE_OF[2] + 1e-9 for o in kb.objects):
                pair = split(team, m)
                if pair is not None or team.live != [m]:
                    break
            why = m.step()
        if why:
            return why, m, False, {}
    elif three:                                       # the three apart look for everything first, then H-A carries
        got, pair = split(team, m, three=True), None  # while C looks for what is left (as D3), or the three docked
        if got is not None:                           # carry it all
            mh, mc, ma = got
            first = run_explorers(team, [mh, mc, ma])
            if dock_all:
                if regroup3(team, mh, mc, ma) is None:
                    return 'regroup failed', None, True, first
            else:
                mha = regroup(team, mh, ma)
                if mha is None:
                    return 'regroup failed', None, True, first
                pair = (mha, mc)
    else:
        pair = split(team, m)
    split_ = pair is not None or three and got is not None
    why, ends = '', {}
    if pair is not None:
        mha, mc = pair
        ends = run_units(team, mha, mc)
        why, m = ends.get('carrier', ''), mha
        if why.startswith('stuck') and not mha.carried and mha.train.now() < mha.limit:   # (no Undock with boxes
            m = merge(team, mha, mc)                                                          # aboard)
            why = 'merge failed' if m is None else ''
    elif len(team.live) == 1 and team.live[0].members == team.members:
        m = team.live[0]                              # (still, or again, docked: on as M1)
    else:
        why = 'split failed'                          # (undocked, and could not go on)
    while m is not None and not why:
        why = m.step()
    return why, m, split_, ends


TEAMS = ('HCA', 'HA+C', 'H+C+A')


@dataclass
class Snap(b0.Snap):
    """v2 P9: compose.Snap (unchanged: frozen for a running experiment) and what the v2 rule choosers read besides:
    options, the compositions the chooser may answer (all three at an event; staying left out at the forced re-asks,
    research/fastsim_v2 planned._choose1), and redock, redock(kb) at the snapshot. compose.choose and the learned
    bridges read only the parent's fields. v2 P9 (B2): seen, the set's seen share (Mission.seen_share: H1apart's
    threshold, research/fastsim_v2 planned.apart)."""
    options: tuple = TEAMS
    redock: str = None
    seen: float = 0.0


def redock(kb):
    """v2 P9 (research/fastsim_v2 planned.redock without `now`, MASCOT's answers): the nearest composition that carries
    a box the set knows -- named, on the floor, not claimed by another set -- 'HA+C' (a tier 1 or 2 known), 'HCA'
    (tier 3 only) or None (none known). Approximation: a claim is the other set's target as last heard
    (mission_node.TeamLink), not planned.CLAIM_S's 300 s."""
    tiers = {o['tier'] for o in kb.objects if o['kind'] == 'box' and not o.get('state') and not o.get('claimed')}
    return None if not tiers else 'HA+C' if tiers & {1, 2} else 'HCA'


def b0_choose(snap):
    """B0's chooser as v2 has it (research/fastsim_v2 planned.b0_rule): the task layer's tier-3-only regroup first (H-A +
    C or H-C-A, the boxes known tier 3 only: H-C-A; planned.tier3_only, REGROUP 'known'), else compose.choose on the
    snapshot (its unfound now the set's estimate); an answer not among the options (staying, at a forced re-ask): H-A +
    C if offered (run_planned: anything but H-C-A is H-A + C)."""
    if snap.team in ('HA+C', 'HCA') and 'HCA' in snap.options and snap.redock == 'HCA':
        return 'HCA'
    want = b0.choose(snap)
    return want if want in snap.options else ('HA+C' if 'HA+C' in snap.options else snap.options[0])


def hold(snap):
    """v2's rollout base policy (research/fastsim_v2 planned.hold, REGROUP 'known'): keep the composition, but the
    redock rule from it -- apart, the nearest composition carrying a box known; H-A + C with tier 3 only known: H-C-A
    (planned.redock(env, uid, now)); staying not offered: H-A + C."""
    now, opts = snap.team, snap.options
    w = snap.redock if now == 'H+C+A' or (now == 'HA+C' and snap.redock == 'HCA') else None
    if w in opts:
        return w
    return now if now in opts else ('HA+C' if 'HA+C' in opts else opts[0])


def apart(team, mha):
    """v2 P9 (research/fastsim_v2 planned._choose1: H-A + C -> H + C + A, H|A with nothing aboard; C is apart already):
    H|A undock where H-A stands and A backs off A_BACK more, as at the split (checked first against the map, the same
    scripted move). (H's Mission, A's), or None: no room, or the hook did not let go (still H-A)."""
    a0 = compose(compose(mha.loc.pose, mha.loc.rel[1]), (-CLEARANCE, 0.0, 0.0))   # A as Undock leaves it
    if not clear(mha, Body(1), a0, 'run', -A_BACK, [(mha.loc.pose, 1)]):
        mha.note('apart: no room')
        return None
    got = team.world.undock(mha.train, mha.members[-1])
    if got is None:
        mha.note('apart: undock failed')
        return None
    th, ta = got
    team.retire(mha)
    mh, ma = team.add(th, mha.loc.pose), team.add(ta, a0)
    stand(mh), stand(ma)
    ma.nav.step('run', -A_BACK, record=False)
    mh.note('apart')
    return mh, ma


def snapshot(team, form, options=TEAMS):
    """What compose.choose decides on: the team now, where its units stand, what is known and what is still to find.
    v2 P9 (count-free): the boxes still to find are the set's estimate (Mission.unfound; was n - found by the count);
    options and redock for the v2 rule choosers (Snap)."""
    m0 = team.first
    kb, g = m0.kb, m0.loc.grid
    tw = kb.tower()
    todo = g.seen & ~g.things() & ~m0.looked & (m0.tried < 2)
    lines = m0.lines_to_come()
    return Snap(team=form, units={u.name: tuple(u.nav.pivot()[:2]) for u in team.live},
                tower=None if tw is None else tuple(tw['xy']),
                boxes=[(tuple(o['xy']), o['tier']) for o in kb.objects if o['kind'] == 'box' and not o.get('state')],
                unfound=m0.unfound(), things=sum(o['kind'] == 'unknown' for o in kb.objects),
                unseen_m2=float(todo.sum()) * g.res ** 2, aboard=any(u.carried for u in team.live),
                room_hca=tw is None or not lines or m0.tower_room(tw, lines, n=3), options=tuple(options), redock=redock(kb),
                seen=m0.seen_share())


def events(team):
    """What has happened that may change the choice: boxes named, boxes no longer on the floor, the tower found, and
    redock(kb). v2 P9 (research/fastsim_v2 planned.events, the decision points every v2 arm was selected and learned
    at): 'no longer on the floor' = aboard (this set's, or another's as heard) or laid -- the simulator's 'gone' records,
    made at the load -- so a load is an event and the lay after it is not; and the known boxes becoming tier 3 only
    (redock). v1 (m2.events, research/v2_20261123/snapshots/pre_p9): the boxes laid, so a chooser was asked a trip later
    than the fast simulator asks it."""
    kb = team.first.kb
    return (sum(o['kind'] == 'box' for o in kb.objects), sum(o['kind'] == 'box' and o.get('state') in ('aboard', 'laid') for o in kb.objects),
            kb.tower() is not None, redock(kb))


def run_planned(team, m, choose, estimate=None):
    """The team compose.choose picks, at the start and again whenever a box is named or laid or the tower found:
    H-C-A as M1; H-A + C as D3 (split; the three again for a tier 3, or once choose says so); H, C, A apart searching,
    then H-A + C (regroup). Returns as run_d3: (why it ended, the last unit's Mission or None, whether it split, why
    each phase ended). v2 P9 (B2): asked at events (the fast simulator's decision points) and at choose.event(team)
    changing (a chooser's own decision point, as planned.Planned.ask: H1apart's threshold); choose.fixed: the team is
    never changed but by the chooser (planned.Planned.fixed: no merge for a stuck carrier either)."""
    hook, fixed = getattr(choose, 'event', None), getattr(choose, 'fixed', False)    # v2 P9 (B2)
    events_ = (lambda t: events(t) + (hook(t),)) if hook is not None else events
    form, ends, split_ = 'HCA', {}, False
    last = [events_(team)]
    choose0 = choose

    def choose(snap):                                 # (each decision noted, with every team's estimate)
        want = choose0(snap)
        est = {t: round(estimate(snap, t), 1) for t in ('HCA', 'HA+C', 'H+C+A')} if estimate is not None else {}
        (team.live[0] if team.live else team.first).note('compose', now=snap.team, want=want, est=est, boxes=[b[1] for b in snap.boxes],
                        unfound=snap.unfound, things=snap.things, unseen_m2=round(snap.unseen_m2, 2))
        return want

    def ask(now_form):
        """choose()'s answer if something happened since it was last asked, else now_form."""
        ev = events_(team)                            # (v2 P9: and the chooser's own event)
        if ev == last[0]:
            return now_form
        last[0] = ev
        return choose(snapshot(team, now_form))

    def leaving(now_form):
        """v2 P9: a phase's until(): True once ask() answers another composition, which then holds for every unit of
        the phase (until.got[0]). Before, a unit that checked after the event's first asker got now_form (no event
        since) and went on, apart searching to the next event; research/fastsim_v2 planned.ask asks every unit at its
        own events, here on the same knowledge, so they all leave."""
        got = []

        def until():
            if not got:
                w = ask(now_form)
                if w != now_form:
                    got.append(w)
            return bool(got)
        until.got = got
        return until
    want = choose(snapshot(team, form))
    stuck_ev = None
    while True:
        if form == 'HCA':
            if want == 'HA+C' and not m.carried:
                got = split(team, m)
                if got is not None:
                    (mha, mc), form, split_ = got, 'HA+C', True
                    continue
                if len(team.live) != 1:
                    return 'split failed', None, split_, ends
                want = 'HCA'                          # no room here: asked again at the next event
            elif want == 'H+C+A' and not m.carried:
                got = split(team, m, three=True)
                if got is not None:
                    (mh, mc, ma), form, split_ = got, 'H+C+A', True
                    continue
                if len(team.live) != 1:
                    return 'split failed', None, split_, ends
                want = 'HCA'
            why = m.step()
            if why:
                # v2 P9 (research/fastsim_v2 planned._choose1, no progress docked): stuck, nothing aboard, with boxes it
                # knows on the floor that it cannot load -- asked again with staying no option (a chooser that stays,
                # P0, ends the mission so). ponytail: once per event, so a split with no room is not retried in place
                if why.startswith('stuck') and not m.carried and redock(m.kb) is not None and events_(team) != stuck_ev:
                    stuck_ev = events_(team)
                    want = choose(snapshot(team, 'HCA', options=('HA+C', 'H+C+A')))
                    if want != 'HCA':
                        continue
                return why, m, split_, ends
            if want == 'HCA':                         # v2 P9 (research/fastsim_v2 planned.Planned.ask, _choose1): a team
                want = ask('HCA')                     # wanted while a box is aboard is made once it is gone, not asked
            #                                           again on the way (before: the next step's ask, no event since,
            #                                           answered 'HCA' and the wish was lost; the v2 bridge's events count
            #                                           a load, so its chooser is asked with a box aboard)
        elif form == 'H+C+A':
            team.stop = False
            until = leaving('H+C+A')
            ends.update(run_explorers(team, [mh, mc, ma], until=until))
            # the three again, or H-A with C on its own: the answer that ended the search apart; the search over, asked
            # with staying no option (v2 P9: options, research/fastsim_v2 planned._choose1; before: asked again, any)
            want = until.got[0] if until.got else choose(snapshot(team, 'H+C+A', options=('HCA', 'HA+C')))
            if want == 'HCA':
                m = regroup3(team, mh, mc, ma)
                if m is None:
                    return 'regroup failed', None, split_, ends
                form = 'HCA'
                continue
            mha = regroup(team, mh, ma)
            if mha is None:
                return 'regroup failed', None, split_, ends
            form, want = 'HA+C', 'HA+C'
        else:                                         # HA+C
            team.stop = False
            until = leaving('HA+C')                   # (v2 P9: to H-C-A or, now, to H + C + A)
            out = run_units(team, mha, mc, until=until)
            ends.update({f'{k} ({len(ends)})': v for k, v in out.items()})
            why = out.get('carrier', '')
            if why == 'told to stop' and until.got == ['H+C+A']:   # v2 P9 (research/fastsim_v2 planned.NEXT, _choose1):
                got = apart(team, mha)                              # H|A with nothing aboard, C apart already; no room
                if got is not None:                                 # or still latched: on as H-A + C, asked again at
                    (mh, ma), form = got, 'H+C+A'                   # the next event
                continue
            if why == 'told to stop' or (not fixed and why.startswith('stuck') and not mha.carried    # (v2 P9: fixed,
                                         and mha.train.now() < mha.limit):                         #  no merge)
                m = merge(team, mha, mc)
                if m is None:
                    return 'merge failed', None, split_, ends
                form, want = 'HCA', 'HCA'
                continue
            return why, mha, split_, ends


def run_m2_2d(w, seed, slide=0.08, limit=3600.0, reach=1.0, radius=0.5, adaptive_gap=True, spread=2.0, floor_rule=True,
              one_per_trip=True, d3=True, lazy=False, three=False, planned=False, known=False, dock_all=False, told_arena=False):
    """One M2 mission in world w (D3; d3=False: the docked train throughout, M1 in the arena), judged on the truth as
    mission2d.run_2d: dict(ok, why, t, delivered, n, far, danger, bumped, split, docks, log). lazy, three, dock_all:
    as run_d3; planned: run_planned with B0's chooser (b0_choose: compose.choose as v2 has it). known: every box (where,
    its tier, its faces) and the tower known from the start, as if named already: nothing to search for, a bound on
    what knowing more could save (not a policy). told_arena: the missions are told the arena (v2 P9 B2: a v2 mission
    input, Mission(arena); the 2D map is the world, the arena centred on its origin)."""
    log = []
    arena = Arena2D(w, np.random.default_rng(seed), slide, reach, log)
    r = w['robots']['head']
    head0 = (r['x'], r['y'], math.radians(r['heading_deg']))
    half = max(w['arena']['size']) / 2 + 0.3          # v2 P9: the map holds the arena (the v2 worlds are up to 9 m a
    team = Team(arena, dict(radius=radius, adaptive_gap=adaptive_gap, reach=reach, limit=limit,   # side for one set;
                            spread=spread, floor_rule=floor_rule, one_per_trip=one_per_trip,     # Mission's default grid
                            grid=Grid(half=half) if half > 4.0 else None,    # is 4 m each way: smaller worlds as before)
                            arena=(0.0, 0.0, 0.0, *w['arena']['size']) if told_arena else None))   # (v2 P9 B2)
    T, n = (w['tower']['x'], w['tower']['y']), len(w['boxes'])

    def delivered():                                  # the boxes delivered, on the truth (the harness's, not the robots')
        robots = {}
        for u in arena.units:
            robots.update(train_poses(u.sim.head, u.members))
        aboard_now = {b[0]['tag'].split(':')[-1] for u in arena.units for b in u.passage.boxes}
        return {tag for tag, p in dict(arena.laid_true).items() if tag not in aboard_now and math.dist(p, T) <= radius
                and not any(aboard(p, q) for q in robots.values())}
    team.done = lambda: len(delivered()) == n        # v2 P9: the trial stops on the truth, as the v2 simulator ends on
    m = team.add(arena.unit(MEMBERS, head0), head0)  # real delivery (before: the robots' count of n laid)
    s = m.scans()
    m.loc.correct(s)
    m.perceive(s)
    if known:
        from mascot_mission.plan import FACE_ERR
        kb = m.kb
        for i, b in enumerate(w['boxes']):
            o = kb.near((b['x'], b['y']), gate=0.10)
            if o is None:
                o = dict(id=kb.next_id, looks=0, source='camera')
                kb.objects.append(o)
                kb.next_id += 1
            o.update(xy=(b['x'], b['y']), kind='box', tier=b['tier'], standing=bool(b.get('upright', True)), looks=1,
                     tag=f'box{i}', face=math.radians(b.get('heading_deg', 0.0)) % (math.pi / 2),
                     face_err=FACE_ERR['skill'], face_skill=True)
        t = w['tower']
        o = kb.near((t['x'], t['y']), gate=0.10) or dict(id=kb.next_id, looks=0, source='camera')
        if o not in kb.objects:
            kb.objects.append(o)
            kb.next_id += 1
        o.update(xy=(t['x'], t['y']), kind='tower', tier=0, standing=True, looks=1, tag='tower')
        m.looked[:] = True                            # (nothing else lies on the floor: the floor rule has nothing to keep)
    if d3:                                            # the docked start: the floor round it is clear (START_CLEAR)
        for i in range(len(MEMBERS)):
            m.swept |= m.loc.grid.disc(compose(m.loc.pose, m.loc.rel[i])[:2], START_CLEAR)
    split_, ends = False, {}
    if d3:
        if planned:
            why, m, split_, ends = run_planned(team, m, b0_choose, b0.estimate)   # (v2 P9: B0 as v2 has it)
        else:
            why, m, split_, ends = run_d3(team, m, lazy, three, dock_all)
    else:
        why = ''
        while not why:
            why = m.step()
    good = delivered()
    hits = {}
    for u in arena.every:
        for _, tags in u.sim.hits:
            for tag in tags:
                hits[tag] = hits.get(tag, 0) + 1
    danger = sorted(t for t in hits if t.startswith(DANGER) or t.startswith('unit:'))
    t_end = max(u.t for u in arena.units)
    docks = [e for e in log if e['what'] == 'DOCK']
    return dict(ok=len(good) == len(w['boxes']) and not danger, why=why, t=round(m.train.now() if m else t_end, 1),
                t_end=round(t_end, 1), delivered=len(good), n=len(w['boxes']),
                far=[round(math.dist(p, T), 3) for _, p in arena.laid_true], danger=danger,
                bumped=sorted(t for t in hits if not (t.startswith(DANGER) or t.startswith('unit:'))),
                split=split_, ends=ends, docks=docks, log=log, team=team, arena=arena)

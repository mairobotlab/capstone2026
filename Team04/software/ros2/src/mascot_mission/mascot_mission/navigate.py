"""Going somewhere: plan, make the first motion (a turn, or at most `max_run` of a run), stand, re-localize, plan again.

The unit only ever moves in run_plan motions and stands still between them, where the localizer corrects its pose
and extends the map; every leg is planned again from the corrected pose on the extended map, so odometry errors and
things seen late do not accumulate. move(kind, value) makes one motion and returns members[0]'s odometry delta in its
own frame of before the motion; scans() returns every member's scan while it stands.

With seen_floor, runs backwards stay on floor known clear (plan.Planner.search). Where that leaves no way but there
is one over floor not yet looked at, the unit first looks at what of it lies behind the goal the way ends at (a skill's
blind back-ups from there: look_behind), else goes that way's first leg if it runs forwards (its camera looks as it
goes), or turns to face where it runs backwards and looks; then it plans again. It never backs into floor its camera
has not seen. Trapped (no way, over floor known clear, to anywhere it could turn), it retraces its last motions: a
last turn at a goal can leave the floor behind it neither looked at nor swept, with no room to turn (seed 216 at reach
1.0 m); a leg can end in a pocket the map, refined on the way, leaves no turn in (seed 192). A skill clears the trail.
"""
import math

import numpy as np

from mascot_mission.localize import compose
from mascot_mission.plan import Planner, leaving, viewing, viewing_align, wrap

BEHIND = 0.5           # m behind a goal's body its blind back-ups may go (LoadBox: two 0.25 m shuffles)
TRANSIT_NEAR = 1.0     # m from the goal pose a run may end and still be a way through (run_cap)
BACK_OUT = 0.35        # m a unit trapped with nothing to retrace may back straight out at a time (back_out)


def back_at(stood, p, apart=3, near=0.05, turn=math.radians(5.0)):
    """True once p (pivot x, y, heading) is within `near` and `turn` of a pose stood at `apart` or more legs before."""
    return any(math.dist(p[:2], q[:2]) < near and abs(wrap(p[2] - q[2])) < turn for q in stood[:len(stood) - apart + 1])


class Navigator:
    def __init__(self, loc, body, move, scans, margin=0.05, max_run=0.6, on_stand=None, seen_floor=None, looks=6,
                 retraces=3):
        """on_stand(scans): called after every re-localization, while the unit stands (perception updates).
        max_run: the longest run between stands (each stand's look also adds to the floor known clear that line-ups
        and back-ups need: runs up to 1.2 m over floor known clear saved no moves in 2D and gave 'no way' 31 -> 55).
        seen_floor(): the floor known clear (plan.Planner.search), asked every leg; None: not used. looks: turns to
        look along a way over unseen floor, per go(). retraces: last motions undone when trapped, per go()."""
        self.loc, self.body, self.move, self.scans = loc, body, move, scans
        self.margin, self.max_run, self.on_stand, self.seen_floor, self.looks = margin, max_run, on_stand, seen_floor, looks
        self.retraces, self.trail = retraces, []
        self.on_leg = None                           # (a trace: each leg's pose, what it did, the plan it had)
        self.may_retrace = None                      # may_retrace(kind, v): None, or False where undoing a motion
                                                     # would meet something that came since (M2: another unit)
        self.motion_ok = None                        # motion_ok(kind, v, start=None): None, or False where a motion
                                                     # planned earlier would meet what moved since (M2: another unit)
        self.chain = True                            # a run right after the turn before it, where safe (run_after)
        self.long_run = None                         # m a run on a way through, all over floor known clear, may go
        self.end = None                              # (the goal pose the last plan ends at)

    def pivot(self):
        return compose(self.loc.pose, (-self.body.head_offset(), 0.0, 0.0))

    def go(self, goal, align=None, objects=(), max_legs=40, update=None):
        """objects: [(x, y, radius)] to keep clear of, or a function returning them (asked again every leg: what the
        camera finds on the way). update: a function returning (goal, align), asked every leg (the target's place as
        the camera sees it better) until the unit stands where it stood 3 or more legs before: the target, seen from
        here and from there, moves the goal round in a loop (MuJoCo seed 110: a lying box, 4 x 40 legs), so from then
        on the goal stays. Returns dict(ok, legs, why, time_s: the planner's estimate of the first plan)."""
        first, looked, behind, retraced, stood, frozen, then = None, 0, 0, 0, [], False, None
        for leg in range(max_legs):
            frozen = frozen or back_at(stood, self.pivot())
            objs = objects() if callable(objects) else objects
            if then is not None:                     # the turn the plan had next, after a run: a run's end is where
                (heading, after), then = then, None  # it was planned (1-2 cm), so the plan holds; the turn checked
                turn, P = self.turn_to(heading, objs)   # on the map as it is now (no search: 0.3-1 s each, more on a
                if turn is not None:                 # Pi), and so the run the plan had after it (run_after)
                    run = None
                    if self.chain and after is not None:
                        floor = self.seen_floor() if self.seen_floor else None
                        P.floor_clr = None if floor is None else P.clearance(P.blocked_now | ~floor)
                        run = self.run_after(P, turn, [('turn', turn), after])
                    self._leg('step (planned)' if run is None else 'step (planned), run on', {}, ('turn', turn))
                    stood.append(self.pivot())
                    self.step('turn', turn, then=run)
                    continue
            if update is not None and not frozen:
                goal, align = update()
            floor = self.seen_floor() if self.seen_floor else None
            P = Planner(self.loc.grid, self.body, self.margin)
            res = P.search(self.pivot(), goal, objs, align, floor)
            if not res['ok'] and floor is not None and behind < self.looks and self.look_behind(P, goal, objs, align, floor):
                behind += 1
                self._leg('look behind', res)
                continue
            if not res['ok'] and floor is not None and looked < self.looks and self.look_along(P, goal, objs, align):
                looked += 1
                self._leg('look along', res)
                continue
            if (not res['ok'] and retraced < self.retraces and self.trail
                    and (not P.can_turn(*(np.array([v]) for v in self.pivot()))[0] or self.trapped(objs, floor))
                    and (self.may_retrace is None or self.may_retrace(*self.trail[-1]))):
                # (no room to turn where it stands either: a pocket the map, refined on the way in, closed round it;
                # it could turn in a spot within it, so not trapped: 2D worlds5cal 110, a lone module between a
                # chair's legs and a wall, 'no way' for 300 s)
                kind, v = self.trail.pop()           # undo it: the body sweeps only what it has just swept
                self._leg('retrace', res, (kind, -v))
                self.step(kind, -v, record=False)
                retraced += 1
                continue
            if not res['ok'] and retraced < self.retraces and not self.trail and self.trapped(objs, floor):
                s = self.back_out(P, floor)          # (a skill cleared the trail)
                if s > 0.0 and (self.motion_ok is None or self.motion_ok('run', -s)):
                    self._leg('back out', res, ('run', -s))
                    self.step('run', -s, record=False)
                    retraced += 1
                    continue
            if not res['ok']:
                self._leg('no way', res)
                return dict(ok=False, legs=leg, why=res['why'], time_s=first)
            first = res['time_s'] if first is None else first
            # turns under 1.5 deg are left out (the planner starts along the lattice heading nearest the unit's own)
            todo = [(k, v) for k, v in res['plans'] if (abs(v) > math.radians(1.5) if k == 'turn' else abs(v) > 0.01)]
            if not todo:
                self._leg('there', res)
                return dict(ok=True, legs=leg, why='', time_s=first)
            kind, v = todo[0]                        # one motion, then plan again from where it really ended: a
            self.end = res['states'][-1]             # turn's pivot slides up to 8 cm and its heading 1-2 deg, and
            if kind == 'run':                        # the run planned before it went by a box 1 cm off (then: the
                cap = self.run_cap(P, self.pivot(), v)                 # heading the plan turns to next, and the run
                if abs(v) <= cap and len(todo) > 1 and todo[1][0] == 'turn':   # after that)
                    then = (float(wrap(self.pivot()[2] + todo[1][1])),
                            todo[2] if len(todo) > 2 and todo[2][0] == 'run' else None)
                v = max(-cap, min(cap, v))
            run = self.run_after(P, v, todo) if self.chain and kind == 'turn' else None
            self._leg('step' if run is None else 'step, run on', res, (kind, v))
            stood.append(self.pivot())
            self.step(kind, v, then=run)
        return dict(ok=False, legs=max_legs, why='too many legs', time_s=first)

    def run_after(self, P, turn, todo):
        """The run the plan makes after this turn, to make right after it with no stand between, or None: only where
        the run, from wherever the turn's pivot may slide to (P.wander), keeps the margin from everything on the map
        and stays on floor known clear as a run backwards does (Planner.search: the camera has not looked along it
        from there), and off the other units (motion_ok). The stand after a turn re-localizes before the run (the
        slide) and looks along it; with neither needed it only costs: a stand, a search and a motion's start and stop."""
        if len(todo) < 2 or todo[1][0] != 'run':
            return None
        x, y, a0 = self.pivot()
        a, w = a0 + turn, P.wander(turn)
        cap = self.run_cap(P, (x, y, a), todo[1][1])
        run = max(-cap, min(cap, todo[1][1]))
        s = np.linspace(0.0, run, max(2, int(abs(run) / 0.01) + 1))
        X, Y = x + s * math.cos(a), y + s * math.sin(a)
        if not (P.room(P.clr, X, Y, a) > P.margin + w).all():
            return None
        if P.floor_clr is not None and not (P.room(P.floor_clr, X, Y, a) > w - 0.01).all():
            return None
        if self.motion_ok is not None and not self.motion_ok('run', run, start=(x, y, a)):
            return None
        return ('run', run)

    def run_cap(self, P, start, v):
        """How far a run of v from pivot `start` may go before a stand: max_run, or long_run on a way through (it ends
        TRANSIT_NEAR or more from the goal pose) all over floor known clear (P.floor_clr): nothing lies there the camera
        could still find, and the stands near the goal still look round for the floor the skills back up over (runs to
        1.2 m everywhere had given 'no way' 31 -> 55). MuJoCo worlds5 1: H-A crossed 3.5 m of floor C had looked at to the
        box C found in 0.6 m legs, ~5 cm/s."""
        if self.long_run is None or P.floor_clr is None or abs(v) <= self.max_run or self.end is None:
            return self.max_run
        d = math.copysign(min(abs(v), self.long_run), v)
        x, y, a = start
        if math.dist((x + d * math.cos(a), y + d * math.sin(a)), self.end[:2]) < TRANSIT_NEAR:
            return self.max_run
        s = np.linspace(0.0, d, max(2, int(abs(d) / 0.01) + 1))
        if (P.room(P.floor_clr, x + s * math.cos(a), y + s * math.sin(a), a) > -0.01).all():
            return self.long_run
        return self.max_run

    def turn_to(self, heading, objs):
        """The turn from where the unit stands to `heading`, if it is clear on the map as it is now (as the planner
        checks a turn: margin and the pivot's slide), and of others that moved since (motion_ok); else None. With the
        planner it checked it on (its blocked_now and clr)."""
        p = self.pivot()
        turn = float(wrap(heading - p[2]))
        P = Planner(self.loc.grid, self.body, self.margin)
        if abs(turn) <= math.radians(1.5):
            return None, P                           # (nothing left of it: plan as usual)
        P.blocked_now = P.blocked(objs, here=p)
        P.clr = P.clearance(P.blocked_now)
        if not P.turn_clear(P.clr, p[0], p[1], p[2], p[2] + turn):
            return None, P
        if self.motion_ok is not None and not self.motion_ok('turn', turn):
            return None, P
        return turn, P

    def _leg(self, what, res, motion=None):
        if self.on_leg:
            self.on_leg(dict(what=what, pivot=[round(float(x), 3) for x in self.pivot()], why=res.get('why', ''),
                             motion=None if motion is None else [motion[0], round(float(motion[1]), 3)],
                             plan=[[k, round(float(v), 3)] for k, v in res.get('plans', [])][:4]))

    def trapped(self, objs, floor):
        """No way, over floor known clear, to anywhere it could turn 45 deg one way or the other: a pocket it can only
        shuffle along its axis in is a trap too (seed 192: 0.21 m of it)."""
        turns = lambda p, X, Y, A: p.can_turn(X, Y, A)
        return not Planner(self.loc.grid, self.body, self.margin).search(self.pivot(), turns, objs, None, floor)['ok']

    def back_out(self, P, floor):
        """Trapped with nothing to retrace (a skill cleared the trail): the longest straight run backwards, up to
        BACK_OUT, keeping `tight` from everything on the map (no deeper in than it stands) and the body itself on floor
        known clear, not the planner's discs, which bulge 2.2 cm past its sides: the way the skill came (2D worlds5cal
        111: Unload's run ended by a wall with a bag beside it the map had not held, no room to turn; the floor known
        clear ended 0.6-3 cm past the body's side, and the planner backed out nowhere for the rest of the mission).
        P: the planner of the last search (its clr). 0: none."""
        x, y, a = self.pivot()
        c, s_ = math.cos(a), math.sin(a)
        r0 = float(P.room(P.clr, np.array([x]), np.array([y]), a)[0])
        least = min(P.tight, r0 - 0.01)
        g, t, w = self.loc.grid, self.body.length / 2, self.body.width / 2
        best = 0.0
        for k in range(1, int(round(BACK_OUT / 0.01)) + 1):
            px, py = x - k * 0.01 * c, y - k * 0.01 * s_
            if not P.room(P.clr, np.array([px]), np.array([py]), a)[0] > least:
                break
            if k % 5:                                # (the body's cells every 5 cm: as Mission.cover marks them)
                continue
            if floor is not None:
                r = math.hypot(t, w)
                i0, j0 = np.maximum(g.index((px - r, py - r)), 0)
                i1, j1 = np.minimum(g.index((px + r, py + r)) + 1, g.n)
                I, J = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
                dx, dy = g.origin[0] + (I + 0.5) * g.res - px, g.origin[1] + (J + 0.5) * g.res - py
                if not floor[I, J][(np.abs(c * dx + s_ * dy) <= t) & (np.abs(-s_ * dx + c * dy) <= w)].all():
                    break
            best = k * 0.01
        return best

    def step(self, kind, v, record=True, then=None):
        """One motion (and `then`, a second one right after it: run_after), a stand, re-localization, perception.
        record: kept to be retraced (the last 8)."""
        if record:
            self.trail = (self.trail + [(kind, v)] + ([then] if then else []))[-8:]
        self.loc.moved(self.move(kind, v, then=[then] if then else []))   # (one train plan: no stop between them)
        scans = self.scans()
        self.loc.correct(scans, 'turn' if kind == 'turn' else 'run')
        if self.on_stand:
            self.on_stand(scans)

    def look_behind(self, P, goal, objs, align, floor):
        """There is a way but for floor not yet looked at, and the goal it ends at may back up blind over some (the
        BEHIND m behind its body: a skill's back-ups; the rear lidar misses a lying box): go a leg towards looking at
        that floor (a viewing goal on its middle), so the goal may hold once it is seen (2D seed 12: a box between a
        wall and a table, the floor behind its only way in not looked at; 36 'no way'). False: no such goal, nothing
        of it unseen that a look could clear, or already where it looks from."""
        free = Planner(self.loc.grid, self.body, self.margin).search(self.pivot(), goal, objs, align)
        if not free['ok']:
            return False
        x, y, a = free['states'][-1]
        g, t, w = self.loc.grid, self.body.length / 2, self.body.width / 2 + 0.03
        d, v = np.meshgrid(np.arange(0.0, BEHIND + 1e-9, g.res), np.arange(-w, w + 1e-9, g.res), indexing='ij')
        ij = g.index(np.stack([x - (t + d) * math.cos(a) - v * math.sin(a), y - (t + d) * math.sin(a) + v * math.cos(a)], -1).reshape(-1, 2))
        ij = ij[g.inside(ij)]
        unseen = ij[~floor[ij[:, 0], ij[:, 1]] & ~P.blocked_now[ij[:, 0], ij[:, 1]]]   # (a thing there: no look clears it)
        if not len(unseen):
            return False
        target = tuple(g.origin + (unseen.mean(0) + 0.5) * g.res)
        view = Planner(self.loc.grid, self.body, self.margin).search(self.pivot(), leaving(viewing(target)), objs,
                                                                   viewing_align([target], self.body), floor)
        plans = [(k, v) for k, v in view['plans'] if abs(v) > (math.radians(1.5) if k == 'turn' else 0.01)] if view['ok'] else []
        if not plans:
            return False
        kind, v = plans[0]
        if kind == 'run':
            v = max(-self.max_run, min(self.max_run, v))
        if self.motion_ok is not None and not self.motion_ok(kind, v):
            return False
        self.step(kind, v)
        return True

    def look_along(self, P, goal, objs, align):
        """There is a way over floor not yet looked at: go its first leg if that runs forwards, or turn to face where
        it runs backwards and look. False: no way at all, or already facing it, or no room to turn."""
        start = self.pivot()
        free = Planner(self.loc.grid, self.body, self.margin).search(start, goal, objs, align)
        plans = [(k, v) for k, v in free['plans'] if abs(v) > (math.radians(1.5) if k == 'turn' else 0.01)] if free['ok'] else []
        if not any(k == 'run' for k, _ in plans):
            return False
        heading, turns = start[2], []
        for k, v in plans:                           # the turns before its first run, and which way that run goes
            if k == 'turn':
                heading += v
                turns.append(v)
                continue
            if v > 0:                                # forwards: the camera looks as it goes
                for kind, w in [('turn', t) for t in turns] + [('run', min(v, self.max_run))]:
                    if self.motion_ok is not None and not self.motion_ok(kind, w):   # (planned before the turns:
                        return True                  # another unit may have come since, M2 seed 147: plan again)
                    self.step(kind, w)
                return True
            face = heading + math.pi
            break
        turn = float(wrap(face - start[2]))
        if abs(turn) < math.radians(10.0) or not P.turn_clear(P.clr, start[0], start[1], start[2], start[2] + turn):
            return False
        if self.motion_ok is not None and not self.motion_ok('turn', turn):
            return False
        self.step('turn', turn)
        return True

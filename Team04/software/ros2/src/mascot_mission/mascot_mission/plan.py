"""Paths for a module or a docked train, which moves only in straight runs and turns on the spot (run_plan).

A state is the unit's turn pivot (its middle: CHEST's base_link in a 3-train) on a 5 cm lattice and one of 16
headings. Moves: a straight step along the heading, forwards or backwards (lattice steps (1,0), (2,1), (1,1), ...), or
a turn on the spot to any other heading. The cost is time: runs at the train's speed, turns at its turn rate plus what
each turn costs to start, stop and re-localize. Dijkstra from the start (scipy, in C) gives the time to every state;
the goal is the cheapest state that satisfies the goal test, and the path is cut into plans: turn, run, turn, run...

Safety, conservative by construction:
  - the body is covered by two rows of discs; a state is free when every disc's centre is farther than the disc's
    radius + margin from anything blocked, read off the 2.5 cm map's distance field at the exact (not rounded) point;
    a return's obstacle may sit anywhere in its cell, so half a cell diagonal comes off every distance; a straight
    run may squeeze down to `tight` (dearer), so a unit that finds a gap tighter than it looked can back out;
  - a turn on the spot: the body free at every lattice heading it passes (18-27 deg apart: the corners' arcs bulge
    7 mm past the chords, inside the discs' 2.2 cm), grown by how far the pivot slides in a turn that big (a 3-train's end modules slide
    sideways; CHEST's odometry moved 53-80 mm in 90 deg turns) + margin;
  - blocked = what is known to stand there (Grid.things: near or seen from two places; thin legs: ever_hit), or never
    seen by any lidar,
    or an object the camera found (lidar misses lying boxes and standing tier-1 boxes on up-tilted units).
"""
import math

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

UNLOAD_GAP = 0.090     # tower centre behind the rear end when Unload opens the gates: the rear gate's plate swings 53 mm
                       # behind its axle, 15 mm inside the rear end (38 mm out), and the skill sets its gap_m (from the
                       # tower's side) with its rear lidar and a run, to within about 2 cm
TOWER_HALF = 0.025     # the tower's half width: Unload's gap_m (from its side) = gap - TOWER_HALF
UNLOAD_RUN = 0.806     # how far Unload drives forward, both gates open (3-train: passage 385.5 + longest box 320 + 100 mm):
                       # the rear end ends 0.4 m past the farthest box it left
PASSAGE_OF = {2: 0.2355, 3: 0.3855}      # box length the passage takes between the closed gates (mascot_skills.unload)
UNLOAD_RUN_OF = {2: 0.551, 3: UNLOAD_RUN}   # 2-train: passage 235.5 + longest box 215 + 100 mm
FRONT_GATE_OF = {2: 0.257, 3: 0.407}     # the closed front gate's inner face ahead of the rear end (HEAD's front less 43 mm)
BACKUP = 0.125         # the least Unload backs up from where the mission leaves the train (a load with more slack in the
                       # passage: slack + 2 cm, so every box is pushed against the front gate: mission.Mission.lay)
BEHIND_M = 0.10        # LoadBox backs up only with this more than the run clear behind, by its rear lidar (load.py
                       # behind_m): the planner's room for its back-ups has it too (2D seed 12: a shuffle after the tip,
                       # 0.25 m planned clear, a wall 0.248 m behind by the lidar: BLOCKED)
LIDAR_BEHIND = 0.15    # LoadBox backs off a pushed box to 0.10 m ahead of the standoff, first asking its rear lidar for
                       # that run + behind_m (0.10) clear: up to the standoff's rear end. Where the mission leaves it (at
                       # the standoff or behind it) this much behind must be clear of everything, for the lidar's noise
                       # (2D seed 12: a wall just behind, the back-off refused, BLOCKED with the box pushed over)
BACKOFF = (0.02, 0.43, 0.15)   # LoadBox's back-off after a push (load.py tip): it ends the push with HEAD's base_link
                       # 0.02 m before the box's centre (half the box 0.025 - tip_push_m 0.08 + its front 0.075) and asks the
                       # rear lidar for the run back + behind_m (0.08 + 0.25 + 0.10 m) clear within 0.15 m of its axis
                       # (nearest_behind, Unload's tower_aside_m); refused, the box lies pushed over wherever it fell (2D
                       # world 20 k0: a wall 0.264 m behind across the corridor's corner, the box fell toward a corner
                       # and could not be loaded: the mission stuck)
PUSH_ERR = math.radians(6.0)   # how far the line LoadBox pushes along may turn out off the one planned: where the
                       # train and the box are believed, each 1-3 cm off, at 0.5 m (2D world 20 k0: 5.3 deg; its moves
                       # after the push, planned along the line, backed into a wall along the true one)
LOAD_BACK = 0.30       # LoadBox backs up blind from where the mission leaves it: a 0.25 m shuffle before a sideways
                       # correction, 0.25 m between attempts (mascot_skills.load)
SHUFFLE_T1 = 10.0      # deg: LoadBox shuffles, too, where a first turn over this comes with a run under 0.15 m
SHUFFLE_BACK, SHUFFLES, SHUFFLE_TURNS = 0.25, 2, math.radians(90.0)   # LoadBox lining up near a box backs up blind
                       # first, up to twice, while its turns would add up to over 90 deg (mascot_skills.load line_up;
                       # test_plan checks these against its PARAMS)
STANDOFF = 0.35        # LoadBox lines up with its front this far before the box's near end; it shuffles in any of its
                       # align tries while that end is within STANDOFF + 0.15 m: from where the mission left it, or lined
                       # up, at whatever heading the box made it take (seed 41 in 2D: the second try's shuffle, 0.25 m
                       # behind the lined-up pose, backed into the tower)


def blind_back(ahead):
    """How far LoadBox may back up blind behind where the mission leaves it, the box's near end `ahead` m before its
    front (arrays): two shuffles there if that is within STANDOFF + 0.15 m, else two from the lined-up pose (ahead -
    STANDOFF m further on); LOAD_BACK at least (between attempts). For a lying box (a sideways correction at the
    standoff shuffles); a standing one is lined up with straight from where the train stands (load.entry: the entry on
    the line to it), its turns small, and shuffles only once tipped (fallen_askew)."""
    room = SHUFFLES * SHUFFLE_BACK
    return np.where(ahead <= STANDOFF + 0.15, room, np.maximum(LOAD_BACK, room - (ahead - STANDOFF)))
ASKEW = {1: math.radians(5.0), 2: math.radians(5.0), 3: math.radians(5.0)}   # a pushed box falls up to this far off
                             # the line the train came along (fallen_askew): LoadBox pushes only within FACE_LIMIT of a
                             # face's normal, and a box pushed so falls within 0.5 deg of the push (MuJoCo, 144 pushes;
                             # on a corner 23-38 deg off: it refuses those), its line-up across 12 mm, where the train
                             # stands a few cm off the planned pose; LoadBox then lines up with it as it lies, blind
FACE_LIMIT = math.radians(15.0)   # LoadBox's max_face_deg: a push further off its faces' normal it refuses (REFUSED)
FACE_ERR = dict(seen=math.radians(5.0), skill=math.radians(1.0))   # a standing box's faces as the objects node sees
                             # them (within 0.75 m of the camera) and as LoadBox measured them lined up (0.38 m): about
                             # this far off, twice at most (MuJoCo, the detector: p90 5-10 deg, at most 10; 2 at most)
REFUSE_S = 300.0       # s a line LoadBox may refuse costs: its line-up and a way round to another (2D: 70-150 s), in the
                       # planner's seconds (Body: 0.08 m/s, 0.10 rad/s + 4 s a turn, 2-4x the trains' real time): at
                       # 100 the planner took lines 14-24 deg off the faces it believed, and 74 % of those were refused
                       # (2D carry2: 107 of 512 loads with faces known)
FACE_SAFE = math.radians(2.0)   # lines within FACE_LIMIT less this of the faces believed are pushed; beyond FACE_LIMIT
                       # plus this, refused: 2D carry2, 512 loads: 0-13 deg 1-3 % refused, 13-18 50-70 % (the skill's
                       # own faces, 1 deg), 18-40 all 57 (the objects node's, 5 deg): its band to 25 deg never paid
FACE_FAR = 0.80        # m: faces unseen, LoadBox's start no further than this (camera within the objects node's
                       # face_range_m 0.75): the last look there measures them, the goal turns the line (Navigator)
LINE_ERR = math.radians(3.0)   # how far the line LoadBox comes along may turn out off the one planned (where the train
                             # stands, a few cm off): a box LoadBox refused is aimed at this much nearer a normal for each
                             # refusal (Mission.load, facing aim; 5 deg either side at least) (MuJoCo M2 seed 20: aimed within 14 deg,
                             # refused at 15-16 five times; aiming so at every box: 43 % fewer refusals in 2D, but no
                             # faster, its other ways into tight spots)
BOX_LEN_OF = {1: 0.110, 2: 0.215, 3: 0.320}
BOX_ASIDE = 0.10       # the box being loaded: its half diagonal 35 mm + where it is believed (camera) + a map cell
OVERLAP = 0.03         # a start this far into the conservative body/object discs may still back out (only to more room)
ESCAPE = 0.80          # within this of the start, runs may squeeze down to `tight` (a train's length + what it passes)

STEPS = [(1, 0), (2, 1), (1, 1), (1, 2), (0, 1), (-1, 2), (-1, 1), (-2, 1),
         (-1, 0), (-2, -1), (-1, -1), (-1, -2), (0, -1), (1, -2), (1, -1), (2, -1)]
ANGLE = np.array([math.atan2(dy, dx) for dx, dy in STEPS])
K = len(STEPS)
BATCH = 1 << 15        # states x steps per batched call (batches): its arrays stay a few MB


def batches(steps, shape):
    """The steps (1-D) of a check made at every step, in slices shaped to broadcast against states of `shape` along a
    new first axis: one call per slice rather than per step (a map_coordinates call costs as much as a few hundred
    points), the same values point by point."""
    per = max(1, BATCH // max(1, math.prod(shape)))
    for i in range(0, len(steps), per):
        yield steps[i:i + per].reshape((-1,) + (1,) * len(shape))


class Body:
    """A unit of n docked modules (150 mm pitch, 0.24 m wide) about its turn pivot, x forward."""

    def __init__(self, n, width=0.24, wander=None, v=0.08, w=0.10, turn_s=4.0):
        self.n, self.length, self.width = n, 0.150 * n, width
        k = max(2, int(math.ceil(self.length / (width / 2))))           # two rows of discs, spacing <= half width
        s = self.length / k
        self.disc_x = np.repeat(-self.length / 2 + s / 2 + s * np.arange(k), 2)
        self.disc_y = np.tile([-width / 4, width / 4], k)
        self.disc_r = math.hypot(width / 4, s / 2)                       # 3-train: 2.6 cm past the ends, 2.2 cm aside
        self.wander = {1: 0.02, 2: 0.05}.get(n, 0.08) if wander is None else wander
        self.turn_r = math.hypot(self.length / 2, width / 2) + self.wander
        self.v, self.w, self.turn_s = v, w, turn_s                      # m/s, rad/s (3-train, worst motors: 0.06-0.13), s per turn
        self.passage, self.unload_run = PASSAGE_OF.get(n, 0.0), UNLOAD_RUN_OF.get(n, 0.0)   # (a carrying train: H...A)
        self.front_gate = FRONT_GATE_OF.get(n, 0.0)                     # the closed front gate ahead of the rear end

    def head_offset(self):
        """How far members[0]'s base_link is ahead of the pivot."""
        return self.length / 2 - 0.075


class Planner:
    def __init__(self, grid, body, margin=0.05, res=0.05, tight=0.03):
        """margin: room a goal state and a turn keep; tight: the least room a straight run keeps (dearer below
        margin): a unit that finds a gap tighter than it looked when it drove in can still back out of it."""
        self.grid, self.body, self.margin, self.res, self.tight = grid, body, margin, res, tight
        self.floor_base = None                                        # (search sets it: floor known clear)
        self._aside = {}                                              # (aside's clearances)

    def blocked(self, objects=(), here=None, unseen=True, things=True):
        """Fine-grid cells a body must keep clear of: occupied (unless things=False: only the objects), unseen (unless
        unseen=False: only what is known to be there), or covered by objects [(x, y, radius)]; the cells under the
        unit where it stands (`here`, pivot pose) are free: it is there."""
        g = self.grid
        b = (g.things() if things else np.zeros(g.lo.shape, bool)) | (~g.seen if unseen else False)
        if objects:
            cx, cy = (g.origin[k] + (np.arange(g.n) + 0.5) * g.res for k in (0, 1))
            for x, y, r in objects:                                    # (each over the cells round it only)
                i0, i1 = np.searchsorted(cx, x - r - 1e-9), np.searchsorted(cx, x + r + 1e-9, 'right')
                j0, j1 = np.searchsorted(cy, y - r - 1e-9), np.searchsorted(cy, y + r + 1e-9, 'right')
                b[i0:i1, j0:j1] |= (cx[i0:i1, None] - x) ** 2 + (cy[None, j0:j1] - y) ** 2 <= r * r
        if here is not None:
            c, s = math.cos(here[2]), math.sin(here[2])
            xs = g.origin[0] + (np.arange(g.n) + 0.5) * g.res
            X, Y = np.meshgrid(xs, g.origin[1] + (np.arange(g.n) + 0.5) * g.res, indexing='ij')
            u, v = c * (X - here[0]) + s * (Y - here[1]), -s * (X - here[0]) + c * (Y - here[1])
            under = (np.abs(u) <= self.body.length / 2 + 0.02) & (np.abs(v) <= self.body.width / 2 + 0.02)
            b &= ~(under & ~g.things())
        return b

    def clearance(self, blocked):
        """Distance (m) from each fine cell centre to the nearest blocked point, less half a cell diagonal."""
        g = self.grid
        return ndimage.distance_transform_edt(~blocked) * g.res - g.res * math.sqrt(0.5)

    def lattice(self, bounds, start):
        """The lattice over bounds: 5 cm steps along axes turned by `rot` (the start's heading less the nearest of the
        16 headings), one node exactly on the start: the unit starts on it, heading along it, and runs end where
        planned. Returns node positions X, Y [i, j], rot, and the start's heading and node k0, i0, j0."""
        (x0, y0), (x1, y1) = bounds
        k0 = int(np.argmin(np.abs(wrap(ANGLE - start[2]))))
        rot = float(wrap(start[2] - ANGLE[k0]))
        c, s = math.cos(rot), math.sin(rot)
        cx, cy = np.array([x0, x1, x0, x1]) - start[0], np.array([y0, y0, y1, y1]) - start[1]
        u, v = c * cx + s * cy, -s * cx + c * cy                      # the corners along the turned axes
        iu = np.arange(math.ceil(u.min() / self.res), math.floor(u.max() / self.res) + 1)
        jv = np.arange(math.ceil(v.min() / self.res), math.floor(v.max() / self.res) + 1)
        U, V = np.meshgrid(iu * self.res, jv * self.res, indexing='ij')
        return start[0] + c * U - s * V, start[1] + s * U + c * V, rot, k0, int(np.flatnonzero(iu == 0)[0]), int(np.flatnonzero(jv == 0)[0])

    def wander(self, angle):
        """How far the pivot may slide in a turn of `angle`: the slide builds up as it turns, to its most by 90 deg.
        # ponytail: proportional model; check it against the MuJoCo train trials' turns of 5-90 deg."""
        return self.body.wander * min(1.0, abs(angle) / (math.pi / 2))

    def turn_clear(self, clr, x, y, a0, a1, step=math.radians(1.0)):
        """A turn on the spot from a0 to a1 at (x, y): the body (grown by the pivot's wander) clear at every degree."""
        need = self.body.disc_r + self.wander(a1 - a0) + self.margin
        A = np.linspace(a0, a1, max(2, int(abs(a1 - a0) / step) + 1))
        c, s = (np.array([[f(a)] for a in A]) for f in (math.cos, math.sin))        # every degree in one call
        return not (self.sample(clr, x + self.body.disc_x * c - self.body.disc_y * s, y + self.body.disc_x * s + self.body.disc_y * c) <= need).any()

    def sample(self, clr, X, Y):
        """clearance at exact map points (bilinear); 0 off the grid: ndimage.map_coordinates' order 1, mode
        'constant', to 1e-15, gathered from the flat array (the planner's most called step: 1.7x faster)."""
        g = self.grid
        n0, n1 = clr.shape
        u = (np.asarray(X, float) - g.origin[0]) / g.res - 0.5
        v = (np.asarray(Y, float) - g.origin[1]) / g.res - 0.5
        u, v = np.broadcast_arrays(u, v)
        inside = (u >= 0) & (u <= n0 - 1) & (v >= 0) & (v <= n1 - 1)
        u, v = np.clip(u, 0, n0 - 1), np.clip(v, 0, n1 - 1)
        i, j = np.minimum(u.astype(np.intp), n0 - 2), np.minimum(v.astype(np.intp), n1 - 2)
        fu, fv = u - i, v - j
        f, k = clr.ravel(), i * n1 + j
        a, b, c, d = f[k], f[k + n1], f[k + 1], f[k + n1 + 1]
        return np.where(inside, (a + (b - a) * fu) * (1 - fv) + (c + (d - c) * fu) * fv, 0.0)

    def room(self, clr, X, Y, a, discs=slice(None)):
        """How far the body at pivot (X, Y) heading a (arrays) keeps from anything blocked: the least disc clearance
        less the disc radius (m; < 0: overlapping). discs: which of the body's discs (default all)."""
        c, s = np.cos(a), np.sin(a)
        dx, dy = (d[discs].reshape((-1,) + (1,) * max(np.ndim(X), np.ndim(Y), np.ndim(a))) for d in (self.body.disc_x, self.body.disc_y))
        # every disc in one call (a call costs as much as a few hundred points): the same values, point by point
        return (self.sample(clr, X + dx * c - dy * s, Y + dx * s + dy * c) - self.body.disc_r).min(axis=0)

    def free_states(self, clr, X, Y, rot=0.0, below=-np.inf):
        """room[k, i, j]: how far the body at pivot (X, Y)[i, j] heading ANGLE[k] + rot keeps from anything blocked
        (free: > margin); turn[i, j]: it may turn all the way round there (the whole circle, the most slide). Where
        its first disc already leaves `below` or less, room is that (no more than it: a test that asks for `below` or
        more fails there all the same) and the other discs are left out: about half the states (unseen space)."""
        room = np.stack([self.room(clr, X, Y, a + rot, discs=slice(0, 1)) for a in ANGLE])     # (one heading: a number)
        for k, a in enumerate(ANGLE):
            at = room[k] > below
            room[k][at] = np.minimum(room[k][at], self.room(clr, X[at], Y[at], a + rot, discs=slice(1, None)))
        turn = self.sample(clr, X, Y) > self.body.turn_r + self.margin
        return room, turn

    def bounds(self, pad=0.3):
        """The part of the map any lidar has seen, padded: nothing outside it can be reached."""
        g = self.grid
        ii, jj = np.nonzero(g.seen)
        lo = g.origin + np.array([ii.min(), jj.min()]) * g.res - pad
        hi = g.origin + np.array([ii.max() + 1, jj.max() + 1]) * g.res + pad
        return tuple(np.maximum(lo, g.origin)), tuple(np.minimum(hi, g.origin + g.n * g.res))

    def search(self, start, goal, objects=(), align=None, seen_floor=None):
        """Cheapest path from start (pivot x, y, heading) to any state where goal(planner, X, Y, A) is true (arrays of
        pivot x, y, heading angle; the planner's clearance `clr` and `blocked` are set). align(x, y, a) -> the exact
        heading to end on at the goal (a last turn, if the unit may turn there). seen_floor: fine-grid cells known to
        hold nothing the lidar misses (a standing tier-1 box under an up-tilted scan cone, a lying box): the camera
        looked there or the body has been there; runs backwards then stay on it. Forwards the camera looks 1.5 m
        ahead at every stand and a leg runs 0.6 m at most (Navigator); turns sweep little beyond the body. Returns
        dict(ok, time_s, plans [('turn', rad) | ('run', m)], states [(x, y, heading)], why)."""
        self.blocked_now = blocked = self.blocked(objects, here=start)
        self.known_now = self.blocked(objects, here=start, unseen=False)   # what is known to be there (skills' motions)
        self.hidden_now = self.blocked(objects, here=start, unseen=False, things=False)   # what the lidar may miss:
        # the camera's objects (a skill's back-up asks its rear lidar first: what that sees stops it, safely)
        self.clr = clr = self.clearance(blocked)
        self.floor_base = None if seen_floor is None else blocked | ~seen_floor       # runs keep off unseen floor too
        self.retry_base = None if seen_floor is None else self.hidden_now | (~seen_floor & ~self.grid.things())
        self.floor_clr = None if seen_floor is None else self.clearance(self.floor_base)
        (x0, y0), (x1, y1) = self.bounds()                            # (with the start in it, whatever was seen)
        X, Y, rot, k0, i0, j0 = self.lattice(((min(x0, start[0] - 0.3), min(y0, start[1] - 0.3)),
                                              (max(x1, start[0] + 0.3), max(y1, start[1] + 0.3))), start)
        nx, ny = X.shape
        idx = lambda k, i, j: (k * nx + i) * ny + j
        src = idx(k0, i0, j0)
        r_start = self.room(clr, X[i0:i0 + 1, j0], Y[i0:i0 + 1, j0], ANGLE[k0] + rot)[0]   # (room[k0, i0, j0])
        if not r_start > -OVERLAP:
            return dict(ok=False, why='the start overlaps something (or unseen space)')
        goals = []                                                     # a goal test: bool, or seconds to add (inf: no)
        for a in ANGLE:
            gk = np.asarray(goal(self, X, Y, np.full_like(X, a + rot)))
            goals.append(np.where(gk, 0.0, np.inf) if gk.dtype == bool else gk.copy())
        if not any(np.isfinite(e).any() for e in goals):               # none at all (a search for its maps): no graph
            return dict(ok=False, why='no free goal state')
        near = (X - start[0]) ** 2 + (Y - start[1]) ** 2 <= ESCAPE ** 2      # a start closer than margin (a gap tighter
        floor = (min(r_start - 0.01, self.tight) if r_start < self.margin    # than it looked): runs near it keep this,
                 else min(self.margin, r_start - 0.01))                       # never deeper in (1 cm: the discs' ripple
                                                                          # along the axis, which a start just above
                                                                          # margin has too: seed 192 stood at 5.8 cm by a
                                                                          # table's leg, the next step 5.0, the last 5.0)
        room, turn = self.free_states(clr, X, Y, rot, below=min(-OVERLAP, floor))   # (every test below asks for more)
        if seen_floor is not None:                                    # room over floor known clear, where a run may
            onfloor = np.full(room.shape, -np.inf)                    # end (more than least; elsewhere the step fails
            for k, a in enumerate(ANGLE):                             # anyway) and at the start (floor < r_start)
                at = room[k] > min(floor, self.margin)
                onfloor[k][at] = self.room(self.floor_clr, X[at], Y[at], a + rot)
            deeper = min(onfloor[k0, i0, j0], 0.0) - 0.01             # a start off it may still leave (not deeper)
        free = room > self.margin
        c, s = math.cos(rot), math.sin(rot)
        rows, cols, cost = [], [], []
        N, Xf, Yf, nearf = nx * ny, X.ravel(), Y.ravel(), near.ravel()   # (states by flat index: idx(k, i, j) = k N + f)
        for k, (dx, dy) in enumerate(STEPS):
            L = self.res * math.hypot(dx, dy) / self.body.v
            out, runs = room[k] > -OVERLAP, []
            for sgn in (1, -1):                                        # forwards and backwards
                inner = slice(max(0, -sgn * dx), max(0, nx - max(0, sgn * dx))), slice(max(0, -sgn * dy), max(0, ny - max(0, sgn * dy)))
                ok = np.zeros((nx, ny), bool)                          # (where it ends on the lattice)
                ok[inner] = out[inner]
                f = np.flatnonzero(ok)                                 # from f to f2
                f2 = f + sgn * (dx * ny + dy)
                r1 = room[k].ravel()[f2]
                least = np.where(nearf[f2], floor, self.margin)
                # into a free state; only when it starts closer than margin (a gap tighter than it looked, the
                # conservative discs of an object it passed) down to `tight` near the start, never deeper in than it
                # started (along its own axis: sliding past what is beside it, or away from it). Passing things
                # needs the margin: squeezing by a box whose place the camera had 3.7 cm off touched it.
                step_ok = r1 > least
                if seen_floor is not None and sgn < 0:                # backwards: blind but for the lidar
                    step_ok &= onfloor[k].ravel()[f2] > deeper
                if abs(dx) + abs(dy) > 1:                              # a longer step: its middle too (where the
                    at = np.flatnonzero(step_ok)                       # step is still ok: elsewhere it fails anyway)
                    mx = Xf[f[at]] + sgn * (dx * c - dy * s) * self.res / 2
                    my = Yf[f[at]] + sgn * (dx * s + dy * c) * self.res / 2
                    rm = self.room(clr, mx, my, ANGLE[k] + rot)
                    keep = rm >= np.minimum(r1[at], least[at]) - 1e-9
                    if seen_floor is not None and sgn < 0:
                        keep[keep] = self.room(self.floor_clr, mx[keep], my[keep], ANGLE[k] + rot) > deeper
                    step_ok[at] = keep
                squeeze = 1.0 + 4.0 * np.clip((self.margin - r1[step_ok]) / self.margin, 0.0, 1.0)   # dearer below margin
                runs.append((k * N + f[step_ok], k * N + f2[step_ok],
                             L * (1.0 if sgn > 0 else 1.2) * squeeze))  # backing up a little dearer, squeezing much
            # a turn: the body at every heading it passes (18-27 deg apart), grown by the pivot's slide for a turn that
            # big: the least room on its way round (the shorter way), more than that (only where heading k has more
            # than any turn asks: on every way)
            on = np.flatnonzero(room[k] > min(self.margin, floor))
            rk, on_way = room.reshape(K, -1)[:, on], {}
            for way, n in ((1, K // 2), (-1, K - K // 2 - 1)):
                m = rk[k]
                for j in range(1, n + 1):
                    m = on_way[(k + way * j) % K] = np.minimum(m, rk[(k + way * j) % K])
            for k2 in range(K):                                        # each state's edges by where they go (turns
                if k2 == k:                                            # to lower headings, runs, higher): csr_matrix
                    for e in (runs if dx * ny + dy < 0 else runs[::-1]):   # need not sort them (the same graph)
                        rows.append(e[0]), cols.append(e[1]), cost.append(e[2])
                    continue
                dth = abs((ANGLE[k2] - ANGLE[k] + math.pi) % (2 * math.pi) - math.pi)
                ok = on_way[k2] > self.margin + self.wander(dth)
                if floor < self.tight:                                 # a start closer than tight: small turns near
                    ok |= nearf[on] & (on_way[k2] > floor + self.wander(dth)) & (dth < 0.5)
                f = on[ok]                                             # it, never deeper in (with the slide)
                rows.append(k * N + f), cols.append(k2 * N + f)
                cost.append(np.full(len(f), self.body.turn_s + dth / self.body.w))
        n = K * nx * ny
        G = csr_matrix((np.concatenate(cost), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n))
        dist, pred = dijkstra(G, indices=src, return_predecessors=True)
        extra = np.stack([np.where(free[k], e, np.inf) for k, e in enumerate(goals)]).ravel()
        d = dist + extra
        best = int(np.argmin(d))
        if not np.isfinite(d[best]):
            return dict(ok=False, why='no goal state reachable' if np.isfinite(extra).any() else 'no free goal state')
        path = [best]
        while path[-1] != src:
            path.append(int(pred[path[-1]]))
        path.reverse()
        states = [(float(X[(p // ny) % nx, p % ny]), float(Y[(p // ny) % nx, p % ny]), float(wrap(ANGLE[p // (nx * ny)] + rot))) for p in path]
        states[0] = tuple(start)                                      # (the node is the start: no rounding)
        if align is not None:                                         # end facing exactly, where turning is safe
            x, y, a = states[-1]
            a2 = align(x, y, a)
            if self.turn_clear(clr, x, y, a, a + wrap(a2 - a)):
                states.append((x, y, a2))
        return dict(ok=True, time_s=float(d[best]), states=states, plans=plans_of(start, states))

    def can_turn(self, x, y, a, by=math.radians(45.0)):
        """True where the body at pivot (x, y) heading a (arrays) may turn by `by` one way or the other: free at every
        15 deg on the way, grown by the slide of a turn that big (the planner goes on from there, a turn at a time)."""
        need = self.margin + self.wander(by)
        steps = np.linspace(0.0, by, int(math.ceil(by / math.radians(15.0))) + 1)
        out = np.zeros(np.broadcast(x, y, a).shape, bool)
        for sgn in (1.0, -1.0):
            ok = np.ones(out.shape, bool)
            for d in batches(sgn * steps, out.shape):
                ok &= (self.room(self.clr, x, y, a + d) > need).all(axis=0)
            out |= ok
        return out

    def aside(self, base, ignore):
        """clearance(base less the mapped thing at `ignore` = (x, y, radius)), kept: the goal tests ask for the same
        few hundreds of times in one search (each a distance transform), and the map stands still while it searches."""
        key = (id(base), tuple(map(float, ignore)))
        if key not in self._aside or self._aside[key][0] is not base:
            self._aside[key] = (base, self.clearance(base & ~self.grid.blob(ignore[:2], ignore[2])))
        return self._aside[key][1]

    def body_clear(self, x, y, a, s0, s1, ignore, need=0.02, base=None):
        """True where the body at pivot (x, y) heading a (arrays) keeps more than `need` from anything blocked when
        run along its axis from s0 to s1 (m, arrays), the object `ignore` = (x, y, radius) aside. A skill's own motions
        (LoadBox's drive over the box, Unload's back-up and run) are slow and watched by the skill's own sensors: a
        small margin, and only what is known to be there counts (behind a standing box is the lidar's shadow until the
        skill has tipped it; the skill looks before it drives on)."""
        base = self.known_now if base is None else base               # what counts (default: known to be there)
        clr = self.aside(base, ignore)
        s0, s1 = np.broadcast_to(s0, np.shape(x)), np.broadcast_to(s1, np.shape(x))
        ok = np.ones(np.shape(x), bool)
        for f in batches(np.linspace(0.0, 1.0, int(np.ceil(np.max(np.abs(s1 - s0), initial=0.0) / 0.03)) + 2), np.shape(x)):
            s = s0 + f * (s1 - s0)
            ok &= (self.room(clr, x + s * np.cos(a), y + s * np.sin(a), a) > need).all(axis=0)
        return ok

    def clear_along(self, x, y, a, s0, s1, need, ignore=None):
        """True where every point from s0 to s1 (m) ahead of (x, y) along heading a is farther than `need` from anything
        known to be there, the object `ignore` = (x, y, radius) aside (the box being loaded, the tower)."""
        clr = self.clearance(self.known_now) if ignore is None else self.aside(self.known_now, ignore)
        ok = np.ones(np.shape(x), bool)
        for s in batches(np.arange(s0, s1 + 1e-9, 0.025), np.shape(x)):
            ok &= (self.sample(clr, x + s * np.cos(a), y + s * np.sin(a)) > need).all(axis=0)
        return ok


def body_discs(x, y, a, length, width, grow, step=0.04):
    """Discs (x, y, r) that cover a body (pivot x, y, heading a; length x width) grown by `grow`: centres on a grid
    at most `step` apart over it, each reaching the grid's half diagonal + grow."""
    nu, nv = int(math.ceil(length / step)) + 1, int(math.ceil(width / step)) + 1
    r = math.hypot(length / (nu - 1) / 2, width / (nv - 1) / 2) + grow
    c, s = math.cos(a), math.sin(a)
    return [(x + u * c - v * s, y + u * s + v * c, r) for u in np.linspace(-length / 2, length / 2, nu)
            for v in np.linspace(-width / 2, width / 2, nv)]


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def axis_toward(axis, a):
    """The direction along a box's axis (0..pi, either end) nearer heading a: the way to drive onto it."""
    return np.where(np.abs(wrap(a - axis)) <= math.pi / 2, axis, axis + math.pi)


def facing(target, length, near=0.45, far=0.85, bearing_deg=12.0, axis=None, avoid=(), apart_deg=60.0, tip_only=False,
           face=None, aim=0.0):
    """Goal for LoadBox (the skill's precondition: the train faces the box within about 1 m): members[0]'s base_link
    faces target from near..far away within bearing_deg; there is room beyond the box for it to fall over (a standing
    box tips away from the train: its length + 5 cm), and for the train to drive on over it until the box is inside.
    The skill (mascot_skills.load) lines up standoff_m (0.35 m) before the box's near end, turning about the train's
    middle, pushes a standing box over, and drives over it (its near end + length + 0.12 m); it backs up blind by up
    to LOAD_BACK (a shuffle before a sideways correction, between attempts): room behind, over floor known clear.
    axis: a lying box's axis (0..pi): it only goes in lying along the 80 mm passage (in the funnel test 32-39 of 48
    went in, twisted 0-60 deg), so the train comes along its axis, from either end: HEAD on the axis line within 5 cm,
    heading within 14 deg of it (the planner's 16 headings lie up to 26.6 deg apart: 10 deg left 15 % of axes with
    none; the last turn, facing_align, lines it up), near..far from the box's near end; the skill corrects the rest.
    avoid: bearings (from target) LoadBox saw nothing from (a face in shade); HEAD comes from apart_deg away.
    tip_only: a standing box LoadBox only tips over (its tip_only goal): no room for its line-up with the box fallen
    askew (fallen_askew), the caller comes to it lying afterwards. face: a standing box's faces seen (their normal,
    0..pi/2): LoadBox pushes along the line it comes on only within FACE_LIMIT of a face's normal; a line within
    FACE_LIMIT - FACE_SAFE - aim costs nothing more (aim: a box refused, LINE_ERR for each), one that may be refused
    (up to FACE_LIMIT) REFUSE_S, one over FACE_LIMIT is no goal (faces unseen: any line, it learns them lined up; the
    caller comes within FACE_FAR so that they are seen first): MuJoCo, the faces the objects node saw were 0-5 deg
    nearer a normal than LoadBox then measured them, and lines planned 15-17 deg off them were refused 8 of 8 times
    (the planner took them, at REFUSE_S, over longer ways to better lines; 2D worlds5 9 with faces LoadBox measured:
    four refusals 15.4-16.6 deg off from the one spot)."""
    if axis is not None:
        return facing_lying(target, length, axis, near, far, avoid=avoid, apart_deg=apart_deg)

    def test(p, X, Y, A):
        h = p.body.head_offset()
        hx, hy = X + h * np.cos(A), Y + h * np.sin(A)
        dx, dy = target[0] - hx, target[1] - hy
        d = np.hypot(dx, dy)
        d_aligned = np.hypot(target[0] - X, target[1] - Y) - h            # turned to face it, the pivot staying put
        a_aligned = np.arctan2(target[1] - Y, target[0] - X)
        ok = ((d >= near) & (d <= far) & (d_aligned >= near) & (d_aligned <= far)
              & (np.abs(wrap(np.arctan2(dy, dx) - A)) <= math.radians(bearing_deg)))
        for b in avoid:
            ok &= np.abs(wrap(np.arctan2(-dy, -dx) - b)) >= math.radians(apart_deg)
        if ok.any():                                                      # room to fall, either way it may face
            ok[ok] = p.clear_along(np.full(2 * ok.sum(), target[0]), np.full(2 * ok.sum(), target[1]),
                                   np.concatenate([A[ok], a_aligned[ok]]), 0.05, length + 0.05, 0.04,
                                   ignore=(target[0], target[1], BOX_ASIDE)).reshape(2, -1).all(0)
        if ok.any():                                                      # the drive over it, from the aligned pose,
            ok[ok] = p.body_clear(X[ok], Y[ok], a_aligned[ok], -LIDAR_BEHIND, d_aligned[ok] + length + 0.05,   # and
                                  ignore=(target[0], target[1], BOX_ASIDE))   # what its back-off after the push asks the
        if ok.any():                                                      # rear lidar; a retry's back-up (standing, it
            ok[ok] = p.body_clear(X[ok], Y[ok], a_aligned[ok], -LOAD_BACK, 0.0, ignore=(target[0], target[1], BOX_ASIDE),
                                  base=p.hidden_now)                      # lines up straight from where it is: no shuffle
            ok[ok] = seen_behind(p, X[ok], Y[ok], a_aligned[ok], LOAD_BACK, base=p.retry_base)   # before the tip):
            # nothing the rear lidar misses, the floor known clear where it saw nothing (walls, legs: the lidar stops
            # the back-up and the next try starts where it stands; 2D seed 12, 216: a box between walls and furniture)
        if ok.any():                                                      # the back-off after the push (BACKOFF),
            b = a_aligned[ok] + np.array([[-PUSH_ERR], [0.0], [PUSH_ERR]])  # along lines a little off (the skill lines
            end, run, aside = BACKOFF                                     # up from where it is)
            r = end + p.body.length - 0.075                               # (the rear end, the push ended)
            ok[ok] = p.clear_along((target[0] - r * np.cos(b)).ravel(), (target[1] - r * np.sin(b)).ravel(),
                                   (b + np.pi).ravel(), 0.0, run, aside).reshape(3, -1).all(0)
        if ok.any() and not tip_only:                                     # it falls askew and the skill lines up
            ok[ok] = fallen_askew(p, target, length, a_aligned[ok], at=(X[ok], Y[ok]))   # with it where it lies (tier by length)
        cost = np.where(ok, 0.0, np.inf)
        if face is not None:                                              # a line LoadBox may refuse: dearer
            off = np.abs(wrap(4 * (a_aligned - face))) / 4
            free = max(FACE_LIMIT - FACE_SAFE - aim, math.radians(5.0))
            cost += np.where(off <= free, 0.0, np.where(off <= FACE_LIMIT, REFUSE_S, np.inf))
        if tip_only:                                                      # tipped over, the mission comes to it
            fine = np.isfinite(cost)                                      # lying, from where it falls: where it
            cost[fine] += TIP_UNREACHED * (3 - lying_reach(p, target, length, a_aligned[fine]))   # may fall out of
        return cost if face is not None or tip_only else ok               # reach, dearer (2D seed 12: by a wall)
    return test


TIP_UNREACHED = 40.0   # s a tip_only start costs more for each of three falls (along the push, ASKEW off either way)
                       # after which the box cannot be loaded lying: a pose where all three can, if there is one


def lying_reach(p, target, length, a, near=0.45, far=0.85):
    """For a standing box at target tipped over along heading a (arrays): of three ways it falls (along the push, ASKEW
    off it either way; its near end where its far face stood, as mission2d tip has it), how many leave it loadable
    lying: a state on its axis with HEAD midway between near and far from one of its ends, free, passes facing_lying
    there (the drive over it clear, the skill's blind back-ups over floor known clear)."""
    tier = min(ASKEW, key=lambda k: abs(BOX_LEN_OF[k] - length))
    d = (near + far) / 2 + length / 2 + p.body.head_offset()           # the pivot from the box's centre
    n = np.zeros(np.shape(a), int)
    for i in range(len(a)):                                            # (one goal each: the box's place differs)
        for s in (0.0, -1.0, 1.0):
            f = float(a[i]) + s * ASKEW[tier]
            c = (target[0] + (0.025 + length / 2) * math.cos(f), target[1] + (0.025 + length / 2) * math.sin(f))
            for g in (f, f + math.pi):                                 # from its near end, or its far end
                X, Y = np.array([c[0] - d * math.cos(g)]), np.array([c[1] - d * math.sin(g)])
                if p.room(p.clr, X, Y, g)[0] > p.margin and facing_lying(c, length, f % math.pi, near, far)(p, X, Y, np.array([g])).all():
                    n[i] += 1
                    break
    return n


def seen_behind(p, x, y, a, back, spare=None, base=None, covered=None):
    """True where the floor a skill backs up over blind (the rear lidar misses a lying box) is known clear: from the
    rear end of the body at pivot (x, y) heading a (arrays) `back` m (array or number) further back, the body's width
    and 3 cm aside, every 2.5 cm by 5 cm, on floor the camera looked at or the train covered and nothing mapped
    (Planner.floor_base, or base: Planner.retry_base); spare: (x, y, r) where anything goes (the tower it backs up
    to). The floor under the body itself it covers when it gets there; covered: (x, y, a) arrays as x, a pose the body
    stands at before (the goal LoadBox starts from), whose floor it covers too (Mission.cover). No floor rule: all True."""
    ok = np.ones(np.shape(x), bool)
    fb = p.floor_base if base is None else base
    if fb is None:
        return ok
    g, t = p.grid, p.body.length / 2
    back = np.broadcast_to(back, np.shape(x))
    c, s = np.cos(a), np.sin(a)
    v = np.arange(-p.body.width / 2 - 0.03, p.body.width / 2 + 0.0301, 0.05).reshape((-1,) + (1,) * np.ndim(x))
    for d in batches(np.arange(0.0, np.max(back, initial=0.0) + 1e-9, 0.025), v.shape[:1] + np.shape(x)):
        use = d <= back + 1e-9                                        # (every point of a slice at once)
        px, py = x - (t + d) * c - v * s, y - (t + d) * s + v * c
        ij = g.index(np.stack([px, py], -1))
        inside = g.inside(ij)
        free = np.zeros(np.shape(px), bool)
        free[inside] = ~fb[ij[inside, 0], ij[inside, 1]]
        if spare is not None:
            free |= np.hypot(px - spare[0], py - spare[1]) < spare[2]
        if covered is not None:
            cx, cy, ca = covered
            u, w = (px - cx) * np.cos(ca) + (py - cy) * np.sin(ca), (py - cy) * np.cos(ca) - (px - cx) * np.sin(ca)
            free |= (np.abs(u) <= t) & (np.abs(w) <= p.body.width / 2)
        ok &= (free | ~use).all(axis=(0, 1))
    return ok


def fallen_askew(p, target, length, a, at=None):
    """Room for LoadBox after it pushed the standing box at target over along heading a (arrays) and the box fell as
    far off the push as it may either way (ASKEW): the skill's own moves to line up with it (mascot_skills.load
    plan_to: a turn, a run, a turn about the train's middle, from where the push left HEAD's base_link, 0.35 m before
    the box's centre (tip_back_m + FRONT_X + half the box), to 0.40 m before it along the box (standoff_m + FRONT_X
    - half the box); the box being near (0.30 m ahead), first up to SHUFFLES blind back-ups of SHUFFLE_BACK over
    floor known clear, re-planned after each, while the turns add up to over SHUFFLE_TURNS or a turn over SHUFFLE_T1 comes
    with a run under 0.15 m), each turn free at every 15 deg with its slide, the run and the box's fall clear, and
    the drive over it and the back-ups from there. at: the goal's pivots (x, y), arrays as a, lined up along a: the
    shuffles back up over the floor the train stood on there (2D worlds5cal 113: a box by a corner, its one line left
    over a single cell not looked at under that pose, 100 'no way' until the time ran out)."""
    h, tx, ty, aside = p.body.head_offset(), target[0], target[1], (target[0], target[1], BOX_ASIDE)
    tier = min(ASKEW, key=lambda k: abs(BOX_LEN_OF[k] - length))
    # every askew angle at once, [askew, state]: each check's verdict on a state is the state's own, so one call does
    # them all (but the run's body_clear samples by the longest run in its call: one call per sample count)
    f = a + np.linspace(-ASKEW[tier], ASKEW[tier], 9)[:, None]      # anywhere between (seed 41 in 2D: 10 deg askew,
                                                                    # its way back passed between the two extremes')
    x0, y0 = tx - (0.35 + h) * np.cos(a), ty - (0.35 + h) * np.sin(a)          # its middle after the push
    x1, y1 = tx - (0.40 + h) * np.cos(f), ty - (0.40 + h) * np.sin(f)          # and lined up with the box
    sx, sy = [x0], [y0]                                                        # where the k-th shuffle starts (the
    for _ in range(SHUFFLES - 1):                                              # same for every angle)
        sx.append(sx[-1] - SHUFFLE_BACK * np.cos(a))
        sy.append(sy[-1] - SHUFFLE_BACK * np.sin(a))
    sx, sy, sa = np.stack(sx), np.stack(sy), np.broadcast_to(a, (SHUFFLES, len(a)))
    flat = lambda check, *args, **kw: (check(*(np.ravel(v) if np.ndim(v) > 1 else v for v in args), **kw)
                                       .reshape(-1, len(a)))        # (1-D arrays in, as from its other callers)
    shuffle_ok = np.ones(sx.shape, bool)
    cov = None if at is None else tuple(np.ravel(np.broadcast_to(v, sx.shape)) for v in (at[0], at[1], a))
    for d in (-PUSH_ERR, 0.0, PUSH_ERR):                           # (and what the rear lidar asks) along the line
        c, s_ = np.cos(d), np.sin(d)                                # pushed, PUSH_ERR off the planned either way:
        rx, ry = tx + (sx - tx) * c - (sy - ty) * s_, ty + (sx - tx) * s_ + (sy - ty) * c   # (turned about the box)
        shuffle_ok &= (flat(p.body_clear, rx, ry, sa + d, -SHUFFLE_BACK - BEHIND_M, 0.0, ignore=aside)
                       & flat(seen_behind, p, rx, ry, sa + d, SHUFFLE_BACK, covered=cov))
    ok = np.ones(np.shape(a), bool)
    x0, y0, back = np.broadcast_to(x0, f.shape), np.broadcast_to(y0, f.shape), np.ones(f.shape, bool)
    for k in range(SHUFFLES):                                                   # the shuffles first
        t1, run = pivot_plan(x0, y0, a, x1, y1)
        back &= ((np.abs(t1) + np.abs(wrap(f - a - t1)) > SHUFFLE_TURNS)
                 | ((np.abs(t1) > math.radians(SHUFFLE_T1)) & (np.abs(run) < 0.15)))
        ok &= ~back.any(0) | shuffle_ok[k]
        x0, y0 = np.where(back, x0 - SHUFFLE_BACK * np.cos(a), x0), np.where(back, y0 - SHUFFLE_BACK * np.sin(a), y0)
    t1, run = pivot_plan(x0, y0, a, x1, y1)
    ok &= flat(turn_free, p, np.stack([x0, x1]), np.stack([y0, y1]), np.stack([np.broadcast_to(a, f.shape), a + t1]),
               np.stack([t1, wrap(f - a - t1)])).all(0)
    s0, s1 = np.minimum(run, 0.0), np.maximum(run, 0.0)
    count = np.ceil(np.max(np.abs(s1 - s0), 1, initial=0.0) / 0.03)          # body_clear's for each angle alone
    for c in np.unique(count):
        rows = count == c
        ok &= flat(p.body_clear, x0[rows], y0[rows], (a + t1)[rows], s0[rows], s1[rows], ignore=aside).all(0)
    ok &= flat(p.clear_along, np.full(f.shape, tx), np.full(f.shape, ty), f, 0.05, length + 0.05, 0.04, ignore=aside).all(0)
    ok &= flat(p.body_clear, x1, y1, f, 0.0, length + 0.47, ignore=aside).all(0)           # the drive over it
    ok &= flat(p.body_clear, x1, y1, f, -SHUFFLES * SHUFFLE_BACK, 0.0, ignore=aside, base=p.hidden_now).all(0)   # the
    return ok        # next try's shuffles, lined up: nothing the rear lidar misses (what it sees stops them; 2D seed 12:
                     # a table and a wall within them, the only way along a face); not over floor known clear too: that
                     # fan reaches 1.3 m round the box, behind the train's own way in, and kept seeds 5, 12, 20, 41 in
                     # 2D from loading for 600-2000 s


def pivot_plan(x0, y0, a0, x1, y1):
    """mascot_skills.load plan_to for the train's middle (arrays): the first turn and the run from (x0, y0) heading a0
    to (x1, y1); a target behind is backed up to."""
    t1 = wrap(np.arctan2(y1 - y0, x1 - x0) - a0)
    run = np.hypot(x1 - x0, y1 - y0)
    rev = np.abs(t1) > math.pi / 2
    return np.where(rev, wrap(t1 - math.pi), t1), np.where(rev, -run, run)


def turn_free(p, x, y, a, t, need=0.02):
    """True where a skill may turn the body at pivot (x, y) from heading a by t (arrays): more than `need` from
    anything at every 15 deg on the way, grown by the slide of a turn that big (a skill's own motion: slow, a small
    margin as body_clear keeps)."""
    ok = np.ones(np.shape(a), bool)
    need = need + np.vectorize(p.wander)(t)
    for f in batches(np.linspace(0.0, 1.0, 13), np.shape(a)):        # 15 deg steps for turns up to 180
        ok &= (p.room(p.clr, x, y, a + f * t) > need).all(axis=0)
    return ok


def facing_lying(target, length, axis, near, far, twist_deg=14.0, offset=0.05, avoid=(), apart_deg=60.0):
    def test(p, X, Y, A):
        h = p.body.head_offset()
        u = axis_toward(axis, A)
        ux, uy = np.cos(u), np.sin(u)
        ok = np.abs(wrap(A - u)) <= math.radians(twist_deg)
        for b in avoid:                                                # (facing: not from where it saw nothing)
            ok &= np.abs(wrap(np.arctan2(Y + h * np.sin(A) - target[1], X + h * np.cos(A) - target[0]) - b)) >= math.radians(apart_deg)
        for a in (A, u):                                               # as it stands, and turned onto the axis
            hx, hy = X + h * np.cos(a), Y + h * np.sin(a)
            along = (target[0] - hx) * ux + (target[1] - hy) * uy - length / 2          # to the near end
            across = np.abs(-(target[0] - hx) * uy + (target[1] - hy) * ux)
            ok &= (along >= near) & (along <= far) & (across <= offset)
        back = np.zeros(np.shape(X))
        if ok.any():                                                   # the drive onto it and over it; the back-ups
            hx, hy = X[ok] + h * ux[ok], Y[ok] + h * uy[ok]
            run = (target[0] - hx) * ux[ok] + (target[1] - hy) * uy[ok] + length / 2 + 0.05
            back[ok] = blind_back(run - length - 0.05 - 0.075)        # its near end before the front
            ok[ok] = p.body_clear(X[ok], Y[ok], u[ok], -back[ok] - BEHIND_M, run, ignore=(target[0], target[1], length / 2 + 0.06))
        if ok.any():                                                   # blind: over floor known clear
            ok[ok] = seen_behind(p, X[ok], Y[ok], u[ok], back[ok])
        return ok
    return test


def viewing(target, near=0.45, far=0.90, bearing_deg=20.0, avoid=(), apart_deg=30.0, within=None):
    """Goal for a look with HEAD's camera (54 deg wide; the objects node confirms a box or the tower, and calls a thing
    an obstacle, only 0.25-1.0 m from the camera, which sits 0.07 m ahead of base_link): members[0]'s base_link faces
    target from near..far away within bearing_deg, nothing blocked on the line of sight (up to 10 cm short of it,
    every 2.4 cm or closer: a leg 24 mm thick fits between sparser samples). avoid: bearings (from target) of looks
    that named nothing; this one comes from at least apart_deg away (what hid it may not be in the map). within:
    bearings from target it may look from (booleans over n equal steps round, as delivery_bearings gives them)."""
    def test(p, X, Y, A):
        h = p.body.head_offset()
        hx, hy = X + h * np.cos(A), Y + h * np.sin(A)
        dx, dy = target[0] - hx, target[1] - hy
        d = np.hypot(dx, dy)
        ok = (d >= near) & (d <= far) & (np.abs(wrap(np.arctan2(dy, dx) - A)) <= math.radians(bearing_deg))
        for b in avoid:
            ok &= np.abs(wrap(np.arctan2(-dy, -dx) - b)) >= math.radians(apart_deg)
        if within is not None:
            ok &= within[np.round(np.arctan2(-dy, -dx) / (2 * np.pi) * len(within)).astype(int) % len(within)]
        if ok.any():                                                   # (every point of every line at once)
            a = np.arctan2(dy[ok], dx[ok])
            s = np.linspace(0.0, 1.0, int(math.ceil((far - 0.10) / 0.024)) + 1)[:, None] * (d[ok] - 0.10)
            ok[ok] = (p.sample(p.clr, hx[ok] + s * np.cos(a), hy[ok] + s * np.sin(a)) > 0.0).all(0)
        return ok
    return test


def viewing_any(targets, apart_deg=30.0, each_s=20.0, **kw):
    """Goal for a look at one or more of targets [(xy, avoid bearings)] at once (viewing, each with its own avoid):
    a state that views any of them, the more the better: each beyond the first takes each_s off what reaching it costs
    (one trip of the camera's instead of one each)."""
    tests = [viewing(xy, avoid=avoid, apart_deg=apart_deg, **kw) for xy, avoid in targets]

    def test(p, X, Y, A):
        n = sum(np.asarray(t(p, X, Y, A), float) for t in tests)
        return np.where(n > 0, -each_s * (n - 1), np.inf)
    return test


def viewing_align(targets, body, bearing_deg=20.0, enough_deg=15.0):
    """The heading that keeps the targets the goal saw (within bearing_deg of where the unit ends heading) in the
    middle of the camera's view: their mean bearing from members[0], the pivot staying put; none (no last turn: a leg
    and a stand, ~4 s) while every one of them is within enough_deg already (the objects node names things up to ~25
    deg off the middle)."""
    def align(x, y, a):
        h = body.head_offset()
        hx, hy = x + h * math.cos(a), y + h * math.sin(a)
        b = [math.atan2(t[1] - hy, t[0] - hx) for t in targets]
        b = [v for v in b if abs(wrap(v - a)) <= math.radians(bearing_deg)] or [min(b, key=lambda v: abs(wrap(v - a)))]
        if all(abs(wrap(v - a)) <= math.radians(enough_deg) for v in b):
            return a
        return float(a + wrap(math.atan2(sum(math.sin(v) for v in b), sum(math.cos(v) for v in b)) - a))
    return align


def leaving(goal):
    """The goal, where the unit can also turn 45 deg one way or the other (it has to go on from there: a state with
    just the margin left, and the next scan moving it a few cm, trapped a train between a wall and its boxes)."""
    def test(p, X, Y, A):
        g = np.asarray(goal(p, X, Y, A))
        ok = g.copy() if g.dtype == bool else np.isfinite(g)
        if ok.any():
            ok[ok] = p.can_turn(X[ok], Y[ok], A[ok])
        return ok if g.dtype == bool else np.where(ok, g, np.inf)     # (a goal's seconds to add, kept)
    return test


def facing_align(target, body, axis=None):
    """The heading that points members[0] straight at target, the pivot staying put (a lying box: along its axis)."""
    if axis is not None:
        return lambda x, y, a: float(axis_toward(axis, a))

    def align(x, y, a):
        for _ in range(3):                                            # the head swings with the heading: settle it
            h = body.head_offset()
            a = math.atan2(target[1] - (y + h * math.sin(a)), target[0] - (x + h * math.cos(a)))
        return a
    return align


def unload_gap(D, g0, g1, backup=BACKUP):
    """Where Unload opens the gates (tower centre behind the rear end) for a train that arrived with the tower D behind
    its rear end: after backing up at least `backup`, within g0..g1."""
    return np.clip(D - backup, g0, g1)


def delivery_bearings(p, target, gap, n=72):
    """Which of n bearings from the tower a delivery could still use: the body backed up to `gap` along it, its run
    away free, and room to turn at the end (the goal's own conditions, from the backed-up pose)."""
    a = np.arange(n) * 2 * np.pi / n
    x = target[0] + (gap + p.body.length / 2) * np.cos(a)
    y = target[1] + (gap + p.body.length / 2) * np.sin(a)
    ok = p.body_clear(x, y, a, 0.0, p.body.unload_run, ignore=(target[0], target[1], 0.06))
    end = gap + p.body.length / 2 + p.body.unload_run
    return ok & p.can_turn(target[0] + end * np.cos(a), target[1] + end * np.sin(a), a)


def backing(target, gap=None, gap_max=None, slack=0.0, bearing_deg=12.0, spread=0.0, spoils_deg=75.0, within=None):
    """Goal for Unload (the skill's precondition: the train's rear at the tower): the tower's centre is behind the
    train's rear end, near..far away within bearing_deg; the mission then turns the train to have it straight behind
    (backing_align: the skill does not turn). The skill measures the tower with the rear lidar (the nearest return
    within 0.15 m of its axis, unload.tower_reach back: 1.2 m, or the gap + 0.8 m), backs up until it is `gap` behind (its gap_m from the tower's side), opens
    both gates and drives UNLOAD_RUN forward: the boxes stay on the floor where the passage was. It backs up BACKUP
    at least, and slack + 2 cm for a load with more slack in the passage (its length less the boxes'): the closed
    front gate then pushes every box against itself, and they lie at a known place (mission.Mission.lay). So there
    must be room for the body all the way back to the tower and forward again (the tower aside; boxes delivered
    before are objects, not aside), the back-up over floor known clear (the rear lidar misses a lying box, and the
    closed gate would push it at the tower), and where the run ends it must be able to turn 45 deg one way or the
    other. gap: where the skill opens the gates (default UNLOAD_GAP), or any gap from there to gap_max (unload_gap);
    the goal is backup..backup + 0.35 m beyond it.
    spread: more deliveries to come: seconds added per 5 deg of the delivery bearings still free within spoils_deg of
    this one (its boxes will block them), so it lays them at the edge of a free arc rather than in its middle. within:
    the bearings (booleans over n equal steps round, as delivery_bearings gives them) it may lay its boxes along
    (Mission.delivery_within: those leaving room for the deliveries to come)."""
    g0 = UNLOAD_GAP if gap is None else gap
    g1 = g0 if gap_max is None else max(g0, gap_max)
    backup = max(BACKUP, slack + 0.02)
    near, far = g0 + backup, g1 + backup + 0.35
    last = {}                                                         # the spoils on the maps of the search asking
                                                                      # (the same for all its headings)

    def test(p, X, Y, A):
        t = p.body.length / 2                                         # the rear end is as far behind the pivot
        rx, ry = X - t * np.cos(A), Y - t * np.sin(A)
        dx, dy = target[0] - rx, target[1] - ry
        d = np.hypot(dx, dy)
        d_aligned = np.hypot(target[0] - X, target[1] - Y) - t
        ok = ((d >= near) & (d <= far) & (d_aligned >= near) & (d_aligned <= far)
              & (np.abs(wrap(np.arctan2(dy, dx) - (A + np.pi))) <= math.radians(bearing_deg)))
        if ok.any():
            a = np.arctan2(Y[ok] - target[1], X[ok] - target[0])          # aligned: the tower straight behind
            back = d_aligned[ok] - unload_gap(d_aligned[ok], g0, g1, backup)
            clear = p.body_clear(X[ok], Y[ok], a, -back, p.body.unload_run - back, ignore=(target[0], target[1], 0.06))
            ok[ok] = clear & seen_behind(p, X[ok], Y[ok], a, back, spare=(target[0], target[1], 0.07))   # blind
        if ok.any() and within is not None:                           # only where the lines to come still fit
            n = len(within)
            ok[ok] = within[np.round(np.arctan2(Y[ok] - target[1], X[ok] - target[0]) / (2 * np.pi) * n).astype(int) % n]
        if ok.any():                                                  # where it ends it can turn: no dead end
            a = np.arctan2(Y[ok] - target[1], X[ok] - target[0])
            end = p.body.unload_run - (d_aligned[ok] - unload_gap(d_aligned[ok], g0, g1, backup))
            ok[ok] = p.can_turn(X[ok] + end * np.cos(a), Y[ok] + end * np.sin(a), a)
        if not spread or not ok.any():
            return ok
        if last.get('clr') is not p.clr:
            free = delivery_bearings(p, target, g0).astype(float)
            n = len(free)
            w = int(round(spoils_deg / 360.0 * n))
            last.update(clr=p.clr, spoils=np.array([free[(i + np.arange(-w, w + 1)) % n].sum() - free[i] for i in range(n)]))
        spoils = last['spoils']
        n = len(spoils)
        b = np.round(np.arctan2(Y - target[1], X - target[0]) / (2 * np.pi) * n).astype(int) % n
        return np.where(ok, spread * spoils[b], np.inf)
    return test


def backing_align(target, body):
    def align(x, y, a):
        for _ in range(3):
            t = body.head_offset()
            a = math.atan2(target[1] - (y - t * math.sin(a)), target[0] - (x - t * math.cos(a))) + math.pi
        return (a + math.pi) % (2 * math.pi) - math.pi
    return align


def plans_of(start, states):
    """The states as run_plan motions from the true start: a turn to the first heading, then turn/run segments."""
    out, pos, head = [], start[:2], start[2]

    def turn_to(a):
        nonlocal head
        d = (a - head + math.pi) % (2 * math.pi) - math.pi
        if abs(d) > 1e-6:
            out.append(('turn', d))
        head = a
    for s0, s1 in zip(states, states[1:]):
        if abs(s1[2] - s0[2]) > 1e-9 and math.dist(s0[:2], s1[:2]) < 1e-9:
            continue                                                  # a turn: made when the next run starts
        v = (s1[0] - pos[0], s1[1] - pos[1])
        L = math.hypot(*v)
        fwd = (math.cos(s1[2]), math.sin(s1[2]))
        sgn = 1.0 if v[0] * fwd[0] + v[1] * fwd[1] >= 0 else -1.0
        turn_to(s1[2])
        if out and out[-1][0] == 'run' and (out[-1][1] >= 0) == (sgn > 0):
            out[-1] = ('run', out[-1][1] + sgn * L)
        else:
            out.append(('run', sgn * L))
        pos = s1[:2]
    if states:
        turn_to(states[-1][2])
    return out

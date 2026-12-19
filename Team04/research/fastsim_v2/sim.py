"""Fast decision-level simulator for physically reconfigurable teams under intermittent communication.

Robot-agnostic: a system description (systems/*.json) gives module types, unit types (coupled member orders) with
medium, footprint and consumable capacities, the coupling and decoupling rules, object classes with their
requirements, acquire/release skills, camera sensing and radio range. MASCOT is one description.

Decisions are made by unit roots at option ends and interrupts (new information on contact, a coupling request,
reaching a rendezvous target). Knowledge lives per unit (coupled modules share it over the wired bus) and moves
between units only on contact (range r), with alignment error added to transferred records. Abstractions, stated:
no inter-unit collisions (the engineered safety layer is outside this model), camera coverage ignores furniture
occlusion (detection does not), skills succeed with fixed probabilities. Times are UNCALIBRATED until G3.
"""
import collections
import copy
import json
import math
import zlib
from pathlib import Path

import numpy as np

import ring
import worlds
from grid import Grid

HERE = Path(__file__).resolve().parent
INTERRUPTIBLE = ('EXPLORE', 'RENDEZVOUS', 'WAIT', 'RALLY')
SEARCH_TRIES = 6     # v2: an unnamed thing is looked at again up to this many times before the search may end (B0: 6)
PRIOR_W = .1         # v2 review fix (11-23, V2_LOG_KO.md 11.3 C1; user decision (c)): the weight of the count prior in
#                      Env.unfound, as a share of the floor (replaces SEEN_MIN = .1, the least seen share)
LIDAR_HITS = 2       # v2 review fix (11-23, C1): scans of a cell after which a box there would be registered (b0sense._hit)
NO_WAY_S = 60.       # v2 review fix (11-23, E4): s two units whose coupling found no room behind the leader do not retry
_RAYS = {}


def lidar_rays(R, cell, n=360):
    """Cell offsets along n lidar rays to range R (half-cell steps), cached: (di, dj), each (n, steps)."""
    key = (round(R, 3), cell, n)
    if key not in _RAYS:
        steps = np.arange(1, int(R / (cell * .5)) + 1) * cell * .5;a = np.linspace(0., 2 * math.pi, n, endpoint=False)
        _RAYS[key] = (np.rint(np.outer(np.cos(a), steps) / cell).astype(np.int32), np.rint(np.outer(np.sin(a), steps) / cell).astype(np.int32))
    return _RAYS[key]


def _trap(d, v, a):
    d = abs(d);ta = v / a
    return 2 * math.sqrt(d / a) if a * ta * ta >= d else 2 * ta + (d - a * ta * ta) / v


def _seg(xy, yaw, length):
    c, s = math.cos(yaw) * length / 2, math.sin(yaw) * length / 2
    return (xy[0] - c, xy[1] - s, xy[0] + c, xy[1] + s)


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class System:
    def __init__(self, spec):
        self.s = spec if isinstance(spec, dict) else json.loads(Path(spec).read_text())
        self.couple_map = {(c['lead'], c['follow']): c['result'] for c in self.s['couplings']}
        self.pitch = self.s.get('pitch_m', .15)

    def utype(self, members):
        return ''.join(m.split(':')[1] for m in members)

    def unit(self, ut):
        return self.s['units'][ut]

    def run_s(self, n, d):
        L = self.s['motion']['limits'];k, c = self.s['motion']['run_kc'][str(min(n, 3))]
        return k * _trap(d, L['v_max'], L['a_max']) + c if d > 1e-3 else 0.

    def turn_s(self, n, ang):
        L = self.s['motion']['limits'];k, c = self.s['motion']['turn_kc'][str(min(n, 3))]
        return k * _trap(ang, L['w_max'], L['dw_max']) + c if abs(ang) > math.radians(3) else 0.

    def requires(self, cls):
        return self.s['object_classes'][str(cls)]['requires']


class _KCache(dict):
    """Per-unit derived data (its own map's path graphs): rebuilt on demand, never copied with the env."""
    def __deepcopy__(self, memo):
        return _KCache()


class Knowledge:
    """What one unit knows, in world coordinates with per-record error (frames abstracted as error)."""
    def __init__(self, shape):
        self.looked = np.zeros(shape, bool)
        self.dead = np.zeros(shape, bool)   # cells an EXPLORE could not see from where this unit can stand (own, not sent)
        self.objs = {}      # oid -> dict(xy, t, cls, err, state: 'floor' | 'gone')
        self.goal = None    # dict(xy, t, err)
        self.goal_unknown = None   # the tower seen by lidar only: dict(xy, t, err, tries)
        self.last = {}      # module -> (x, y, t)
        self.types = {}     # module -> (unit type, t): the composition it was in when last met
        self.plan = {}      # module -> (x, y, eta, t): where its unit was heading and when it expected to be there (as of t)
        self.claims = {}    # oid -> (uid, t)
        self.occ = np.zeros(shape, bool)   # static obstacle cells it has sensed (lidar: walls, furniture); the arena's walls known
        self.occ[0, :] = self.occ[-1, :] = self.occ[:, 0] = self.occ[:, -1] = True
        self.occ_ver = 0    # bumped when occ grows (its own map's path graphs are rebuilt)
        self.cargo = {}     # module -> (boxes aboard its unit, t): when last met
        self.want = {}      # set -> its wanted composition as this unit knows it (planned.Planned.rec): passed on by contact
        self.laid = []      # lines laid at the goal that it knows of: its own, heard on contact, seen near the tower (ring.free)
        # v2 review fix (11-23, V2_LOG_KO.md 11.3 E1): module -> [what it knew of the module's place (last, plan), rallied]
        # when it reached that place and found nobody (planned.Planned._chase): not chased again until newer news of
        # the module. Its own (not passed on by contact).
        self.stale = {}
        # v2 review fix (11-23, V2_LOG_KO.md 11.3 C1): how many lidar scans (up to LIDAR_HITS) have swept each cell (every
        # ray up to its first static hit: Env.scan_occ) -- where a box would have been registered (B0's lidar registers a
        # thing seen by two scans: b0sense) even if no camera looked there yet (Env.seen_share). Merged on contact (max).
        self.swept = np.zeros(shape, np.uint8)

    def copy(self):
        k = Knowledge(self.looked.shape);k.looked = self.looked.copy();k.dead = self.dead.copy();k.occ = self.occ.copy();k.occ_ver = self.occ_ver;k.cargo = dict(self.cargo)
        k.want = {f: dict(r) for f, r in self.want.items()};k.laid = list(self.laid);k.stale = {m: list(v) for m, v in self.stale.items()}
        k.swept = self.swept.copy()
        k.objs = {o: dict(r) for o, r in self.objs.items()};k.goal = dict(self.goal) if self.goal else None
        k.goal_unknown = dict(self.goal_unknown) if self.goal_unknown else None
        k.last = dict(self.last);k.plan = dict(self.plan);k.claims = dict(self.claims);k.types = dict(self.types);return k

    def merge_from(self, other, align, t=None):
        """Pull other's knowledge (radio: transferred records gain alignment error). Returns True if anything new.
        t: the time now (the env passes it; None: the set's wanted composition merges newest record first, as before
        the 11-23 review fixes E2, E3)."""
        new = False          # decision-relevant news only (records); coverage merges silently
        self.looked |= other.looked;np.maximum(self.swept, other.swept, out=self.swept)
        if (other.occ & ~self.occ).any():
            self.occ |= other.occ;self.occ_ver += 1
        for o, r in other.objs.items():
            mine = self.objs.get(o)
            if mine is None or r['t'] > mine['t']:
                news = mine is None or mine['state'] != r['state'] or (mine['cls'] is None) != (r['cls'] is None)
                self.objs[o] = dict(r, err=r['err'] + align);new = new or news
        if other.goal_unknown and self.goal is None and self.goal_unknown is None:
            self.goal_unknown = dict(other.goal_unknown, err=other.goal_unknown['err'] + align)
        if other.goal and (self.goal is None or other.goal['t'] > self.goal['t']):
            self.goal = dict(other.goal, err=other.goal['err'] + align);new = True
        for m, v in other.last.items():
            if m not in self.last or v[2] > self.last[m][2]:
                self.last[m] = v
        for m, v in other.plan.items():
            if m not in self.plan or v[3] > self.plan[m][3]:
                self.plan[m] = v
        for m, v in other.types.items():
            if m not in self.types or v[1] > self.types[m][1]:
                self.types[m] = v
        for m, v in other.cargo.items():
            if m not in self.cargo or v[1] > self.cargo[m][1]:
                self.cargo[m] = v
        for f, r in other.want.items():
            mine = self.want.get(f)
            if mine is not None and t is not None and mine['w'] != r['w']:
                # v2 review fix (11-23, V2_LOG_KO.md 11.3 E2): a reconfiguration already under way (its record locked by
                # the unit that started it, planned.Planned._choose, until it is reached or REGROUP_S runs out) is not
                # reversed by a teammate's record, and a teammate whose want was decided no later than it takes it on;
                # otherwise (both locked or neither) the newest record wins, as before.
                ml, tl = mine.get('lock', 0.) > t, r.get('lock', 0.) > t
                take = r['t'] > mine['t'] if ml == tl else tl and mine['since'] <= r['since']
            else:
                take = mine is None or r['t'] > mine['t']
            if take:
                rec = dict(r)
                if t is not None:       # v2 review fix (11-23, V2_LOG_KO.md 11.3 E3): the REGROUP_S clock of a want new
                    same = mine is not None and mine['w'] == r['w']      # to this unit starts now, not at the teammate's since
                    rec['since'] = mine['since'] if same else t
                    if same and mine.get('lock', 0.) > rec.get('lock', 0.):
                        rec['lock'] = mine['lock']
                self.want[f] = rec
        self.laid += [line for line in other.laid if line not in self.laid]
        for o, c in other.claims.items():
            if o not in self.claims or c[1] > self.claims[o][1]:
                self.claims[o] = c
        return new


class Unit:
    def __init__(self, uid, members, ut, pose, know):
        self.uid, self.members, self.ut = uid, list(members), ut
        self.x, self.y, self.th = pose
        self.know = know
        self.cargo = []
        self.t_load = None          # when the first box now aboard was loaded (v2: carry_on's limit, rules.CARRY_S)
        self.option = None          # dict(kind, ...) while executing
        self.phases = []            # remaining phases: dict(kind, end, ...)
        self.motion = []            # segments (t0, t1, pose0, pose1)

    @property
    def n(self):
        return len(self.members)

    def pose_at(self, t):
        for t0, t1, p0, p1 in self.motion:
            if t0 <= t <= t1:
                f = 0. if t1 <= t0 else (t - t0) / (t1 - t0)
                return (p0[0] + f * (p1[0] - p0[0]), p0[1] + f * (p1[1] - p0[1]), p0[2] + f * _wrap(p1[2] - p0[2]))
        return (self.x, self.y, self.th) if not self.motion or t < self.motion[0][0] else self.motion[-1][3]

    def member_xy(self, pitch):
        c, s = math.cos(self.th), math.sin(self.th)
        return [(self.x - k * pitch * c, self.y - k * pitch * s) for k in range(self.n)]


class Env:
    def __init__(self, system, layout, seed=0, horizon=1200., comm_range=None, tier_override=None, dt=1., start=None,
                 reconfig='primitive', share_plans=False, known=False, commit=None):
        """reconfig: 'primitive' (DECOUPLE, COUPLE + ACCEPT/REJECT) or 'form' (FORM(target composition): the shortest
        sequence of splits and couplings, from the system description, run as one procedure without decisions)."""
        self.reconfig = reconfig
        self.look_hook = self.tick_hook = None    # analysis hooks: look_hook(unit, window, mask), tick_hook(env)
        self.share_plans = share_plans      # contacts also pass each unit's destination and arrival time (intentions)
        self.commit = dict(commit or {})    # family -> time before which it may not reconfigure (a committed strategy)
        self.sys = system if isinstance(system, System) else System(system)
        self.L = layout;self.H = float(horizon);self.dt = dt
        self.rng = np.random.default_rng(seed)
        self.r_comm = self.sys.s['communication']['range_m'] if comm_range is None else comm_range
        self.grid = Grid(layout['arena'], layout['segments'], layout['circles'])
        sen = self.sys.s['sensing']
        self.objects = []
        for i, b in enumerate(layout['boxes']):
            cls = b['tier'] if tier_override is None else tier_override(i, b, self.rng)
            shade = float(self.rng.uniform(-math.pi, math.pi)) if self.rng.random() < sen['p_shade'] else None
            self.objects.append(dict(xy=(b['x'], b['y']), cls=cls, state='floor', holder=None, shade=shade))
        self._n_truth = len(self.objects)       # v2 (11-23): the simulator's truth only, no unit knows it (v1: n_objects,
        #                                         a mission input, B0's kb.n); the name keeps any decision code off it
        lo, hi = worlds.V2[len(layout['units'])]['count']   # v2 review fix (11-23, C1): the prior mean of the count, the
        self.prior_n = (lo + hi) / 2.                       # mean of the problem's count range for this number of sets
        #                                                    (worlds.V2: 7.5, 11.5, 16), known before the mission to all
        self.suspects = [tuple(p) for p in layout.get('suspects', [])]
        self.goal_xy = tuple(layout['tower'])
        # floor objects and the goal are obstacles to travel (B0: a standing box 5 cm square, lying L x 5 cm, the
        # tower 5 cm square); an object leaves the map when it is taken aboard
        fp = self.sys.s.get('footprints', {})
        self.grid.static = self.grid.static | self.grid.mask([_seg(self.goal_xy, 0., fp.get('goal_m', .05))])
        self._masks = [self.grid.mask([_seg(b['xy'], self.L['boxes'][i].get('yaw', 0.), fp.get('upright_m', .05) if self.L['boxes'][i].get('upright', True)
                                             else self.sys.s['object_classes'][str(b['cls'])].get('length_m', .2))]) for i, b in enumerate(self.objects)]
        self._update_map()
        self.goal_shade = float(self.rng.uniform(-math.pi, math.pi)) if self.rng.random() < sen['p_shade'] else None
        self.t = 0.;self.units = {};self.requests = {};self.done = False;self.success = False;self.log = []
        for train in layout['units']:
            # start: None (as the layout: docked) or a split of each train by member letters, e.g. 'HA+C', or such a
            # split per family {'M1': None, 'M2': 'H+C+A'}
            st = start.get(train[0].split(':')[0]) if isinstance(start, dict) else start
            groups = [train] if st is None else self._start_groups(train, st)    # (v2 P7: a method, s-bot by sizes)
            for members in groups:
                x, y, th = layout['robots'][members[0]]
                k = Knowledge(self.grid.occ.shape)
                for m in train:
                    k.last[m] = (*layout['robots'][m][:2], 0.)
                if st is not None:      # v2 review fix (11-23, V2_LOG_KO.md 11.3 S0; static review F3): a set started
                    for g in groups:    # split knows its set-mates' start compositions (believed_set, planned.form_of from
                        for m in g:     # t = 0; before: a set-mate with no k.types entry counted as alone). Docked: as before.
                            k.types[m] = (self.sys.utype(g), 0.)
                self.units[members[0]] = Unit(members[0], members, self.sys.utype(members), (x, y, th), k)
        self.free_cells = ~self.grid.occ
        if known:                               # a bound: every object (class, place) and the goal known from the start
            for u in self.units.values():
                for o, ob in enumerate(self.objects):
                    u.know.objs[o] = dict(xy=ob['xy'], t=0., cls=ob['cls'], err=.015, state='floor')
                u.know.goal = dict(xy=self.goal_xy, t=0., err=.015)
        self.pending = set(self.units)          # units that need a decision now
        self._next_lidar = 0. if self.sys.s['sensing'].get('lidar_period_s', 2.) < 1e8 else math.inf;self._appr = {}   # (b0 sensing: lidar at stands only)
        self._kc = _KCache()
        self.stats = dict(contacts=0, merges=0, couples=0, decouples=0, acquires=0, delivers=0, failures={})
        self.use = collections.Counter()        # s per (unit type, option, phase): where the time goes (calibration)
        self.moves = collections.defaultdict(lambda: [0, 0., 0.])   # (unit type, option, turn|run) -> n, rad|m, s (planned)
        self.attempts = collections.Counter()   # acquire skill runs per unit type
        self.refused = {}
        self.cool = {}       # set -> time until which it may not FORM again (couple.form_cooldown_s)
        self.forming = {}    # set -> a FORM being executed by primitives (couple.form_model 'primitive'): target, mods, t0, by, fails
        self.consult = {}    # unit -> (carriability pattern, time) when its composition head last weighed a MERGE (compose.merges)
        self.crn = None      # common random numbers (branch rollouts): a salt; draws are then a hash of the event (_rand)
        self.crn_n = {}      # event -> how many times it was drawn (the n-th look of a unit at an object, ...)
        self.laid = []       # lines laid at the goal: (bearing, tiers in loading order, modules of the train) (ring.py)
        self.reserved = {}   # unit -> the line it is delivering (ring.FIX: counted as laid until laid or given up)
        self.ring = bool(self.sys.s['release'].get('ring')) and 'ring' in layout   # the goal's room (B0's geometry)
        self.stuck = None    # why the episode cannot end well (a carrier with no bearing left at the goal: B0 ends so)
        self.busy = {}       # work spot -> (uid, until): one unit works at a box / the tower at a time                       # {(uid, type), (uid, type)} -> time until a new request is allowed

    def _start_groups(self, train, st):
        """A train split at the start by member letters, e.g. 'HA+C' -> [[H, A], [C]] (v2 P7: a method of its own, so a
        system of identical robots splits by sizes instead: sbot_env.Env._start_groups)."""
        return [[m for L in g for m in train if m.split(':')[1] == L] for g in st.split('+')]

    def _known_mask(self, boxes):
        m = np.zeros_like(self.grid.static)
        for i in boxes:
            if self.objects[i]['state'] == 'floor':      # (a box it believes there but already moved: no obstacle in fact)
                m |= self._masks[i]
        return m

    def _floor_mask(self, but=None):
        m = np.zeros_like(self.grid.static)
        for i, ob in enumerate(self.objects):
            if ob['state'] == 'floor' and i != but:
                m |= self._masks[i]
        return m

    def _update_map(self):
        self.grid.set_dynamic(self._floor_mask());self._appr = {}

    def approaches(self, o, ut, known=None):
        """Approach headings (toward the object) with room for the acquire skill; cached per (object, unit type). known (a
        unit's Knowledge): only the boxes it knows on the floor block the lines (its decision); None: the true floor."""
        floor = None if known is None else tuple(sorted(b for b, r in known.objs.items() if isinstance(b, int) and r['state'] == 'floor' and b != o))
        key = (o, ut) if floor is None else (o, ut, floor)
        if key in self._appr:
            return self._appr[key]
        aq = self.sys.s['acquire'];out = []
        if aq.get('geometry') != 'drive_over':
            self._appr[key] = [None];return self._appr[key]
        ob = self.objects[o];bx, by = ob['xy'];yaw = self.L['boxes'][o].get('yaw', 0.)
        Lb = self.sys.s['object_classes'][str(ob['cls'])].get('length_m', .2);Lu = self.sys.unit(ut)['length_m']
        back = aq['standoff_m'] + Lu + aq['behind_m'];fwd = Lb + aq['beyond_extra_m'];half = aq['width_m'] / 2
        fm = self._floor_mask(but=o) if floor is None else self._known_mask(floor)
        g = self.grid;occ = g.static | fm                                # the object itself is driven over
        table = self.L.get('approach')                  # B0's load goal on the static map (reach.py): its lines, checked
        if table is not None and o < len(table['2']):   # here only against the boxes still on the floor
            occ = fm;lines = table[str(min(max(len(ut), 2), 3))][o]
        else:
            lines = [yaw + k * 2 * math.pi / aq['faces'] + math.radians(off) for k in range(aq['faces'])
                     for off in (-aq['face_limit_deg'] * .66, 0., aq['face_limit_deg'] * .66)]
        static = table is None or o >= len(table['2'])  # (B0's goal already weighed the walls: only the floor here)
        for th in lines:
            c, s_ = math.cos(th), math.sin(th);ok = True
            for along in np.arange(-back, fwd + 1e-9, g.cell * .5):
                for side in (-half, 0., half):
                    x, y = bx + along * c - side * s_, by + along * s_ + side * c
                    out_ = abs(x) > g.sx / 2 - .02 or abs(y) > g.sy / 2 - .02
                    if (static and out_) or (not out_ and occ[g.cell_of(x, y)]):
                        ok = False;break
                if not ok:
                    break
            if ok:
                out.append(th)
        self._appr[key] = out
        return out

    # ------------------------------------------------------------------ candidates
    def believed_set(self, uid):
        """uid's set as uid knows it (11-05, information fix): itself as it is; every other unit of its set as last heard
        -- the composition it was in when last met (k.types, most recent first; a module not met since: alone), where it
        was or was heading (k.plan when as recent as k.last) and how many boxes it carried (k.cargo)."""
        u = self.units[uid];k = u.know;fam = uid.split(':')[0]
        out = [dict(ut=u.ut, x=u.x, y=u.y, cargo=len(u.cargo), members=list(u.members), me=True)];done = set(u.members)
        for m in sorted((m for m in k.last if m.split(':')[0] == fam and m not in done), key=lambda m: (-k.last[m][2], m)):
            if m in done:
                continue
            ty = k.types[m][0] if m in k.types else m.split(':')[1]
            mem = [f'{fam}:{L}' for L in 'HCA' if L in ty and f'{fam}:{L}' not in done] or [m]
            done |= set(mem);x, y, t = k.last[m];pl = k.plan.get(m)
            if pl is not None and pl[3] >= t:
                x, y = pl[0], pl[1]
            out.append(dict(ut=''.join(mm.split(':')[1] for mm in mem), x=x, y=y, cargo=k.cargo.get(m, (0, 0.))[0], members=mem, me=False))
        return out

    def kgrid(self, u):
        """The unit's own map for its decisions: the walls and furniture it has sensed and the boxes it knows on the
        floor are obstacles, everything else free (11-05, information fix: distances, reachability and the blocks worth
        a look come from what the unit knows; travel itself still follows the true map)."""
        k = u.know;boxes = tuple(sorted(o for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor'))
        key = (k.occ_ver, boxes, k.occ.shape);c = self._kc.get(u.uid)
        if c is None or c[0] != key:
            kg = copy.copy(self.grid);m = k.occ.copy()
            for o in boxes:
                m |= self._masks[o]
            kg.static, kg.occ, kg._graphs = k.occ, m, {}
            c = self._kc[u.uid] = (key, kg)
        return c[1]

    def candidates(self, uid):
        u = self.units[uid];s = self.sys
        if uid in self.requests:                # an incoming coupling request: answer it
            cid = self.requests[uid]
            return [dict(kind='ACCEPT', partner=cid['from']), dict(kind='REJECT', partner=cid['from'])]
        rad = s.unit(u.ut)['radius_m'];out = [dict(kind='WAIT')];kg = self.kgrid(u)
        g, src = kg.field(rad, u.x, u.y);dist = g['cache'][src][0]

        def d_to(xy, within):        # to the nearest reachable place within `within` m of xy (on its own map)
            return kg.reach(rad, (u.x, u.y), xy, within)
        # EXPLORE: the best few unlooked blocks (0.5 m) by unlooked cells not known blocked / (1 + distance)
        B = self.BLOCK;un = ~u.know.occ & ~u.know.looked & ~u.know.dead;nx, ny = un.shape
        blocks = []
        for bi in range(0, nx, B):
            for bj in range(0, ny, B):
                c = int(un[bi:bi + B, bj:bj + B].sum())
                if c >= 6:
                    cx, cy = self.grid.xy(min(bi + B // 2, nx - 1), min(bj + B // 2, ny - 1))
                    i, j = kg.nearest_free(g, cx, cy);d = float(dist[g['idx'][i, j]])   # (a block cut off on its own map: not offered)
                    if math.isfinite(d):
                        blocks.append((c / (1. + d), c, d, (cx, cy), (bi, bj)))
        blocks.sort(reverse=True)
        for k, (score, c, d, xy, blk) in enumerate(blocks[:4]):
            out.append(dict(kind='EXPLORE', target=xy, cells=c, dist=d, rank=k, block=blk, sector=self.sector(xy)))
        best = {}                                # and the best block of each sector not offered yet: far, strategic choices
        for score, c, d, xy, blk in blocks[4:]:
            best.setdefault(self.sector(xy), (score, c, d, xy, blk))
        for k, (score, c, d, xy, blk) in sorted(best.items()):
            if all(o.get('block') != blk for o in out):
                out.append(dict(kind='EXPLORE', target=xy, cells=c, dist=d, rank=4 + k, block=blk, sector=k))
        cap = s.unit(u.ut)['capacity'];used = {}
        for o in u.cargo:
            for key, v in s.requires(self.objects[o]['cls']).items():
                used[key] = used.get(key, 0.) + v
        for o, r in u.know.objs.items():
            if r['state'] != 'floor' or r['cls'] is None:
                continue
            req = s.requires(r['cls'])
            if all(cap.get(key, 0.) - used.get(key, 0.) >= v - 1e-9 for key, v in req.items()):
                ths = [t for t in self.approaches(o, u.ut, known=u.know) if t is not None]
                if not ths:                           # no room for this unit's acquire skill (B0's 'load: no way')
                    continue
                sd = s.s['acquire']['standoff_m']    # the nearest (by path) line-up start
                d, th = min((d_to((r['xy'][0] - sd * math.cos(t), r['xy'][1] - sd * math.sin(t)), .3), t) for t in ths)
                if math.isfinite(d):
                    out.append(dict(kind='ACQUIRE', obj=o, cls=r['cls'], dist=d, th=th, age=self.t - r['t'], err=r['err'],
                                    claimed=o in u.know.claims and u.know.claims[o][0] != uid))
        for o, r in u.know.objs.items():
            if r['state'] == 'floor' and r['cls'] is None:
                d = d_to(r['xy'], s.s['sensing']['camera_range_m'] - .1)       # near enough to name it (B0: 0.45-0.9 m)
                if math.isfinite(d):
                    out.append(dict(kind='INSPECT', obj=o, dist=d, tries=r.get('tries', 0)))
        if u.know.goal is None and u.know.goal_unknown:
            d = d_to(u.know.goal_unknown['xy'], s.s['sensing']['camera_range_m'] - .1)
            if math.isfinite(d):
                out.append(dict(kind='INSPECT', obj='goal', dist=d, tries=u.know.goal_unknown.get('tries', 0)))
        if u.cargo and u.know.goal:
            d = d_to(u.know.goal['xy'], s.s['release']['standoff_m'] + .15)
            if self.ring and not ring.free(self, len(u.ut), reserved=False).any():   # no bearing left for this carrier (B0: 'deliver:
                self.stuck = self.stuck or f'goal not reachable (carrying, {u.ut})'   # no way', the mission ends)
            elif math.isfinite(d):
                out.append(dict(kind='DELIVER', dist=d))
        locked = self.t < self.commit.get(uid.split(':')[0], 0.)
        for vid, v in (self.units.items() if self.reconfig == 'primitive' and not locked else ()):
            if vid == uid or u.cargo or v.cargo or not self._contact(u, v, s.s['couple']['range_m']) or \
                    self.refused.get(frozenset(((uid, u.ut), (vid, v.ut))), -1.) > self.t:
                continue
            if not s.s.get('cross_set_coupling', False) and vid.split(':')[0] != uid.split(':')[0]:
                continue
            for lead, fol in ((u, v), (v, u)):
                res = s.couple_map.get((lead.ut, fol.ut))
                if res:
                    out.append(dict(kind='COUPLE', partner=vid, lead=lead.uid, result=res))
        if u.n > 1 and not u.cargo and self.reconfig == 'primitive' and not locked:
            for k, (a, b) in enumerate(s.s['decouple']['splits'].get(u.ut, [])):
                out.append(dict(kind='DECOUPLE', split=k, into=(a, b)))
        if self.reconfig == 'form' and not u.cargo and not locked and self.t >= self.cool.get(uid.split(':')[0], 0.):
            group = self._group(u)
            for target, cost in self._forms(tuple(sorted(w.ut for w in group))).items():
                out.append(dict(kind='FORM', target=target, cost=cost, group=[w.uid for w in group], dist=0.))
        near = {m for v in self.units.values() if v is not u and self._contact(u, v, s.s['couple']['range_m']) for m in v.members}
        for m, (x, y, t) in u.know.last.items():
            if m in u.members or m in near:          # (no rendezvous with a module already within coupling range)
                continue
            pl = u.know.plan.get(m) if self.share_plans else None
            pred = pl is not None and pl[3] >= t          # (as recent as the pose: where it was going then)
            if pred:
                x, y = pl[0], pl[1]
            d = d_to((x, y), .3)
            if math.isfinite(d) and math.dist((u.x, u.y), (x, y)) > .3:
                out.append(dict(kind='RENDEZVOUS', module=m, target=(x, y), age=self.t - t, dist=d, predicted=pred))
        rp = self.rally_point(uid)               # the set's meeting point agreed before the mission: its start
        if math.dist((u.x, u.y), rp) > .5:
            d = d_to(rp, .3)
            if math.isfinite(d):
                out.append(dict(kind='RALLY', target=rp, dist=d))
        return out

    def decision_units(self):
        """Units that must decide now (answers to coupling requests first)."""
        if self.forming:
            self._drive_forms()
        self.pending &= set(self.units)
        return sorted(self.pending, key=lambda x: (x not in self.requests, x))

    def view(self, x, y, th):
        """The camera's footprint from pose (x, y, th): (window slices, boolean mask over the window)."""
        sen = self.sys.s['sensing'];R = sen['camera_range_m'];half = math.radians(sen['camera_fov_deg']) / 2
        g = self.grid;i0, j0 = g.cell_of(x - R, y - R);i1, j1 = g.cell_of(x + R, y + R)
        X, Y = g.X[i0:i1 + 1, j0:j1 + 1], g.Y[i0:i1 + 1, j0:j1 + 1]
        dd = np.hypot(X - x, Y - y);bear = np.abs((np.arctan2(Y - y, X - x) - th + np.pi) % (2 * np.pi) - np.pi)
        return (slice(i0, i1 + 1), slice(j0, j1 + 1)), (dd <= R) & (bear <= half)

    SECTORS = 6

    def sector(self, xy):
        """Which of SECTORS equal angular sectors around the arena's centre xy lies in."""
        return int((math.atan2(xy[1], xy[0]) + math.pi) / (2 * math.pi / self.SECTORS)) % self.SECTORS

    def rally_point(self, uid):
        """Where the set of uid started (its head's start pose): known to all its modules before the mission."""
        fam = uid.split(':')[0];x, y, _ = self.L['robots'][f'{fam}:H'];return (x, y)

    def _group(self, u):
        """u and its own set's units within the coupling range that are free to reconfigure with it."""
        fam = u.uid.split(':')[0];busy = set().union(*(r['mods'] for r in self.forming.values())) if self.forming else set()
        return [u] + sorted((v for vid, v in self.units.items() if vid != u.uid and vid.split(':')[0] == fam and not v.cargo
                             and not set(v.members) & busy
                             and self._contact(u, v, self.sys.s['couple']['range_m']) and vid not in self.requests
                             and (v.option is None or v.option['kind'] in INTERRUPTIBLE + ('PLAN', 'HOLD'))), key=lambda v: v.uid)

    _FORMS = {}

    def _forms(self, cur):
        """Reachable compositions from cur (sorted unit types) with the time of the cheapest way there (Dijkstra over
        compositions: a split costs decouple.duration_s, a coupling its last approach + latch + a short staging run)."""
        key = (id(self.sys), cur)
        if key in Env._FORMS:
            return Env._FORMS[key]
        s = self.sys.s;cp = s['couple'];stand = s['motion'].get('stand_s', 0.)
        def couple_s(fol):
            n = len(fol)
            return cp['join_s'] + sum(self.sys.turn_s(n, v) if k == 'turn' else self.sys.run_s(n, v) for k, v in cp['approach_moves']) + \
                (len(cp['approach_moves']) + 1) * stand + self.sys.run_s(n, .3)
        import heapq
        best = {cur: 0.};todo = [(0., cur)];prev = {}
        while todo:
            c, conf = heapq.heappop(todo)
            if c > best.get(conf, math.inf):
                continue
            nxt = []
            for i, x in enumerate(conf):
                rest = conf[:i] + conf[i + 1:]
                for a, b in s['decouple']['splits'].get(x, []):
                    nxt.append((c + s['decouple']['duration_s'], tuple(sorted(rest + (a, b))), ('dec', x, a, b)))
                for j, y in enumerate(conf):
                    if j != i and (x, y) in self.sys.couple_map:
                        r = tuple(v for k, v in enumerate(conf) if k not in (i, j))
                        nxt.append((c + couple_s(y), tuple(sorted(r + (self.sys.couple_map[(x, y)],))), ('cpl', x, y, self.sys.couple_map[(x, y)])))
            for c2, conf2, step in nxt:
                if c2 < best.get(conf2, math.inf):
                    best[conf2] = c2;prev[conf2] = (conf, step);heapq.heappush(todo, (c2, conf2))
        out = {k: v for k, v in best.items() if k != cur};Env._FORMS[key] = out;Env._FORMP[key] = prev
        return out

    _FORMP = {}

    def _form_path(self, cur, target):
        """The primitive steps of the cheapest way from cur to target: [('dec', x, a, b) | ('cpl', lead, fol, result)]."""
        if cur == target:
            return []
        if target not in self._forms(cur):
            return None
        prev = Env._FORMP[(id(self.sys), cur)];steps = [];conf = target
        while conf != cur:
            conf, step = prev[conf];steps.append(step)
        return steps[::-1]

    def _form_paths(self, cur, target):
        """Every cheapest primitive sequence from cur to target (ties of the composition Dijkstra; tiny spaces)."""
        if cur == target:
            return [[]]
        full = self._forms(cur).get(target)
        if full is None:
            return []
        out = []
        for c2, step, w in self._form_steps(cur):
            rest = 0. if c2 == target else self._forms(c2).get(target)
            if rest is not None and abs(w + rest - full) < 1e-6:
                out += [[step] + p for p in self._form_paths(c2, target)]
        return out

    def _form_steps(self, conf):
        """The primitive steps from a composition: (next composition, step, its estimated seconds)."""
        s = self.sys.s;self._forms(conf);out = []
        prev = Env._FORMP[(id(self.sys), conf)]
        for c2, (c1, step) in prev.items():
            if c1 == conf:
                out.append((c2, step, self._forms(conf)[c2]))
        cp = s['couple'];stand = s['motion'].get('stand_s', 0.)
        couple_s = lambda fol: cp['join_s'] + sum(self.sys.turn_s(len(fol), v) if k == 'turn' else self.sys.run_s(len(fol), v) for k, v in cp['approach_moves']) + \
            (len(cp['approach_moves']) + 1) * stand + self.sys.run_s(len(fol), .3)        # (as in _forms)
        for i, x in enumerate(conf):                          # (steps a cheaper route shadows in the Dijkstra tree)
            rest = conf[:i] + conf[i + 1:]
            for a, b in s['decouple']['splits'].get(x, []):
                c2 = tuple(sorted(rest + (a, b)));step = ('dec', x, a, b)
                if not any(o[1] == step for o in out):
                    out.append((c2, step, s['decouple']['duration_s']))
            for j, y in enumerate(conf):
                if j != i and (x, y) in self.sys.couple_map:
                    r = tuple(v for kk, v in enumerate(conf) if kk not in (i, j));res = self.sys.couple_map[(x, y)]
                    c2 = tuple(sorted(r + (res,)));step = ('cpl', x, y, res)
                    if not any(o[1] == step for o in out):
                        out.append((c2, step, couple_s(y)))
        return out

    def _form_plan(self, u, target, group):
        """Among the cheapest primitive sequences of a FORM, the one whose couplings need the least staging travel: the
        poses each split leaves (the DECOUPLE placement rule) are played forward, and each coupling's follower is costed
        from there to its staging point (path, turns, runs) -- the order of the splits changes where it stands."""
        cur = tuple(sorted(w.ut for w in group));paths = self._form_paths(cur, tuple(sorted(target)))
        if len(paths) < 2:
            return paths[0] if paths else None
        s = self.sys;pitch = s.pitch;cp = s.s['couple']

        def cost(path):
            poses = {w.ut: (w.x, w.y, w.th) for w in group};t = 0.
            for st in path:
                if st[0] == 'dec':
                    x0, y0, th = poses.pop(st[1]);back = (len(st[2]) + .7) * pitch
                    poses[st[2]] = (x0, y0, th);poses[st[3]] = (x0 - back * math.cos(th), y0 - back * math.sin(th), th)
                    continue
                (xl, yl, th), (xf, yf, tf) = poses.pop(st[1]), poses.pop(st[2]);back = len(st[1]) * pitch + cp['stage_m']
                stage = (xl - back * math.cos(th), yl - back * math.sin(th));n = len(st[2]);h = tf
                pts = self.grid.path(s.unit(st[2])['radius_m'], (xf, yf), stage) or [(xf, yf)]
                for p0, p1 in zip(pts, pts[1:]):
                    d = math.dist(p0, p1)
                    if d > 1e-3:
                        h1 = math.atan2(p1[1] - p0[1], p1[0] - p0[0]);t += s.turn_s(n, abs(_wrap(h1 - h))) + s.run_s(n, d);h = h1
                t += s.turn_s(n, abs(_wrap(th - h)));poses[st[3]] = (xl, yl, th)
            return t
        return min(paths, key=cost)

    def _drive_forms(self):
        """couple.form_model 'primitive': a FORM is a decision about the target composition only; its units execute
        the same primitives the rules use (DECOUPLE; COUPLE + ACCEPT with the staging travel, room check, approach,
        latch and its success draw), each with its decision time, independent steps in parallel. A unit that no
        remaining step needs leaves at once; failures retry; six failure ends of its own units (about three attempts)
        or 10 min end the FORM where it is."""
        for fam, rec in list(self.forming.items()):
            units = [w for w in self.units.values() if set(w.members) & rec['mods']]
            cur = tuple(sorted(w.ut for w in units));paths = self._form_paths(cur, rec['target']);plan = rec.get('plan') or []
            path = next((q for q in paths if q == plan[len(plan) - len(q):]), paths[0]) if paths else None   # (the planned order)
            if path is not None and path and rec['fails'] < 6 and self.t <= rec['t0'] + 600.:
                need = {t for st in path for t in ((st[1],) if st[0] == 'dec' else (st[1], st[2]))}
                idle = {w.ut: w for w in units if w.option is None and not w.phases}     # (unit types are unique in a set)
                for t, w in list(idle.items()):
                    req = self.requests.get(w.uid)
                    if t not in need:                                          # done: it leaves the FORM now
                        rec['mods'] -= set(w.members);tg = list(rec['target']);tg.remove(t);rec['target'] = tuple(tg)
                        self.pending.add(w.uid);del idle[t]
                    elif req and req['from'] in self.units and set(self.units[req['from']].members) <= rec['mods']:
                        del idle[t];self.act(w.uid, dict(kind='ACCEPT', partner=req['from']))
                for st in path:
                    ins = (st[1],) if st[0] == 'dec' else (st[1], st[2])
                    if all(t in idle for t in ins):
                        ws = [idle.pop(t) for t in ins]
                        self.act(ws[0].uid, dict(kind='DECOUPLE', into=(st[2], st[3])) if st[0] == 'dec' else
                                 dict(kind='COUPLE', partner=ws[1].uid, lead=ws[0].uid, result=st[3]))
                for w in idle.values():                                        # (waiting for a partner's step)
                    self.pending.discard(w.uid)
                continue
            del self.forming[fam]                                              # reached, or given up where it is
            for w in units:
                if w.option is None and not w.phases:
                    self.pending.add(w.uid)
            self.cool[fam] = self.t + self.sys.s['couple'].get('form_cooldown_s', 0.)
            self.log.append((round(self.t, 1), rec['by'], 'FORMED' if cur == rec['target'] else 'FORM_FAILED', '+'.join(rec['goal'])))

    def _do_form(self, u):
        """End of a FORM: the group's units are replaced by the target composition (the unit holding the decider's root
        module where the decider stands, the others behind it on its axis), sharing the group's merged knowledge."""
        o = u.option;group = [self.units[g] for g in o['group'] if g in self.units];fam = u.uid.split(':')[0]
        know = group[0].know.copy()
        for w in group[1:]:
            know.merge_from(w.know, 0., self.t)
        know.dead[:] = False;x, y, th = u.x, u.y, u.th;c, sn = math.cos(th), math.sin(th)
        for w in group:
            w.option = None;w.phases = [];w.motion = [];self.units.pop(w.uid, None);self.pending.discard(w.uid)
        root = u.members[0].split(':')[1];back = 0.;new = []
        for t in sorted(o['target'], key=lambda t: (root not in t, t)):
            ms = [f'{fam}:{L}' for L in t];nu = Unit(ms[0], ms, t, (x - back * c, y - back * sn, th), know.copy())
            back += (len(ms) + .7) * self.sys.pitch;self.units[nu.uid] = nu;new.append(nu)
        for w in new:
            for m in w.members:
                for v in new:
                    v.know.last[m] = (w.x, w.y, self.t)
        self.pending |= {w.uid for w in new};self.stats['forms'] = self.stats.get('forms', 0) + 1
        self.cool[fam] = self.t + self.sys.s['couple'].get('form_cooldown_s', 0.)   # no new FORM for this set for a while
        self.log.append((round(self.t, 1), u.uid, 'FORMED', '+'.join(o['target'])))

    def _begin_form(self, u, target, group):
        """A FORM of group to target, executed by primitives (_drive_forms)."""
        for w in group:
            self._cancel(w) if w is not u else None;self.pending.discard(w.uid);w.option = None;w.phases = [];w.motion = []
        fam = u.uid.split(':')[0]
        self.forming[fam] = dict(target=tuple(sorted(target)), goal=tuple(sorted(target)), mods={m for w in group for m in w.members},
                                 t0=self.t, by=u.uid, fails=0, plan=None)
        if self.sys.s['couple'].get('form_plan'):
            self.forming[fam]['plan'] = self._form_plan(u, target, group)
        self._drive_forms()

    def _merge_goto(self, u, xy):
        self._plan_travel(u, xy, 0.);u.phases = [dict(kind='travel', end=u.motion[-1][1] if u.motion else self.t)]

    def _merge_where(self, u):
        """Where the MERGE partner is believed to be: its shared plan if as recent as its pose, else its last pose."""
        m = u.option['module'];x, y, t = u.know.last.get(m, (u.x, u.y, -1.))
        pl = u.know.plan.get(m) if self.share_plans else None
        return (pl[0], pl[1]) if pl is not None and pl[3] >= t else (x, y)

    def _merge_try(self, u):
        """A MERGE within coupling range of its partner: the FORM starts if the partner's unit can join (free, in an
        interruptible option or holding), else the unit waits for it, up to 3 min from its decision."""
        o = u.option;group = self._group(u);part = next((w for w in group if o['module'] in w.members), None)
        if part is None:
            if not u.phases or u.phases[0]['kind'] != 'wait':
                u.motion = [];u.phases = [dict(kind='wait', end=self.t + 2.)]
            return
        target = tuple(sorted(list(o['target']) + [w.ut for w in group if w is not u and w is not part]))
        if target not in self._forms(tuple(sorted(w.ut for w in group))):
            return self._end(u, 'STALE')
        self._begin_form(u, target, group)

    def _merge_hold(self, u, v):
        """Within radio range of its MERGE partner (not yet within coupling range): the partner is asked to hold (if it
        is free or in an interruptible option, carries nothing and answers no request), and the unit heads for where
        the partner is now (re-planned at most every 5 s)."""
        if (v.option is None or v.option['kind'] in INTERRUPTIBLE) and not v.cargo and v.uid not in self.requests:
            self._cancel(v);self.pending.discard(v.uid);v.option = dict(kind='HOLD', by=u.uid);v.phases = [dict(kind='wait', end=self.t + 20.)]
        dest = u.motion[-1][3][:2] if u.motion else (u.x, u.y)
        if math.dist(dest, (v.x, v.y)) > .5 and self.t - u.option['replan'] >= 5.:
            u.option['replan'] = self.t;self._merge_goto(u, (v.x, v.y))

    def _refuse(self, a, b):
        """A refused (or unanswered) request: the same two units, as they are, do not ask again for couple.retry_s."""
        self.refused[frozenset(((a.uid, a.ut), (b.uid, b.ut)))] = self.t + self.sys.s['couple'].get('retry_s', 0.)

    def _contact(self, u, v, r=None):
        """Within r (default: radio range) between any two members."""
        r = self.r_comm if r is None else r
        if math.isinf(r):
            return True
        p, q = u.member_xy(self.sys.pitch), v.member_xy(self.sys.pitch)
        return min(math.dist(a, b) for a in p for b in q) <= r

    def component(self, uid):
        """The units uid can exchange knowledge with now, directly or relayed: its connected component of the contact
        graph (units within radio range of each other, over which _contacts merges knowledge hop by hop), uid first,
        then in the order of self.units. A docked train is one unit (its members share by wire)."""
        seen = {uid};todo = [self.units[uid]]
        while todo:
            u = todo.pop()
            for vid, v in self.units.items():
                if vid not in seen and self._contact(u, v):
                    seen.add(vid);todo.append(v)
        return [uid] + [vid for vid in self.units if vid in seen and vid != uid]

    # ------------------------------------------------------------------ acting
    def act(self, uid, c):
        u = self.units[uid];s = self.sys;kind = c['kind']
        self.pending.discard(uid)
        if kind in ('ACCEPT', 'REJECT'):
            req = self.requests.pop(uid);a = self.units.get(req['from'])
            if kind == 'REJECT' or a is None or a.option is None or a.option.get('kind') != 'COUPLE_WAIT':
                if a is not None and a.option and a.option.get('kind') == 'COUPLE_WAIT':
                    self._refuse(a, u);self._end(a, 'REFUSED')
                self._end(u, 'REJECTED') if u.option is None else None
                return
            self._cancel(u)                       # (its own decision under way, if any, is dropped)
            lead, fol = (a, u) if req['lead'] == a.uid else (u, a)
            if s.couple_map.get((lead.ut, fol.ut)) != req['result']:      # (types changed since the request)
                self._end(a, 'REFUSED');self._end(u, 'REJECTED') if u.option is None else None;return
            self._cancel(a)
            # B0 m2.dock: the follower drives to its staging pose (its front stage_m behind the leader's rear, on its
            # axis, turned onto its heading), makes the last approach and latches; the leader holds still
            cp = s.s['couple'];back = lead.n * s.pitch + cp['stage_m'];th = lead.th;c_, s_ = math.cos(th), math.sin(th)
            rl, rf = s.unit(lead.ut)['radius_m'], s.unit(fol.ut)['radius_m'];gl, gf = self.grid.graph(rl), self.grid.graph(rf)
            for sh in (0., .1, -.1, .2, -.2, .3, .4, .5, .6, .8, 1.):   # no room behind: the leader pulls along its axis first
                lp = (lead.x + sh * c_, lead.y + sh * s_);stage = (lp[0] - back * c_, lp[1] - back * s_)
                # (where the leader stands needs no test: the grid's discretization may call it occupied)
                moved_ok = sh == 0. or gl['free'][self.grid.cell_of(*lp)] and self.grid.clear_line(
                    gl['free'], (lead.x + .1 * math.copysign(c_, sh), lead.y + .1 * math.copysign(s_, sh)), lp)
                if moved_ok and gf['free'][self.grid.cell_of(*stage)] and self.grid.path(rf, (fol.x, fol.y), stage) is not None:
                    break
            else:               # v2 review fix (11-23, V2_LOG_KO.md 11.3 E4): no room behind the leader -- the two do not
                self.refused[frozenset(((a.uid, a.ut), (u.uid, u.ut)))] = self.t + NO_WAY_S   # ask again for NO_WAY_S
                self._end(a, 'NO_WAY');self._end(u, 'NO_WAY');return                          # (was: every 3 s until REGROUP_S)
            for w in (lead, fol):
                w.option = dict(kind='COUPLING', lead=lead.uid, fol=fol.uid, result=req['result'])
            pulled = self.t
            if sh:              # ponytail: B0 picks a merge spot with room instead (policy level); a straight pull here
                dt = s.run_s(lead.n, abs(sh)) + s.s['motion'].get('stand_s', 0.);pulled = self.t + dt
                lead.motion = [(self.t, pulled, (lead.x, lead.y, th), (lp[0], lp[1], th))]
            self._plan_travel(fol, stage, 0., face=lambda x, y: th)
            arrive = max(pulled, fol.motion[-1][1] if fol.motion else self.t)
            last = sum(s.turn_s(fol.n, v) if k == 'turn' else s.run_s(fol.n, v) for k, v in cp['approach_moves']) + \
                len(cp['approach_moves']) * s.s['motion'].get('stand_s', 0.)
            end = arrive + last + cp['join_s']
            fol.phases = [dict(kind='travel', end=arrive), dict(kind='couple', end=end)]
            lead.phases = ([dict(kind='travel', end=pulled)] if sh else []) + [dict(kind='couple', end=end)]
            return
        if kind == 'ACQUIRE':
            u.know.claims[c['obj']] = (uid, self.t)          # claimed when decided
        ds = s.s.get('decision_s_by_kind', {}).get(kind, s.s.get('decision_s', 0.))   # path planning dominates (B0 PLAN_S)
        if kind == 'RENDEZVOUS' and any(c['module'] in v.members and self._contact(u, v) for v in self.units.values() if v is not u):
            ds = s.s.get('decision_s_by_kind', {}).get('WAIT', ds)              # (a partner in contact: no path planning to speak of)
        if ds > 0:
            u.option = dict(kind='PLAN', then=c);u.phases = [dict(kind='plan', end=self.t + ds)];return
        self._start(u, c)

    def _start(self, u, c):
        s = self.sys;kind = c['kind'];uid = u.uid
        if kind == 'WAIT':
            u.option = dict(kind='WAIT');u.phases = [dict(kind='wait', end=self.t + 10.)];return
        if kind == 'COUPLE':
            if c['partner'] not in self.units:                # it coupled with another meanwhile
                return self._end(u, 'PARTNER_GONE')
            v = self.units[c['partner']]          # a request reaches a partner still deciding (it answers instead)
            if v.option and v.option['kind'] not in INTERRUPTIBLE + ('PLAN',) or c['partner'] in self.requests:
                self._end(u, 'PARTNER_BUSY');return
            lead, fol = (u, v) if c['lead'] == uid else (v, u)   # what the two make now (either may have changed
            res = s.couple_map.get((lead.ut, fol.ut))             # while this one decided)
            if res is None or u.cargo or v.cargo or not self._contact(u, v, s.s['couple']['range_m']):
                return self._end(u, 'STALE')
            u.option = dict(kind='COUPLE_WAIT', partner=v.uid);u.phases = [dict(kind='wait', end=self.t + 15.)]
            self.requests[v.uid] = dict(**{'from': uid}, lead=lead.uid, result=res)
            self.pending.add(v.uid);return
        if kind == 'FORM':
            group = self._group(u)                             # the same group as when decided, or it is stale
            if sorted(w.uid for w in group) != sorted(c['group']) or c['target'] not in self._forms(tuple(sorted(w.ut for w in group))):
                return self._end(u, 'STALE')
            if s.s['couple'].get('form_model', 'macro') == 'primitive':
                return self._begin_form(u, c['target'], group)
            for w in group[1:]:
                self._cancel(w);self.pending.discard(w.uid);w.option = dict(kind='FORMING', by=uid)
            u.option = dict(kind='FORM', target=c['target'], group=c['group'])
            u.phases = [dict(kind='form', end=self.t + self._forms(tuple(sorted(w.ut for w in group)))[c['target']])];return
        if kind == 'MERGE':                                   # meet-to-merge: to the partner, then a FORM on contact
            u.option = dict(kind='MERGE', module=c['module'], target=tuple(sorted(c['target'])), t0=self.t, tries=0, replan=self.t)
            return self._merge_goto(u, c['xy'])
        if kind == 'DECOUPLE':
            if u.cargo or tuple(c['into']) not in [tuple(x) for x in s.s['decouple']['splits'].get(u.ut, [])]:
                return self._end(u, 'STALE')
            u.option = dict(kind='DECOUPLE', into=c['into']);u.phases = [dict(kind='decouple', end=self.t + s.s['decouple']['duration_s'])];return
        # travel options
        face = None                                           # f(x, y) -> heading the option ends in
        if kind == 'EXPLORE':
            dest = c['target'];stop = .5;after = [dict(kind='look', dir_to=dest, end_dt=s.s['sensing']['look_s'])]
            face = lambda x, y, d=dest: math.atan2(d[1] - y, d[0] - x)
        elif kind == 'ACQUIRE':
            rec = u.know.objs[c['obj']]['xy'];stop = 0.
            ths = [t for t in self.approaches(c['obj'], u.ut) if t is not None]
            if ths:
                here = math.atan2(rec[1] - u.y, rec[0] - u.x)
                sd = s.s['acquire']['standoff_m'];rad = s.unit(u.ut)['radius_m']
                th = min(ths, key=lambda t: abs(_wrap(t - here)))   # the face toward it; another if that start is cut off
                if math.isinf(self.grid.reach(rad, (u.x, u.y), (rec[0] - sd * math.cos(th), rec[1] - sd * math.sin(th)), .3)) and c.get('th') in ths:
                    th = c['th']
                dest = (rec[0] - sd * math.cos(th), rec[1] - sd * math.sin(th));face = lambda x, y, th=th: th
            else:
                dest = rec;stop = s.s['acquire']['standoff_m']
                face = lambda x, y, d=rec: math.atan2(d[1] - y, d[0] - x)
            after = [dict(kind='look', dir_to=rec, end_dt=s.s['sensing']['look_s']), dict(kind='acquire', obj=c['obj'], end_dt=s.s['acquire']['duration_s'])]
            align = s.s['acquire'].get('align_s', {}).get(str(min(u.n, 3)), 0.)   # lining up on a face line (calibrated)
            if align > 0:
                after.insert(0, dict(kind='align', end_dt=align))
        elif kind == 'DELIVER':
            dest = u.know.goal['xy'];stop = s.s['release']['standoff_m'];after = [dict(kind='release', end_dt=s.s['release']['duration_s'])]
            if self.ring:                                     # along the bearing B0 would lay this line, at its gap
                b, kind = ring.bearing(self, u);c = dict(c, bearing=b, gap=kind)   # (ring.bearing)
                if b is not None and ring.RESERVE:
                    self.reserved[u.uid] = (b, tuple(self.objects[o]['cls'] for o in u.cargo), len(u.ut), kind)
                if b is not None and kind == 'far' and ring._refined(self):   # (laid out at the far gap: the carrier
                    cargo = [self.objects[o]['cls'] for o in u.cargo]           #  stands as far out)
                    d = max(stop, ring.far_gap(ring.lay_n(cargo, len(u.ut)), cargo[-1], ring._radius(self)) + s.unit(u.ut)['length_m'] / 2)
                else:
                    d = stop
                at = None if b is None else (dest[0] + d * math.cos(b), dest[1] + d * math.sin(b))
                if at is not None and self.grid.path(s.unit(u.ut)['radius_m'], (u.x, u.y), at):
                    dest, stop = at, 0.
            if s.s['release'].get('backing', False):         # the rear toward the goal (B0: Unload backs to the tower)
                face = lambda x, y, d=dest: math.atan2(y - d[1], x - d[0])
        elif kind == 'INSPECT':
            rec = u.know.goal_unknown if c['obj'] == 'goal' else u.know.objs[c['obj']]
            if rec is None:                                   # named meanwhile (news while deciding)
                return self._end(u, 'STALE')
            rec['tries'] = rec.get('tries', 0) + 1
            dest, b = self._viewpoint(u, rec['xy'], rec.get('views', ()))
            rec['views'] = rec.get('views', ()) + (b,)      # (a tuple: records are copied shallowly between units)
            stop = 0.;after = [dict(kind='look', dir_to=rec['xy'], end_dt=s.s['sensing']['look_s'])]
            face = lambda x, y, d=rec['xy']: math.atan2(d[1] - y, d[0] - x)
        elif kind in ('RENDEZVOUS', 'RALLY'):
            dest = c['target'];stop = .0;after = []
        else:
            raise ValueError(kind)
        u.option = dict(c)
        self._plan_travel(u, dest, stop, face)
        u.phases = [dict(kind='travel', end=u.motion[-1][1] if u.motion else self.t)] + after

    def _viewpoint(self, u, xy, views=(), apart=math.radians(50.)):
        """Where to look at xy from (B0 inspect: where the camera sees it, the cheapest way there, each look from
        apart or more off the bearings it was looked from before): the reachable free point with line of sight,
        nearest by path; with none apart, the one farthest off them. Returns (point, its bearing from xy)."""
        sd = self.sys.s['sensing']['inspect_standoff_m'];rad = self.sys.unit(u.ut)['radius_m'];g = self.grid.graph(rad)
        best, fallback = None, None
        for k in range(12):
            b = k * math.pi / 6;off = min([abs(_wrap(b - v)) for v in views], default=math.pi)
            for d in (sd, sd + .2, sd - .15):
                p = (xy[0] + d * math.cos(b), xy[1] + d * math.sin(b))
                if not (abs(p[0]) < self.grid.sx / 2 and abs(p[1]) < self.grid.sy / 2 and g['free'][self.grid.cell_of(*p)]
                        and self.grid.visible(p, xy)):
                    continue
                cost = self.grid.reach(rad, (u.x, u.y), p, .05)
                if math.isfinite(cost):
                    if off >= apart and (best is None or cost < best[0]):
                        best = (cost, p, b)
                    if fallback is None or off > fallback[0]:
                        fallback = (off, p, b)
                    break
        if best:
            return best[1], best[2]
        if fallback:
            return fallback[1], fallback[2]
        b = math.atan2(u.y - xy[1], u.x - xy[0])
        return (xy[0] + sd * math.cos(b), xy[1] + sd * math.sin(b)), b

    def _plan_travel(self, u, dest, stop, face=None):
        """Turn and run along the path (runs of at most max_run_m), every motion ending in a stand; face: the heading
        to end in (an in-place turn at the end)."""
        s = self.sys;rad = s.unit(u.ut)['radius_m'];stand = s.s['motion'].get('stand_s', 0.);kind = u.option['kind']
        path = self.grid.path(rad, (u.x, u.y), dest) or [(u.x, u.y)]
        # stop `stop` m short of the destination along the path, facing it
        if stop > 0 and len(path) > 1:
            total = 0.;pts = [path[0]]
            for a, b in zip(path, path[1:]):
                seg = math.dist(a, b)
                if math.dist(b, dest) <= stop:
                    rem = max(0., math.dist(a, dest) - stop) if math.dist(a, dest) > stop else 0.
                    f = min(1., rem / seg) if seg > 1e-9 else 0.
                    pts.append((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])));break
                pts.append(b)
            path = pts
        t = self.t;th = u.th;pose = (u.x, u.y, u.th);u.motion = []
        for a, b in zip(path, path[1:]):
            seg = math.dist(a, b)
            if seg < 1e-3:
                continue
            h = math.atan2(b[1] - a[1], b[0] - a[0]);t, th = self._turn(u, t, pose[:2], th, h, kind, stand)
            mr = s.s['motion'].get('max_run_m') or seg;k = max(1, math.ceil(seg / mr - 1e-9))
            for q in range(k):          # runs of at most max_run, each ending in a stand (scan + look)
                p0 = (a[0] + (b[0] - a[0]) * q / k, a[1] + (b[1] - a[1]) * q / k, h)
                p1 = (a[0] + (b[0] - a[0]) * (q + 1) / k, a[1] + (b[1] - a[1]) * (q + 1) / k, h)
                dt = s.run_s(u.n, seg / k) + stand;u.motion.append((t, t + dt, p0, p1));t += dt
                m = self.moves[(u.ut, kind, 'run')];m[0] += 1;m[1] += seg / k;m[2] += dt
            pose = (b[0], b[1], h)
        if face is not None:
            x, y = pose[:2] if len(path) > 1 else (u.x, u.y)
            t, th = self._turn(u, t, (x, y), th, face(x, y), kind, stand)

    def _turn(self, u, t, xy, th, h, kind, stand):
        dt = self.sys.turn_s(u.n, _wrap(h - th))
        if dt > 0:
            dt += stand
            u.motion.append((t, t + dt, (xy[0], xy[1], th), (xy[0], xy[1], h)))
            m = self.moves[(u.ut, kind, 'turn')];m[0] += 1;m[1] += abs(_wrap(h - th));m[2] += dt
        return t + dt, h

    def _cancel(self, u):
        self.reserved.pop(u.uid, None)
        if u.option and u.option['kind'] in INTERRUPTIBLE:
            p = u.pose_at(self.t);u.x, u.y, u.th = p
        u.option = None;u.phases = [];u.motion = []

    INSTANT = ('PARTNER_BUSY', 'REFUSED', 'REJECTED', 'NO_ANSWER', 'PARTNER_GONE', 'STALE', 'NO_WAY')
    BLOCK = 5               # exploration blocks: 5 x 5 cells (0.5 m)

    def _end(self, u, code=None):
        self.reserved.pop(u.uid, None)
        if code and code not in ('OK',):
            self.stats['failures'][code] = self.stats['failures'].get(code, 0) + 1
            for r in self.forming.values():             # (a FORM counts only its own units' failures)
                if set(u.members) & r['mods']:
                    r['fails'] += 1
        if u.option:
            self.log.append((round(self.t, 1), u.uid, u.option['kind'], code))
        u.option = None;u.phases = [];u.motion = []
        if code in self.INSTANT:          # a refusal costs a short wait: no zero-time decision loops
            u.option = dict(kind='WAIT');u.phases = [dict(kind='wait', end=self.t + 2.)];return
        self.pending.add(u.uid)

    # ------------------------------------------------------------------ phases
    def _look(self, u, dir_to):
        sen = self.sys.s['sensing'];x, y = u.x, u.y
        th = math.atan2(dir_to[1] - y, dir_to[0] - x) if math.dist((x, y), dir_to) > .05 else u.th
        u.th = th;R = sen['camera_range_m'];half = math.radians(sen['camera_fov_deg']) / 2
        sl, view = self.view(x, y, th)
        if self.look_hook:
            self.look_hook(u, sl, view)
        u.know.looked[sl] |= view
        if self.ring and math.dist((x, y), self.goal_xy) <= ring._radius(self) + R:      # (near the tower: it sees the lines laid)
            u.know.laid += [line for line in self.laid if line not in u.know.laid]
        found = False
        for o, ob in enumerate(self.objects):
            if ob['state'] == 'floor' and self._sees(x, y, th, ob['xy'], ob['shade'], R, half, ('see', u.uid, o)):
                r = u.know.objs.get(o)
                if r is None or r['state'] != 'floor' or r['cls'] is None or r['t'] < self.t:
                    found = found or r is None or r['cls'] is None
                    u.know.objs[o] = dict(xy=tuple(ob['xy'] + self._normal2(sen['record_sigma_m'], 'rec', u.uid, o)), t=self.t,
                                          cls=ob['cls'], err=sen['record_sigma_m'], state='floor')
        for o, r in list(u.know.objs.items()):     # a record whose object is not where it was seen: gone
            if isinstance(o, str):
                continue
            ob = self.objects[o]
            if r['state'] == 'floor' and ob['state'] != 'floor' and math.dist((x, y), r['xy']) <= R and \
                    abs(_wrap(math.atan2(r['xy'][1] - y, r['xy'][0] - x) - th)) <= half and self.grid.visible((x, y), r['xy']):
                r.update(state='gone', t=self.t)             # (seen empty: in range, in view and not hidden)
        for k, p in enumerate(self.suspects):
            r = u.know.objs.get('s%d' % k)
            if r and r['state'] == 'floor' and math.dist((x, y), p) <= R and abs(_wrap(math.atan2(p[1] - y, p[0] - x) - th)) <= half \
                    and self.grid.visible((x, y), p):
                r.update(state='gone', t=self.t)
        if self._sees(x, y, th, self.goal_xy, self.goal_shade, R, half, ('see', u.uid, 'goal')):
            found = found or u.know.goal is None
            u.know.goal = dict(xy=self.goal_xy, t=self.t, err=sen['record_sigma_m']);u.know.goal_unknown = None
        return found

    def scan_occ(self, u, x, y):
        """The unit's lidar sweep from (x, y): the first static obstacle cell on each ray within range enters its own map."""
        R = self.sys.s['sensing'].get('lidar_range_m', 0.)
        if R <= 0.:
            return
        di, dj = lidar_rays(R, self.grid.cell);i0, j0 = self.grid.cell_of(x, y);nx, ny = self.grid.static.shape
        I, J = i0 + di, j0 + dj;out = (I < 0) | (I >= nx) | (J < 0) | (J >= ny)
        I, J = np.clip(I, 0, nx - 1), np.clip(J, 0, ny - 1);hit = self.grid.static[I, J] | out
        has = hit.any(1);first = hit.argmax(1);r = np.flatnonzero(has)
        hi, hj = I[r, first[r]], J[r, first[r]];k = u.know
        if (~k.occ[hi, hj]).any():
            k.occ[hi, hj] = True;k.occ_ver += 1
        swept = np.arange(I.shape[1])[None] < np.where(has, first, I.shape[1])[:, None]   # (C1: the cells before each ray's hit)
        ii, jj = I[swept], J[swept];k.swept[ii, jj] = np.minimum(k.swept[ii, jj] + 1, LIDAR_HITS)   # (one per scan)

    def _lidar(self):
        """Each unit's lidar registers boxes and the tower within range as unidentified records (no class)."""
        R = self.sys.s['sensing'].get('lidar_range_m', 0.)
        for u in self.units.values():
            self.scan_occ(u, u.x, u.y)
            for o, ob in enumerate(self.objects):
                if ob['state'] != 'floor' or o in u.know.objs or math.dist((u.x, u.y), ob['xy']) > R:
                    continue
                if self.grid.visible((u.x, u.y), ob['xy']):
                    u.know.objs[o] = dict(xy=ob['xy'], t=self.t, cls=None, err=.03, state='floor', tries=0)
                    if u.option and u.option['kind'] in INTERRUPTIBLE:
                        self._cancel(u);self._end(u, 'NEW_OBJECT')
            for k, p in enumerate(self.suspects):
                key = 's%d' % k
                if key not in u.know.objs and math.dist((u.x, u.y), p) <= R and self.grid.visible((u.x, u.y), p):
                    u.know.objs[key] = dict(xy=p, t=self.t, cls=None, err=.03, state='floor', tries=0)
            if u.know.goal is None and u.know.goal_unknown is None and math.dist((u.x, u.y), self.goal_xy) <= R \
                    and self.grid.visible((u.x, u.y), self.goal_xy):
                u.know.goal_unknown = dict(xy=self.goal_xy, t=self.t, err=.03, tries=0)

    def _rand(self, *key):
        """A uniform draw. Normally the episode's stream; with common random numbers (self.crn set: branch rollouts)
        a hash of the event and its occurrence count, so the same event (the n-th look of a unit at an object, its
        n-th acquire attempt, ...) draws the same number in every branch and the branches differ by the decision."""
        if self.crn is None:
            return self.rng.random()
        n = self.crn_n.get(key, 0);self.crn_n[key] = n + 1
        x = (zlib.crc32(repr((self.crn, n) + key).encode()) + 0x9E3779B97F4A7C15) & 0xFFFFFFFFFFFFFFFF   # (splitmix64)
        x = ((x ^ (x >> 30)) * 0xBF58476D1CE4E5B9) & 0xFFFFFFFFFFFFFFFF;x = ((x ^ (x >> 27)) * 0x94D049BB133111EB) & 0xFFFFFFFFFFFFFFFF
        return ((x ^ (x >> 31)) >> 11) / float(1 << 53)

    def _normal2(self, sigma, *key):
        """Two normal draws (record error): the stream, or Box-Muller on two event draws."""
        if self.crn is None:
            return self.rng.normal(0, sigma, 2)
        r = math.sqrt(-2. * math.log(max(1e-12, self._rand(*key, 'r'))));a = 2. * math.pi * self._rand(*key, 'a')
        return np.array([r * math.cos(a), r * math.sin(a)]) * sigma

    def _sees(self, x, y, th, p, shade, R, half, key=('see',)):
        if math.dist((x, y), p) > R or abs(_wrap(math.atan2(p[1] - y, p[0] - x) - th)) > half:
            return False
        sen = self.sys.s['sensing']
        if shade is not None and abs(_wrap(math.atan2(y - p[1], x - p[0]) - shade)) <= math.radians(sen['shade_arc_deg']) / 2:
            return False
        return self._rand(*key) < sen['p_detect'] and self.grid.visible((x, y), p)

    def _phase_done(self, u, ph):
        s = self.sys;k = ph['kind']
        if k == 'plan':
            c = u.option['then'];u.option = None;u.phases = []
            return self._start(u, c)
        if k == 'travel':
            if u.motion:
                u.x, u.y, u.th = u.motion[-1][3]
            u.motion = []
            if u.option['kind'] in ('RENDEZVOUS', 'RALLY'):
                return self._end(u, 'ARRIVED')
            if u.option['kind'] == 'MERGE':                   # arrived where the partner was believed to be
                xy = self._merge_where(u)
                if u.option['tries'] < 3 and math.dist(xy, (u.x, u.y)) > .5:
                    u.option['tries'] += 1;return self._merge_goto(u, xy)
                return self._end(u, 'ARRIVED')
        elif k == 'look':
            self._look(u, ph['dir_to'])
            if u.option['kind'] == 'EXPLORE':
                bi, bj = u.option['block'];B = self.BLOCK;sl = (slice(bi, bi + B), slice(bj, bj + B))
                un = ~u.know.occ[sl] & ~u.know.looked[sl] & ~u.know.dead[sl]
                if int(un.sum()) >= u.option['cells']:
                    u.know.dead[sl] |= un
        elif k == 'acquire':
            o = ph['obj'];ob = self.objects[o];self.attempts[u.ut] += 1
            u.know.claims.pop(o, None)
            seen = ob['state'] == 'floor' and math.dist((u.x, u.y), ob['xy']) <= s.s['acquire']['standoff_m'] + .45
            if not seen:
                u.know.objs[o] = dict(u.know.objs[o], state='gone', t=self.t);return self._end(u, 'NOT_FOUND')
            if self._rand('acq', u.uid, o) >= s.s['acquire']['success']:
                return self._end(u, 'ACQUIRE_FAILED')
            u.t_load = self.t if not u.cargo else u.t_load
            ob.update(state='aboard', holder=u.uid);u.cargo.append(o);u.know.objs[o] = dict(u.know.objs[o], state='gone', t=self.t)
            self._update_map()
            self.stats['acquires'] += 1
        elif k == 'release':
            if self._rand('rel', u.uid) >= s.s['release']['success']:
                return self._end(u, 'RELEASE_FAILED')
            if self.ring:                                     # the line laid blocks the bearings near it (ring.free)
                g = self.goal_xy;b = u.option.get('bearing')
                self.laid.append((math.atan2(u.y - g[1], u.x - g[0]) if b is None else b,
                                  tuple(self.objects[o]['cls'] for o in u.cargo), len(u.ut), u.option.get('gap') or 'far'))
                u.know.laid.append(self.laid[-1])            # (it knows its own line)
                self.reserved.pop(u.uid, None)
            for o in u.cargo:
                self.objects[o].update(state='delivered', holder=None)
            self.stats['delivers'] += len(u.cargo);u.cargo = []
        elif k == 'wait':
            if u.option['kind'] == 'MERGE':                   # near a busy partner: wait for it
                if self.t - u.option['t0'] < 180.:
                    u.phases = [dict(kind='wait', end=self.t + 2.)];return
                return self._end(u, 'MERGE_TIMEOUT')
            if u.option['kind'] == 'COUPLE_WAIT':
                v = self.requests.pop(u.option['partner'], None)
                self.pending.discard(u.option['partner']) if v else None
                if u.option['partner'] in self.units:
                    self._refuse(u, self.units[u.option['partner']])
                return self._end(u, 'NO_ANSWER')
        elif k == 'couple':
            o = u.option          # whichever of the pair comes first resolves both
            lead, fol = self.units.get(o['lead']), self.units.get(o['fol'])
            if lead is None or fol is None:
                return self._end(u, 'COUPLE_FAILED')
            if self._rand('cpl', lead.uid) >= s.s['couple']['success']:
                self._end(lead, 'COUPLE_FAILED');self._end(fol, 'COUPLE_FAILED');return
            k2 = lead.know.copy();k2.merge_from(fol.know, 0., self.t);k2.dead |= fol.know.dead
            nu = Unit(lead.uid, lead.members + fol.members, o['result'], (lead.x, lead.y, lead.th), k2)
            for m in nu.members:
                nu.know.last[m] = (nu.x, nu.y, self.t)
            for w in (lead, fol):        # the old objects end here (the loop must not see their phase again)
                w.option = None;w.phases = [];w.motion = []
            del self.units[fol.uid];self.pending.discard(fol.uid);self.units[lead.uid] = nu
            self.stats['couples'] += 1;self.log.append((round(self.t, 1), lead.uid, 'COUPLED', o['result']))
            self.pending.add(nu.uid);return
        elif k == 'form':
            return self._do_form(u)
        elif k == 'decouple':
            a, b = u.option['into'];na = len(a)
            lead_m, fol_m = u.members[:na], u.members[na:]
            c, sn = math.cos(u.th), math.sin(u.th);back = (len(lead_m) + .7) * s.pitch
            lu = Unit(lead_m[0], lead_m, a, (u.x, u.y, u.th), u.know.copy())
            fu = Unit(fol_m[0], fol_m, b, (u.x - back * c, u.y - back * sn, u.th), u.know.copy())
            u.option = None;u.phases = [];u.motion = []
            del self.units[u.uid];self.units[lu.uid] = lu;self.units[fu.uid] = fu
            for w in (lu, fu):
                w.know.dead[:] = False
                for m in w.members:
                    lu.know.last[m] = fu.know.last[m] = (w.x, w.y, self.t)
            self.pending |= {lu.uid, fu.uid};self.stats['decouples'] += 1
            self.log.append((round(self.t, 1), u.uid, 'DECOUPLED', (a, b)));return
        u.phases.pop(0)
        if u.phases:
            nxt = u.phases[0]
            key = self._spot(u, nxt)
            if key is not None:                               # the work spot is taken: wait until it is free
                who, until = self.busy.get(key, (None, 0.))
                if who is not None and who != u.uid and who in self.units and until > self.t:
                    u.phases.insert(0, dict(kind='wait', end=until));return
                self.busy[key] = (u.uid, self.t + nxt.get('end_dt', 0.))
            if 'end_dt' in nxt:
                nxt['end'] = self.t + nxt['end_dt']
        else:
            self._end(u, 'OK')

    def _spot(self, u, ph):
        """The work spot a phase occupies (one unit at a time): a box being aligned on / acquired / inspected, or the
        tower's unloading place. None for phases that occupy no spot."""
        if not self.sys.s['couple'].get('spot_exclusive', True) or u.option is None:
            return None
        k, o = ph['kind'], u.option.get('kind')
        if k in ('align', 'acquire') or (k == 'look' and o == 'INSPECT'):
            return ('obj', u.option.get('obj'))
        if k == 'release':
            return ('goal',)
        return None

    # ------------------------------------------------------------------ time
    def searched(self, uid, cs=None):
        """v2 (11-23, user: search complete = all reachable floor seen; V2_DESIGN_KO.md 9 pitfall 1): nothing is left for
        uid to look at as it knows -- no EXPLORE candidate (reachable unlooked floor on its own map) and no INSPECT with
        fewer than SEARCH_TRIES tries (the goal's included). cs: uid's candidates if made already (else made here, with
        a coupling request set aside; cached per unit and time: only advance changes what this reads)."""
        if cs is not None and cs[0]['kind'] not in ('ACCEPT', 'REJECT'):
            return not any(c['kind'] == 'EXPLORE' or (c['kind'] == 'INSPECT' and c['tries'] < SEARCH_TRIES) for c in cs)
        key = (uid, self.t);memo = self.__dict__.setdefault('_searched', {})
        if key not in memo:
            req = self.requests.pop(uid, None)
            try:
                memo.clear() if len(memo) > 64 else None
                memo[key] = self.searched(uid, self.candidates(uid))
            finally:
                if req is not None:
                    self.requests[uid] = req
        return memo[key]

    def seen_share(self, uid):
        """v2 review fix (11-23, V2_LOG_KO.md 11.3 C1): the share of uid's free floor (its own map, less dead cells) where its
        sensing would have registered a box: looked at by its camera or swept by its lidar (Knowledge.swept). Before: the
        camera-looked share only, which the named count outran (the lidar registers things up to 3 m away and the units
        go and name them: review audit 7.2, +8 to +15 boxes too many mid-mission). Unit-side model: the lidar's own
        blind spots (a standing tier 1 under an up-tilted scan plane, b0sense) are not known to the unit, so not left out."""
        k = self.units[uid].know;free = ~k.occ & ~k.dead
        return float(((k.looked | (k.swept >= LIDAR_HITS)) & free).sum() / max(1, free.sum()))

    def unfound(self, uid):
        """v2 (user 11-23, decision (c)): how many objects uid has not found, estimated; 0 once its search is over.
        v2 review fix (11-23, V2_LOG_KO.md 11.3 C1): the Gamma-Poisson posterior mean of the count with a prior -- total =
        (registered + prior_n PRIOR_W) / (seen_share + PRIOR_W) (prior worth PRIOR_W of the floor, mean prior_n: the
        count range's mean for the mission's number of sets), unfound = total - named. registered: the boxes named, plus the
        things registered (lidar) but not named yet, each counted with the share of the things it has resolved that were
        boxes ((named + 1) / (named + resolved empty + 2): table legs and the like look like boxes to the lidar). Before:
        named / seen - named (0 before the first box was named; +8 to +15 too high mid-mission)."""
        if self.searched(uid):
            return 0
        k = self.units[uid].know
        named = sum(1 for o, r in k.objs.items() if isinstance(o, int) and r['cls'] is not None)
        pend = sum(1 for r in k.objs.values() if r['cls'] is None and r['state'] == 'floor')
        empty = sum(1 for r in k.objs.values() if r['cls'] is None and r['state'] == 'gone')
        reg = named + pend * (named + 1.) / (named + empty + 2.)
        return max(0, int(round((reg + self.prior_n * PRIOR_W) / (self.seen_share(uid) + PRIOR_W) - named)))

    def _team_idle(self):
        """v2 (V2_DESIGN_KO.md 9 pitfall 2): the team has nothing left it can do, for good -- every unit waits, carries
        nothing, has no coupling under way and its search over, and no object on the floor that some unit has named can be
        approached by a unit type able to carry it. The mission then ends (a success only if all were delivered)."""
        def waits(u):            # (a WAIT decided goes through its decision time: PLAN then WAIT)
            o = u.option or {};o = o.get('then', o) if o.get('kind') == 'PLAN' else o
            return o.get('kind', 'WAIT') == 'WAIT'
        if self.forming or self.requests or any(u.cargo or not waits(u) for u in self.units.values()):
            return False
        if not all(self.searched(uid) for uid in self.units):
            return False
        named = {o for u in self.units.values() for o, r in u.know.objs.items() if isinstance(o, int) and r['cls'] is not None}
        for o in named:
            ob = self.objects[o];req = self.sys.requires(ob['cls'])
            if ob['state'] == 'floor' and any(all(spec['capacity'].get(k, 0.) >= v - 1e-9 for k, v in req.items()) and self.approaches(o, ut)
                                              for ut, spec in self.sys.s['units'].items()):
                return False
        return True

    def advance(self):
        """Run until some unit needs a decision or the episode ends. Returns the task reward of the interval."""
        reward = 0.
        if not self.done and not self.stuck and self._team_idle():
            self.stuck = 'team idle (objects left)'
        if self.stuck and not self.done:                      # (a failure, as a timeout is)
            self.done = True;return -1.
        while not self.pending and not self.done:
            for u in self.units.values():
                self.use[(u.ut, u.option['kind'] if u.option else 'IDLE', u.phases[0]['kind'] if u.phases else '-')] += self.dt
            if self.tick_hook:
                self.tick_hook(self)
            self.t += self.dt;reward -= self.dt / self.H
            for u in list(self.units.values()):
                if u.motion:
                    u.x, u.y, u.th = u.pose_at(self.t)
            if self.t >= self._next_lidar:
                self._lidar();self._next_lidar = self.t + self.sys.s['sensing'].get('lidar_period_s', 2.)
            self._contacts()
            for u in list(self.units.values()):
                while u.uid in self.units and u.phases and u.phases[0]['end'] <= self.t and u.uid not in self.requests:
                    self._phase_done(u, u.phases[0])
            if self.forming:
                self._drive_forms()
            if all(o['state'] == 'delivered' for o in self.objects):
                self.done = self.success = True
            elif self.t >= self.H:
                self.done = True;reward -= 1.
        return reward

    def _contacts(self):
        us = list(self.units.values());align = self.sys.s['communication']['align_sigma_m']
        meet = self.sys.s['couple']['range_m']
        for i, u in enumerate(us):
            for v in us[i + 1:]:
                near = self._contact(u, v, meet)
                if not self._contact(u, v):
                    for w, other in ((u, v), (v, u)):
                        if near and w.option and w.option['kind'] == 'RENDEZVOUS' and w.option['module'] in other.members:
                            self._cancel(w);self._end(w, 'CONTACT')
                    continue
                self.stats['contacts'] += 1
                for m in v.members:
                    u.know.last[m] = (v.x, v.y, self.t);u.know.types[m] = (v.ut, self.t);u.know.cargo[m] = (len(v.cargo), self.t)
                for m in u.members:
                    v.know.last[m] = (u.x, u.y, self.t);v.know.types[m] = (u.ut, self.t);v.know.cargo[m] = (len(u.cargo), self.t)
                if self.share_plans:
                    for a, b in ((u, v), (v, u)):
                        dest = (*b.motion[-1][3][:2], b.motion[-1][1], self.t) if b.motion else (b.x, b.y, self.t, self.t)
                        for m in b.members:
                            a.know.plan[m] = dest
                nu = u.know.merge_from(v.know, align, self.t);nv = v.know.merge_from(u.know, align, self.t)
                if nu or nv:
                    self.stats['merges'] += 1
                for w, new, other in ((u, nu, v), (v, nv, u)):
                    o = w.option
                    if o is None:
                        continue
                    reached = near and o['kind'] == 'RENDEZVOUS' and o['module'] in other.members
                    if (new and o['kind'] in INTERRUPTIBLE) or reached:
                        self._cancel(w);self._end(w, 'CONTACT')
                for w, other in ((u, v), (v, u)):                 # meet-to-merge
                    o = w.option
                    if o and o['kind'] == 'MERGE' and o['module'] in other.members and w.uid in self.units:
                        self._merge_try(w) if near else self._merge_hold(w, other)

    # ------------------------------------------------------------------ evaluator truth (shaping, critic)
    CHAIN = ('detected', 'known', 'capable', 'aboard', 'tower', 'delivered')

    INFO = ('cov', 'goal', 'detected', 'known', 'capable')    # reachable with nothing delivered (gates.py g4b)

    def potential(self, w=None, part=None):
        """Chain potential (evaluator truth): team coverage, the team knows the goal, and per object the furthest stage
        reached: detected (a lidar record) < named (its class known: what acquiring needs) < named by a unit able to
        carry it < aboard < its carrier knows the goal < delivered. part: 'info' (terms reachable without carrying:
        INFO) or 'carry' (aboard, tower, delivered) only."""
        w = dict(w or dict(cov=.3, goal=.1, detected=.05, known=.2, capable=.2, aboard=.3, tower=.2, delivered=.4))
        if part:
            w = {k: (v if (k in self.INFO) == (part == 'info') else 0.) for k, v in w.items()}
        if self.done:
            return 0.
        team = np.zeros_like(self.grid.occ)
        for u in self.units.values():
            team |= u.know.looked
        cov = (team & self.free_cells).sum() / max(1, self.free_cells.sum())
        phi = w['cov'] * cov + (w['goal'] if any(u.know.goal for u in self.units.values()) else 0.);n = len(self.objects)
        for o in range(n):
            phi += sum(w[k] for k in self.CHAIN[:self.stage(o)]) / n
        return float(phi)

    def stage(self, o):
        """How far along the chain object o is (0-6, CHAIN[:stage] reached), on the evaluator's truth."""
        ob = self.objects[o]
        if ob['state'] == 'delivered':
            return 6
        if ob['state'] == 'aboard':
            car = self.units.get(ob['holder']);return 5 if car and car.know.goal else 4
        floor = [(u, r) for u in self.units.values() for r in (u.know.objs.get(o),) if r and r['state'] == 'floor']
        named = [u for u, r in floor if r['cls'] is not None];req = self.sys.requires(ob['cls'])
        return 3 if any(all(self.sys.unit(u.ut)['capacity'].get(k, 0.) >= v - 1e-9 for k, v in req.items()) for u in named) \
            else 2 if named else 1 if floor else 0


def load_layouts(path):
    return json.loads(Path(path).read_text())['layouts']


if __name__ == '__main__':
    # Self-check on one dev layout: a greedy single-train run must find, acquire and deliver at least one box,
    # contacts must merge knowledge, and coupling/decoupling must keep 6 modules.
    import time
    lay = load_layouts(HERE / 'layouts/dev_b5.json')[0]
    env = Env(HERE / 'systems/mascot.json', lay, seed=1, horizon=1200.)
    t0 = time.time();steps = 0
    while not env.done:
        for uid in env.decision_units():
            cs = env.candidates(uid)
            pick = next((c for c in cs if c['kind'] == 'DELIVER'), None) or next((c for c in cs if c['kind'] == 'ACQUIRE'), None) \
                or next((c for c in cs if c['kind'] == 'INSPECT' and c['tries'] < 3), None) \
                or next((c for c in cs if c['kind'] == 'EXPLORE'), None) or cs[0]
            env.act(uid, pick);steps += 1
        env.advance()
    mods = sum(u.n for u in env.units.values())
    # coupling cycle: split M1's train into H + CA, then dock them back (the follower answers ACCEPT)
    e2 = Env(HERE / 'systems/mascot.json', lay, seed=2, horizon=300.)
    split = next(c for c in e2.candidates('M1:H') if c['kind'] == 'DECOUPLE' and c['into'] == ('H', 'CA'))
    e2.act('M1:H', split)
    while not e2.stats['decouples']:
        for uid in e2.decision_units():
            e2.act(uid, dict(kind='WAIT'))
        e2.advance()
    assert set(e2.units) >= {'M1:H', 'M1:C'} and e2.units['M1:H'].ut == 'H' and e2.units['M1:C'].ut == 'CA', e2.units.keys()
    for _ in range(50):
        for uid in e2.decision_units():
            cs = e2.candidates(uid)
            c = next((c for c in cs if c['kind'] in ('ACCEPT',)), None) or next((c for c in cs if c['kind'] == 'COUPLE' and c['result'] == 'HCA'), None) or dict(kind='WAIT')
            e2.act(uid, c)
        e2.advance()
        if e2.stats['couples']:
            break
    assert e2.units['M1:H'].ut == 'HCA' and 'M1:C' not in e2.units and e2.stats['failures'].get('COUPLE_FAILED', 0) == 0, (e2.log, e2.stats)
    assert sum(u.n for u in e2.units.values()) == 6
    print('coupling cycle ok:', [x for x in e2.log if x[2] in ('DECOUPLED', 'COUPLED')])
    print('self-check: success', env.success, 't %.0f' % env.t, 'decisions', steps, 'wall %.2f s' % (time.time() - t0), env.stats)
    assert mods == 6 and env.stats['acquires'] >= 1, env.stats

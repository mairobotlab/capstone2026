"""The tower's room (B0's delivery geometry in the fast simulator): a delivery backs a carrier up to the tower along
one of 72 bearings, and the line of boxes it lays there blocks the bearings near it for later deliveries. B0 plans
with exactly this (mascot_mission.mission: free_bearings, laid_halfangle, lay_n, arcs_take, tower_room,
delivery_within; plan.delivery_bearings); without it the fast simulator let a long train deliver where B0's could
not (2D, 10-30: the option-C head HC2 failed 4 of 34 worlds 'tower not reachable (carrying)', B0 0).

Generated with B0's own code (python ring.py ...): per layout, the bearings free for a 2- and a 3-module carrier on
the static map (walls, furniture, the tower aside) -> layout['ring']; per line (tiers in loading order, the train
that lays it, the train that backs in later), the half-angle it blocks -> systems/mascot_ring.json. At run time only
this file's pure functions are used. Usage: ring.py --table | ring.py --layouts L.json [...] [--procs 6]

Delivery radius (10-31): a layout may carry 'delivery_radius' (default 0.5 m, B0's 2D/MuJoCo setting; 1.0 m for the
two-set, ten-box task). B0 lays each line as far out as the radius lets it (the adaptive gap) where there is room for
that and nearer (UNLOAD_GAP) where there is not (Mission._deliver); a layout with 'ring_far' (the bearings with room
at the far gap, per carrier and last-loaded tier) lays so, and each laid line blocks by the half-angle of its own gap.
Layouts without it keep the earlier model (every line at the far gap: B0's own planning model)."""
import argparse
import itertools
import json
import math
import os
import sys
from multiprocessing import Pool

from pathlib import Path

import numpy as np


HERE = Path(__file__).resolve().parent

N = 72                                                # bearings round the tower (plan.delivery_bearings)
TABLE = None


def _table():
    global TABLE
    if TABLE is None:
        TABLE = json.loads((HERE / 'systems/mascot_ring.json').read_text())
    return TABLE


def lay_n(tiers, n):
    """mission.lay_n: a tier 3 box only the three docked carry."""
    return 3 if 3 in tiers else n


def _radius(env):
    return float(env.L.get('delivery_radius', 0.5))


def _refined(env):
    return 'ring_far' in env.L


def halfangle(tiers, back, lay=None, env=None, kind='far'):
    """mission.Mission.line_halfangle (adaptive gap) from the table: the line of `tiers` laid by a `lay`-train at its
    far gap ('far', B0's planning model) or at UNLOAD_GAP ('near'), for a later `back`-train; radius from env (0.5 m
    without one)."""
    lay = 3 if 3 in tiers else (lay or back)          # (a tier 3 box only the three docked carry: lay_n)
    R = 0.5 if env is None else _radius(env)
    t = '-'.join(map(str, tiers))
    if R == 0.5 and kind == 'far':
        return _table()['halfangle'][f"{lay},{back},{t}"]
    return _table()['halfangle_r'][f"{R:g},{kind},{lay},{back},{t}"]


def far_gap(lay, last, R):
    """B0's adaptive gap (Mission.line_halfangle): the last-loaded box's centre within radius - 5 cm."""
    c = _table()['consts']
    return max(c['unload_gap'], R - 0.05 - c['front_gate'][str(lay)] + c['box_len'][str(last)] / 2)


def far_ok(env, n, last, i):
    """Whether bearing i has room for an n-train to lay its line (last loaded: tier `last`) at the far gap."""
    return not _refined(env) or bool(env.L['ring_far'][str(n)][str(last)][i])


def arcs_take(free, widths):
    """mission.arcs_take (copied): whether lines of these half-angles fit the free bearings, each pair the wider one's
    half-angle apart; greedy from each start (sound: a yes holds)."""
    w = sorted(widths, reverse=True)
    n = len(free)
    if not w:
        return True
    k = [int(math.ceil(x / (2 * math.pi / n) - 1e-9)) for x in w]
    nxt = np.full(2 * n + 1, 3 * n)
    for j in range(2 * n - 1, -1, -1):
        nxt[j] = j if free[j % n] else nxt[j + 1]
    for s in np.flatnonzero(free):
        pos = s
        for x in k[:-1]:
            pos = nxt[min(pos + x, 2 * n)]
        if pos - s < n and s + n - pos >= k[0]:
            return True
    return False


B = np.arange(N) * 2 * math.pi / N


def longest(f):
    """The longest run of free bearings round the circle."""
    if f.all():
        return len(f)
    if not f.any():
        return 0
    g = np.roll(f, -int(np.argmin(f)))          # (start at a blocked bearing: no run wraps)
    best = run = 0
    for x in g:
        run = run + 1 if x else 0;best = max(best, run)
    return best


def free(env, back, reserved=True, laid=None):
    """Bearings free now for a `back`-module carrier: the static ones less those the lines laid block for it (RESERVE
    and reserved: and the lines being delivered; never for 'no bearing left at all', a lasting state). laid: the lines a
    unit knows of (its decisions, 11-05 information fix); None: the lines laid in fact (the delivery at the tower)."""
    f = np.array(env.L['ring'][str(back)], bool)
    for line in list(env.laid if laid is None else laid) + (list(getattr(env, 'reserved', {}).values()) if RESERVE and reserved else []):   # (bearing, tiers, lay[, gap])
        b, tiers, lay = line[:3];kind = line[3] if len(line) > 3 else 'far'
        f &= ~(np.abs((B - b + math.pi) % (2 * math.pi) - math.pi) < halfangle(tiers, back, lay, env, kind) - 1e-9)
    return f


# 11-02 tower-room fix (user-approved, every method alike; FASTSIM_RING_FIX=0: B0's rule as it was): (1) one box not
# found yet counts as a tier 3 (B0 counted them all tier 2); (2) a line goes where the three-module train keeps its
# longest free arc; (3) a line being delivered counts as laid (sim.Env.reserved): units arriving together do not take the
# same room twice. Dev worlds 2-set 44, 3-set 9: the learned exploration's other order left the train no bearing.
_PARTS = {'1': 'TP', '0': ''}.get(os.environ.get('FASTSIM_RING_FIX', '1'), os.environ.get('FASTSIM_RING_FIX', ''))
# (default T + P, P only where room is short; R measured harmful: dev B0 failures 8 -> 14, P0 25 -> 56 -- left out.
#  P everywhere cost B0 +25.5 s [+7, +41] by walking round to the arc's end even with room to spare.)
T3_UNFOUND, PACK, RESERVE = 'T' in _PARTS, 'P' in _PARTS, 'R' in _PARTS     # (FASTSIM_RING_FIX=TPR | T | P | R | 0 ...)
FIX = bool(_PARTS)


def lines_to_come(env, k, but=(), t3=None):
    """mission.lines_to_come as the unit knows it: every box known on the floor alone, and those not found yet (v2: as
    many as the unit estimates, sim.Env.unfound; tier 2 for them; with t3 -- default T3_UNFOUND -- one of them a tier 3: only the three docked lay it, so a pair's
    delivery keeps room for the train while a tier 3 may still turn up; 11-02, dev 2-set 44: the pairs' lines took the
    train's bearings 24 -> 8 while two tier 3 boxes were unfound, and the second found no room); boxes aboard (but)
    are not among them."""
    known = [[r['cls']] for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None and o not in but]
    uid = next(v for v, u in env.units.items() if u.know is k)                       # (the unit whose knowledge this is)
    unknown = [[2]] * env.unfound(uid)            # (v2, user 11-23: the estimate, sim.Env.unfound; v1: n - found)
    if unknown and (T3_UNFOUND if t3 is None else t3):
        unknown[0] = [3]
    return known + unknown


def room(env, k, lines, n):
    """mission.tower_room: whether the bearings free now take `lines` one after another (n: the train that lays the
    lines of tiers 1-2)."""
    lay = [lay_n(t, n) for t in lines]
    back = max(lay)
    return arcs_take(free(env, back, laid=k.laid), [halfangle(t, back, ly, env) for t, ly in zip(lines, lay)])


def bundle_ok(env, u, o=None):
    """mission.Mission.bundle_ok (the user's rule, 10-14): one box more aboard (o, a known one; None: one still to
    be found, a tier 1) only while the lines to come with it aboard fit the goal's room -- or would not without it
    either. Without a known goal: yes (B0 checks only once the tower is known)."""
    if u.know.goal is None:
        return True
    load = [env.objects[x]['cls'] for x in u.cargo]
    rest = lines_to_come(env, u.know, but=set(u.cargo) | ({o} if o is not None else set()))
    if o is None and [2] in rest:
        rest.remove([2])                                  # (the one found rides along)
    tier = 1 if o is None else u.know.objs[o]['cls']
    n = len(u.ut)
    return room(env, u.know, [load + [tier]] + rest, n) or not room(env, u.know, [load, [2 if o is None else tier]] + rest, n)


def bearing(env, u):
    """The bearing u's delivery lays its line along, and at which gap, as B0 lays it (mission.Mission._deliver): of the
    bearings free for u, those after which the lines still to come fit (delivery_within; none such: any free); of
    those, the ones with room to lay at the far gap first (B0 tries the far gap first); the nearest to where u comes
    from. (B0's plan.backing adds 2 s per bearing still free within 75 deg, which its path times outweigh: 2D world
    43001, always docked, laid its first line mid-arc at 274 deg, the side it came from; ring2d.py.) Returns
    (bearing, 'far' | 'near'), or (None, None): no bearing free."""
    n = len(u.ut);own = free(env, n)
    if not own.any():
        own = free(env, n, reserved=False)              # (only lines being delivered in the way: as B0 would)
    if not own.any():
        return None, None
    goal = env.L['tower'];here = math.atan2(u.y - goal[1], u.x - goal[0])
    cargo = [env.objects[o]['cls'] for o in u.cargo]
    ok = own.copy();short = False
    for t3 in ((True, False) if T3_UNFOUND else (False,)):     # (the fix's reservation first; none fits: B0's own)
        lines = lines_to_come(env, u.know, but=set(u.cargo), t3=t3)
        if not lines:
            break
        nr = max(lay_n(t, n) for t in lines)
        rest = [halfangle(t, nr, None, env) for t in lines];later = free(env, nr)
        w = halfangle(cargo, nr, lay_n(cargo, n), env)
        for i in np.flatnonzero(own):
            ok[i] = arcs_take(later & ~(np.abs((B - B[i] + math.pi) % (2 * math.pi) - math.pi) < w - 1e-9), rest)
        if ok.any():
            break
        short = True                                   # (room short: no bearing keeps room for all that is to come)
    if not ok.any():
        ok = own
    last = cargo[-1] if cargo else 1
    far = [i for i in np.flatnonzero(ok) if far_ok(env, n, last, i)]
    pick = far or list(np.flatnonzero(ok))
    if PACK and short:                # (11-02: lay where the train keeps the longest free arc -- lines packed to the arc's
        f3 = free(env, 3);w3 = halfangle(cargo, 3, lay_n(cargo, n), env)     # ends, not splitting it mid-arc; dev 2-set 44:
        left = {i: longest(f3 & ~(np.abs((B - B[i] + math.pi) % (2 * math.pi) - math.pi) < w3 - 1e-9)) for i in pick}   # the
        most = max(left.values());pick = [i for i in pick if left[i] == most]                   # train's own singles at
    i = min(pick, key=lambda i: abs((B[i] - here + math.pi) % (2 * math.pi) - math.pi))       # 120 / 155 deg cut 24 -> 2)
    return float(B[i]), ('far' if far else 'near')


# ---------------------------------------------------------------------------------------------- generation (B0 code)
def _b0():
    import worlds
    worlds._setup()
    from mascot_mission import mission, plan, grid
    return mission, plan, grid


def make_table(radii=(0.5, 1.0, 1.25, 1.5, 2.0)):
    """Every line of up to three boxes (tiers in loading order) x the train laying it x the train backing in later:
    mission.laid_halfangle, at B0's adaptive far gap for each delivery radius and at UNLOAD_GAP ('near'); and the
    constants the runtime needs (UNLOAD_GAP, front gates, box lengths)."""
    mission, plan, _ = _b0()
    L = {1: 0.110, 2: 0.215, 3: 0.320}
    seqs = [t for k in (1, 2, 3) for t in itertools.product((1, 2, 3), repeat=k)]   # (any line of up to three:
    old, by_r = {}, {}                                                                  # bundle_ok weighs lines that
    for n in (2, 3):                                                                    # would not all fit, as B0 does)
        for tiers in seqs:
            lay = lay_n(tiers, n)
            if lay != n:
                continue
            for R in radii:
                g = max(plan.UNLOAD_GAP, R - 0.05 - plan.Body(lay).front_gate + L[tiers[-1]] / 2)
                for back in (2, 3):
                    t = '-'.join(map(str, tiers))
                    v = mission.laid_halfangle(lay, back, tiers, round(g, 4))
                    by_r[f"{R:g},far,{lay},{back},{t}"] = v
                    if R == 0.5:
                        old[f"{lay},{back},{t}"] = v
            for back in (2, 3):
                v = mission.laid_halfangle(lay, back, tiers, round(plan.UNLOAD_GAP, 4))
                for R in radii:
                    by_r[f"{R:g},near,{lay},{back},{'-'.join(map(str, tiers))}"] = v
    (HERE / 'systems/mascot_ring.json').write_text(json.dumps(dict(
        source='mascot_mission.mission.laid_halfangle at the adaptive far gap per delivery radius, and at UNLOAD_GAP; ring.py --table',
        halfangle=old, halfangle_r=by_r,
        consts=dict(unload_gap=plan.UNLOAD_GAP, front_gate={str(n): plan.Body(n).front_gate for n in (2, 3)}, box_len={str(k): v for k, v in L.items()})),
        indent=0))
    print(len(old), 'lines at 0.5 m (far),', len(by_r), 'by radius and gap ->', HERE / 'systems/mascot_ring.json')


def layout_ring(lay, radius=None):
    """plan.delivery_bearings for a 2- and a 3-module carrier by the layout's tower on its static map (the arena
    inside known free, walls and furniture as the layout keeps them: segments and circles) at UNLOAD_GAP -> 'ring';
    with a delivery radius other than 0.5 m (the layout's, or `radius`), also at the far gap per carrier and last
    tier -> 'ring_far' (where B0 can lay out there)."""
    mission, plan, grid = _b0()
    R = float(radius or lay.get('delivery_radius', 0.5))
    sx, sy = lay['arena']
    g = grid.Grid(half=max(sx, sy) / 2 + 0.6)
    c = g.origin[0] + (np.arange(g.n) + 0.5) * g.res
    X, Y = np.meshgrid(c, c, indexing='ij')
    g.seen[:] = (np.abs(X) < sx / 2) & (np.abs(Y) < sy / 2)
    objs = []
    for (x0, y0, x1, y1) in lay['segments']:
        k = max(1, int(math.dist((x0, y0), (x1, y1)) / 0.015))
        objs += [(x0 + (x1 - x0) * i / k, y0 + (y1 - y0) * i / k, 0.01) for i in range(k + 1)]
    objs += [(x, y, r) for x, y, r in lay['circles']]
    tw = lay['tower'];h = lay['robots']['M1:H']
    L = {1: 0.110, 2: 0.215, 3: 0.320}
    out, far = {}, {}
    for n in (2, 3):
        P = plan.Planner(g, plan.Body(n))
        P.search((h[0], h[1], h[2]), lambda p, X_, Y_, A_: np.zeros(X_.shape, bool), objs)     # (its maps only)
        out[str(n)] = [bool(v) for v in plan.delivery_bearings(P, tw, plan.UNLOAD_GAP, n=N)]
        if R != 0.5:
            far[str(n)] = {str(t): [bool(v) for v in plan.delivery_bearings(
                P, tw, max(plan.UNLOAD_GAP, R - 0.05 - plan.Body(n).front_gate + L[t] / 2), n=N)] for t in ((1, 2) if n == 2 else (1, 2, 3))}
    return (out, far) if far else out


def main():
    ap = argparse.ArgumentParser();ap.add_argument('--table', action='store_true');ap.add_argument('--layouts', nargs='*', default=[])
    ap.add_argument('--procs', type=int, default=6)
    a = ap.parse_args()
    if a.table:
        make_table()
    for f in a.layouts:
        d = json.load(open(f))
        with Pool(a.procs) as p:
            rings = p.map(layout_ring, d['layouts'], chunksize=8)
        for l, r in zip(d['layouts'], rings):
            if isinstance(r, tuple):
                l['ring'], l['ring_far'] = r
            else:
                l['ring'] = r
        json.dump(d, open(f, 'w'), separators=(',', ':'))
        near = [r[0] if isinstance(r, tuple) else r for r in rings]
        print(f, len(rings), 'layouts; free bearings (2 / 3 modules) median',
              np.median([sum(r['2']) for r in near]), '/', np.median([sum(r['3']) for r in near]), 'of', N,
              *(['| at the far gap (tier 1)', np.median([sum(r[1]['2']['1']) for r in rings]), '/', np.median([sum(r[1]['3']['1']) for r in rings])]
                if isinstance(rings[0], tuple) else []))


if __name__ == '__main__':
    sys.exit(main())

"""Layout manifests for the fast decision-level simulator.

Same distribution as the detailed event simulator's `random` world (learning_worker 'random'):
world_adapter.generate(curriculum=True, loadable=True), both sets start docked H-C-A (user 2026-10-21),
rejected seeds redrawn deterministically (seed + k*10**6, recorded). Splits use disjoint seed ranges;
9000-9047 are not used (they were used for executor debugging).

Each layout keeps the detailed simulator's 2D geometry (sim2d.World2D segments and circles) so the
fast simulator's occupancy grid and the event simulator see the same walls and furniture.
"""
import argparse
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
SPLITS = dict(train=100000, dev=200000, test=300000)   # seed offsets; test is evaluated once per claim


def _setup():
    sys.path[:0] = [str(p) for p in (REPO / 'software/ros2/src').iterdir() if p.is_dir()]
    sys.path.insert(0, str(REPO / 'software/simulation/source'))
    sys.path.append(str(REPO / 'research/capability_framework_20261018'))


def _suspects(w):
    """Isolated thin things lidar cannot tell from a box: table legs (World2D's leg positions)."""
    out = []
    for o in w.get('obstacles', []):
        if o['kind'] != 'table':
            continue
        sz, lw = o.get('size', (1.2, 0.6, 0.72)), o.get('leg', 0.045);h = math.radians(o.get('heading_deg', 0.))
        c, s = math.cos(h), math.sin(h)
        for u, v in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            a, b = u * (sz[0] / 2 - lw), v * (sz[1] / 2 - lw)
            out.append((o['x'] + a * c - b * s, o['y'] + a * s + b * c))
    return out


# v2 (11-23, research/v2_20261123/V2_DESIGN_KO.md 3, 6, 9 (b)): per set count the box count range; arena side as v1
# (scripts/gen_wide.sh); delivery radius the smallest of 1.0, 1.25, 1.5, 2.0 m with <= 2 % of v1's rule missions failing
# for the tower's room at the range's maximum (user 11-23; V2_LOG_KO.md 1.4-1.5), boxes >= radius + 0.2 m from the tower. A world is generated with the range's maximum and cut to its own
# count: worldgen places the boxes before the tower and the furniture, so these and the starts do not depend on the
# count. Seeds train / dev / test 400000 / 500000 / 600000 + 10000 x sets (v1 used 100000-339999; redraws + k x 1e6).
V2 = {1: dict(count=(5, 10), size=(6., 9.), radius=1.25, clear=1.45), 2: dict(count=(8, 15), size=(9., 12.), radius=2., clear=2.2),
      3: dict(count=(12, 20), size=(11., 14.), radius=2., clear=2.2)}
V2_SEEDS = dict(train=400000, dev=500000, test=600000)
P3_MAX, STRATA = .6, 6
MASS = {1: (0.05, 0.09), 2: (0.09, 0.14), 3: (0.14, 0.20)}      # (worldgen.generate's, per tier)


def v2_draw(seed, sets, stratum=None, count=None):
    """A world's (count n, tier 3 share p3, tiers, masses, stratum) from its seed, a stream of its own. stratum None (training):
    n ~ U{lo..hi}, p3 ~ U(0, .6); 0-5 (dev, test): p3 ~ U(.2 b, .2 (b + 1)) with b = stratum // 2, n uniform in the
    range's lower (stratum even: lo .. (lo + hi + 1) // 2 - 1) or upper half. round(p3 n) boxes tier 3, exactly, in
    random places; the others tier 1 or 2 with p .5 each. count: this count instead of the drawn one (checks)."""
    lo, hi = V2[sets]['count'];g = np.random.default_rng([seed, 1123])
    if stratum is None:
        n, p3 = int(g.integers(lo, hi + 1)), float(g.uniform(0., P3_MAX))
    else:
        b, upper = divmod(stratum, 2);mid = (lo + hi + 1) // 2
        n = int(g.integers(mid, hi + 1) if upper else g.integers(lo, mid));p3 = float(g.uniform(.2 * b, .2 * (b + 1)))
    n = count or n
    tiers = [int(t) for t in g.integers(1, 3, n)]
    for i in g.choice(n, int(math.floor(p3 * n + .5)), replace=False):
        tiers[i] = 3
    return n, p3, tiers, [round(float(g.uniform(*MASS[t])), 3) for t in tiers], stratum


def _v2_cut(w, ws, units, v2, box_clear=0.):
    """The generated world (made without the loadable rule) cut to v2_draw's n boxes with its tiers and masses, then the
    generator's loadable rule on it once, for the final tiers (trials.boxes_loadable: a box moves to a loadable spot from
    the world's stream). None: a box has no loadable spot, or a cut box is nearer the tower than box_clear before the rule
    (checked first: the rule costs ~5 s a box, and at a 2.2 m clearance most draws fail it; layout checks it after too)."""
    from world_adapter import worldgen
    from mascot_mission.trials import boxes_loadable
    n, _, tiers, masses, _ = v2
    w['boxes'] = w['boxes'][:n]
    if box_clear and min(math.dist((b['x'], b['y']), (w['tower']['x'], w['tower']['y'])) for b in w['boxes']) < box_clear:
        return None
    for b, t, kg in zip(w['boxes'], tiers, masses):
        b['tier'], b['mass'] = t, kg
    view = dict(w, robots={('head' if u == units[0][0] else u): r for u, r in w['robots'].items()})
    try:
        w['v2_moved'] = boxes_loadable(view, ws, worldgen)
    except RuntimeError:
        return None
    return w


def layout(seed, boxes, furniture=True, size=(3., 6.), box_clear=0., radius=None, sets=2, v2=None):
    """box_clear: every box this far or more from the tower (redrawn otherwise; 10-31: a delivery radius of 1.0 m
    needs boxes to start outside it, 1.2 m). radius: the delivery radius the layout's mission uses (kept in it).
    v2: v2_draw's draw; `boxes` is then the range's maximum the world is generated with (_v2_cut), and the layout
    carries B0's load approaches (reach.py) and the tower's room (ring.py) -- a box with no approach for either
    carrier that can carry it redraws the world (approachable; v1 required no box without any approach of its test
    worlds; 11-23 checks: 1 of 48 two-set worlds at 15 had none, 1 of 48 three-set worlds a tier 3 box with none for the
    docked train, where every rule waited to the horizon).
    Redraws: 20 (v1), 100 for v2 (11-23: at a 2.2 m clearance ~10 % of draws keep all boxes clear, 4 of 48 seeds failed 20)."""
    _setup()
    from world_adapter import outcome
    rejected = []
    for k in range(20 if v2 is None else 100):
        ws = seed + k * 10 ** 6
        w, m = outcome(ws, boxes, ('HCA',) * sets, curriculum=True, loadable=v2 is None, size=size)   # (v2: _v2_cut checks)
        if w is not None and v2 is not None:
            w = _v2_cut(w, ws, m['units'], v2, box_clear)
        if w is not None and (not box_clear or min(math.dist((b['x'], b['y']), (w['tower']['x'], w['tower']['y']))
                                                   for b in w['boxes']) >= box_clear):
            L = _layout(w, m, seed, ws, rejected, furniture, radius)
            if v2 is None:
                return L
            import reach, ring
            L['approach'] = reach.layout_approach(L)
            if approachable(L):
                r = ring.layout_ring(L)
                L['ring'], L['ring_far'] = r if isinstance(r, tuple) else (r, None)
                if L['ring_far'] is None:
                    del L['ring_far']
                L['v2'] = dict(generated=boxes, count=v2[0], p3=round(v2[1], 4), n3=v2[2].count(3), moved=w['v2_moved'],
                               masses=v2[3], stratum=v2[4])
                return L
        rejected.append(ws)
    return dict(seed=seed, status='rejected', redraws=rejected)


def approachable(L):
    """Every box has a load approach (reach.py) for a carrier that can carry it: tier 3 the docked three, tiers 1-2 also
    a pair."""
    return all(a3 if b['tier'] == 3 else (a2 or a3) for b, a2, a3 in zip(L['boxes'], L['approach']['2'], L['approach']['3']))


def _layout(w, m, seed, ws, rejected, furniture, radius):
    from mascot_mission.sim2d import World2D
    if not furniture:
        w['obstacles'] = []
    W = World2D.from_world(w, robot_poses={})
    static = [i for i, t in enumerate(W.seg_tag) if not str(t).startswith('box') and t != 'tower']
    circles = [i for i, t in enumerate(W.cir_tag) if not str(t).startswith('box') and t != 'tower']
    robots = {u: (r['x'], r['y'], math.radians(r.get('heading_deg', 0.))) for u, r in w['robots'].items()}
    return dict(seed=seed, world_seed=ws, status='accepted', redraws=list(rejected), arena=w['arena']['size'],
                robots=robots, units=m['units'],
                boxes=[dict(x=b['x'], y=b['y'], tier=b['tier'], yaw=math.radians(b.get('heading_deg', 0.)),
                            upright=bool(b.get('upright', True))) for b in w['boxes']],
                tower=(w['tower']['x'], w['tower']['y']),
                segments=[list(W.seg[i]) for i in static], seg_tags=[str(W.seg_tag[i]) for i in static],
                circles=[list(W.cir[i]) for i in circles], furniture=len(w['obstacles']), suspects=_suspects(w),
                **({'delivery_radius': radius} if radius else {}))


def from_world(w, seed=None, names=None):
    """A layout from a world dict already made (e.g. the B0 calibration worlds ~/mascot_work/scriptopt/worlds5cal,
    one train 'head', 'chest', 'abdomen' -> M1:H, M1:C, M1:A)."""
    _setup()
    from mascot_mission.sim2d import World2D
    names = names or {'head': 'M1:H', 'chest': 'M1:C', 'abdomen': 'M1:A'}
    W = World2D.from_world(w, robot_poses={})
    static = [i for i, t in enumerate(W.seg_tag) if not str(t).startswith('box') and t != 'tower']
    circles = [i for i, t in enumerate(W.cir_tag) if not str(t).startswith('box') and t != 'tower']
    robots = {names.get(u, u): (r['x'], r['y'], math.radians(r.get('heading_deg', 0.))) for u, r in w['robots'].items()}
    fams = {}
    for u in robots:
        fams.setdefault(u.split(':')[0], []).append(u)
    order = {'H': 0, 'C': 1, 'A': 2}
    units = [sorted(m, key=lambda u: order[u.split(':')[1]]) for m in fams.values()]
    return dict(seed=seed if seed is not None else w.get('seed'), world_seed=w.get('seed'), status='accepted', redraws=[],
                arena=w['arena']['size'], robots=robots, units=units,
                boxes=[dict(x=b['x'], y=b['y'], tier=b['tier'], yaw=math.radians(b.get('heading_deg', 0.)),
                            upright=bool(b.get('upright', True))) for b in w['boxes']],
                tower=(w['tower']['x'], w['tower']['y']),
                segments=[list(W.seg[i]) for i in static], seg_tags=[str(W.seg_tag[i]) for i in static],
                circles=[list(W.cir[i]) for i in circles], furniture=len(w.get('obstacles', [])), suspects=_suspects(w))


def _job(a):
    return layout(*a)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--split', choices=SPLITS, required=True)
    p.add_argument('--n', type=int, required=True)
    p.add_argument('--boxes', type=int, default=1)
    p.add_argument('--no-furniture', action='store_true')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--procs', type=int, default=12)
    p.add_argument('--size', type=float, nargs=2, default=(3., 6.))   # arena side range (m); design: 10-15 boxes in a larger field
    p.add_argument('--offset', type=int, default=0)                   # added to the split's seed offset (another set of the split)
    p.add_argument('--box-clear', type=float, default=0.)             # every box this far from the tower (redraw otherwise)
    p.add_argument('--radius', type=float, default=None)              # the delivery radius kept in each layout (ring.py)
    p.add_argument('--sets', type=int, default=2)                     # MASCOT sets, each a docked H-C-A at the start
    p.add_argument('--v2', action='store_true')                       # V2[sets] and V2_SEEDS (--boxes --size ignored;
    a = p.parse_args()                                                # --radius --box-clear override V2's); dev, test stratified
    if a.v2:
        c = V2[a.sets];a.boxes, a.size = c['count'][1], c['size'];a.radius = a.radius or c['radius'];a.box_clear = a.box_clear or c['clear']
        seeds = [V2_SEEDS[a.split] + 10000 * a.sets + a.offset + i for i in range(a.n)]
        draws = [v2_draw(s, a.sets, None if a.split == 'train' else (a.offset + i) % STRATA) for i, s in enumerate(seeds)]
    else:
        seeds = [SPLITS[a.split] + a.offset + i for i in range(a.n)];draws = [None] * a.n
    with Pool(a.procs) as pool:
        rows = pool.map(_job, [(s, a.boxes, not a.no_furniture, tuple(a.size), a.box_clear, a.radius, a.sets, d) for s, d in zip(seeds, draws)], chunksize=4)
    ok = [r for r in rows if r['status'] == 'accepted']
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(dict(split=a.split, boxes=a.boxes, furniture=not a.no_furniture, size=list(a.size), generator=(
        f"world_adapter.generate curriculum loadable {','.join(['HCA'] * a.sets)}; redraw seed+k*1e6"
        + (f'; boxes >= {a.box_clear} m from the tower' if a.box_clear else '') + (f'; delivery radius {a.radius} m' if a.radius else '')
        + (f'; v2: generated with {a.boxes}, cut to v2_draw (count {V2[a.sets]["count"]}, p3 < {P3_MAX}'
           + (', stratified)' if a.split != 'train' else ')') + ', loadable for the final tiers' if a.v2 else '')), layouts=ok,
        rejected=[r['seed'] for r in rows if r['status'] != 'accepted']), separators=(',', ':')))
    print(f'{a.split}: {len(ok)}/{len(rows)} accepted, redrawn {sum(bool(r.get("redraws")) for r in ok)}'
          + (f', redraws {sum(len(r["redraws"]) for r in rows)}, boxes moved for their tier {sum(len(r["v2"]["moved"]) for r in ok)}' if a.v2 else ''))


if __name__ == '__main__':
    main()

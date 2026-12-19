"""v2 P9: worlds for the v2 MuJoCo analysis and the 2D bridge runs.
  gen     NEW v2 worlds, seed base 700000 (+ 10000 x sets + i; worlds.py's train 400000, dev 500000 and test 600000 are
          taken): research/fastsim_v2/worlds.py's v2 generator as it is (worlds.layout with worlds.v2_draw: V2[sets]'s count
          range, arena, delivery radius and clearance; stratified as dev and test, stratum i mod 6; B0's load approaches and
          the tower's room; redraws seed + k x 1e6). Output: worlds.py's file format.
  verify  every layout of a file regenerates as its world (world_v2) in this python: run it in the env that builds the
          worlds (the mascot conda env for MuJoCo and 2D).
  world_v2(lay): a v2 layout's world dict (worldgen's, for sim_bridge and mission2d.Arena2D), regenerated on worlds.layout's
          path and checked to be that layout's; robots named for ROS (M1:H -> head, M2:H -> head2).
Run from research/fastsim_v2 with the ROS workspace sourced (gen: venv-learn, as scripts/gen_v2.sh):
  python -B p9/worlds_v2.py gen --sets 1 --n 6 --procs 2 --out p9/worlds/v2mj_1set.json
  python -B p9/worlds_v2.py verify p9/worlds/v2mj_1set.json"""
import argparse
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

P9 = Path(__file__).resolve().parent
FAST = P9.parent
sys.path.insert(0, str(FAST))
import worlds  # noqa: E402
from sim2sim import NAMES  # noqa: E402

NAMES = dict(NAMES, head3='M3:H', chest3='M3:C', abdomen3='M3:A')   # v3 MJ: a third set (trials.plan_sets: suffix 3)
SEED0 = 700000
ROS = {v: k for k, v in NAMES.items()}


def world_v2(lay):
    """The world of a v2 layout (worlds.layout's path: world_adapter.outcome with the range's maximum, cut by v2_draw and
    the loadable rule, worlds._v2_cut), regenerated and checked to be that layout's; robots named for ROS."""
    worlds._setup()
    import world_adapter
    sets = len(lay['units']);c = worlds.V2[sets];v = lay['v2']
    w, m = world_adapter.outcome(lay['world_seed'], v['generated'], ('HCA',) * sets, curriculum=True, loadable=False, size=c['size'])
    w = None if w is None else worlds._v2_cut(w, lay['world_seed'], m['units'], worlds.v2_draw(lay['seed'], sets, v['stratum']))
    if w is None or len(w['boxes']) != len(lay['boxes']) or any(math.dist((b['x'], b['y']), (q['x'], q['y'])) > 1e-6 or b['tier'] != q['tier']
                                                                for b, q in zip(w['boxes'], lay['boxes'])):
        raise RuntimeError(f"layout {lay['seed']}: its world regenerated differs")
    w['robots'] = {ROS[u]: r for u, r in w['robots'].items()}
    w['seed'], w['delivery_radius'] = lay['seed'], float(lay['delivery_radius'])
    return w


def gen(sets, n, procs, out):
    c = worlds.V2[sets]
    seeds = [SEED0 + 10000 * sets + i for i in range(n)]
    draws = [worlds.v2_draw(s, sets, i % worlds.STRATA) for i, s in enumerate(seeds)]
    with Pool(procs) as p:
        rows = p.map(worlds._job, [(s, c['count'][1], True, tuple(c['size']), c['clear'], c['radius'], sets, d)
                                   for s, d in zip(seeds, draws)], chunksize=1)
    ok = [r for r in rows if r['status'] == 'accepted']
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Path(out).write_text(json.dumps(dict(split=f'mj{SEED0}', boxes=c['count'][1], furniture=True, size=list(c['size']), generator=(
        f"worlds.layout (research/fastsim_v2/worlds.py v2): world_adapter.generate curriculum {','.join(['HCA'] * sets)}; redraw "
        f"seed+k*1e6; boxes >= {c['clear']} m from the tower; delivery radius {c['radius']} m; generated with {c['count'][1]}, cut to "
        f"v2_draw (count {c['count']}, p3 < {worlds.P3_MAX}, stratified i mod {worlds.STRATA}), loadable for the final tiers; seeds "
        f"{SEED0} + 10000 x sets + i (p9/worlds_v2.py)"), layouts=ok, rejected=[r['seed'] for r in rows if r['status'] != 'accepted']),
        separators=(',', ':')))
    print(f'{out}: {len(ok)}/{len(rows)} accepted, redrawn {sum(bool(r.get("redraws")) for r in ok)}; '
          + '; '.join(f"{L['seed']}: {L['v2']['count']} boxes ({L['v2']['n3']} tier 3), stratum {L['v2']['stratum']}, arena {L['arena']}"
                      for L in ok))


def verify(path):
    import hashlib
    d = json.loads(Path(path).read_text());bad = 0
    for lay in d['layouts']:
        try:
            w = world_v2(lay)
            h = hashlib.sha256(json.dumps(w, sort_keys=True, default=str).encode()).hexdigest()[:16]
            print(f"{lay['seed']}: regenerated, {len(w['boxes'])} boxes, robots {sorted(w['robots'])}, world sha {h}")
        except Exception as e:
            bad += 1;print(f"{lay['seed']}: FAIL {e!r}")
    print(f'verify {path}: {"PASS" if not bad else f"FAIL {bad}"} ({len(d["layouts"])} layouts)')
    return not bad


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('cmd', choices=('gen', 'verify'));ap.add_argument('path', nargs='?')
    ap.add_argument('--sets', type=int);ap.add_argument('--n', type=int, default=6);ap.add_argument('--procs', type=int, default=2)
    ap.add_argument('--out')
    a = ap.parse_args()
    if a.cmd == 'gen':
        gen(a.sets, a.n, a.procs, a.out)
    else:
        sys.exit(0 if verify(a.path) else 1)

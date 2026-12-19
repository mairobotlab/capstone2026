"""Gate N0: is there an information coupling to learn at all?

Rule-based teams (P0 docked, P1 split-pursuit) on dev layouts across radio range (inf, 3, 1, 0.5 m) and the share of
boxes that need the full train (tier 3: none / nominal / all). If radio range barely changes mission time, there is
no information coupling and the meet-to-merge claim (C2) has no information half on this system.
"""
import argparse
import itertools
import json
import math
import statistics
from multiprocessing import Pool
from pathlib import Path

from rules import D3Plus, Docked, ScatterGather, ScatterPlus, SplitD3, SplitPursuit, run
from sim import Env, System, load_layouts

HERE = Path(__file__).resolve().parent
TIERS = dict(nominal=None, no3=lambda i, b, rng: min(b['tier'], 2), all3=lambda i, b, rng: 3)


def job(a):
    li, lay, seed, rng_m, tier, pol, horizon = a
    env = Env(HERE / 'systems/mascot.json', lay, seed=seed, horizon=horizon, comm_range=rng_m, tier_override=TIERS[tier])
    p = dict(P0=Docked, P1=SplitPursuit, P2=SplitD3, P3=lambda: ScatterGather('HA+C'), P4=lambda: ScatterGather('HCA'), D3p=D3Plus, SCp=ScatterPlus)[pol]()
    r = run(env, p)
    return dict(layout=li, seed=seed, range=rng_m, tier=tier, policy=pol, **r)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--layouts', type=Path, default=HERE / 'layouts/dev_b5.json')
    ap.add_argument('--seeds', type=int, default=2)
    ap.add_argument('--horizon', type=float, default=1200.)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--policies', default='P0,P1,P2');ap.add_argument('--tiers', default='nominal,no3,all3')
    a = ap.parse_args()
    lays = load_layouts(a.layouts)
    pols = tuple(a.policies.split(','));tiers = tuple(a.tiers.split(','))
    grid = list(itertools.product(range(len(lays)), range(a.seeds), (math.inf, 3., 1., .5), tiers, pols))
    with Pool(12) as pool:
        rows = pool.map(job, [(li, lays[li], 1000 + s, r, t, p, a.horizon) for li, s, r, t, p in grid], chunksize=8)
    a.out.write_text(json.dumps(rows))
    print(f'{"tier":6s} {"policy":3s} ' + ' '.join(f'{"r="+str(r):>18s}' for r in ('inf', 3., 1., .5)))
    for tier in tiers:
        for pol in pols:
            cells = []
            for r in (math.inf, 3., 1., .5):
                g = [x for x in rows if x['tier'] == tier and x['policy'] == pol and x['range'] == r]
                ok = [x['t'] for x in g if x['success']]
                tt = [x['t'] if x['success'] else a.horizon for x in g]
                cells.append(f'{len(ok):2d}/{len(g)} {statistics.mean(tt):6.0f}s')
            print(f'{tier:6s} {pol:3s} ' + ' '.join(f'{c:>18s}' for c in cells))


if __name__ == '__main__':
    main()

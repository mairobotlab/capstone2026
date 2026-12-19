"""Where does distribution pay in MASCOT? Rule strategies against docked P0 (paired, dev layouts) over the system and
scenario parameters that the root-cause analysis named: radio range, tier mix, arena size, reconfiguration cost.
Strategies: P0 docked; P2 split (H-A carries, C scouts); D3+; M2 scouts for 240 s while M1 carries docked; M2 split
while M1 docked. Usage: crossover.py --out results/crossover_v1.json"""
import argparse
import copy
import itertools
import json
import math
import random
import statistics as st
from multiprocessing import Pool

from rules import D3Plus, Docked, ScatterThenDock, SplitD3, run
from sim import Env, System, load_layouts, HERE
from ppo import TIERS

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())
ARENAS = {'6-7.5m': 'layouts/dev_b10_6to7.5.json', '9-12m': 'layouts/dev_b10_9to12.json'}


class BySet:
    def __init__(self, p1, p2):
        self.p = {'M1': p1, 'M2': p2}

    def choose(self, env, uid, cs):
        return self.p[uid.split(':')[0]].choose(env, uid, cs)


POL = dict(P0=Docked, P2=SplitD3, D3p=D3Plus, M2scout240=lambda: BySet(Docked(), ScatterThenDock(240.)),
           M2split=lambda: BySet(Docked(), SplitD3()))


def spec_for(rscale):
    s = copy.deepcopy(SPEC)
    s['decouple']['duration_s'] *= rscale;s['couple']['join_s'] *= rscale
    s['couple']['approach_moves'] = [[k, v * rscale] for k, v in s['couple']['approach_moves']]
    return s


def job(a):
    arena, li, seed, pol, radio, tiers, rscale = a
    lay = load_layouts(HERE / ARENAS[arena])[li]
    env = Env(System(spec_for(rscale)), lay, seed=seed, horizon=7200., comm_range=radio, tier_override=TIERS[tiers], share_plans=True)
    r = run(env, POL[pol]())
    return dict(arena=arena, li=li, seed=seed, pol=pol, radio=radio, tiers=tiers, rscale=rscale, ok=r['success'], t=r['t'])


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('--out', required=True);ap.add_argument('--layouts', type=int, default=24)
    a = ap.parse_args()
    conds = list(itertools.product(ARENAS, (1., 2., 3., math.inf), ('nominal', 'no3'), (1., .5)))
    grid = [(ar, li, 1000 + s, p, rc, ti, rs) for ar, rc, ti, rs in conds for li in range(a.layouts) for s in (0, 1) for p in POL]
    with Pool(14) as pool:
        rows = pool.map(job, grid, chunksize=4)
    json.dump(rows, open(a.out, 'w'))
    idx = {(r['arena'], r['radio'], r['tiers'], r['rscale'], r['li'], r['seed'], r['pol']): r for r in rows}
    print(f'{"arena":7s} {"radio":5s} {"tiers":7s} {"recfg":5s} ' + ' '.join(f'{p:>20s}' for p in list(POL)[1:]))
    for ar, rc, ti, rs in conds:
        keys = [(li, 1000 + s) for li in range(a.layouts) for s in (0, 1)
                if all(idx[(ar, rc, ti, rs, li, 1000 + s, p)]['ok'] for p in POL)]
        cells = []
        for p in list(POL)[1:]:
            d = [idx[(ar, rc, ti, rs, li, s, p)]['t'] / idx[(ar, rc, ti, rs, li, s, 'P0')]['t'] - 1 for li, s in keys]
            rnd = random.Random(0);bs = sorted(st.mean(rnd.choices(d, k=len(d))) for _ in range(1000))
            sig = '*' if bs[25] > 0 or bs[974] < 0 else ' '
            cells.append(f'{100 * st.mean(d):+6.1f}% [{100 * bs[25]:+5.1f},{100 * bs[974]:+5.1f}]{sig}')
        print(f'{ar:7s} {str(rc):5s} {ti:7s} {rs:<5} ' + ' '.join(f'{c:>20s}' for c in cells))

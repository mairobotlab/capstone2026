"""Failure-scene analysis on dev layouts: where a team's time goes, by box and by decision.

Runs a rule team (P0/P1/P2) or a learned actor (checkpoint, greedy or sampled) on dev layouts and records, per box,
the first time each chain stage is reached (detected, named, named by a unit able to carry it, aboard, its carrier
knows the goal, delivered: Env.stage), who named it and whether that unit could carry it (discoverer != carrier), the
tier, and per episode the options taken and how they ended (rendezvous arrived or met, couplings, refusals).
Usage: analyse.py --policy P2|<ckpt.pt> [--greedy] [--radio 1.0] [--out file.json]
"""
import argparse
import collections
import json
from multiprocessing import Pool

import numpy as np

from sim import Env, System, load_layouts, HERE

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())


def _policy(name, state):
    if name in ('P0', 'P1', 'P2', 'P3', 'P4', 'D3p', 'SCp'):
        from rules import D3Plus, Docked, ScatterGather, ScatterPlus, SplitD3, SplitPursuit
        p = dict(P0=Docked, P1=SplitPursuit, P2=SplitD3, P3=lambda: ScatterGather('HA+C'), P4=lambda: ScatterGather('HCA'), D3p=D3Plus, SCp=ScatterPlus)[name]()
        return lambda env, uid, cs: p.choose(env, uid, cs)
    from policy import TeamPolicy
    tp = TeamPolicy(state);mode, rng = ('greedy' if name == 'greedy' else 'sample'), np.random.default_rng(0)

    def choose(env, uid, cs):
        return tp.choose(env, uid, cs, mode, rng)

    return choose


def episode(a):
    name, state, lay, seed, radio, horizon, tiers, reconfig, plans, start = a
    from ppo import TIERS
    choose = _policy(name, state)
    env = Env(System(SPEC), lay, seed=seed, horizon=horizon, comm_range=radio, tier_override=TIERS[tiers], reconfig=reconfig,
              share_plans=plans, start=start)
    n = len(env.objects);first = [[None] * 7 for _ in range(n)];namer = [None] * n;k = 0
    while not env.done and k < 6000:
        for uid in env.decision_units():
            env.act(uid, choose(env, uid, env.candidates(uid)));k += 1
        env.advance()
        for o in range(n):
            st = env.stage(o)
            for s in range(1, st + 1):
                if first[o][s] is None:
                    first[o][s] = env.t
            if namer[o] is None and st >= 2:
                namer[o] = next((u.ut for u in env.units.values() if (u.know.objs.get(o) or {}).get('cls') is not None), None)
    ends = collections.Counter((x[2], x[3] if isinstance(x[3], str) else 'tuple') for x in env.log)
    boxes = [dict(tier=env.objects[o]['cls'], first=first[o], namer=namer[o],
                  namer_capable=None if namer[o] is None else all(env.sys.unit(namer[o])['capacity'].get(kk, 0.) >= v - 1e-9
                                                                  for kk, v in env.sys.requires(env.objects[o]['cls']).items()))
             for o in range(n)]
    return dict(layout=lay['seed'], seed=seed, success=env.success, t=env.t, decisions=k, boxes=boxes,
                ends={f'{a}:{b}': c for (a, b), c in ends.items()}, use={'/'.join(key): v for key, v in env.use.items()})


def summary(rows):
    ok = [r for r in rows if r['success']]
    print(f'success {len(ok)}/{len(rows)}  mean time (successful) {np.mean([r["t"] for r in ok]):.0f} s')
    names = ('detected', 'named', 'capable knows', 'aboard', 'carrier knows goal', 'delivered')
    for label, sel in (('all boxes', lambda b: True), ('named by a unit that cannot carry it', lambda b: b['namer_capable'] is False),
                       ('named by a capable unit', lambda b: b['namer_capable'] is True), ('tier 3', lambda b: b['tier'] == 3)):
        B = [b for r in ok for b in r['boxes'] if sel(b)]
        if not B:
            continue
        gaps = []
        for s in range(1, 6):
            d = [b['first'][s + 1] - b['first'][s] for b in B if b['first'][s] is not None and b['first'][s + 1] is not None]
            gaps.append(f'{names[s - 1]}->{names[s]} {np.median(d):.0f}' if d else '-')
        print(f'  {label} (n={len(B)}): median s ' + ', '.join(gaps))
    E = collections.Counter()
    for r in rows:
        E.update(r['ends'])
    print('  option ends per episode:', {k: round(v / len(rows), 1) for k, v in sorted(E.items(), key=lambda kv: -kv[1])[:14]})


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('--policy', required=True);ap.add_argument('--greedy', action='store_true')
    ap.add_argument('--radio', type=float, default=1.);ap.add_argument('--horizon', type=float, default=3600.)
    ap.add_argument('--layouts', default=str(HERE / 'layouts/dev_b10_6to7.5.json'));ap.add_argument('--out')
    ap.add_argument('--procs', type=int, default=14);ap.add_argument('--tiers', default='nominal')
    ap.add_argument('--reconfig', default='primitive');ap.add_argument('--plans', action='store_true');ap.add_argument('--start')
    a = ap.parse_args()
    state = None;name = a.policy
    if a.policy.endswith('.pt'):
        import torch
        state = torch.load(a.policy, map_location='cpu');name = 'greedy' if a.greedy else 'sample'
    lays = load_layouts(a.layouts)
    with Pool(a.procs) as pool:
        rows = pool.map(episode, [(name, state, l, s, a.radio, a.horizon, a.tiers, a.reconfig, a.plans, a.start) for l in lays for s in (1000, 1001)])
    if a.out:
        json.dump(rows, open(a.out, 'w'))
    summary(rows)

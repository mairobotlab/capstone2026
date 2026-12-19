"""Per-regime evaluation (pre-registered 10-23): a checkpoint (greedy, docked start, free to reconfigure) against the
rule strategies in every regime: radio 1 / 2 / 3 m x tiers (nominal, no3), dev layouts x 2 seeds. Reports per regime:
success, paired time vs P0 and vs the regime's best rule (the fixed strategy best on average there), and how often the
learner reconfigured (did it split where splitting pays, dock where docking does?). Usage:
eval_regimes.py <ckpt.pt> [--reconfig form] [--out f.json]"""
import argparse
import itertools
import json
import random
import statistics as st
from multiprocessing import Pool

import numpy as np

from crossover import POL
from sim import Env, System, load_layouts, HERE
from ppo import TIERS

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())
LAYS = HERE / 'layouts/dev_b10_6to7.5.json'
LAYS_ARG = None                                  # --lays: another layout file (e.g. the held-out test set)


def job(a):
    who, state, li, seed, radio, tiers, reconfig, mode, switch = a
    lay = load_layouts(LAYS_ARG or LAYS)[li]
    env = Env(System(SPEC), lay, seed=seed, horizon=7200., comm_range=radio, tier_override=TIERS[tiers], share_plans=True,
              reconfig=reconfig if who == 'learned' else 'primitive')
    if who == 'learned':
        from decision_audit import Policy
        pol = Policy('learned', state, mode, seed, switch)
    else:
        pol = POL[who]()
    k = 0
    while not env.done and k < 6000:
        for uid in env.decision_units():
            env.act(uid, pol.choose(env, uid, env.candidates(uid)));k += 1
        env.advance()
    split = sum(1 for x in env.log if x[2] in ('DECOUPLED', 'FORMED') and (x[2] == 'DECOUPLED' or '+' in str(x[3])))
    return dict(who=who, li=li, seed=seed, radio=radio, tiers=tiers, ok=env.success, t=env.t, reconfigs=split)


def ci(d):
    rnd = random.Random(0);bs = sorted(st.mean(rnd.choices(d, k=len(d))) for _ in range(2000))
    return st.mean(d), bs[50], bs[1949]


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('ckpt');ap.add_argument('--reconfig', default='form');ap.add_argument('--out')
    ap.add_argument('--layouts', type=int, default=48);ap.add_argument('--procs', type=int, default=14)
    ap.add_argument('--lays', default=None)
    ap.add_argument('--radios', default='1,2,3')                      # radio ranges ('inf': shared knowledge, one set)                          # layout file (default: the dev set)
    ap.add_argument('--mode', default='greedy', choices=('greedy', 'sample'));ap.add_argument('--switch', type=float, default=None)   # default: the checkpoint's own margin
    a = ap.parse_args()
    LAYS_ARG = a.lays                                # (module level: set before the pool forks)
    import torch
    state = torch.load(a.ckpt, map_location='cpu')
    regimes = list(itertools.product([float('inf') if x == 'inf' else float(x) for x in a.radios.split(',')], ('nominal', 'no3')))
    whos = ['learned'] + list(POL)
    grid = [(w, state if w == 'learned' else None, li, 1000 + s, r, ti, a.reconfig, a.mode, a.switch) for r, ti in regimes for li in range(a.layouts)
            for s in (0, 1) for w in whos]
    with Pool(a.procs) as pool:
        rows = pool.map(job, grid, chunksize=2)
    if a.out:
        json.dump(rows, open(a.out, 'w'))
    idx = {(x['who'], x['radio'], x['tiers'], x['li'], x['seed']): x for x in rows}
    from policy import TeamPolicy
    print(f'== {a.ckpt} mode {a.mode} switch {a.switch if a.switch is not None else TeamPolicy(state).switch_s} s')
    for r, ti in regimes:
        keys = [(li, 1000 + s) for li in range(a.layouts) for s in (0, 1) if all(idx[(w, r, ti, li, 1000 + s)]['ok'] for w in whos)]
        means = {w: st.mean(idx[(w, r, ti, *k)]['t'] for k in keys) for w in whos}
        best = min(POL, key=lambda w: means[w])
        d0 = [idx[('learned', r, ti, *k)]['t'] / idx[('P0', r, ti, *k)]['t'] - 1 for k in keys]
        db = [idx[('learned', r, ti, *k)]['t'] / idx[(best, r, ti, *k)]['t'] - 1 for k in keys]
        m0, m1 = ci(d0), ci(db)
        rec = np.mean([idx[('learned', r, ti, li, 1000 + s)]['reconfigs'] > 0 for li in range(a.layouts) for s in (0, 1)])
        okl = sum(idx[('learned', r, ti, li, 1000 + s)]['ok'] for li in range(a.layouts) for s in (0, 1))
        print(f'  radio {r:.0f} m {ti:7s}: learned {okl}/{2 * a.layouts} ok | vs P0 {100 * m0[0]:+5.1f}% [{100 * m0[1]:+.1f},{100 * m0[2]:+.1f}] | '
              f'best rule here {best} ({100 * (means[best] / means["P0"] - 1):+.1f}% vs P0): learned vs it {100 * m1[0]:+5.1f}% '
              f'[{100 * m1[1]:+.1f},{100 * m1[2]:+.1f}] | reconfigured in {100 * rec:.0f}% of episodes')

"""Is the learned policy's start decision wrong, or its play after a split? Each set's first decision is forced to a
FORM into a split composition (or left to the policy: 'own'); the learned policy plays everything else. Paired over
dev layouts x seeds, per regime. Usage: split_probe.py <ckpt.pt> [--layouts 48]"""
import argparse
import itertools
import json
import random
import statistics as st
from multiprocessing import Pool

from decision_audit import Policy
from ppo import TIERS
from sim import Env, System, load_layouts, HERE

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())
FORCE = ('own', 'HA+C', 'H+C+A')


def job(a):
    state, li, seed, radio, tiers, force = a
    env = Env(System(SPEC), load_layouts(HERE / 'layouts/dev_b10_6to7.5.json')[li], seed=seed, horizon=7200., comm_range=radio,
              tier_override=TIERS[tiers], share_plans=True, reconfig='form')
    pol = Policy('learned', state);first = set();k = 0
    while not env.done and k < 6000:
        for uid in env.decision_units():
            cs = env.candidates(uid);c = None;fam = uid.split(':')[0]
            if force != 'own' and fam not in first:
                first.add(fam);c = next((x for x in cs if x['kind'] == 'FORM' and '+'.join(sorted(x['target'])) == '+'.join(sorted(force.split('+')))), None)
            env.act(uid, c or pol.choose(env, uid, cs));k += 1
        env.advance()
    split = sum(1 for x in env.log if x[2] in ('FORMED', 'DECOUPLED'))
    return dict(li=li, seed=seed, radio=radio, tiers=tiers, force=force, ok=env.success, t=env.t, reconfigs=split, couples=env.stats['couples'])


def ci(d):
    rnd = random.Random(0);bs = sorted(st.mean(rnd.choices(d, k=len(d))) for _ in range(2000))
    return st.mean(d), bs[50], bs[1949]


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('ckpt');ap.add_argument('--layouts', type=int, default=48);ap.add_argument('--out')
    ap.add_argument('--procs', type=int, default=4)
    a = ap.parse_args()
    import torch
    state = torch.load(a.ckpt, map_location='cpu')
    regimes = [(1., 'nominal'), (3., 'nominal'), (1., 'no3'), (3., 'no3')]
    grid = [(state, li, 1000 + s, r, ti, f) for (r, ti) in regimes for li in range(a.layouts) for s in (0, 1) for f in FORCE]
    with Pool(a.procs) as pool:
        rows = pool.map(job, grid, chunksize=2)
    if a.out:
        json.dump(rows, open(a.out, 'w'))
    idx = {(x['radio'], x['tiers'], x['li'], x['seed'], x['force']): x for x in rows}
    print(f'== {a.ckpt}: forced first FORM per set, learned play after (paired vs its own start decision)')
    for r, ti in regimes:
        keys = [(li, 1000 + s) for li in range(a.layouts) for s in (0, 1) if all(idx[(r, ti, li, 1000 + s, f)]['ok'] for f in FORCE)]
        own = {k: idx[(r, ti, *k, 'own')]['t'] for k in keys}
        out = [f'own {st.mean(own.values()):.0f} s']
        for f in FORCE[1:]:
            m = ci([idx[(r, ti, *k, f)]['t'] / own[k] - 1 for k in keys]);out.append(f'{f} {100 * m[0]:+.1f}% [{100 * m[1]:+.1f},{100 * m[2]:+.1f}]')
        print(f'  radio {r:.0f} m {ti:7s} n={len(keys)}: ' + ' | '.join(out))

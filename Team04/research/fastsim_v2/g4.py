"""Gate G4: does the learning signal point the right way at the decisions that matter?

Decision states are sampled from rule-team episodes (P2, radio 1 m) on dev layouts. At each, up to four alternatives
of different kinds (the policy's choice and others) are forced, each followed by K rollouts of the same rule team to the
end. The truth is the mean mission time per alternative. The signal is what a learner sees for that option: the task
reward until the unit's next decision (-dt/H) plus the potential change over the option (Phi(s') - Phi(s)). For pairs
whose times differ significantly (Welch t, p < 0.05), the share whose signal difference has the right sign is reported
(signal, task only, potential only), by the pair of decision kinds. Usage: g4.py [--layouts 24] [--k 6] [--p 0.08]
"""
import argparse
import collections
import copy
import json
import math
import random
from multiprocessing import Pool

import numpy as np
from scipy import stats

from rules import SplitD3
from sim import Env, System, load_layouts, HERE

ROLL = dict(horizon=3600., comm_range=1.)


def alternatives(cs, chosen):
    """The choice and the best candidate of each other kind (one per kind)."""
    first = {}
    for c in sorted(cs, key=lambda c: c.get('dist', 0.)):
        first.setdefault(c['kind'], c)
    alts = [chosen] + [c for k, c in first.items() if k != chosen['kind'] and k not in ('ACCEPT', 'REJECT')]
    return alts[:4]


def light(env):
    """Clear path caches so a deepcopy stays small (they rebuild on demand)."""
    for g in env.grid._graphs.values():
        g['cache'] = {}
    return env


def rollout(env, pol, uid, c, seed):
    e = copy.deepcopy(env);p = copy.deepcopy(pol);e.rng = np.random.default_rng(seed)
    t0, phi0 = e.t, e.potential();H = e.H
    e.act(uid, c);sig = None;k = 0
    while not e.done and k < 20000:
        for v in e.decision_units():
            if sig is None and v == uid:
                sig = (-(e.t - t0) / H, e.potential() - phi0)
            e.act(v, p.choose(e, v, e.candidates(v)));k += 1
        e.advance()
    if sig is None:
        sig = (-(e.t - t0) / H, e.potential() - phi0)
    return e.t if e.success else e.H + 600., sig


def episode(a):
    lay, seed, K, prob = a
    env = Env(System(str(HERE / 'systems/mascot.json')), lay, seed=seed, **ROLL);pol = SplitD3()
    rnd = random.Random(seed * 7 + 1);out = [];k = 0
    while not env.done and k < 20000:
        for uid in env.decision_units():
            cs = env.candidates(uid);c = pol.choose(env, uid, cs);k += 1
            if cs[0]['kind'] not in ('ACCEPT', 'REJECT') and rnd.random() < prob:
                alts = alternatives(cs, c)
                if len(alts) >= 2:
                    light(env);rows = []
                    for alt in alts:
                        T, S = zip(*[rollout(env, pol, uid, alt, 10_000 * seed + 97 * j + 13 * len(rows)) for j in range(K)])
                        rows.append(dict(kind=alt['kind'], T=list(T), task=[s[0] for s in S], phi=[s[1] for s in S]))
                    out.append(dict(layout=lay['seed'], seed=seed, t=env.t, ut=env.units[uid].ut, chosen=c['kind'], alts=rows))
            env.act(uid, c)
        env.advance()
    return out


def analyse(states):
    agree = collections.defaultdict(lambda: collections.Counter())
    for s in states:
        A = s['alts']
        for i in range(len(A)):
            for j in range(i + 1, len(A)):
                a, b = A[i], A[j]
                if np.std(a['T']) + np.std(b['T']) == 0:
                    continue
                p = stats.ttest_ind(a['T'], b['T'], equal_var=False).pvalue
                if not p < .05:
                    continue
                better = np.mean(a['T']) < np.mean(b['T'])           # a is better (shorter mission)
                key = tuple(sorted((a['kind'], b['kind'])))
                for name, f in (('signal', lambda x: np.mean(x['task']) + np.mean(x['phi'])), ('task', lambda x: np.mean(x['task'])),
                                ('phi', lambda x: np.mean(x['phi']))):
                    ok = (f(a) > f(b)) == better
                    agree[key][name] += ok;agree['ALL'][name] += ok
                agree[key]['n'] += 1;agree['ALL']['n'] += 1
    return agree


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--layouts', type=int, default=24);ap.add_argument('--k', type=int, default=6);ap.add_argument('--p', type=float, default=.08)
    ap.add_argument('--out', default=str(HERE / 'results/g4_v1.json'))
    a = ap.parse_args()
    lays = load_layouts(HERE / 'layouts/dev_b10_6to7.5.json')[:a.layouts]
    with Pool(14) as pool:
        states = [s for r in pool.map(episode, [(l, 3000 + i, a.k, a.p) for i, l in enumerate(lays)]) for s in r]
    json.dump(states, open(a.out, 'w'))
    ag = analyse(states)
    print(f'{len(states)} decision states, {ag["ALL"]["n"]} significant pairs')
    for key, c in sorted(ag.items(), key=lambda kv: -kv[1]['n']):
        if c['n'] >= 3 or key == 'ALL':
            print(f'  {str(key):38s} n={c["n"]:3d}  signal {c["signal"] / c["n"]:.2f}  task-only {c["task"] / c["n"]:.2f}  potential-only {c["phi"] / c["n"]:.2f}')

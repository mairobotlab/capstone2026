"""What a checkpoint does at a set's first decision (docked start), averaged over dev layouts, per regime: with a
structural head, the seconds it expects each composition to save against staying and how often it would choose it
(greedy); without one, the actor's probability per candidate kind / FORM target. Usage: start_probs.py <ckpt.pt> [...]"""
import collections
import json
import sys

import numpy as np
import torch

import compose
import features as F
from policy import TeamPolicy
from ppo import TIERS
from sim import Env, System, load_layouts, HERE

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())

if __name__ == '__main__':
    lays = load_layouts(HERE / 'layouts/dev_b10_6to7.5.json')
    for path in sys.argv[1:]:
        tp = TeamPolicy(torch.load(path, map_location='cpu'))
        for radio, tiers in ((1., 'nominal'), (3., 'no3')):
            P = collections.defaultdict(list);G = collections.defaultdict(list);pick = collections.Counter()
            for li, lay in enumerate(lays):
                env = Env(System(SPEC), lay, seed=1000, horizon=7200., comm_range=radio, tier_override=TIERS[tiers], share_plans=True, reconfig='form')
                for uid in env.decision_units():
                    cs = env.candidates(uid)
                    if tp.head is not None:
                        opts = compose.options(cs, env, uid);q = tp.struct(env, uid, opts)
                        for o, qq in zip(opts, q):
                            G[compose.name(o)].append((qq - q[0]) * tp.temp)
                        pick[compose.name(opts[compose.pick(q, 'greedy', None, tp.temp)])] += 1
                        continue
                    kept, X, m, g, lg = tp.task(env, uid, cs);p = np.exp(lg - lg.max());p /= p.sum();acc = collections.Counter()
                    for c, qq in zip(kept, p):
                        acc['FORM ' + '+'.join(sorted(c['target'])) if c['kind'] == 'FORM' else c['kind']] += qq
                    for k in set(P) | set(acc):
                        P[k].append(acc.get(k, 0.))
            if tp.head is not None:
                n = sum(pick.values())
                print(f'{path} radio {radio:.0f} m {tiers}: expected gain vs stay (s) ' + ', '.join(f'{k} {np.mean(v):+.0f}' for k, v in sorted(G.items(), key=lambda x: -np.mean(x[1])))
                      + ' | greedy picks ' + ', '.join(f'{k} {v / n:.2f}' for k, v in pick.most_common()))
            else:
                print(f'{path} radio {radio:.0f} m {tiers}: ' + ', '.join(f'{k} {np.mean(v):.3f}' for k, v in sorted(P.items(), key=lambda x: -np.mean(x[1]))))

"""Paired comparison of a learned policy (analyse.py rows) with the rule teams (N0 rows) on the dev episodes, overall
and by the number of tier-3 boxes in the world (where splitting pays and where it does not).
Usage: compare.py <scenes.json> [--n0 results/n0_dev_b10_v4.json] [--radio 1.0]"""
import argparse
import collections
import json
import math
import random

import numpy as np

from sim import HERE


def ci(d):
    rnd = random.Random(0);bs = sorted(np.mean(rnd.choices(d, k=len(d))) for _ in range(2000))
    return np.mean(d), bs[50], bs[1949]


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('scenes');ap.add_argument('--n0', default=str(HERE / 'results/n0_dev_b10_v4.json'))
    ap.add_argument('--radio', type=float, default=1.);ap.add_argument('--tiers', default='nominal')
    a = ap.parse_args()
    ours = {(r['layout'], r['seed']): r for r in json.load(open(a.scenes))}
    lays = {l['seed']: l for l in json.load(open(HERE / 'layouts/dev_b10_6to7.5.json'))['layouts']}
    n0 = json.load(open(a.n0));li = {i: l['seed'] for i, l in enumerate(json.load(open(HERE / 'layouts/dev_b10_6to7.5.json'))['layouts'])}
    print(f'learned: success {sum(r["success"] for r in ours.values())}/{len(ours)}')
    for pol in ('P0', 'P1', 'P2'):
        ref = {(li[x['layout']], x['seed']): x for x in n0 if x['tier'] == a.tiers and x['range'] == a.radio and x['policy'] == pol}
        groups = collections.defaultdict(list)
        for k, r in ours.items():
            q = ref.get(k)
            if q and q['success'] and r['success']:
                t3 = sum(b['tier'] == 3 for b in lays[k[0]]['boxes']);d = r['t'] / q['t'] - 1
                groups['all'].append(d);groups['tier3 0-1' if t3 <= 1 else 'tier3 2' if t3 == 2 else 'tier3 3+'].append(d)
        print(f'  vs {pol} (success {sum(x["success"] for x in ref.values())}/{len(ref)}): ' + '  '.join(
            f'{g} n={len(v)} {100 * ci(v)[0]:+.1f}% [{100 * ci(v)[1]:+.1f}, {100 * ci(v)[2]:+.1f}]' for g, v in sorted(groups.items())))

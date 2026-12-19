"""v3 (user 11-27: s-bot one to three sets): checks/time_limit.py's rule for s-bot at THREE sets (base policy =
planned.hold from the docked start in s-bot's rule model; every dev world of three sets, env seeds 0, 1, radios 1, 2, 3 m
and unlimited, horizon 10800 s; 99th percentile, goal not reachable excluded). The s-bot limit (4800 s, from one and two
sets) holds for v3 if every three-set condition's 99th percentile is <= 4800 s. Output v3/logs/time_limit_sbot3.json.
Run from research/fastsim_v2 with venv-learn and the usual settings: python -B ../v2_20261123/v3/time_limit_sbot3.py [procs]"""
import json
import math
import sys
from multiprocessing import Pool

import numpy as np

sys.argv.append('--sbot')
sys.path.insert(0, '../v2_20261123/checks')
import time_limit as TL  # noqa: E402   (its run is under __main__; importing only defines one() and FILES)
from sim import load_layouts  # noqa: E402

INF = float('inf')
TL.FILES = {3: ('layouts/v2_dev_3set.json', (1., 2., 3., INF))}

if __name__ == '__main__':
    procs = next((int(a) for a in sys.argv[1:] if a.isdigit()), 3)
    f, radios = TL.FILES[3]
    jobs = [(3, li, s, r) for li in range(len(load_layouts(f))) for s in (0, 1) for r in radios]
    with Pool(procs) as p:
        R = p.map(TL.one, jobs, chunksize=2)
    open('../v2_20261123/v3/logs/time_limit_sbot3.json', 'w').write(json.dumps(R))
    need = 0.
    for r in radios:
        X = [x for x in R if x['r'] == r];Y = [x for x in X if x['ok'] or not x['why'].startswith('goal not reachable')]
        q = float(np.percentile([x['end'] if x['ok'] else 1e9 for x in Y], 99, method='higher'));need = max(need, q)
        print(f'3 sets radio {r}: {len(X)} missions, failed {sum(not x["ok"] for x in X)} {sorted({x["why"] for x in X if not x["ok"]})}, '
              f'99th percentile {q:.0f} s, max {max(x["end"] for x in X if x["ok"]):.0f} s', flush=True)
    print(f'needed limit {600 * math.ceil(need / 600):.0f} s' if need < 1e9 else 'a condition fails over 1 %',
          '-> s-bot 4800 s holds' if need <= 4800 else '-> s-bot 4800 s does NOT hold')

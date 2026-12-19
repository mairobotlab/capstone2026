"""G3-lite: the fast simulator against B0's 2D mission (MuJoCo-calibrated) on the same worlds.

Worlds: runs/calibration/worlds5cal 101-120 (copied from ~/mascot_work/scriptopt, 11-01) (one set, 5 boxes, B0 run bl1, streams k = 0-2).
Compares the docked strategy (fast P0 vs B0 m1) per world: success, mean time, rank correlation.
Usage: calibrate.py [--set key=value ...] (overrides of the system description, dotted keys).
"""
import argparse
import copy
import json
import math
import statistics
from multiprocessing import Pool
from pathlib import Path

from rules import Docked, SplitD3, run
from sim import Env, System, load_layouts

HERE = Path(__file__).resolve().parent
B0 = HERE.parents[1] / 'runs/calibration/b0_2d_diag'     # B0 2D's instrumented runs (copied from ~/mascot_work/scriptopt/2d/diag, 11-01)


def b0(world, policy='m1'):
    out = []
    for k in range(3):
        f = B0 / f'bl1_{world}_{k}_{policy}.json'
        if f.exists():
            d = json.loads(f.read_text());out.append((d['ok'], d['t']))
    return out


def job(a):
    spec, lay, seed, pol = a
    env = Env(System(spec), lay, seed=seed, horizon=3000., comm_range=math.inf)   # B0 is one planner: shared knowledge
    r = run(env, dict(P0=Docked, P2=SplitD3)[pol]())
    return lay['seed'], seed, r['success'], r['t']


def spearman(x, y):
    rx = {v: i for i, v in enumerate(sorted(range(len(x)), key=lambda i: x[i]))}
    ry = {v: i for i, v in enumerate(sorted(range(len(y)), key=lambda i: y[i]))}
    n = len(x);d2 = sum((rx[i] - ry[i]) ** 2 for i in range(n))
    return 1 - 6 * d2 / (n * (n * n - 1)) if n > 2 else float('nan')


def evaluate(spec, lays, seeds=6, pol='P0', ref_policy='m1'):
    with Pool(12) as pool:
        rows = pool.map(job, [(spec, l, 500 + s, pol) for l in lays for s in range(seeds)])
    per = {}
    for w, s, ok, t in rows:
        per.setdefault(w, []).append((ok, t))
    W, fast, ref = [], [], []
    for l in lays:
        w = l['seed'];b = [t for ok, t in b0(w, ref_policy) if ok];f = [t for ok, t in per[w] if ok]
        if b and f:
            W.append(w);fast.append(statistics.mean(f));ref.append(statistics.mean(b))
    ratio = [f / r for f, r in zip(fast, ref)]
    return dict(worlds=len(W), fast_success=sum(ok for v in per.values() for ok, _ in v), fast_runs=len(rows),
                b0_success=sum(ok for l in lays for ok, _ in b0(l['seed'], ref_policy)), mean_fast=statistics.mean(fast), mean_b0=statistics.mean(ref),
                ratio_mean=statistics.mean(ratio), ratio_min=min(ratio), ratio_max=max(ratio), spearman=spearman(fast, ref),
                per_world={w: (round(f), round(r)) for w, f, r in zip(W, fast, ref)})


def override(spec, kv):
    spec = copy.deepcopy(spec)
    for item in kv:
        key, val = item.split('=');node = spec;parts = key.split('.')
        for p in parts[:-1]:
            node = node[p]
        node[parts[-1]] = json.loads(val)
    return spec


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('--set', nargs='*', default=[]);ap.add_argument('--seeds', type=int, default=6)
    a = ap.parse_args()
    spec = override(json.loads((HERE / 'systems/mascot.json').read_text()), a.set)
    every = load_layouts(HERE / 'layouts/cal_b0_worlds5cal.json')
    for part, lays in (('fit 101-110', [l for l in every if l['seed'] <= 110]), ('held-out 111-120', [l for l in every if l['seed'] > 110])):
        res = {}
        print('--', part)
        for pol, ref in (('P0', 'm1'), ('P2', 'd3')):
            r = res[pol] = evaluate(spec, lays, a.seeds, pol, ref)
            print(pol, 'vs B0', ref, json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items() if k != 'per_world'}))
        common = sorted(set(res['P0']['per_world']) & set(res['P2']['per_world']))
        f = [res['P2']['per_world'][w][0] / res['P0']['per_world'][w][0] for w in common]
        b = [res['P2']['per_world'][w][1] / res['P0']['per_world'][w][1] for w in common]
        print('split/docked time ratio on %d common worlds: fast %.3f, B0 (d3/m1) %.3f, rank corr of the ratio %.2f' % (
            len(common), statistics.mean(f), statistics.mean(b), spearman(f, b)))

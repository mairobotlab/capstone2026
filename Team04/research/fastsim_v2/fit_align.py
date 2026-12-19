"""Fit acquire.align_s[n] (s per load attempt, by unit size) so the fast simulator's load-approach time matches B0's
(instrumented clock), on fit worlds; report the held-out worlds. Usage: fit_align.py [--fit 101-110] [--seeds 3]"""
import argparse
import collections
import glob
import json
import math
from multiprocessing import Pool

from breakdown import TIMING
from calibrate import HERE
from rules import Docked, SplitD3, run
from sim import Env, System, load_layouts

LOGS = TIMING.parents[1] / 'snap/bl1/logs'


def b0(world, pol):
    """B0 load-approach s and load attempts by unit size, summed over its trials of this world."""
    t, n = collections.Counter(), collections.Counter()
    for f in glob.glob(str(TIMING / f'{world}_*_{pol}.json')):
        txt = open(f).read().strip()
        if not txt:
            continue
        d = json.loads(txt)
        if not d['ok']:
            continue
        for u, cats in d['per_unit'].items():
            t[min(len(u), 3)] += cats.get('load_approach', 0.)
        k = f.split('_')[-2]
        for e in json.load(open(LOGS / f'{world}_{k}_{pol}.json')):
            if e.get('what') == 'load':
                n[min(len(e['unit']), 3)] += 1
    return t, n


def fast(a):
    spec, lay, seed, pol = a
    env = Env(System(spec), lay, seed=seed, horizon=3000., comm_range=math.inf)
    r = run(env, dict(P0=Docked, P2=SplitD3)[pol]())
    t, n = collections.Counter(), collections.Counter()
    if r['success']:
        for (ut, o, ph), s in env.use.items():
            if o == 'ACQUIRE' and ph in ('travel', 'look', 'align'):
                t[min(len(ut), 3)] += s
        for k, v in env.attempts.items():
            n[min(len(k), 3)] += v
    return lay['seed'], t, n


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('--fit', default='101-110');ap.add_argument('--seeds', type=int, default=3)
    a = ap.parse_args();lo, hi = map(int, a.fit.split('-'))
    spec = json.loads((HERE / 'systems/mascot.json').read_text());spec['acquire']['align_s'] = {}
    lays = load_layouts(HERE / 'layouts/cal_b0_worlds5cal.json')
    for pol, ref in (('P0', 'm1'), ('P2', 'd3')):
        with Pool(12) as pool:
            rows = pool.map(fast, [(spec, l, 500 + s, pol) for l in lays for s in range(a.seeds)])
        for part, sel in (('fit', lambda w: lo <= w <= hi), ('held-out', lambda w: not lo <= w <= hi)):
            B, BN, F, FN = collections.Counter(), collections.Counter(), collections.Counter(), collections.Counter()
            for l in lays:
                w = l['seed']
                if not sel(w):
                    continue
                t, n = b0(w, ref);B.update(t);BN.update(n)
                for ww, ft, fn in rows:
                    if ww == w:
                        F.update(ft);FN.update(fn)
            print(pol, part, {n: dict(b0_per_attempt=round(B[n] / max(1, BN[n]), 1), fast_per_attempt=round(F[n] / max(1, FN[n]), 1),
                                      extra=round(B[n] / max(1, BN[n]) - F[n] / max(1, FN[n]), 1), attempts=(BN[n], FN[n])) for n in sorted(BN)})

"""The three learned layers alone and together (11-03; the 2 x 2 x 2 comparison agreed with the user 11-01): composition
B0's rule (planned.b0_rule) or the learned head (--comp, HC5c), exploration B0's or the learned explorer (--explore),
work allocation B0's or the learned allocator (--alloc), on the same dev runs (paired; a failure = horizon + 600 s),
plus P0 (always docked). Arms are named C/E/A with C in {B0, HC}, E in {-, x}, A in {-, a}: B0/-/- = B0 throughout,
HC/x/a = every layer learned. Reports each arm against B0--- and the layer effects (main effects and interactions
as mean paired differences). Usage: factorial.py --explore A.pt[,..] --alloc B.pt[,..] --dev F@radios [...] --n 48
--out results/factorial.json"""
import argparse
import itertools
import json
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import alloc_rpi as A
import explore_rpi as E
import explore_train as T
import head_train
import planned


def pol(comp, arm, explore, alloc, margin):
    if arm == 'P0':
        return planned.Planned(planned.fixed('HCA'))
    c, e, a = arm.split('/')
    return planned.Planned(planned.b0_rule if c == 'B0' else T._comp(comp), E.plug(explore, 0.) if e == 'x' else None, None,
                           A.Allocator(E.load(alloc), margin) if a == 'a' else None)


def one(a):
    lay, li, s, r, ti, comp, explore, alloc, margin, arm = a
    env = head_train.make_env(lay, 1000 + s, r, None, ti)
    acc = {}
    t = head_train.play(env, pol(comp, arm, explore, alloc, margin), acc=acc)
    return dict(li=li, s=s, r=r, ti=ti, m=arm, ok=env.success, t=t, still=round(sum(x['still'] for x in acc.values()) / len(acc), 1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--comp', default='runs/HC5c_s1/head_60.pt');ap.add_argument('--explore', required=True);ap.add_argument('--alloc', required=True)
    ap.add_argument('--margin', type=float, default=0.);ap.add_argument('--dev', nargs='+', required=True);ap.add_argument('--n', type=int, default=48)
    ap.add_argument('--procs', type=int, default=14);ap.add_argument('--out', required=True)
    a = ap.parse_args()
    arms = ['P0'] + ['/'.join(x) for x in itertools.product(('B0', 'HC'), ('-', 'x'), ('-', 'a'))]
    devs = E.files(a.dev, a.n)
    jobs = [(lay, (fi, li), s, r, ti, a.comp, a.explore, a.alloc, a.margin, m) for fi, (_, lays, radios, _) in enumerate(devs) for li, lay in enumerate(lays)
            for s in (0, 1) for r in radios for ti in ('nominal', 'no3') for m in arms]
    with Pool(a.procs) as p:
        R = p.map(one, jobs, chunksize=4)
    Path(a.out).write_text(json.dumps(dict(args=vars(a), runs=R)))
    key = lambda x: (tuple(x['li']), x['s'], x['r'], x['ti'])
    by = {m: {key(x): x for x in R if x['m'] == m} for m in arms}
    ks = sorted(by['B0/-/-'])
    print(f'{len(ks)} paired runs per arm; vs B0/-/- (B0 throughout): mean difference s, failures, standing still s/module')
    for fi, name in [(None, 'all')] + list(enumerate(f[0] for f in devs)):
        sel = [k for k in ks if fi is None or k[0][0] == fi]
        print(f'== {name} ({len(sel)} runs)')
        for m in arms:
            d = np.array([by[m][k]['t'] - by['B0/-/-'][k]['t'] for k in sel])
            print(f'  {m:7s} {d.mean():+8.1f} s ({100 * d.mean() / np.mean([by["B0/-/-"][k]["t"] for k in sel]):+.2f} %)  fails {sum(not by[m][k]["ok"] for k in sel):3d}  '
                  f'still {np.mean([by[m][k]["still"] for k in sel]):.0f}')
        t = {m: np.array([by[m][k]['t'] for k in sel]) for m in arms if m != 'P0'}
        f = lambda c, e, a_: t[f'{c}/{e}/{a_}']
        main = {'composition': np.mean([f('HC', e, a_) - f('B0', e, a_) for e in '-x' for a_ in '-a'], 0),
                'exploration': np.mean([f(c, 'x', a_) - f(c, '-', a_) for c in ('B0', 'HC') for a_ in '-a'], 0),
                'allocation': np.mean([f(c, e, 'a') - f(c, e, '-') for c in ('B0', 'HC') for e in '-x'], 0)}
        inter = {'comp x explore': np.mean([(f('HC', 'x', a_) - f('HC', '-', a_)) - (f('B0', 'x', a_) - f('B0', '-', a_)) for a_ in '-a'], 0),
                 'comp x alloc': np.mean([(f('HC', e, 'a') - f('HC', e, '-')) - (f('B0', e, 'a') - f('B0', e, '-')) for e in '-x'], 0),
                 'explore x alloc': np.mean([(f(c, 'x', 'a') - f(c, 'x', '-')) - (f(c, '-', 'a') - f(c, '-', '-')) for c in ('B0', 'HC')], 0)}
        print('  main effects (s): ' + ', '.join(f'{k} {v.mean():+.1f}' for k, v in main.items()) +
              ' | interactions (s, negative = better together): ' + ', '.join(f'{k} {v.mean():+.1f}' for k, v in inter.items()))


if __name__ == '__main__':
    main()

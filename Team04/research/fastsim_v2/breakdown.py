"""Where the time goes: B0 2D (instrumented clock, runs/calibration/b0_2d_diag/timing) vs the fast simulator, per
activity, mean s per trial on the calibration worlds (docked P0 vs m1, split P2 vs d3).
Usage: breakdown.py [--seeds 3] [--set key=value ...]"""
import argparse
import collections
import glob
import json
import math
from multiprocessing import Pool
from pathlib import Path

from calibrate import HERE, override
from rules import Docked, SplitD3, run
from sim import Env, System, load_layouts

TIMING = HERE.parents[1] / 'runs/calibration/b0_2d_diag/timing'
FAST = {('ACQUIRE', 'travel'): 'load_approach', ('ACQUIRE', 'look'): 'load_approach', ('ACQUIRE', 'acquire'): 'load_skill',
        ('DELIVER', 'travel'): 'deliver_approach', ('DELIVER', 'release'): 'unload_skill', ('INSPECT', 'travel'): 'inspect',
        ('INSPECT', 'look'): 'inspect', ('EXPLORE', 'travel'): 'explore', ('EXPLORE', 'look'): 'explore',
        ('COUPLE_WAIT', 'wait'): 'dock', ('COUPLING', 'couple'): 'dock', ('DECOUPLE', 'decouple'): 'undock',
        ('RENDEZVOUS', 'travel'): 'meet', ('WAIT', 'wait'): 'wait', ('IDLE', '-'): 'wait', ('PLAN', 'plan'): 'plan', ('ACQUIRE', 'align'): 'load_approach', ('COUPLING', 'travel'): 'dock'}
B0 = {'sweep': 'explore', 'tower_look': 'inspect', 'park': 'meet', 'sync': 'wait'}


def b0_rows(pol):
    out = []
    for f in sorted(glob.glob(str(TIMING / f'*_*_{pol}.json'))):
        txt = Path(f).read_text().strip()
        if txt:
            d = json.loads(txt);acc = collections.Counter()
            for u, cats in d['per_unit'].items():
                for c, s in cats.items():
                    c = 'wait' if c.startswith('wait:') else B0.get(c, c)
                    acc[('carrier' if len(u) >= 2 else 'scout' if u == 'C' else 'other', c)] += s
            out.append(dict(world=d['world'], ok=d['ok'], t=d['t'], acc=acc))
    return out


def job(a):
    spec, lay, seed, pol = a
    env = Env(System(spec), lay, seed=seed, horizon=3000., comm_range=math.inf)
    r = run(env, dict(P0=Docked, P2=SplitD3)[pol]());acc = collections.Counter()
    for (ut, o, ph), s in env.use.items():
        acc[('carrier' if len(ut) >= 2 else 'scout' if ut == 'C' else 'other', FAST.get((o, ph), o + '/' + ph))] += s
    return dict(world=lay['seed'], ok=r['success'], t=r['t'], acc=acc)


def table(rows, worlds):
    rows = [r for r in rows if r['ok'] and r['world'] in worlds]
    tot = collections.Counter()
    for r in rows:
        tot.update(r['acc'])
    return {k: v / max(1, len(rows)) for k, v in tot.items()}, sum(r['t'] for r in rows) / max(1, len(rows)), len(rows)


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('--seeds', type=int, default=3);ap.add_argument('--set', nargs='*', default=[])
    a = ap.parse_args()
    spec = override(json.loads((HERE / 'systems/mascot.json').read_text()), a.set)
    lays = load_layouts(HERE / 'layouts/cal_b0_worlds5cal.json')
    for pol, ref in (('P0', 'm1'), ('P2', 'd3')):
        b = b0_rows(ref)
        with Pool(12) as pool:
            f = pool.map(job, [(spec, l, 500 + s, pol) for l in lays for s in range(a.seeds)])
        worlds = {r['world'] for r in b if r['ok']} & {r['world'] for r in f if r['ok']}
        tb, Tb, nb = table(b, worlds);tf, Tf, nf = table(f, worlds)
        print(f'\n{pol} vs B0 {ref}: {len(worlds)} worlds, successful trials B0 {nb} fast {nf}; mean time B0 {Tb:.0f} s fast {Tf:.0f} s')
        print(f'  {"who":8s} {"activity":18s} {"B0 s":>7s} {"fast s":>7s} {"fast-B0":>8s}')
        for k in sorted(set(tb) | set(tf), key=lambda k: (k[0], -max(tb.get(k, 0), tf.get(k, 0)))):
            if max(tb.get(k, 0), tf.get(k, 0)) >= 1:
                print(f'  {k[0]:8s} {k[1]:18s} {tb.get(k, 0):7.1f} {tf.get(k, 0):7.1f} {tf.get(k, 0) - tb.get(k, 0):+8.1f}')

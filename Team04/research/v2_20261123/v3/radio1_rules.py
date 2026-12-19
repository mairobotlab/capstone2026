"""v3 (V3_DESIGN_KO.md 1.6): the rule side of the new conditions by v2's procedures unchanged -- ONE set at 1, 2, 3 m
(both systems) and, for s-bot (user 11-27: the same conditions as MASCOT), THREE sets at 1, 2, 3 m and unlimited
(--sets 3 --radios 1,2,3,inf):
  tune  diag/k2v2.py's tuning (K2 settings and H1apart's theta; v2 train worlds, 8 per stratum, env seed 0) + its select
  dev   checks/test_v2.run on the dev worlds (all 96 x env seeds 0, 1), the rule arms only (the learned ones come later)
  name  checks/test_v2.name: the per-condition selected rule
Only the radio list (k2v2.RADIOS) and the output folder (k2v2.OUT, test_v2.OUT, dev_map.OUT -> results/v3/radio1) are
set in memory; no v2 file is written. s-bot is this session's job; for MASCOT the other session's outputs
(research/v2_radio1_20261127, the same procedure) are used and this script reproduces a sample of them.
Run from research/fastsim_v2 with venv-learn and FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="":
  python -B ../v2_20261123/v3/radio1_rules.py tune|dev|name [--system sbot] [--sets 1] [--radios 1,2,3] [--procs 4] [--worlds 0:96]
  (name: every condition of the folder's dev rows; tune's select: every tune file of the folder)"""
import argparse
import json
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, '.');sys.path.insert(0, 'diag');sys.path.insert(0, '../v2_20261123/checks')
import k2v2  # noqa: E402
import test_v2 as T  # noqa: E402
import dev_map as D  # noqa: E402


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('mode', choices=('tune', 'dev', 'name'))
    ap.add_argument('--system', default='sbot', choices=('mascot', 'sbot'));ap.add_argument('--procs', type=int, default=4)
    ap.add_argument('--worlds', default='0:96');ap.add_argument('--out', default='results/v3/radio1')
    ap.add_argument('--sets', type=int, default=1);ap.add_argument('--radios', default='1,2,3')
    a = ap.parse_args();sy = a.system;out = Path(a.out);out.mkdir(parents=True, exist_ok=True)
    n = a.sets;RANGES = tuple(float(r) for r in a.radios.split(','))
    k2v2.RADIOS = {k: RANGES if k == n else () for k in (1, 2, 3)};k2v2.OUT = T.OUT = D.OUT = out
    D.SETS = dict(D.SETS, sbot=(1, 2, 3))
    ns = argparse.Namespace
    if a.mode == 'tune':
        for fam in ('k2', 'apart'):
            P = k2v2.pick(n, 8);k2v2.system(sy)                      # (imported before the workers fork, as k2v2's main)
            jobs = [(n, li, r, g, fam, sy) for s in sorted(P) for li in P[s] for r in RANGES for g in k2v2.FAMILY[fam][0](n)]
            with Pool(a.procs) as p:
                R = p.map(k2v2.one, jobs, chunksize=2)
            (out / f'{k2v2.prefix(sy)}{fam}_tune_{n}set.json').write_text(json.dumps(R))
            print(f'{sy} {fam}: {len(R)} missions, failed {sum(not x["ok"] for x in R)}', flush=True)
            k2v2.select(fam, sy)
    elif a.mode == 'dev':
        T.run(ns(system=sy, split='dev', procs=a.procs, arms=','.join(D.arms(sy)), worlds=a.worlds, sets=str(n), out=None))
    else:
        T.name(ns(system=sy, rows=None, named=None))

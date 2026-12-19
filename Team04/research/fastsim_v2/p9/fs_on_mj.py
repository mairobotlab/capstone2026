"""v2 P9 (V2_LOG 22.3): the fast simulator's prediction for the MuJoCo analysis -- the same arms on the same MuJoCo worlds
(p9/worlds/v2mj_{1,2}set.json, never the test worlds), env seeds 0 and 1, through checks/test_v2.one (only its world file
swapped). Conditions as the MuJoCo pre-registration: 1 set radio unlimited, 2 sets 2 m.
Run from research/fastsim_v2 with venv-learn, FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0 CUDA_VISIBLE_DEVICES="":
  python -B p9/fs_on_mj.py ARM[,ARM...] [--procs 3]      (rows appended to ../v2_20261123/p9b/fs_on_mj.jsonl, done ones skipped)"""
import argparse
import json
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, '../v2_20261123/checks')
import test_v2 as T  # noqa: E402
from sim import load_layouts  # noqa: E402

T.layouts = lambda sets, split: load_layouts(f'p9/worlds/v2mj_{sets}set.json')
OUT = Path('../v2_20261123/p9b/fs_on_mj.jsonl')
COND = {1: float('inf'), 2: 2.}
KEY = ('sets', 'li', 's', 'r', 'arm')

if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('arms');ap.add_argument('--procs', type=int, default=3);a = ap.parse_args()
    sel = {f: json.loads((T.OUT / f'{n}_selected.json').read_text()) for f, n in (('K2', 'k2'), ('H1apart', 'apart'))}
    named = json.loads((T.OUT / 'named.json').read_text())
    done = {tuple(x[k] for k in KEY) for x in map(json.loads, OUT.read_text().splitlines())} if OUT.exists() else set()
    jobs = []
    for sets, r in COND.items():
        for arm in a.arms.split(','):
            real = named[f'{sets},{r:g}'] if arm == 'named' else arm
            par = list(sel[real][f'{sets},{r:g}']) if real in sel else None
            jobs += [('mascot', 'mj', sets, li, s, r, real, par) for li in range(len(T.layouts(sets, 'mj'))) for s in (0, 1)
                     if (sets, li, s, r, real) not in done]
    print(f'{len(jobs)} missions to run', flush=True)
    T.k2v2.system('mascot');T.D.registry('mascot')
    with Pool(a.procs, maxtasksperchild=20) as p, open(OUT, 'a') as f:
        for x in p.imap_unordered(T.one, jobs, chunksize=1):
            f.write(json.dumps(x) + '\n');f.flush()
            print(x['sets'], x['li'], x['s'], x['arm'], x['ok'], round(x['t'], 1), flush=True)

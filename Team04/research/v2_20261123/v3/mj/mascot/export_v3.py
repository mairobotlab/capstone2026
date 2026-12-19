"""v3 MJ: the v3 learned arm (test_v3.v3_spec, replicate R) as the robot stack's numpy plug-ins, and gate (c) for them.
np_v2.export with the v3 checkpoints, plus the arm's carry bound in the npz meta ('carry_bound': support.bound of
support.records_of(the alloc fits) = results/v3/train/a_rR.npz), which bridge_v2.plugins reads to wrap the allocator in
support.CarrySupport exactly as test_v3.guarded_base does (V3_DESIGN_KO.md 1.7). A v2 npz has no 'carry_bound': v2 as it was.
Run from research/fastsim_v2 with venv-learn (export, fastsim, check) -- FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0:
  python -B ../v2_20261123/v3/mj/mascot/export_v3.py export R            -> v3/mj/mascot/npz/learned_v3_rR.npz
  python -B ../v2_20261123/v3/mj/mascot/export_v3.py fastsim NPZ OUT_STEM layouts/v2_dev_2set.json:LI:RADIO ...
        dev missions in the fast simulator with the numpy plug-ins (np_v2._fastsim_job, one after the other in this process:
        no pool), every decision recorded for check
  python -B ../v2_20261123/v3/mj/mascot/export_v3.py check NPZ DEC.npz ... [--need N]
        np_v2.check (same choice, |dq| within staged_mj.TOL) + the carry bound still the one test_v3 computes"""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
V3 = HERE.parents[1]                                  # research/v2_20261123/v3
FAST = V3.parents[1] / 'fastsim_v2'
sys.path[:0] = [str(FAST), str(FAST / 'p9'), str(V3)]
import np_v2  # noqa: E402
import support as SUP  # noqa: E402


def spec(r):
    """test_v3.v3_spec('mascot', 'L<r>'), its own code (comp, explore fits, alloc fits; relative to research/fastsim_v2)."""
    import test_v3
    comp, ex, al = test_v3.v3_spec('mascot', f'L{r}')
    return comp, ex.split(','), al.split(',')


def export(r, out=None):
    comp, ex, al = spec(r)
    out = Path(out or HERE / f'npz/learned_v3_r{r}.npz')
    np_v2.export(out, comp, ex, al)
    rec = SUP.records_of(','.join(al));bound = SUP.bound(rec)
    z = np.load(out);arr = {k: z[k] for k in z.files};meta = json.loads(str(arr.pop('meta')))
    meta.update(v3=True, replicate=r, carry_bound=bound, carry_records=str(rec), carry_records_sha256=hashlib.sha256(rec.read_bytes()).hexdigest())
    np.savez(out, meta=np.array(json.dumps(meta)), **arr)
    print(f'{out}: v3 L{r}, carry bound {bound:.4f} (x {SUP.rules.CARRY_S:g} s = {bound * SUP.rules.CARRY_S:.1f} s) from {rec}')


def fastsim(npz, stem, jobs):
    for i, j in enumerate(jobs):
        f, li, radio = j.split(':')
        print('fastsim', np_v2._fastsim_job((f, int(li), 0, float(radio), npz, f'{stem}_{i}.npz')), flush=True)   # (env seed 0)


def check(npz, decs, need):
    meta = json.loads(str(np.load(npz)['meta']));rec = SUP.records_of(','.join(meta['alloc']))
    same = meta.get('carry_bound') == SUP.bound(rec) and hashlib.sha256(rec.read_bytes()).hexdigest() == meta.get('carry_records_sha256')
    print(f'carry bound {meta.get("carry_bound")} = support.bound({rec}): {same}')
    return np_v2.check(npz, decs, need) and same


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser();ap.add_argument('cmd', choices=('export', 'fastsim', 'check'));ap.add_argument('args', nargs='+')
    ap.add_argument('--need', type=int, default=100);a = ap.parse_args()
    if a.cmd == 'export':
        for r in a.args:
            export(int(r))
    elif a.cmd == 'fastsim':
        fastsim(a.args[0], a.args[1], a.args[2:])
    else:
        sys.exit(0 if check(a.args[0], a.args[1:], a.need) else 1)

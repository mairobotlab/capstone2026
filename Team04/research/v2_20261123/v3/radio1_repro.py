"""v3 (V3_DESIGN_KO.md 0, 4.3): before the other session's MASCOT one-set 1-3 m rule outputs (research/v2_radio1_20261127,
stopped by the user 11-27 02:5x after tune and 3324 dev rows) are used, a random sample of them is run again here:
tuning missions (diag/k2v2.one) and dev rule rows (checks/test_v2.one) must give the same (ok, t). Sources copied to
results/v3/radio1 (sha256 of the originals: PROVENANCE_mascot.sha256). Run from research/fastsim_v2 with venv-learn and
FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0:  python -B ../v2_20261123/v3/radio1_repro.py [N] [--procs 2]"""
import json
import random
import sys
from multiprocessing import Pool

sys.path.insert(0, '.');sys.path.insert(0, 'diag');sys.path.insert(0, '../v2_20261123/checks')
import k2v2  # noqa: E402
import test_v2 as T  # noqa: E402
import dev_map as D  # noqa: E402

O = 'results/v3/radio1'


def job(a):
    kind, x = a
    if kind == 'tune':
        y = k2v2.one((x['sets'], x['li'], x['r'], tuple(x['par']), x['fam'], 'mascot'))
    else:
        y = T.one(('mascot', 'dev', x['sets'], x['li'], x['s'], x['r'], x['arm'], x['par']))
    return kind, x, (y['ok'], y['t'])


if __name__ == '__main__':
    n = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 12
    procs = int(sys.argv[sys.argv.index('--procs') + 1]) if '--procs' in sys.argv else 2
    rng = random.Random(1127);jobs = []
    for fam in ('k2', 'apart'):
        R = json.loads(open(f'{O}/{fam}_tune_1set.json').read())
        jobs += [('tune', dict(x, fam=fam)) for x in rng.sample(R, n // 2)]
    jobs += [('dev', x) for x in rng.sample(D.load(f'{O}/dev_map_mascot.jsonl'), n)]
    k2v2.system('mascot');D.registry('mascot')
    bad = 0
    with Pool(procs) as p:
        for kind, x, got in p.imap_unordered(job, jobs):
            same = got == (x['ok'], x['t']);bad += not same
            print(f"{kind} {x.get('fam', x.get('arm'))} li {x['li']} r {x['r']} par {x['par']}: stored {(x['ok'], x['t'])} now {got} {'same' if same else 'DIFFERS'}", flush=True)
    print(f'radio1 reproduction: {"PASS" if not bad else f"FAIL {bad}"} ({len(jobs)} missions)')
    sys.exit(1 if bad else 0)

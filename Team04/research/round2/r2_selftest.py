"""Round-2 self-test (ROUND2_PLAN.md 5.2): run before any round-2 job, once per system. One process, a few minutes.
  R2_SYSTEM=mascot|sbot python -B ../round2/r2_selftest.py [--li 0] [--seed 12345]      (from research/fastsim_v2)
  1. r2lib.episode with the continuation 'hold' and B0's plug-ins equals head_train.episode bit for bit (the copy is
     faithful: any round-2 difference comes from the continuation or the plug-ins, nothing else).
  2. r2lib.pi1 is the v3 policy as the v3 test deployed it: a dev mission under it ends as test_v2.one's L<r> mission.
  3. One episode with the continuation 'pi1' and pi_1's plug-ins runs; its cost against 'hold' is printed (job planning).
Exits non-zero on a failed check."""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import r2lib as L  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from sim import load_layouts  # noqa: E402

ap = argparse.ArgumentParser();ap.add_argument('--li', type=int, default=0);ap.add_argument('--seed', type=int, default=12345)
ap.add_argument('--rep', type=int, default=0);ap.add_argument('--sets', type=int, default=2);ap.add_argument('--radio', type=float, default=2.)
a = ap.parse_args()
H, T = L.head_train, L.V.T
runs = T.runs_dir(L.SYSTEM)
state = torch.load(runs / f'v3_comp_s{a.rep}/head_60.pt', map_location='cpu')['struct']
lay = load_layouts(f'layouts/v2_dev_{a.sets}set.json')[a.li]
args = (state, lay, a.seed, a.radio, None, 1, 2, 30., .1, 30., 300., 'hold')
ok = True


def same(x, y):
    return (x['t'] == y['t'] and x['ok'] == y['ok'] and x['dec'] == y['dec'] and len(x['recs']) == len(y['recs'])
            and all(np.array_equal(p[2], q[2]) and p[4] == q[4] for p, q in zip(x['recs'], y['recs'])))


t0 = time.time();ref = H.episode(args);t_ref = time.time() - t0
L.REP, L.CONT, L.PLUGINS = a.rep, 'hold', False
x = L.episode(args)
c1 = same(ref, x);ok &= c1
print(f'1 copy of head_train.episode: {"same" if c1 else "DIFFERENT"} (t {ref["t"]:.1f} / {x["t"]:.1f} s, {len(ref["recs"])} branched '
      f'decisions, gaps {[list(np.round(p[2], 1)) for p in ref["recs"]]})', flush=True)

L.V.v3()                                                  # (the v3 test's settings, as test_v3 run sets them)
row = T.one((L.SYSTEM, 'dev', a.sets, a.li, 0, a.radio, f'L{a.rep}', None))
mk, Pol, Hz = L.V.k2v2.system(L.SYSTEM)
env = mk(lay, H.env_seed(lay, 0), a.radio, horizon=Hz);b = L.pi1(a.rep, a.sets)
t2 = H.play(env, Pol(b['chooser'], b['explorer'], None, b['allocator']))
c2 = abs(t2 - row['t']) < 1e-6;ok &= c2
print(f'2 pi1 = the deployed v3 policy: {"same" if c2 else "DIFFERENT"} (mission {t2:.1f} s, test_v2.one {row["t"]:.1f} s)', flush=True)

L.CONT, L.PLUGINS = 'pi1', True
t0 = time.time();y = L.episode(args);t_pi1 = time.time() - t0
print(f'3 pi1 continuation: mission {y["t"]:.1f} s, {len(y["recs"])} branched decisions, gaps {[list(np.round(p[2], 1)) for p in y["recs"]]}; '
      f'wall {t_pi1:.0f} s vs hold {t_ref:.0f} s (x{t_pi1 / max(t_ref, 1e-9):.1f})', flush=True)
sys.exit(0 if ok else 1)

"""Round-2 composition training (ROUND2_PLAN.md, experiment B): head_train.py with r2lib.episode in place of its own.
  python -B ../round2/r2_train.py --cont pi1|hold --rep R [--no-plugins] <head_train.py's arguments>
--cont: what plays each option on in the rollouts: pi1 (replicate R's v3 policy), hold (v3's labels), keep_x (the
        composition kept to the end, pi_1's exploration and allocation) or pi1:Vk
        (pi_1 with its composition chooser damped as experiment D's variant Vk, r2lib.VARIANTS).
--rep: the v3 replicate whose policy is pi_1 (its exploration and allocation also run the training missions).
--no-plugins: the training missions with B0's exploration and allocation, as v3 (selftest only).
Run from research/fastsim_v2 with R2_SYSTEM and the v3 environment variables (ROUND2_PLAN.md 5)."""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import r2lib  # noqa: E402

ap = argparse.ArgumentParser(add_help=False)
ap.add_argument('--cont', required=True);ap.add_argument('--rep', type=int, required=True)
ap.add_argument('--no-plugins', action='store_true')
a, rest = ap.parse_known_args()
assert a.cont in ('pi1', 'hold', 'keep_x') or (a.cont.startswith('pi1:') and a.cont[4:] in r2lib.VARIANTS), f'--cont {a.cont}'
r2lib.REP, r2lib.CONT, r2lib.PLUGINS = a.rep, a.cont, not a.no_plugins
assert '--base' not in rest or rest[rest.index('--base') + 1] == 'hold', 'pass --base hold (the continuation is --cont)'
r2lib.head_train.episode = r2lib.episode
print(f'round 2: system {r2lib.SYSTEM}, continuation {a.cont}, pi_1 = v3 replicate {a.rep}, mission plug-ins {r2lib.PLUGINS}',
      flush=True)
sys.argv = ['head_train.py'] + rest
r2lib.head_train.main()

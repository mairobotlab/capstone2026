"""v2 tuned rule K2 (V2_DESIGN_KO.md 5 H2, 10 P5; V2_LOG_KO.md 8): k1k2.k2_rule's grid (d0 sets docked at the start, a docked
set splits at unseen share >= theta with no tier 3 known, a split set docks again at >= m tier 3 known and no tier 1/2),
tuned per condition known before the mission (sets x radio) on v2 train worlds: 8 per stratum (the first in file order;
stratum = tier 3 share bin x count half, as dev and test), env seed 0, horizon 4200 s (head_train.HORIZON). Selected per
condition: the setting with the smallest largest gap over the six strata to the best setting of that stratum (ties: the
mean), worlds where a setting could not reach the goal ('goal not reachable', design 3) left out of that stratum for all.
Usage (from research/fastsim_v2, FASTSIM_SENSE=b0 FASTSIM_RING_FIX=1 FASTSIM_COMMIT=0): diag/k2v2.py run SETS [procs];
diag/k2v2.py select -> results/v2/k2_selected.json {"sets,radio": [d0, theta, m]}
--family apart (v2 review fix D2, V2_LOG_KO.md 11.1 (d), 12: H1's all-apart arm planned.apart(theta), the first set apart
from the start and docking by the redock rule once its seen share reaches theta; grid theta 0, .25, .5, .75, 1) tunes that
family on the same strata, worlds, seed, horizon and selection rule: results/v2/apart_tune_{SETS}set.json and
results/v2/apart_selected.json {"sets,radio": [theta]}. --per N: N worlds per stratum (default 8; fewer only to try the
pipeline).
--system sbot (v2 P8, 11-23, V2_LOG_KO.md 15): the same tuning for s-bot -- its env (sbot_env.make_env) and rule model
(sbot_planned.SPlanned), the same families (k2_rule in the composition vocabulary, planned.apart), the MASCOT v2 train
worlds of 1 and 2 sets, strata, env seed 0 and selection rule; horizon = s-bot's time limit (sbot_env.HORIZON, design
7.3) -> results/v2/sbot_{family}_tune_{SETS}set.json, select -> results/v2/sbot_{family}_selected.json."""
import argparse
import json
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, '.');sys.path.insert(0, 'diag')
import head_train  # noqa: E402
import k1k2  # noqa: E402
import planned  # noqa: E402
import worlds  # noqa: E402
from sim import load_layouts  # noqa: E402

INF = float('inf')
RADIOS = {1: (INF,), 2: (1., 2., 3., INF), 3: (1., 2., 3., INF)}
OUT = Path('results/v2')
SBOT = Path(__file__).resolve().parents[2] / 'sbot_v2'
FAMILY = {'k2': (k1k2.k2_grid, lambda par: k1k2.k2_rule(*par)),
          'apart': (lambda sets: [(th,) for th in (0., .25, .5, .75, 1.)], lambda par: planned.apart(*par))}


def system(name):
    """v2 P8 (11-23, V2_LOG_KO.md 15): (make_env, rule model class, horizon) of a system -- MASCOT (head_train.make_env,
    planned.Planned, head_train.HORIZON) or s-bot (sbot_env.make_env, sbot_planned.SPlanned, sbot_env.HORIZON); s-bot's
    modules imported only when asked (a MASCOT run imports nothing new)."""
    if name == 'mascot':
        return head_train.make_env, planned.Planned, head_train.HORIZON
    if str(SBOT) not in sys.path:
        sys.path.insert(0, str(SBOT))
    import sbot_env
    import sbot_planned
    return sbot_env.make_env, sbot_planned.SPlanned, sbot_env.HORIZON


def prefix(name):
    return '' if name == 'mascot' else f'{name}_'        # (v2 P8: s-bot's files beside MASCOT's)


def stratum(lay, sets):
    lo, hi = worlds.V2[sets]['count'];v = lay['v2']
    return 2 * min(int(v['p3'] / .2), 2) + int(v['count'] >= (lo + hi + 1) // 2)


def pick(sets, per=8):
    L = load_layouts(f'layouts/v2_train_{sets}set.json');out = {s: [] for s in range(worlds.STRATA)}
    for li, lay in enumerate(L):
        s = stratum(lay, sets)
        if len(out[s]) < per:
            out[s].append(li)
    return out


def one(a):
    sets, li, r, par, fam, sy = a
    lay = load_layouts(f'layouts/v2_train_{sets}set.json')[li];mk, Pol, H = system(sy)     # (v2 P8: the system's)
    env = mk(lay, head_train.env_seed(lay, 0), r, horizon=H)
    t = head_train.play(env, Pol(FAMILY[fam][1](par)))
    return dict(sets=sets, li=li, r=r, par=list(par), ok=env.success, t=t, stratum=stratum(lay, sets),
                why=None if env.success else (env.stuck or 'horizon'))


def select(fam='k2', sy='mascot'):
    sel = {}
    for f in sorted(OUT.glob(f'{prefix(sy)}{fam}_tune_*set.json')):
        R = json.loads(f.read_text())
        for sets, r in sorted({(x['sets'], x['r']) for x in R}):
            X = [x for x in R if x['sets'] == sets and x['r'] == r]
            bad = {x['li'] for x in X if (x['why'] or '').startswith('goal not reachable')}
            arms = sorted({tuple(x['par']) for x in X}, key=str)
            mean = {}
            for s in range(worlds.STRATA):
                for a in arms:
                    mean[(s, a)] = np.mean([x['t'] for x in X if x['stratum'] == s and tuple(x['par']) == a and x['li'] not in bad])
            gap = {a: max(mean[(s, a)] - min(mean[(s, b)] for b in arms) for s in range(worlds.STRATA)) for a in arms}
            best = min(arms, key=lambda a: (gap[a], np.mean([mean[(s, a)] for s in range(worlds.STRATA)])))
            sel[f'{sets},{r:g}'] = list(best)
            print(f'{sets} set(s) radio {r:g}: {best} largest stratum gap {gap[best]:.0f} s (left out: {len(bad)} worlds); next '
                  + ', '.join(f'{a} {gap[a]:.0f}' for a in sorted(arms, key=gap.get)[1:4]))
    (OUT / f'{prefix(sy)}{fam}_selected.json').write_text(json.dumps(sel, indent=1))


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('mode', choices=('run', 'select'));ap.add_argument('sets', type=int, nargs='?')
    ap.add_argument('procs', type=int, nargs='?', default=4);ap.add_argument('--family', choices=sorted(FAMILY), default='k2')
    ap.add_argument('--per', type=int, default=8);ap.add_argument('--system', choices=('mascot', 'sbot'), default='mascot')
    a = ap.parse_args()
    if a.mode == 'select':
        select(a.family, a.system)
    else:
        sets = a.sets;P = pick(sets, a.per);system(a.system)       # (imported before the workers fork)
        jobs = [(sets, li, r, g, a.family, a.system) for s in sorted(P) for li in P[s] for r in RADIOS[sets] for g in FAMILY[a.family][0](sets)]
        OUT.mkdir(parents=True, exist_ok=True)
        with Pool(a.procs) as p:
            R = p.map(one, jobs, chunksize=2)
        (OUT / f'{prefix(a.system)}{a.family}_tune_{sets}set.json').write_text(json.dumps(R))
        print(f'{sets} set(s): {len(R)} missions, failed {sum(not x["ok"] for x in R)}', {w: sum(x['why'] == w for x in R) for w in {x['why'] for x in R if x['why']}})

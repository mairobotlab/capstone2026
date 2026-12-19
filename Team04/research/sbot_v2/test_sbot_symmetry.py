"""Symmetry check (V2_DESIGN_KO.md 7 G1, V2_LOG_KO.md 10 step 6 and 14): the same mission with the robots of each set
numbered otherwise -- the same places, other numbers (sbot_env.Env(perm=...)) -- must give the same decisions, the same
event log up to the renumbering and the same end time, for every rule (P0 S1 A3 D3 SDF HOLD apart(.5); MIX with two
sets) on 1- and 2-set v2 dev worlds (1 set radio unlimited, 2 sets 2 m); and the same learned inputs at every decision
(the unit's own state, its candidates' features, the composition head's state and options, the exploration and the
trip heads' features: what a learned policy would read). Run from research/sbot_v2:
  /home/leesg17/mascot_work/venv-learn/bin/python -B test_sbot_symmetry.py [procs] [worlds]"""
import sys
from multiprocessing import Pool

import numpy as np

import sbot_env as S
import sbot_planned as P
import sbot_rules as R
from sbot_env import sim

import alloc_rpi as AR  # noqa: E402  (on the path through sbot_env)
import compose  # noqa: E402
import explore_head as XH  # noqa: E402
import features as F  # noqa: E402
import head_train  # noqa: E402
import planned  # noqa: E402

H = 13600.          # (a test horizon long enough for the missions to end; v2's s-bot limit is set in P8)
PERMS = [{'M1': (2, 0, 1), 'M2': (1, 2, 0)}, {'M1': (1, 0, 2), 'M2': (0, 2, 1)}]
RULES = dict(R.RULES, apart=R.apart(.5))
KEYS = ('obj', 'partner', 'lead', 'result', 'module', 'into', 'target')


def relabel(x, names):
    if isinstance(x, str):
        return names.get(x, x)
    if isinstance(x, (tuple, list)):
        return type(x)(relabel(v, names) for v in x)
    return x


def learned(env, uid, cs):
    """Every learned input at this decision (rounded to 1e-6), as leak_test.inputs reads them."""
    r = lambda a: np.round(np.asarray(a, np.float64), 6).tolist()  # noqa: E731
    now = planned.form_of(env, uid);u = env.units[uid];out = [r(F.own(env, uid)), r([F.candidate(env, uid, c) for c in cs])]
    if now is not None and cs[0]['kind'] not in ('ACCEPT', 'REJECT'):
        opts = [None] + [planned.option(env, uid, now, f) for f in planned.nxt(now, env) if f != now]
        out += [r(x) for x in compose.features(env, uid, opts, True)]
    ex = [c for c in cs if c['kind'] == 'EXPLORE']
    if len(ex) > 1:
        out += [r(x) for x in XH.task_feats2(env, uid, ex)]
    acq = [c for c in cs if c['kind'] == 'ACQUIRE' and not c['claimed']]
    if acq and not u.cargo:
        opts = planned.alloc_cands(env, u, acq)
        if len(opts) > 1:
            out += [r(x) for x in AR.feats(env, uid, opts, v2=True)]
    return out


def mission(sets, li, arm, perm):
    """The mission's decisions (time, unit, option and its arguments) and event log, robots named back to chain order."""
    lay = sim.load_layouts(S.FAST / f'layouts/v2_dev_{sets}set.json')[li]
    env = S.make_env(lay, head_train.env_seed(lay, 0), float('inf') if sets == 1 else 2., horizon=H, perm=perm)
    names = {}
    for train in lay['units']:
        fam = train[0].split(':')[0];p = perm[fam] if perm else None
        names.update({f'{fam}:R{(i if p is None else p[i]) + 1}': f'{fam}:R{i + 1}' for i in range(len(train))})
    pol = P.SPlanned(RULES[arm]);dec = [];k = 0
    while not env.done and k < 40000:
        for uid in env.decision_units():
            cs = env.candidates(uid);x = learned(env, uid, cs)
            c = pol.choose(env, uid, cs);env.act(uid, c);k += 1
            dec.append(relabel((env.t, uid, c['kind']) + tuple(c.get(x) for x in KEYS), names) + (x,))
        env.advance()
    return dict(t=env.t, ok=env.success, dec=dec, log=relabel(list(env.log), names))


def one(a):
    sets, li, arm = a
    base = mission(sets, li, arm, None);out = dict(sets=sets, li=li, arm=arm, t=base['t'], ok=base['ok'], n=len(base['dec']), same=True, diff=None)
    for perm in PERMS:
        m = mission(sets, li, arm, perm)
        for key in ('t', 'ok', 'dec', 'log'):
            if m[key] != base[key]:
                if isinstance(m[key], list):
                    i = next((i for i, (x, y) in enumerate(zip(m[key], base[key])) if x != y), min(len(m[key]), len(base[key])))
                    d = (key, i, base[key][i:i + 1], m[key][i:i + 1])
                else:
                    d = (key, base[key], m[key])
                out.update(same=False, diff=(perm, d));return out
    return out


if __name__ == '__main__':
    procs = int(sys.argv[1]) if len(sys.argv) > 1 else 3;nw = int(sys.argv[2]) if len(sys.argv) > 2 else 6
    jobs = [(s, li, arm) for s in (1, 2) for li in range(nw) for arm in RULES if not (arm == 'MIX' and s == 1)]
    with Pool(procs) as p:
        Rs = p.map(one, jobs, chunksize=1)
    bad = [r for r in Rs if not r['same']]
    for s in (1, 2):
        X = [r for r in Rs if r['sets'] == s]
        print(f'{s} set(s): {sum(r["same"] for r in X)}/{len(X)} missions identical under {len(PERMS)} renumberings '
              f'({sum(r["n"] for r in X)} decisions each way, {sum(r["ok"] for r in X)} ended in success)')
    for r in bad:
        print('DIFFERENT', r['sets'], r['li'], r['arm'], r['diff'])
    print('symmetry:', 'pass' if not bad else 'FAIL')
    sys.exit(1 if bad else 0)

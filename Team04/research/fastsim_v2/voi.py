"""Value of information: the time still needed to finish, estimated from what the team knows and how it is configured
(C1, requirement co-location). A box is delivered once three things meet in one unit: knowledge of the box, the
capability to carry its class, knowledge of the goal. The estimate adds, per set:
  carry: for each known box, a fetch-and-deliver trip by its set's carrier (a unit able to carry its class), plus a
         relay when that carrier does not know the box yet (the holder must reach it), plus a regroup when no unit of
         the set can carry the class;
  search: for the boxes not yet named, the unexplored floor over the set's explorers (independent units);
and the sets' maximum bounds the mission. Features are linear in seconds; their weights are fitted (least squares) to
the remaining times of rule teams across regimes. Only the evaluator uses it (shaping), from the truth of who knows
what. Usage: voi.py fit --out results/voi_fit.json"""
import argparse
import json
import math
import random
from multiprocessing import Pool

import numpy as np

from sim import Env, System, load_layouts, HERE

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())
NAMES = ('trips', 'relays', 'regroups', 'search', 'busy', 'one')


def _can(env, ut, cls):
    cap = env.sys.unit(ut)['capacity']
    return all(cap.get(k, 0.) >= v - 1e-9 for k, v in env.sys.requires(cls).items())


def features(env):
    """Per set f: [trip seconds of its known boxes, relay seconds, regroups needed, search seconds, seconds its units are
    still busy, 1]; returned for both sets (the estimate is the larger set's)."""
    v = env.sys.s['motion']['limits']['v_max'] * .45          # effective travel speed with stands and turns (~0.22 m/s)
    sk = env.sys.s['acquire']['duration_s'] + env.sys.s['release']['duration_s'] + 2 * 4.5
    goal = env.goal_xy;fams = sorted({u.uid.split(':')[0] for u in env.units.values()})
    left = [o for o, ob in enumerate(env.objects) if ob['state'] != 'delivered']
    named = {o for u in env.units.values() for o, r in u.know.objs.items() if isinstance(o, int) and r['cls'] is not None}
    out = {};per = {f: dict(trips=0., relays=0., regroup=0) for f in fams}
    sets = {f: [u for u in env.units.values() if u.uid.split(':')[0] == f] for f in fams}
    for o in left:                                # each box to the set whose able carrier would bring it soonest
        ob = env.objects[o]
        if ob['state'] == 'aboard':
            car = env.units.get(ob['holder'])
            if car:
                per[car.uid.split(':')[0]]['trips'] += math.dist((car.x, car.y), goal) / v + env.sys.s['release']['duration_s']
            continue
        if o not in named:
            continue
        best = None
        for f in fams:
            carriers = [c for c in sets[f] if 'H' in c.ut];able = [c for c in carriers if _can(env, c.ut, ob['cls'])]
            regroup = not able;cand = able or carriers
            for c in cand:
                trip = (math.dist((c.x, c.y), ob['xy']) + math.dist(ob['xy'], goal)) / v + sk
                relay = 0.
                if (c.know.objs.get(o) or {}).get('cls') is None:
                    holders = [u for u in env.units.values() if (u.know.objs.get(o) or {}).get('cls') is not None]
                    relay = min((math.dist((h.x, h.y), (c.x, c.y)) for h in holders), default=0.) / v
                key = trip + relay + 100. * regroup
                if best is None or key < best[0]:
                    best = (key, f, trip, relay, regroup)
        if best:
            _, f, trip, relay, regroup = best
            per[f]['trips'] += trip;per[f]['relays'] += relay;per[f]['regroup'] = max(per[f]['regroup'], int(regroup))
    for f in fams:
        units = sets[f];trips, relays, regroup = per[f]['trips'], per[f]['relays'], per[f]['regroup']
        unknown = (env.n_objects - len(named)) / len(fams)
        team = np.zeros_like(env.free_cells)
        for u in units:
            team |= u.know.looked
        unexpl = float((env.free_cells & ~team).sum()) * env.grid.cell ** 2
        search = unknown * unexpl / max(1, len(units))
        busy = sum(max(0., (u.phases[-1]['end'] if u.phases and 'end' in u.phases[-1] else env.t) - env.t) for u in units) / max(1, len(units))
        out[f] = np.array([trips, relays, regroup, search, busy, 1.])
    return out


def estimate(env, w):
    fs = features(env)
    return max(float(np.dot(w, x)) for x in fs.values()) if fs else 0.


def _collect(a):
    """States of a rule team's episode (every 20 s) with the true remaining time."""
    from crossover import POL
    pol, li, seed, radio, p3 = a
    lay = load_layouts(HERE / 'layouts/train_b10_6to7.5.json')[li]
    over = (lambda i, b, r: 3 if r.random() < p3 else (1 if r.random() < .5 else 2))
    env = Env(System(SPEC), lay, seed=seed, horizon=7200., comm_range=radio, tier_override=over, share_plans=True)
    p = POL[pol]();snaps = [];nxt = 0.;k = 0
    while not env.done and k < 6000:
        for uid in env.decision_units():
            env.act(uid, p.choose(env, uid, env.candidates(uid)));k += 1
        env.advance()
        if env.t >= nxt and not env.done:
            snaps.append((env.t, {f: x.tolist() for f, x in features(env).items()}));nxt = env.t + 20.
    return [(env.t - t, fs) for t, fs in snaps] if env.success else []


def fit(out):
    rnd = random.Random(0)
    jobs = [(rnd.choice(('P0', 'P2', 'D3p', 'M2scout240', 'M2split')), rnd.randrange(2000), rnd.randrange(10 ** 6), rnd.choice((1., 2., 3.)),
             rnd.uniform(0., .5)) for _ in range(600)]
    with Pool(14) as pool:
        eps = pool.map(_collect, jobs)
    tr, te = eps[:450], eps[450:]

    def design(E):
        X, y = [], []
        for ep in E:
            for rem, fs in ep:
                X.append(max(fs.values(), key=lambda x: x[0] + x[1] + x[3]));y.append(rem)
        return np.array(X), np.array(y)
    X, y = design(tr);w, *_ = np.linalg.lstsq(X, y, rcond=None)
    Xt, yt = design(te);pt = Xt @ w
    r2 = 1 - np.sum((yt - pt) ** 2) / np.sum((yt - yt.mean()) ** 2)
    rho = float(np.corrcoef(np.argsort(np.argsort(pt)), np.argsort(np.argsort(yt)))[0, 1])
    rep = dict(weights=dict(zip(NAMES, w.tolist())), heldout_r2=float(r2), heldout_spearman=rho, n_train=len(y), n_test=len(yt),
               mae_s=float(np.mean(np.abs(yt - pt))))
    json.dump(rep, open(out, 'w'), indent=1);print(json.dumps(rep, indent=1))


if __name__ == '__main__':
    ap = argparse.ArgumentParser();ap.add_argument('cmd');ap.add_argument('--out', default=str(HERE / 'results/voi_fit.json'))
    a = ap.parse_args()
    if a.cmd == 'fit':
        fit(a.out)

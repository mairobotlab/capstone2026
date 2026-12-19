"""Learning the work allocation (level 2, user 11-02): which trip an empty carrier takes (planned.alloc_cands: B0's way
or an ordered bundle of the boxes it may load), by rollout policy iteration as explore_rpi.py, the records in its format
(fit with explore_rpi.py fit). Headroom (diag/alloc_noise.py): at events with >= 2 plans, one rollout's label spreads
31 s (median; level 1: 124 s) and the best option by half the rollouts saves +24 s (SE 7) on the other half.

Features of an option: the carrier's own vector (explore_head.state) and, per plan, the task_feats row of its first box's
ACQUIRE candidate plus plan terms (boxes / 3, path / 10 m, path per box / 5 m, tiers / 9, the last box's distance to the
tower / diagonal, the largest tier / 3, B0's way); B0's way (option 0) is described by B0's nearest-first fill (the plan
marked chain), flagged.
Usage:
  alloc_rpi.py collect --train F@radios@w [...] --episodes 400 --k 4 --out R.npz
  explore_rpi.py fit --records R.npz --out runs/AL0_s0/alloc.pt --seed 0
  alloc_rpi.py eval --heads A.pt[,B.pt] --dev F@radios [...] --arms B0x,alloc:0,alloc:10"""
import argparse
import copy
import json
import math
import random
import statistics as st
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch

import explore_head as X
import explore_rpi as E
import explore_train as T
import head_train
import planned
import ring
import rules

CLIP = 300.


V1, V2 = X.TD + 7, X.TD + 7 + 3 + X.TOWER          # option widths: AL0 (11-02 a0), and with the goal's room (a1)
V3 = V2 + 1                                        # v2 D1 (11-23, V2_LOG_KO.md 17): + the time carried / CARRY_S (the
#                                                    look-on decision; 0 for a trip plan)


def plan_row(env, u, p, b0, v2=True):
    k = u.know;diag = math.hypot(env.grid.sx, env.grid.sy)
    last = k.objs[p['boxes'][-1]]['xy']
    tower = min(math.dist(last, k.goal['xy']), diag) / diag if k.goal is not None else 1.
    tiers = [k.objs[o]['cls'] for o in p['boxes']]
    head = np.concatenate([X.option(env, u.uid, p['first']), [X.fit_after(env, u, p['first'])]])
    row = np.concatenate([head, [p['n'] / 3., p['length'] / 10., p['length'] / p['n'] / 5., sum(tiers) / 9., tower, max(tiers) / 3., float(b0)]])
    if not v2:
        return row
    rest = ring.lines_to_come(env, k, but=set(u.cargo) | set(p['boxes']))   # (everything to come still fits after it)
    after = float(ring.room(env, k, [tiers] + rest, len(u.ut))) if env.ring and k.goal is not None else 1.
    return np.concatenate([row, [after, float(u.ut == 'HCA' and 3 not in tiers), float(p.get('hold', False))], X.tower(env, u)])


def carry_row(env, u, o, go, b0):
    """v2 D1: a look-on answer (go: look on) as a plan row of what is aboard -- the DELIVER candidate's row, the load's
    terms (its path to the goal, tiers), the goal's room after it, go in the hold slot -- and the time carried."""
    k = u.know;diag = math.hypot(env.grid.sx, env.grid.sy);d = next(c for c in o['cs'] if c['kind'] == 'DELIVER')
    tiers = [env.objects[x]['cls'] for x in u.cargo];n = len(tiers)
    head = np.concatenate([X.option(env, u.uid, d), [X.fit_after(env, u, d)]])
    tower = min(math.dist((u.x, u.y), k.goal['xy']), diag) / diag if k.goal is not None else 1.
    row = [n / 3., d['dist'] / 10., d['dist'] / n / 5., sum(tiers) / 9., tower, max(tiers) / 3., float(b0)]
    rest = ring.lines_to_come(env, k, but=set(u.cargo))
    after = float(ring.room(env, k, [tiers] + rest, len(u.ut))) if env.ring and k.goal is not None else 1.
    held = (env.t - u.t_load) / rules.CARRY_S if u.t_load is not None else 0.
    return np.concatenate([head, row, [after, float(u.ut == 'HCA' and 3 not in tiers), float(go)], X.tower(env, u), [held]])


def is_carry(opts):
    return len(opts) == 2 and opts[1] is not None and opts[1].get('kind') == 'CARRY'


def feats(env, uid, opts, v2=True, v3=False):
    """(S, C): option 0 (None, B0's way) as B0's nearest-first fill flagged, then each plan; v3 (D1): a look-on decision
    as its two answers (the rule's flagged), plans with 0 time carried."""
    u = env.units[uid]
    if is_carry(opts):
        o = opts[1]
        return X.state(env, uid), np.stack([carry_row(env, u, o, not o['go'], True), carry_row(env, u, o, o['go'], False)]).astype(np.float32)
    chain = next(p for p in opts[1:] if p['chain'])
    C = np.stack([plan_row(env, u, chain, True, v2)] + [plan_row(env, u, p, False, v2) for p in opts[1:]])
    return X.state(env, uid), (np.pad(C, ((0, 0), (0, 1))) if v3 else C).astype(np.float32)


class Allocator:
    """The learned allocation: the plan of the best q unless within margin s of B0's way (option 0) -> None."""
    def __init__(self, head, margin=0.):
        self.head, self.margin, self.n = head, margin, [0, 0]

    def __call__(self, env, uid, opts):
        if len(opts) == 1 or (is_carry(opts) and self.head.cd != V3):   # (v2 D1: a head without the carry input: the rule)
            return None
        S, C = feats(env, uid, opts, v2=self.head.cd in (V2, V3), v3=self.head.cd == V3)
        q = self._q(S, C);j = int(np.argmax(q));self.n[0] += 1
        if j == 0 or q[j] - q[0] <= self.margin:
            return None
        self.n[1] += 1
        return opts[j]

    def _q(self, S, C):
        with torch.no_grad():
            return self.head(torch.from_numpy(S)[None], torch.from_numpy(C)[None])[0].numpy()


def rollout(env, pol, uid, plan, salt):
    e = copy.deepcopy(env);e.crn = salt;e.crn_n = {}
    p = planned.Planned(pol.chooser)
    p.plans = {k_: dict(v, boxes=list(v['boxes'])) for k_, v in pol.plans.items()}
    p.carry_dec = dict(pol.carry_dec)                         # (v2 D1: the look-on answers given, as the plans)
    if plan is not None and plan.get('kind') == 'CARRY':
        p.carry_dec[uid] = (plan['key'], plan['go'])          # (this check's answer; the next checks the rule's)
    elif plan is not None:
        p.plans[uid] = dict(boxes=list(plan['boxes']), hold=plan.get('hold', False))
    return head_train.play(e, p)


def collect_one(a):
    """Two passes of the same mission, as explore_rpi.collect_one (records uniform over its decisions, 11-05)."""
    lay, seed, radio, p3, comp, per_ep, k, p_rec, eps = a
    s0 = head_train.SIM[0]

    def run(at):
        rng = np.random.default_rng(seed + 17);recs, seen = [], []
        env = head_train.make_env(lay, seed, radio, p3);pol = None

        def hook(env_, uid, opts):
            ask = len(opts) > 2 or is_carry(opts)          # (v2 D1: a look-on decision has two answers)
            if ask:
                seen.append((env_.t, uid, len(opts)))
                if len(seen) - 1 in at:
                    S, C = feats(env_, uid, opts, v3=True)
                    T_ = [float(np.mean([rollout(env_, pol, uid, o, (seed, len(recs), j)) for j in range(k)])) for o in opts]
                    recs.append((S, C, np.clip(T_[0] - np.array(T_), -CLIP, CLIP).astype(np.float32), np.array(T_, np.float32),
                                 ['B0'] + (['CARRY'] if is_carry(opts) else ['PLAN%d' % o['n'] for o in opts[1:]])))
            if ask and rng.random() < eps:
                return opts[int(rng.integers(len(opts)))]
            return None
        pol = planned.Planned(T._comp(comp), allocator=hook)
        head_train.play(env, pol)
        return recs, seen
    recs, seen = run(set())
    at = head_train.at_uniform(len(seen), per_ep, seed, p_rec);same = True
    if at:
        recs, seen2 = run(at);same = seen2 == seen
    return dict(seed=seed, recs=recs, n=len(seen), same=same, sim_s=head_train.SIM[0] - s0)


def collect(a):
    rnd = random.Random(a.seed);trains = E.files(a.train);jobs = []
    for _ in range(a.episodes):
        _, lays, radios, _ = rnd.choices(trains, weights=[t[3] for t in trains])[0]
        jobs.append((rnd.choice(lays), rnd.randrange(10 ** 8), rnd.choice(radios), None, a.comp, a.per_ep, a.k, a.p_rec, a.eps))
    R = []
    with Pool(a.procs, maxtasksperchild=40) as p:
        for r in p.imap(collect_one, jobs, chunksize=1):
            R.append(r)
            if len(R) % 25 == 0:
                print(f'{len(R)}/{len(jobs)} missions, {sum(len(x["recs"]) for x in R)} events', flush=True)
    a.sim_s = sum(r['sim_s'] for r in R);a.same = float(np.mean([r['same'] for r in R]));a.settings = head_train.settings()
    print(f'simulated {a.sim_s:.3g} s; both passes the same trajectory in {100 * a.same:.1f} % of missions', flush=True)
    S, C, G, Q, K, ep = [], [], [], [], [], []
    for i, r in enumerate(R):
        for s_, c_, g_, q_, k_ in r['recs']:
            S.append(s_);C.append(c_);G.append(g_);Q.append(q_);K.append(k_);ep.append(i)
    obj = lambda xs: np.array(xs + [None], dtype=object)[:-1]
    np.savez_compressed(a.out, S=np.stack(S), C=obj(C), G=obj(G), Q=obj(Q), K=obj(K), ep=np.array(ep), meta=json.dumps(vars(a)))
    print(f'{a.out}: {len(S)} events from {len(R)} missions; best option saves vs B0: mean {np.mean([g.max() for g in G]):.1f} s')


def eval_one(a):
    lay, li, s, r, ti, comp, heads, m = a
    env = head_train.make_env(lay, head_train.env_seed(lay, s), r, None, ti)
    al = None if m == 'B0x' else Allocator(E.load(heads), float(m.split(':')[1]))
    acc, look = {}, E.look_audit(env)
    t = head_train.play(env, planned.Planned(T._comp(comp), allocator=al), acc=acc)
    per = {k_: round(sum(x[k_] for x in acc.values()) / len(acc), 1) for k_ in ('move', 'work', 'still')}
    return dict(li=li, s=s, r=r, ti=ti, m=m, ok=env.success, t=t, look=look, dev=al.n if al else [0, 0], **per)


def evaluate(a):
    devs = E.files(a.dev, a.n);arms = a.arms.split(',')
    jobs = [(lay, (fi, li), s, r, ti, a.comp, a.heads, m) for fi, (_, lays, radios, _) in enumerate(devs) for li, lay in enumerate(lays)
            for s in (0, 1) for r in radios for ti in ('nominal',) for m in arms]
    with Pool(a.procs) as p:
        R = p.map(eval_one, jobs, chunksize=4)
    out = {}
    for fi, (stem, _, _, _) in enumerate(devs):
        for ti in ('nominal',):
            rows = [x for x in R if x['li'][0] == fi and x['ti'] == ti];base = st.mean(x['t'] for x in rows if x['m'] == 'B0x')
            out[f'{stem}/{ti}'] = {m: dict(ok=sum(x['ok'] for x in v), n=len(v), t=round(st.mean(x['t'] for x in v), 1),
                                           vs_B0x=round(100 * (st.mean(x['t'] for x in v) / base - 1), 2), still_s=round(st.mean(x['still'] for x in v), 1),
                                           deviate=round(sum(x['dev'][1] for x in v) / max(1, sum(x['dev'][0] for x in v)), 3))
                                   for m in arms for v in [[x for x in rows if x['m'] == m]]}
    print(json.dumps(out, indent=1))
    if a.out:
        Path(a.out).write_text(json.dumps(dict(args=vars(a), result=out, runs=R), default=str))


def main():
    ap = argparse.ArgumentParser();ap.add_argument('cmd', choices=('collect', 'eval'))
    ap.add_argument('--comp', default='runs/HC5c_s1/head_60.pt');ap.add_argument('--train', nargs='*', default=[]);ap.add_argument('--dev', nargs='*', default=[])
    ap.add_argument('--episodes', type=int, default=400);ap.add_argument('--per-ep', type=int, default=4);ap.add_argument('--k', type=int, default=4)
    ap.add_argument('--p-rec', type=float, default=.5);ap.add_argument('--eps', type=float, default=.1);ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', default=None);ap.add_argument('--heads', default=None);ap.add_argument('--arms', default='B0x,alloc:0,alloc:10')
    ap.add_argument('--n', type=int, default=24);ap.add_argument('--procs', type=int, default=12)
    a = ap.parse_args()
    {'collect': collect, 'eval': evaluate}[a.cmd](a)


if __name__ == '__main__':
    main()

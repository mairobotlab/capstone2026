"""Rollout policy iteration for the learned exploration (11-01). Why not explore_train's scheme: in the pilot EXL0 the
head was fitted on rollouts continued by its own greedy policy and on the candidates it already preferred; it became
confidently wrong (seed 1, u10: 242/288 missions finished, +17 % time with failures counted; a deviation margin of
1-40 s changed nothing), choosing far sector blocks and thrashing (141 exploring decisions in a mission against ~9).

Here (approximate policy iteration with rollouts: Bertsekas' rollout algorithm; Lagoudakis & Parr 2003, RCPI):
  collect  missions under a BASE policy (round 0: B0's exploration; later the previous round's head), its choices
           eps-randomised to reach states off its own path; at recorded exploring decisions EVERY candidate is played
           to the end k times from copies of the state, the rest of the mission by the BASE policy (common random
           numbers across the candidates) -> Q_base(s, c). Records: (state, candidates, Q(first) - Q(c) clipped).
  fit      the head (explore_head.ExHead) regresses those differences for every candidate (no selection bias);
           a held-out 20 % of missions measures decision quality by the rollouts: regret of the head's choice and of
           the first offered (B0's) against the best candidate, and how often each picks the best.
  eval     missions on dev layouts: the head greedy (margins over the first offered) against B0's exploration and P0,
           every run counted (a failure as horizon + 600 s), successes beside.
With exact Q the greedy policy is no worse than the base (policy improvement); the held-out regret checks that.

--layer task (step 3, the skill use): the decisions recorded are every choice of B0's task rule (planned's tasker plug-in:
planned.task_cands, B0's own first; loading which box, delivering, naming, exploring which block, waiting, the scout
going to its H), the head over every kind (explore_head.task_feats). fit --only EXPLORE keeps the records where B0
explored and their blocks only: the exploration alone learned from the same records (the ablation).
Usage:
  explore_rpi.py collect [--layer task] --base none|<head.pt[,more]> --train F@radios@w [...] --episodes 400 --per-ep 4 --k 2 --out R.npz
  explore_rpi.py fit --records R.npz [...] [--only EXPLORE] --out runs/EXR_s0/explore_r0.pt [--seed 0]
  explore_rpi.py eval --heads A.pt[,B.pt: their mean] --dev F@radios [...] --arms B0x,P0,explore:0,task:0,skill:0
    arms: B0x (B0's exploration and skill use), P0 (always docked), explore:<margin s> (the head(s) as the explorer),
    task:<margin> (as the tasker), skill:<margin> (the tasker over B0's block only: the skill use alone); old: --margins;
    ':once' after the margin: a deviation is followed by the base's own choice, no WAIT deviation (X.Explorer once)
The composition: --comp (rule or head; default MIX). FASTSIM_SENSE=b0 in the environment for the calibrated sensing."""
import argparse
import copy
import json
import random
import statistics as st
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch

import explore_head as X
import explore_train as T
import head_train
import planned
from sim import load_layouts

CLIP = 300.


_H = {}


def load(spec):
    """A head .pt, or several comma-separated (their mean q); loaded once per process."""
    hs = []
    for f in spec.split(','):
        if f not in _H:
            torch.set_num_threads(1);d = torch.load(f, map_location='cpu')
            h = X.ExHead(cd=d.get('cd', X.CD));h.load_state_dict(d['explore']);h.eval();_H[f] = h
        hs.append(_H[f])
    return hs[0] if len(hs) == 1 else X.Mean(hs)


def plug(spec, margin, blocks=True, once=False):
    """The head(s) as a greedy plug-in (explorer or tasker), the features the head was fitted on; once: X.Explorer."""
    h = load(spec)
    f = {X.TD: X.task_feats, X.TD2: X.task_feats2}.get(h.cd, X.feats)
    return X.Explorer(h, 'greedy', tie_s=margin, feats=f, blocks=blocks, once=once)


def _base(spec, margin, once=False):
    return None if spec in (None, 'none') else plug(spec, margin, once=once)


def slot(layer, chooser, p):
    return planned.Planned(chooser, p) if layer == 'explore' else planned.Planned(chooser, None, p)


def key(c):
    return c['kind'], c.get('block', c.get('obj', c.get('module')))


def rollout(env, pol, uid, k_, salt, deviated=False):
    """From a copy of the state at a decision of uid: the choice of key k_, then the mission to its end by pol (the
    base: its plug-ins and the composition chooser; common random numbers: salt). deviated: k_ is not the base's own
    choice (a base with once=True then takes its own at uid's next decision, as deployed)."""
    e = copy.deepcopy(env);e.crn = salt;e.crn_n = {}
    p = planned.Planned(pol.chooser, pol.explorer, pol.tasker)   # (the set's want travels in e's knowledge)
    c = next(x for x in e.candidates(uid) if key(x) == k_)
    e.act(uid, c)
    if deviated:
        e.__dict__.setdefault('dev_last', {})[uid] = True
    return head_train.play(e, p)


def collect_one(a):
    """Two passes of the same mission (the eps draws have their own rng, the rollouts run on copies: the same
    trajectory): the first counts the decisions that may be recorded, the second records min(per_ep, Binomial(n, p_rec))
    of them, uniform (11-05: it was the first successes, so mostly early decisions)."""
    lay, seed, radio, p3, comp, layer, base, margin, per_ep, k, p_rec, eps, once, tfeats, tower = a
    b = _base(base, margin, once);s0 = head_train.SIM[0]
    feats = X.task_feats2 if tower else (X.task_feats if layer == 'task' or tfeats else X.feats)

    def run(at):
        rng = np.random.default_rng(seed + 5);recs, seen = [], []
        env = head_train.make_env(lay, seed, radio, p3);pol = None

        def hook(env_, uid, cands):
            forced = once and b is not None and env_.__dict__.get('dev_last', {}).get(uid, False)
            pick = (b(env_, uid, cands) if b is not None else cands[0])     # (the base's own choice; once: it may be forced)
            if len(cands) > 1 and not forced:
                seen.append((env_.t, uid, len(cands)))
                if len(seen) - 1 in at:
                    S, C = feats(env_, uid, cands)
                    ref = slot(layer, pol.chooser, b)              # (the continuation: the base policy)
                    T_ = [float(np.mean([rollout(env_, ref, uid, key(c), (seed, len(recs), j), deviated=i > 0) for j in range(k)]))
                          for i, c in enumerate(cands)]
                    recs.append((S, C, np.clip(np.array(T_[0]) - np.array(T_), -CLIP, CLIP).astype(np.float32), np.array(T_, np.float32),
                                 [c['kind'] for c in cands]))
            if len(cands) > 1 and rng.random() < eps:          # (states off the base's own path)
                return cands[int(rng.integers(len(cands)))]
            return pick
        pol = slot(layer, T._comp(comp), hook)
        head_train.play(env, pol)
        return recs, seen
    recs, seen = run(set())
    at = head_train.at_uniform(len(seen), per_ep, seed, p_rec);same = True
    if at:
        recs, seen2 = run(at);same = seen2 == seen
    return dict(seed=seed, recs=recs, n=len(seen), same=same, sim_s=head_train.SIM[0] - s0)


def files(specs, n=None):
    return [(Path(f).stem, load_layouts(f)[:n], [float(r) for r in (rs.partition('@')[0] or 'inf').split(',')], float(rs.partition('@')[2] or 1.))
            for f, _, rs in (x.partition('@') for x in specs)]


def collect(a):
    rnd = random.Random(a.seed);trains = files(a.train);jobs = []
    for _ in range(a.episodes):
        _, lays, radios, _ = rnd.choices(trains, weights=[t[3] for t in trains])[0]
        jobs.append((rnd.choice(lays), rnd.randrange(10 ** 8), rnd.choice(radios), None, a.comp, a.layer, a.base, a.margin,
                     a.per_ep, a.k, a.p_rec, a.eps, a.once, a.tfeats, a.tower))
    R = []
    with Pool(a.procs, maxtasksperchild=40) as p:
        for r in p.imap(collect_one, jobs, chunksize=1):        # (in order; a progress line every 25 missions)
            R.append(r)
            if len(R) % 25 == 0:
                print(f'{len(R)}/{len(jobs)} missions, {sum(len(x["recs"]) for x in R)} decisions', flush=True)
    a.sim_s = sum(r['sim_s'] for r in R);a.same = float(np.mean([r['same'] for r in R]));a.settings = head_train.settings()
    print(f'simulated {a.sim_s:.3g} s; both passes the same trajectory in {100 * a.same:.1f} % of missions', flush=True)
    S, C, G, Q, K, ep = [], [], [], [], [], []
    for i, r in enumerate(R):
        for s_, c_, g_, q_, k_ in r['recs']:
            S.append(s_);C.append(c_);G.append(g_);Q.append(q_);K.append(k_);ep.append(i)
    obj = lambda xs: np.array(xs + [None], dtype=object)[:-1]          # (ragged: one object per decision)
    np.savez_compressed(a.out, S=np.stack(S), C=obj(C), G=obj(G), Q=obj(Q), K=obj(K), ep=np.array(ep), meta=json.dumps(vars(a)))
    gaps = [g.max() for g in G]
    print(f'{a.out}: {len(S)} decisions from {len(R)} missions; best candidate saves vs the first: mean {np.mean(gaps):.1f} s, '
          f'median {np.median(gaps):.1f}, share with a better one by > 10 s {np.mean([x > 10 for x in gaps]):.2f}')


def _load(paths, only=None):
    """The records of every file; only 'explore': those where B0 explored, their EXPLORE choices only (gaps against
    B0's block, the first)."""
    S, C, G, Q, ep = [], [], [], [], [];off = 0
    for f in paths:
        d = np.load(f, allow_pickle=True)
        K = list(d['K']) if 'K' in d else [['EXPLORE'] * len(g) for g in d['G']]
        for s_, c_, g_, q_, k_, e_ in zip(d['S'], d['C'], d['G'], d['Q'], K, d['ep']):
            if only is not None:
                keep = [j for j, x in enumerate(k_) if x == only]
                if not keep or keep[0] != 0 or len(keep) < 2:
                    continue
                c_, g_, q_ = np.asarray(c_)[keep], np.asarray(g_)[keep], np.asarray(q_)[keep]
            S.append(s_);C.append(c_);G.append(g_);Q.append(q_);ep.append(e_ + off)
        off += int(d['ep'].max()) + 1
    return S, C, G, Q, np.array(ep)


def quality(head, S, C, G, idx):
    """Over held-out decisions: regret (s) of the head's choice and of the first offered against the best by the
    rollouts, and how often each picks the best."""
    reg_h, reg_0, hit_h, hit_0, save, dev = [], [], 0, 0, [], []
    with torch.no_grad():
        for i in idx:
            q = head(torch.from_numpy(S[i])[None], torch.from_numpy(np.asarray(C[i], np.float32))[None])[0].numpy()
            g = np.asarray(G[i]);best = g.max();j = int(np.argmax(q))
            reg_h.append(best - g[j]);reg_0.append(best - g[0]);hit_h += int(g[j] >= best - 1e-6);hit_0 += int(g[0] >= best - 1e-6)
            save.append(g[j] - g[0]);dev.append(j != 0)
    n = max(1, len(idx))      # save: s the head's choice saves against the first by the rollouts (unbiased: chosen without them)
    return dict(regret_head=float(np.mean(reg_h)), regret_first=float(np.mean(reg_0)), best_head=hit_h / n, best_first=hit_0 / n,
                save=float(np.mean(save)), save_se=float(np.std(save) / np.sqrt(n)), deviate=float(np.mean(dev)), n=len(idx))


def fit(a):
    torch.manual_seed(a.seed);rng = np.random.default_rng(a.seed)
    S, C, G, Q, ep = _load(a.records, a.only)
    eps_ = np.unique(ep);val_ep = set(np.random.default_rng(a.val_seed).choice(eps_, size=max(1, len(eps_) // 5), replace=False).tolist())
    tr = [i for i in range(len(S)) if ep[i] not in val_ep];va = [i for i in range(len(S)) if ep[i] in val_ep]
    cd = int(np.asarray(C[0]).shape[1]);head = X.ExHead(cd=cd)
    if a.init:                                   # (11-05, research log 8.65: fine-tuning a fitted head; its own state is
        head.load_state_dict(torch.load(a.init, map_location='cpu')['explore'])     # a candidate, epoch -1)
    opt = torch.optim.Adam(head.parameters(), a.lr, weight_decay=1e-4);rep = X.Replay(10 ** 9)
    rep.add(0, [(S[i], np.asarray(C[i], np.float32), np.asarray(G[i], np.float32), np.ones(len(G[i]), np.float32)) for i in tr])
    best, best_state, hist = None, None, []
    if a.init:
        q = quality(head, S, C, G, va);hist.append(dict(epoch=-1, **{k: round(v, 3) for k, v in q.items()}))
        best, best_state = q['regret_head'], {k: v.clone() for k, v in head.state_dict().items()}
    for e in range(a.epochs):
        loss = X.train(head, opt, rep, 1, rng=rng)
        q = quality(head, S, C, G, va);hist.append(dict(epoch=e, loss=round(loss, 1), **{k: round(v, 3) for k, v in q.items()}))
        if best is None or q['regret_head'] < best:
            best, best_state = q['regret_head'], {k: v.clone() for k, v in head.state_dict().items()}
    head.load_state_dict(best_state)
    out = Path(a.out);out.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(explore=best_state, temp=30., cd=cd, only=a.only, records=a.records, init=a.init, val=quality(head, S, C, G, va), train=quality(head, S, C, G, tr)), out)
    print(json.dumps(dict(train_decisions=len(tr), val_decisions=len(va), val=quality(head, S, C, G, va), train=quality(head, S, C, G, tr)), indent=1))
    for h in hist[::max(1, len(hist) // 8)] + hist[-1:]:
        print(h)


def look_audit(env):
    """Each camera look's free cells: new to the team, the module's own repeat, or another module's already (overlapping
    search, whether or not the looker knew). Returns the counts it fills during the run."""
    free = env.free_cells;team = np.zeros_like(free);own = {};c = dict(cells=0, new=0, repeat=0, other=0)

    def hook(u, sl, view):
        v = view & free[sl];o = own.setdefault(u.members[0], np.zeros_like(free))
        n, new, rep = int(v.sum()), int((v & ~team[sl]).sum()), int((v & o[sl]).sum())
        c['cells'] += n;c['new'] += new;c['repeat'] += rep;c['other'] += n - new - rep
        team[sl] |= v;o[sl] |= v
    env.look_hook = hook
    return c


def make_pol(comp, arm, heads):
    """arm: 'B0x' (B0's exploration and skill use, the composition comp), 'P0' (always docked), or '<slot>:<margin>':
    the head(s) as the explorer ('explore'), the tasker ('task'), or the tasker over B0's block only ('skill')."""
    if arm == 'P0':
        return planned.Planned(planned.fixed('HCA'))
    if arm == 'B0x':
        return planned.Planned(T._comp(comp))
    s_, m, *f = arm.split(':');p = plug(heads, float(m), blocks=s_ != 'skill', once='once' in f)
    return slot('explore' if s_ == 'explore' else 'task', T._comp(comp), p)


def eval_one(a):
    lay, li, s, r, ti, comp, heads, m = a
    env = head_train.make_env(lay, head_train.env_seed(lay, s), r, None, ti)
    pol = make_pol(comp, m, heads)
    acc, look = {}, look_audit(env)
    t = head_train.play(env, pol, acc=acc)
    per = {k: round(sum(x[k] for x in acc.values()) / len(acc), 1) for k in ('move', 'work', 'still')}   # (s per module)
    return dict(li=li, s=s, r=r, ti=ti, m=m, ok=env.success, t=t, look=look, **per)


def evaluate(a):
    devs = files(a.dev, a.n)
    arms = a.arms.split(',') if a.arms else ['B0x', 'P0'] + [f'explore:{m}' for m in a.margins.split(',') if m]
    jobs = [(lay, (fi, li), s, r, ti, a.comp, a.heads, m) for fi, (_, lays, radios, _) in enumerate(devs) for li, lay in enumerate(lays)
            for s in (0, 1) for r in radios for ti in ('nominal',) for m in arms]
    with Pool(a.procs) as p:
        R = p.map(eval_one, jobs, chunksize=4)
    out = {}
    for fi, (stem, _, _, _) in enumerate(devs):
        for ti in ('nominal',):
            rows = [x for x in R if x['li'][0] == fi and x['ti'] == ti]
            by = {m: [x for x in rows if x['m'] == m] for m in arms}
            base = st.mean(x['t'] for x in by['B0x']);p0 = st.mean(x['t'] for x in by['P0'])
            out[f'{stem}/{ti}'] = {m: dict(ok=sum(x['ok'] for x in v), n=len(v), t=round(st.mean(x['t'] for x in v), 1),
                                                                       vs_B0x=round(100 * (st.mean(x['t'] for x in v) / base - 1), 2),
                                                                       vs_P0=round(100 * (st.mean(x['t'] for x in v) / p0 - 1), 2),
                                                                       still_s=round(st.mean(x['still'] for x in v), 1),
                                                                       overlap=round(sum(x['look']['other'] for x in v) / max(1, sum(x['look']['cells'] for x in v)), 3))
                                   for m, v in by.items()}
    print(json.dumps(out, indent=1))
    if a.out:
        Path(a.out).write_text(json.dumps(dict(args=vars(a), result=out, runs=R), default=str))


def main():
    ap = argparse.ArgumentParser();ap.add_argument('cmd', choices=('collect', 'fit', 'eval'))
    ap.add_argument('--layer', default='explore', choices=('explore', 'task'));ap.add_argument('--only', default=None)
    ap.add_argument('--val-seed', type=int, default=0);ap.add_argument('--arms', default=None)
    ap.add_argument('--once', action='store_true')        # collect: the base deviates once, then its own (Explorer once)
    ap.add_argument('--tfeats', action='store_true')      # collect --layer explore: the records in task_feats (the one head's)
    ap.add_argument('--tower', action='store_true')       # collect: the records in task_feats2 (with the goal's room)
    ap.add_argument('--base', default='none');ap.add_argument('--margin', type=float, default=10.);ap.add_argument('--comp', default='MIX')
    ap.add_argument('--train', nargs='*', default=[]);ap.add_argument('--dev', nargs='*', default=[])
    ap.add_argument('--episodes', type=int, default=400);ap.add_argument('--per-ep', type=int, default=4);ap.add_argument('--k', type=int, default=2)
    ap.add_argument('--p-rec', type=float, default=.35);ap.add_argument('--eps', type=float, default=.2)
    ap.add_argument('--records', nargs='*', default=[]);ap.add_argument('--out', default=None);ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--epochs', type=int, default=60);ap.add_argument('--lr', type=float, default=1e-3)
    ap.add_argument('--init', default=None)                # fit: start from this fitted head (fine-tuning; 8.65)
    ap.add_argument('--heads', '--explorer', dest='heads', default=None);ap.add_argument('--margins', default='0,10,20');ap.add_argument('--n', type=int, default=24)
    ap.add_argument('--procs', type=int, default=12)
    a = ap.parse_args()
    {'collect': collect, 'fit': fit, 'eval': evaluate}[a.cmd](a)


if __name__ == '__main__':
    sys.exit(main())

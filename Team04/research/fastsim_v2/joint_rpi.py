"""Step 4 (user 11-03: the framework as the contribution, performance first): joint rollout policy iteration over the
three learned layers -- composition (compose.SHead at the sets' events), exploration (explore_head, task_feats2) and
work allocation (alloc_rpi, trip plans) -- each learned against the other two as they are, not against B0.

Round k: missions under the combined base policy (the three heads, greedy; eps 0.1 random options off its path); in each
mission up to --per-ep decisions of each kind are recorded, every option played to the end --k times from copies of the
state and CONTINUED BY THE COMBINED BASE (common random numbers across the options); labels = seconds saved against the
first option (staying / B0's block / B0's way), clipped 300 s. Records: <out>_comp.npz (compose.train's format),
<out>_explore.npz and <out>_alloc.npz (explore_rpi's: fit with explore_rpi.py fit). The composition head is fitted here
(fit-comp: warm start from the base's, the epoch chosen on held-out missions by the realised seconds saved).
Usage:
  joint_rpi.py collect --comp C.pt --explore X.pt[,..] --alloc A.pt[,..] --train F@radios@w [...] --episodes 300 --out R
  joint_rpi.py fit-comp --records R_comp.npz --init C.pt --out runs/JC1_s0/comp.pt --seed 0
  joint_rpi.py eval --arm NAME=COMP,EXPLORE,ALLOC [...] --dev F@radios [...] --n 48 --out results/x.json
    COMP: a composition head .pt, a rule (B0, MIX, MIX2, S1, P0) or BEST (the best fixed rule per team size: S1 / MIX /
    MIX2); EXPLORE / ALLOC: heads (comma lists joined by '+'), or empty for B0's."""
import argparse
import copy
import json
import random
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch

import alloc_rpi as A
import compose
import explore_head as X
import explore_rpi as E
import explore_train as T
import head_train
import planned

CLIP = 300.
_C = {}
BEST = {1: 'S1', 2: 'MIX', 3: 'MIX2'}


def load_comp(spec):
    """A composition head per file (head_train._head keeps one per process: two heads would share it)."""
    if spec not in _C:
        torch.set_num_threads(1);ck = torch.load(spec, map_location='cpu')
        if 'actor' in ck:                       # (11-05: a Teamformer checkpoint, baselines/T/train.py: its greedy plug-in)
            from baselines.T import teamformer as tf
            _C[spec] = tf.chooser(ck)
        else:
            _C[spec] = compose.load_head(ck['struct'])                    # (one head or an ensemble)
    return _C[spec]


def flags(opts):
    """The commitment column: 1 for a committed option ('HA+C!', planned.COMMIT)."""
    return np.array([float(o is not None and o.get('commit', False)) for o in opts], np.float32)[:, None]


class CommitChooser(planned.HeadChooser):
    """A composition head with the commitment flag as one more option input (cd = compose.CD + 1)."""
    def q(self, env, uid, opts, b=0):
        S, C = compose.features(env, uid, opts, True);C = np.concatenate([C, flags(opts)], 1)
        with torch.no_grad():
            return self.head(torch.from_numpy(S)[None], torch.from_numpy(C[:, :self.head.cd])[None], b)[0].numpy(), S, C


def chooser(spec, sets=None, rec=None):
    if spec == 'BEST':
        return T._comp(BEST[sets])
    if spec.endswith('.pt'):
        h = load_comp(spec)
        if not hasattr(h, 'cd'):                # (Teamformer: the plug-in itself, greedy and stateless)
            return h
        return (CommitChooser if h.cd == compose.CD + 1 else planned.HeadChooser)(h, mode='greedy', rec=rec)
    return T._comp(spec)


def base(comp, explore, alloc, sets=None):
    return dict(chooser=chooser(comp, sets), explorer=E.plug(explore, 0.) if explore else None,
                allocator=A.Allocator(E.load(alloc), 0.) if alloc else None)


def rollout(env, pol, b, uid, kind, opt, salt, extra=None):
    """From a copy of the state at a decision of uid: option opt of this kind, then the combined base to the end."""
    e = copy.deepcopy(env);e.crn = salt;e.crn_n = {}
    p = planned.Planned(b['chooser'], b['explorer'], None, b['allocator'])
    p.plans = {k_: dict(v, boxes=list(v['boxes'])) for k_, v in pol.plans.items()}   # (the set's want travels in e's knowledge)
    p.carry_dec = dict(pol.carry_dec)                  # (v2 D1: the look-on answers given, as the plans)
    if kind == 'comp':                                 # (the set wants opt from now: ask() sees its events as answered)
        fam, ev = extra;p.force(e, uid, opt, ev)
    elif kind == 'explore':
        e.act(uid, next(x for x in e.candidates(uid) if E.key(x) == opt))
    elif kind == 'alloc' and opt is not None and opt.get('kind') == 'CARRY':
        p.carry_dec[uid] = (opt['key'], opt['go'])     # (v2 D1: this check's look-on answer)
    elif kind == 'alloc' and opt is not None:
        p.plans[uid] = dict(boxes=list(opt['boxes']), hold=opt.get('hold', False))
    return head_train.play(e, p)


def collect_one(a):
    lay, seed, radio, p3, comp, explore, alloc, per_ep, k, p_rec, eps = a
    rng = np.random.default_rng(seed + 23);out = dict(comp=[], explore=[], alloc=[])
    env = head_train.make_env(lay, seed, radio, p3);sets = len({m.split(':')[0] for m in lay['robots']})
    b = base(comp, explore, alloc, sets);pol = None
    take = lambda kind: len(out[kind]) < per_ep and rng.random() < p_rec[kind]
    labels = lambda T_: (np.clip(T_[0] - np.array(T_), -CLIP, CLIP).astype(np.float32), np.array(T_, np.float32))

    def rec_c(env_, uid, now, names, S, C):
        if not rec_c.stay_ok or len(names) < 2 or not take('comp'):
            return
        fam = uid.split(':')[0];ev = planned.events(env_, uid)
        T_ = [float(np.mean([rollout(env_, pol, b, uid, 'comp', f, (seed, 'c', len(out['comp']), j), (fam, ev)) for j in range(k)])) for f in names]
        if C.shape[1] == compose.CD:                   # (records always carry the commitment column)
            C = np.concatenate([C, np.array([[float(n.endswith('!'))] for n in names], np.float32)], 1)
        g, q = labels(T_);out['comp'].append((S, C, g, env_.t == 0., names, q))
    ch = b['chooser']
    if isinstance(ch, planned.HeadChooser):
        rec_ch = type(ch)(ch.head, mode='greedy', rec=rec_c)

        def comp_hook(env_, uid, now, options):
            rec_c.stay_ok = now in options
            w = rec_ch(env_, uid, now, options)
            return options[int(rng.integers(len(options)))] if len(options) > 1 and rng.random() < eps else w
    else:
        comp_hook = ch

    def ex_hook(env_, uid, cands):
        c = b['explorer'](env_, uid, cands) if b['explorer'] is not None else cands[0]
        if len(cands) > 1 and take('explore'):
            S, C = X.task_feats2(env_, uid, cands)
            T_ = [float(np.mean([rollout(env_, pol, b, uid, 'explore', E.key(x), (seed, 'x', len(out['explore']), j)) for j in range(k)])) for x in cands]
            g, q = labels(T_);out['explore'].append((S, C, g, q, [x['kind'] for x in cands]))
        return cands[int(rng.integers(len(cands)))] if len(cands) > 1 and rng.random() < eps else c

    def al_hook(env_, uid, opts):
        c = b['allocator'](env_, uid, opts) if b['allocator'] is not None else None
        ask = len(opts) > 2 or A.is_carry(opts)        # (v2 D1: a look-on decision has two answers)
        if ask and take('alloc'):
            S, C = A.feats(env_, uid, opts, v2=True, v3=True)
            T_ = [float(np.mean([rollout(env_, pol, b, uid, 'alloc', o, (seed, 'a', len(out['alloc']), j)) for j in range(k)])) for o in opts]
            g, q = labels(T_);out['alloc'].append((S, C, g, q, ['B0'] + (['CARRY'] if A.is_carry(opts) else ['PLAN%d' % o['n'] for o in opts[1:]])))
        return opts[int(rng.integers(len(opts)))] if ask and rng.random() < eps else c
    pol = planned.Planned(comp_hook, ex_hook, None, al_hook)
    t = head_train.play(env, pol)
    return dict(seed=seed, t=t, ok=env.success, **out)


def collect(a):
    rnd = random.Random(a.seed);trains = E.files(a.train);jobs = []
    p_rec = dict(comp=a.p_comp, explore=a.p_explore, alloc=a.p_alloc)
    for _ in range(a.episodes):
        _, lays, radios, _ = rnd.choices(trains, weights=[t[3] for t in trains])[0]
        jobs.append((rnd.choice(lays), rnd.randrange(10 ** 8), rnd.choice(radios), None, a.comp, a.explore, a.alloc, a.per_ep, a.k, p_rec, a.eps))
    R = []
    with Pool(a.procs, maxtasksperchild=40) as p:      # (11-05: workers recycled, memory bounded; results unchanged)
        for r in p.imap(collect_one, jobs, chunksize=1):
            R.append(r)
            if len(R) % 25 == 0:
                print(f'{len(R)}/{len(jobs)} missions: ' + ', '.join(f'{k_} {sum(len(x[k_]) for x in R)}' for k_ in ('comp', 'explore', 'alloc')), flush=True)
    obj = lambda xs: np.array(xs + [None], dtype=object)[:-1]
    meta = json.dumps(vars(a))
    for kind in ('explore', 'alloc'):
        S, C, G, Q, K, ep = [], [], [], [], [], []
        for i, r in enumerate(R):
            for s_, c_, g_, q_, k_ in r[kind]:
                S.append(s_);C.append(c_);G.append(g_);Q.append(q_);K.append(k_);ep.append(i)
        if S:
            np.savez_compressed(f'{a.out}_{kind}.npz', S=np.stack(S), C=obj(C), G=obj(G), Q=obj(Q), K=obj(K), ep=np.array(ep), meta=meta)
    S, C, G, st, names, Q, ep = [], [], [], [], [], [], []
    for i, r in enumerate(R):
        for s_, c_, g_, st_, n_, q_ in r['comp']:
            S.append(s_);C.append(c_);G.append(g_);st.append(st_);names.append(n_);Q.append(q_);ep.append(i)
    if S:
        np.savez_compressed(f'{a.out}_comp.npz', S=np.stack(S), C=obj(C), G=obj(G), start=np.array(st), names=obj(names), Q=obj(Q), ep=np.array(ep), meta=meta)
    print(f'{a.out}: {len(R)} missions (mean {np.mean([r["t"] for r in R]):.0f} s, ok {np.mean([r["ok"] for r in R]):.3f}); records '
          + ', '.join(f'{k_} {sum(len(x[k_]) for x in R)}' for k_ in ('comp', 'explore', 'alloc')))


def comp_save(head, S, C, G, idx, tie=1.):
    """Held-out: seconds the head's greedy choice saves against staying (staying preferred within tie s)."""
    out = []
    with torch.no_grad():
        for i in idx:
            q = head(torch.from_numpy(S[i])[None], torch.from_numpy(np.asarray(C[i], np.float32)[:, :head.cd])[None])[0].numpy()
            j = int(np.argmax(q));j = 0 if q[j] - q[0] < tie / head.temp else j
            out.append(float(G[i][j]))
    return float(np.mean(out)), float(np.std(out) / np.sqrt(max(1, len(out)))), float(np.mean([x != 0 for x in out]))


def fit_comp(a):
    """Fine-tunes the composition head on the joint records (11-05, research log 8.65): the --init head as it is -- one
    head, or an ensemble whose members each see their own bootstrap of the records (compose.train) -- its option width
    kept (the records' commitment column is dropped for a head without one: before, a head without it was widened and
    then deployed as CommitChooser with options it never learned); the epoch (0 = unchanged) chosen on held-out
    missions by the seconds its greedy choice saves."""
    d = np.load(a.records, allow_pickle=True);S, C, G, st, names, ep = list(d['S']), list(d['C']), list(d['G']), list(d['start']), list(d['names']), d['ep']
    eps_ = np.unique(ep);val = set(np.random.default_rng(0).choice(eps_, size=max(1, len(eps_) // 5), replace=False).tolist())
    tr = [i for i in range(len(S)) if ep[i] not in val];va = [i for i in range(len(S)) if ep[i] in val]
    torch.manual_seed(a.seed);rng = np.random.default_rng(a.seed)
    head = compose.load_head(torch.load(a.init, map_location='cpu')['struct']) if a.init else compose.SHead(temp=30., cd=np.asarray(C[0]).shape[1])
    rep = compose.Replay(10 ** 9, a.seed)
    rep.add(0, [(S[i], np.asarray(C[i], np.float32)[:, :head.cd], np.asarray(G[i], np.float32), bool(st[i]), names[i]) for i in tr])
    opt = torch.optim.Adam(head.parameters(), a.lr)
    best, state, hist = None, None, []
    for e in range(a.epochs + 1):
        if e:
            compose.train(head, opt, rep, head.temp, 1, rng=rng)
        sv = comp_save(head, S, C, G, va);hist.append((e, round(sv[0], 2), round(sv[2], 3)))
        if best is None or sv[0] > best:
            best, state = sv[0], {k_: v.clone() for k_, v in head.state_dict().items()}
    head.load_state_dict(state);out = Path(a.out);out.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(struct=state, s_temp=30., set_feat=True, planned=True, records=a.records, init=a.init), out)
    print(json.dumps(dict(train=len(tr), val=len(va), val_save=comp_save(head, S, C, G, va), train_save=comp_save(head, S, C, G, tr),
                          start_val_save=hist[0][1], best_epoch=max(hist, key=lambda h: h[1])[0])), flush=True)
    print(hist[::max(1, len(hist) // 8)] + hist[-1:])


def eval_one(a):
    lay, li, s, r, ti, arm, spec = a
    comp, explore, alloc = spec.split(',');sets = len({m.split(':')[0] for m in lay['robots']})
    b = base(comp, explore.replace('+', ','), alloc.replace('+', ','), sets)
    env = head_train.make_env(lay, head_train.env_seed(lay, s), r, None, ti);acc = {}
    t = head_train.play(env, planned.Planned(b['chooser'], b['explorer'], None, b['allocator']), acc=acc)
    return dict(li=li, s=s, r=r, ti=ti, m=arm, ok=env.success, t=t, still=round(sum(x['still'] for x in acc.values()) / len(acc), 1))


def evaluate(a):
    arms = dict(x.split('=', 1) for x in a.arm);devs = E.files(a.dev, a.n)
    jobs = [(lay, (fi, li), s, r, ti, m, spec) for fi, (_, lays, radios, _) in enumerate(devs) for li, lay in enumerate(lays)
            for s in (0, 1) for r in radios for ti in ('nominal',) for m, spec in arms.items()]
    with Pool(a.procs) as p:
        R = p.map(eval_one, jobs, chunksize=4)
    Path(a.out).write_text(json.dumps(dict(args=vars(a), runs=R)))
    key = lambda x: (tuple(x['li']), x['s'], x['r'], x['ti'])
    ref = a.ref or list(arms)[0];by = {m: {key(x): x for x in R if x['m'] == m} for m in arms}
    for fi, name in [(None, 'all')] + list(enumerate(f[0] for f in devs)):
        ks = [k_ for k_ in by[ref] if fi is None or k_[0][0] == fi];base_t = np.mean([by[ref][k_]['t'] for k_ in ks])
        print(f'== {name} ({len(ks)} runs; vs {ref})')
        for m in arms:
            d_ = np.array([by[m][k_]['t'] - by[ref][k_]['t'] for k_ in ks])
            print(f'  {m:12s} {d_.mean():+8.1f} s ({100 * d_.mean() / base_t:+.2f} %)  fails {sum(not by[m][k_]["ok"] for k_ in ks):3d}  still {np.mean([by[m][k_]["still"] for k_ in ks]):.0f}')


def main():
    ap = argparse.ArgumentParser();ap.add_argument('cmd', choices=('collect', 'fit-comp', 'eval'))
    ap.add_argument('--comp', default='runs/HC5c_s1/head_60.pt');ap.add_argument('--explore', default='');ap.add_argument('--alloc', default='')
    ap.add_argument('--train', nargs='*', default=[]);ap.add_argument('--episodes', type=int, default=300);ap.add_argument('--per-ep', type=int, default=3)
    ap.add_argument('--k', type=int, default=4);ap.add_argument('--p-comp', type=float, default=.5);ap.add_argument('--p-explore', type=float, default=.3)
    ap.add_argument('--p-alloc', type=float, default=.5);ap.add_argument('--eps', type=float, default=.1);ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', default=None);ap.add_argument('--records', default=None);ap.add_argument('--init', default=None)
    ap.add_argument('--epochs', type=int, default=60);ap.add_argument('--lr', type=float, default=3e-4)
    ap.add_argument('--arm', nargs='*', default=[]);ap.add_argument('--ref', default=None);ap.add_argument('--dev', nargs='*', default=[])
    ap.add_argument('--n', type=int, default=48);ap.add_argument('--procs', type=int, default=14)
    a = ap.parse_args()
    {'collect': collect, 'fit-comp': fit_comp, 'eval': evaluate}[a.cmd](a)


if __name__ == '__main__':
    main()

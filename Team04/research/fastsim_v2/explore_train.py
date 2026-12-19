"""Training the learned exploration (explore_head.py) over B0's task layer, the composition chosen by a fixed chooser
(--comp: a composition head .pt, e.g. HC5c's, or a rule: MIX, S1, P0, B0).

Each update: episodes on the training layouts (files FILE@radios@weight as head_train; tier-3 share U(0, .5)) with the
explorer sampling (Boltzmann over q, eps floor); at up to --branch exploring decisions of an episode (each taken with
probability --p-rec) the first offered candidate (B0's choice), the head's best others and a random one (--n-eval in
all) are each played to the end k times from copies of the state (common random numbers, the explorer greedy after),
and the head regresses q(c) - q(first) on the seconds saved (clipped). Evaluation every --eval-every updates on the dev
files: the greedy explorer ('learned') against B0's exploration ('B0x', explorer None) and the always docked P0, all
with the same composition chooser, paired; B0x and P0 are computed once (fixed seeds).
Usage: explore_train.py --run NAME --train F@r@w [...] --dev F@r [...] --comp runs/HC5c_s1/head_60.pt [...]"""
import argparse
import copy
import json
import random
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch

import explore_head as X
import head_train
import planned
from sim import load_layouts, HERE

_COMP, _EX = {}, None
RULES = dict(MIX=planned.mix_rule, MIX2=planned.mix2_rule, S1=planned.split_once, P0=planned.fixed('HCA'), B0=planned.b0_rule,
             D3=planned.d3_rule, SDF=planned.split_dock_found,
             # v2 P8 (11-23, V2_LOG_KO.md 15): H1's arms (not comparators; design 5 H1) -- the first set's start composition
             # differs, the other sets docked, the same redock rule: no split (hold from the docked start), split (M1 split at
             # t = 0, then hold), apart with theta = 0 (the same-rule arm; the tuned theta is per condition: the dev map);
             # and the descriptive fixed arms (no regroup): M1 split kept, M1 apart kept, the other sets docked
             H1none=planned.hold, H1split=planned.first_split, H1apart0=planned.apart(0.),
             FIXsplit=planned.first_kept(1), FIXapart=planned.first_kept(2))


def _comp(spec):
    """The composition chooser: a head's greedy HeadChooser (loaded once per process) or a rule."""
    if spec in RULES:
        return RULES[spec]
    if spec not in _COMP:
        _COMP[spec] = head_train._head(torch.load(spec, map_location='cpu')['struct'])
    return planned.HeadChooser(_COMP[spec], mode='greedy')


def _ex(state):
    global _EX
    if _EX is None:
        torch.set_num_threads(1);_EX = X.ExHead()
    _EX.load_state_dict(state);_EX.eval()
    return _EX


def rollout(env, pol, uid, block, salt, head):
    """From a copy of the state at an exploring decision of uid: take the candidate of `block`, then the episode to its
    end with the same composition chooser and the explorer greedy (common random numbers: salt)."""
    e = copy.deepcopy(env);e.crn = salt;e.crn_n = {}
    p = planned.Planned(pol.chooser, X.Explorer(head, 'greedy'))
    c = next(x for x in e.candidates(uid) if x['kind'] == 'EXPLORE' and x['block'] == block)
    e.act(uid, c)
    return head_train.play(e, p)


def episode(a):
    state, comp, lay, seed, radio, p3, branch, k, temp, eps, clip, p_rec, n_eval = a
    head = _ex(state);rng = np.random.default_rng(seed + 11);recs, calls = [], [0]
    env = head_train.make_env(lay, seed, radio, p3)
    pol = None

    def rec(env_, uid, cands, S, C):
        calls[0] += 1
        if len(recs) >= branch or rng.random() > p_rec:
            return
        with torch.no_grad():
            q = head(torch.from_numpy(S)[None], torch.from_numpy(C)[None])[0].numpy()
        rest = [i for i in np.argsort(-q) if i != 0]
        idx = [0] + rest[:max(0, n_eval - 2)]
        left = [i for i in range(1, len(cands)) if i not in idx]
        if left and len(idx) < n_eval:
            idx.append(int(rng.choice(left)))
        T = {i: float(np.mean([rollout(env_, pol, uid, cands[i]['block'], seed * 101 + len(recs) * 13 + j, head) for j in range(k)])) for i in idx}
        g = np.zeros(len(cands), np.float32);m = np.zeros(len(cands), np.float32)
        for i in idx:
            g[i], m[i] = np.clip(T[0] - T[i], -clip, clip), 1.
        recs.append((S, C, g, m))
    pol = planned.Planned(_comp(comp), X.Explorer(head, 'sample', rng, temp, eps, rec=rec))
    t = head_train.play(env, pol)
    return dict(t=t, ok=env.success, recs=recs, calls=calls[0])


def evaluate(a):
    state, comp, li, lay, seed, radio, tiers, who = a
    env = head_train.make_env(lay, seed, radio, None, tiers)
    if who == 'P0':
        pol = planned.Planned(planned.fixed('HCA'))
    else:
        pol = planned.Planned(_comp(comp), X.Explorer(_ex(state), 'greedy') if who == 'learned' else None)
    t = head_train.play(env, pol)
    return dict(li=li, seed=seed, radio=radio, tiers=tiers, who=who, ok=env.success, t=t)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True);ap.add_argument('--train', nargs='+', required=True);ap.add_argument('--dev', nargs='+', required=True)
    ap.add_argument('--comp', required=True);ap.add_argument('--radios', default='inf')
    ap.add_argument('--updates', type=int, default=60);ap.add_argument('--episodes', type=int, default=24)
    ap.add_argument('--branch', type=int, default=2);ap.add_argument('--k', type=int, default=1);ap.add_argument('--n-eval', type=int, default=4)
    ap.add_argument('--p-rec', type=float, default=.15);ap.add_argument('--clip', type=float, default=300.)
    ap.add_argument('--temp', type=float, default=30.);ap.add_argument('--eps', type=float, default=.1)
    ap.add_argument('--keep', type=int, default=20);ap.add_argument('--lr', type=float, default=1e-3);ap.add_argument('--epochs', type=int, default=4)
    ap.add_argument('--eval-every', type=int, default=10);ap.add_argument('--eval-layouts', type=int, default=24)
    ap.add_argument('--procs', type=int, default=2);ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--init', default=None);ap.add_argument('--start', type=int, default=0)
    ap.add_argument('--refs', default=None)                 # a file of the references' (B0x, P0) runs, shared by seeds
    a = ap.parse_args()
    out = HERE / 'runs' / a.run;out.mkdir(parents=True, exist_ok=True);log = open(out / 'log.jsonl', 'a')
    (out / 'args.json').write_text(json.dumps(vars(a)))
    torch.manual_seed(a.seed);rnd = random.Random(a.seed)
    head = X.ExHead(temp=a.temp)
    if a.init:
        head.load_state_dict(torch.load(a.init, map_location='cpu')['explore'])
    opt = torch.optim.Adam(head.parameters(), a.lr, weight_decay=1e-4);rep = X.Replay(a.keep)
    files = lambda specs, n=None: [(Path(f).stem, load_layouts(f)[:n], [float(r) for r in (rs.partition('@')[0] or a.radios).split(',')],
                                    float(rs.partition('@')[2] or 1.)) for f, _, rs in (x.partition('@') for x in specs)]
    trains, devs = files(a.train), files(a.dev, a.eval_layouts)
    arms = ('learned', 'B0x', 'P0');refs = {}
    meta = dict(dev=a.dev, eval_layouts=a.eval_layouts, comp=a.comp)
    if a.refs and Path(a.refs).exists():
        d = json.loads(Path(a.refs).read_text())
        assert d['meta'] == meta, ('the references file was made for other dev sets or chooser', d['meta'], meta)
        refs = {(k[0], k[1], k[2], float(k[3]), k[4], k[5]): v for k, v in d['runs']}
    snap = lambda: {k_: v.detach().clone() for k_, v in head.state_dict().items()}
    with Pool(a.procs) as pool:
        for up in range(a.start, a.updates + 1):
            if up % a.eval_every == 0:
                st = snap();todo = [(fi, li, s, r, ti, w) for fi, (_, dev, radios, _) in enumerate(devs) for li in range(len(dev)) for s in (0, 1)
                                    for r in radios for ti in ('nominal', 'no3') for w in arms if w == 'learned' or (fi, li, s, r, ti, w) not in refs]
                rows = []
                for key, x in zip(todo, pool.map(evaluate, [(st, a.comp, li, devs[fi][1][li], 1000 + s, r, ti, w) for fi, li, s, r, ti, w in todo], chunksize=2)):
                    x['fi'] = key[0]
                    if x['who'] == 'learned':
                        rows.append(x)
                    else:
                        refs[key] = x
                rows += list(refs.values());ev = {}
                if a.refs and not Path(a.refs).exists():
                    Path(a.refs).write_text(json.dumps(dict(meta=meta, runs=[[list(k_), v] for k_, v in refs.items()])))
                for fi, (stem, _, _, _) in enumerate(devs):
                    for ti in ('nominal', 'no3'):
                        idx = {(x['who'], x['li'], x['seed'], x['radio']): x for x in rows if x['tiers'] == ti and x['fi'] == fi}
                        keys = sorted({(x['li'], x['seed'], x['radio']) for x in rows if x['tiers'] == ti and x['fi'] == fi})
                        keys = [k_ for k_ in keys if all(idx[(w, *k_)]['ok'] for w in arms)]
                        m = {w: float(np.mean([idx[(w, *k_)]['t'] for k_ in keys])) for w in arms}
                        ev.setdefault(stem, {})[ti] = dict(n=len(keys), vs_B0x=round(100 * (m['learned'] / m['B0x'] - 1), 2),
                                                           **{w: round(100 * (m[w] / m['P0'] - 1), 2) for w in arms},
                                                           ok={w: sum(x['ok'] for x in rows if x['tiers'] == ti and x['fi'] == fi and x['who'] == w) for w in arms})
                log.write(json.dumps(dict(update=up, eval=ev)) + '\n');log.flush()
                print(json.dumps(dict(update=up, eval=ev)), flush=True)
                torch.save(dict(explore=st, temp=a.temp, update=up, comp=a.comp), out / f'explore_{up}.pt')
            if up == a.updates:
                break
            t0 = time.time();st = snap();jobs = []
            for _ in range(a.episodes):
                _, train, radios, _ = (rnd.choices(trains, weights=[t[3] for t in trains])[0] if len(set(t[3] for t in trains)) > 1
                                       else rnd.choice(trains)) if len(trains) > 1 else trains[0]
                jobs.append((st, a.comp, rnd.choice(train), rnd.randrange(10 ** 8), rnd.choice(radios), rnd.uniform(0., .5), a.branch, a.k,
                             a.temp, a.eps, a.clip, a.p_rec, a.n_eval))
            eps = pool.map(episode, jobs, chunksize=1)
            recs = [r for e in eps for r in e['recs']];rep.add(up, recs)
            loss = X.train(head, opt, rep, a.epochs) if len(rep) else None
            row = dict(update=up, t=float(np.mean([e['t'] for e in eps])), ok=float(np.mean([e['ok'] for e in eps])), recs=len(recs), replay=len(rep),
                       loss=loss, calls=float(np.mean([e['calls'] for e in eps])), gap_mean=float(np.mean([r[2][r[3] > 0].mean() for r in recs])) if recs else None,
                       gap_best=float(np.mean([r[2].max() for r in recs])) if recs else None, sim_s=round(time.time() - t0, 1))
            log.write(json.dumps(row) + '\n');log.flush()
            if up % 5 == 0:
                print(json.dumps(row), flush=True)


if __name__ == '__main__':
    main()

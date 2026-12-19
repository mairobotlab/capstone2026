"""Policy-level fine-tuning of the learned skill use (user 11-02: '정책 수준 미세조정'), by evolution strategies on mission
time (OpenAI-ES, Salimans et al. 2017: antithetic pairs, centred ranks, Adam).

Why: rollout policy iteration fitted heads whose one-step choices save +6...+9 s on held-out decisions, yet deployed at
every decision they lose to B0 (t1: +2...+12 %; research log 8.40-8.41): the one-step labels cannot see what the
choices add up to. Here the deployed policy itself is scored by whole missions.

Policy: B0's task layer, the composition HC5c_s1, the tasker = a head fitted by RPI (--head, default TK1_s1) deployed
'once' (a deviation followed by B0's own choice at the unit's next decision; WAIT only as B0's), with
  - its last layer tuned (128 weights; its bias cancels in the comparisons), and
  - a gate per (B0's kind, the deviation's kind), seconds added to the deviation's q (30 gates).
theta = [last weights / their std at the start, gates / GATE_S]; the start: the head as fitted, every gate -GATE0 s
(deviate only where the head expects more than GATE0 s).
Each iteration: a fresh batch of M training missions (train w1:w2:w3 = 1:2:2, radios, tier-3 share U(0, .5), seeds);
B0, the centre and 2 x pairs perturbed policies on the same batch (common random numbers); fitness = mean mission time
(a failure: horizon + 600 s); centred ranks; Adam ascent. Every --eval-every iterations and at the end: the centre on
the dev sets (24 layouts per size x 2 seeds x radios x tiers) against B0x (paired; computed once), with its deviation
rate. Writes runs/<run>/log.jsonl, theta_<it>.npy.
Usage: es_tune.py --run ES1_s0 [--iters 75 --pairs 10 --missions 64 --procs 14 --seed 0]"""
import argparse
import json
import random
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch

import explore_head as X
import explore_train as T
import head_train
import planned
from sim import HERE, load_layouts

COMP = 'runs/HC5c_s1/head_60.pt'
K0 = ('ACQUIRE', 'DELIVER', 'INSPECT', 'EXPLORE', 'RENDEZVOUS', 'WAIT')
K1 = ('ACQUIRE', 'DELIVER', 'INSPECT', 'EXPLORE', 'RENDEZVOUS')
PAIRS = [(a, b) for a in K0 for b in K1]
GATE_S, GATE0 = 15., 15.          # (GATE0 15 s: ~14 % of t1 decisions deviate; 30 s: 0.1 %)
TRAIN = [('layouts/train_w1set_6to9.json', [float('inf')], 1.), ('layouts/train_w2set_9to12.json', [1., 2., 3.], 2.),
         ('layouts/train_w3set_11to14.json', [1., 2., 3.], 2.)]
DEV = [('layouts/dev_w1set_6to9.json', [float('inf')]), ('layouts/dev_w2set_9to12.json', [1., 2., 3.]),
       ('layouts/dev_w3set_11to14.json', [1., 2., 3.])]
_H, _L = {}, {}


def head(spec):
    """The head (one per process) and its last layer's starting weights."""
    if spec not in _H:
        torch.set_num_threads(1);d = torch.load(spec, map_location='cpu')
        h = X.ExHead(cd=d.get('cd', X.CD));h.load_state_dict(d['explore']);h.eval()
        _H[spec] = (h, h.q[-1].weight.detach().clone()[0])
    return _H[spec]


def lays(f):
    if f not in _L:
        _L[f] = load_layouts(HERE / f)
    return _L[f]


def tasker(spec, theta):
    h, w0 = head(spec);s = float(w0.std())
    with torch.no_grad():
        h.q[-1].weight[0] = torch.as_tensor(theta[:len(w0)] * s, dtype=torch.float32)
    gates = {p: float(g) * GATE_S for p, g in zip(PAIRS, theta[len(w0):])}
    return X.Explorer(h, 'greedy', tie_s=0., feats=X.task_feats, once=True, gates=gates)


def mission(a):
    """One mission: theta None = B0x (B0's exploration and skill use), else the tuned tasker."""
    spec, theta, f, li, seed, radio, p3, tiers = a
    env = head_train.make_env(lays(f)[li], seed, radio, p3, tiers or 'nominal')
    tk = None if theta is None else tasker(spec, theta)
    pol = planned.Planned(T._comp(COMP), None, tk)
    t = head_train.play(env, pol)
    return t, env.success, (tk.n if tk is not None else [0, 0])


def start(spec):
    h, w0 = head(spec)
    return np.concatenate([(w0 / float(w0.std())).numpy(), np.full(len(PAIRS), -GATE0 / GATE_S)]).astype(np.float64)


def batch(rnd, m):
    out = []
    for _ in range(m):
        f, radios, _ = rnd.choices(TRAIN, weights=[t[2] for t in TRAIN])[0]
        out.append((f, rnd.randrange(len(lays(f))), rnd.randrange(10 ** 8), rnd.choice(radios), rnd.uniform(0., .5)))
    return out


def dev_jobs(spec, theta, n):
    return [(spec, theta, f, li, 1000 + s, r, None, ti) for f, radios in DEV for li in range(n) for s in (0, 1) for r in radios
            for ti in ('nominal', 'no3')]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True);ap.add_argument('--head', default='runs/TK1_s1/task.pt')
    ap.add_argument('--iters', type=int, default=75);ap.add_argument('--pairs', type=int, default=10);ap.add_argument('--missions', type=int, default=64)
    ap.add_argument('--sigma-w', type=float, default=.1);ap.add_argument('--sigma-g', type=float, default=.5);ap.add_argument('--lr', type=float, default=.05)
    ap.add_argument('--eval-every', type=int, default=10);ap.add_argument('--dev-n', type=int, default=24)
    ap.add_argument('--procs', type=int, default=14);ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    out = HERE / 'runs' / a.run;out.mkdir(parents=True, exist_ok=True);log = open(out / 'log.jsonl', 'a')
    (out / 'args.json').write_text(json.dumps(vars(a)))
    rnd = random.Random(a.seed);rng = np.random.default_rng(a.seed)
    theta = start(a.head);d = len(theta);nw = d - len(PAIRS)
    sig = np.concatenate([np.full(nw, a.sigma_w), np.full(len(PAIRS), a.sigma_g)])
    m1, m2 = np.zeros(d), np.zeros(d);b1, b2 = .9, .999
    with Pool(a.procs) as pool:
        ref_f = out / 'dev_B0x.json'
        if ref_f.exists():
            ref = json.loads(ref_f.read_text())
        else:
            ref = [r[0] for r in pool.map(mission, dev_jobs(a.head, None, a.dev_n), chunksize=4)];ref_f.write_text(json.dumps(ref))

        def dev(it):
            R = pool.map(mission, dev_jobs(a.head, theta.copy(), a.dev_n), chunksize=4)
            t = np.array([r[0] for r in R]);diff = t - np.array(ref);n_ = np.array([r[2] for r in R]).sum(0)
            row = dict(it=it, dev_t=float(t.mean()), dev_vs_B0x_s=float(diff.mean()), dev_vs_B0x_pct=float(100 * (t.mean() / np.mean(ref) - 1)),
                       dev_ok=int(sum(r[1] for r in R)), dev_n=len(R), dev_deviate=float(n_[1] / max(1, n_[0])))
            log.write(json.dumps(row) + '\n');log.flush();print(json.dumps(row), flush=True)
            np.save(out / f'theta_{it}.npy', theta)
        for it in range(a.iters + 1):
            if it % a.eval_every == 0 or it == a.iters:
                dev(it)
            if it == a.iters:
                break
            t0 = time.time();B = batch(rnd, a.missions);eps = rng.standard_normal((a.pairs, d))
            pols = [None, theta.copy()] + [theta + s_ * sig * e for e in eps for s_ in (1., -1.)]
            jobs = [(a.head, p, f, li, seed, radio, p3, None) for p in pols for (f, li, seed, radio, p3) in B]
            R = pool.map(mission, jobs, chunksize=2)
            T_ = np.array([r[0] for r in R]).reshape(len(pols), len(B));F = -T_.mean(1)        # fitness: minus mean time
            fp = F[2:]                                                                           # the perturbed, in pairs
            rk = np.empty(len(fp));rk[np.argsort(fp)] = np.arange(len(fp));u = rk / (len(fp) - 1) - .5
            g = ((u[0::2] - u[1::2])[:, None] * eps).sum(0) / (a.pairs * sig)                    # (ascent direction)
            m1 = b1 * m1 + (1 - b1) * g;m2 = b2 * m2 + (1 - b2) * g * g
            theta = theta + a.lr * (m1 / (1 - b1 ** (it + 1))) / (np.sqrt(m2 / (1 - b2 ** (it + 1))) + 1e-8)
            nd = np.array([r[2] for r in R[len(B):2 * len(B)]]).sum(0)
            row = dict(it=it, B0=float(T_[0].mean()), centre=float(T_[1].mean()), centre_vs_B0=float((T_[1] - T_[0]).mean()),
                       perturbed=float(T_[2:].mean()), ok_centre=int(sum(r[1] for r in R[len(B):2 * len(B)])), deviate=float(nd[1] / max(1, nd[0])),
                       gates_mean_s=float(theta[nw:].mean() * GATE_S), sim_s=round(time.time() - t0, 1))
            log.write(json.dumps(row) + '\n');log.flush();print(json.dumps(row), flush=True)


if __name__ == '__main__':
    main()

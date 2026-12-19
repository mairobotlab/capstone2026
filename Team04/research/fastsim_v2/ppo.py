"""Baseline learner on the fast simulator (borrowed foundation, no novelty claimed): IR2-style candidate-attention
actor over each unit's own knowledge (peers' last-known poses and ages, information surplus), Mac-IAICC-style
privileged per-agent critic, PPO with GAE over each agent's own decision sequence (lambda = exp(-dt/tau), gamma 1),
task reward -dt/H (-1 more at the horizon) plus the chain potential (Phi_T = 0). No imitation.

Every unit root decides (shared actor, its unit type an input). Rollouts on CPU worker processes, updates on the GPU.
Usage: ppo.py --run <name> [--updates 300] [--episodes 64] [--train layouts.json] [--radio 1.0]
"""
import argparse
import collections
import json
import math
import random
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

import compose
import features as F
from policy import TeamPolicy
from sim import Env, System, load_layouts, HERE

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())
TIERS = dict(nominal=None, no3=lambda i, b, rng: min(b['tier'], 2), all3=lambda i, b, rng: 3)   # as n0.py


def mlp(i, h, o, n=2):
    layers = [];d = i
    for _ in range(n):
        layers += [nn.Linear(d, h), nn.ReLU()];d = h
    return nn.Sequential(*layers, nn.Linear(d, o))


class Actor(nn.Module):
    """Scores each candidate from its vector and the unit's own vector, with an attention context over candidates."""
    def __init__(self, h=128, cf=None):
        super().__init__()
        self.enc = mlp((cf or F.CF) + F.OWN, h, h, 1);self.att = nn.Linear(h, 1);self.head = mlp(2 * h, h, 1, 1)

    def forward(self, g, X, m):
        h = torch.relu(self.enc(torch.cat([X, g[:, None, :].expand(-1, X.shape[1], -1)], -1)))
        w = self.att(h).squeeze(-1).masked_fill(~m, -1e9).softmax(-1)
        ctx = (w[..., None] * h).sum(1, keepdim=True).expand_as(h)
        return self.head(torch.cat([h, ctx], -1)).squeeze(-1).masked_fill(~m, -1e9)


class Critic(nn.Module):
    def __init__(self, h=256):
        super().__init__()
        self.v = mlp(F.CRIT, h, 1, 2)

    def forward(self, c):
        return self.v(c).squeeze(-1)


# ---------------------------------------------------------------- rollouts (worker processes)
_TP = None


def _policy(ckpt):
    """The worker's team policy, reloaded from the snapshot (built once)."""
    global _TP
    if _TP is None or (_TP.head is None) != (not ckpt.get('struct')):
        _TP = TeamPolicy(ckpt)
    else:
        _TP.load(ckpt)
    return _TP


def _branch(env, tp, uid, kept, lg, k, seed):
    """(Legacy, flat actor.) Counterfactual values of a structural decision: every FORM candidate and the best other
    option, each played to the end by the current (sampling) policy from copies of this state, paired over k seeds."""
    import copy
    alts = [j for j, c in enumerate(kept) if c['kind'] == 'FORM']
    other = [j for j, c in enumerate(kept) if c['kind'] != 'FORM']
    if other:
        alts.append(max(other, key=lambda j: lg[j]))
    for gr in env.grid._graphs.values():              # (caches: cheaper copies)
        gr['cache'] = {}
    Q = []
    for j in alts:
        q = 0.
        for s in range(k):
            e = copy.deepcopy(env);e.rng = np.random.default_rng(seed * 31 + s);e.act(uid, kept[j])
            q += tp.play(e, np.random.default_rng(seed * 37 + s)) / k
        Q.append(q)
    return alts, Q


BRANCH_CLIP = 900.                                                 # --branch-clip
BRANCH_CRN = False                                                 # --branch-crn: branch rollouts with common random numbers


def _branch_s(env, tp, uid, opts, k, seed, mode='sample'):
    """Seconds saved by each structural option against staying (index 0): from copies of this state, each option is
    taken (staying = the task actor decides now) and the mission played to its end by the current sampling policy,
    paired over k seeds (the same simulator and policy random streams for every option)."""
    import copy
    for gr in env.grid._graphs.values():
        gr['cache'] = {}
    T = np.zeros(len(opts));keep = tp.last                     # (each rollout starts from this state's watchdog)
    for j, c in enumerate(opts):
        for s in range(k):
            e = copy.deepcopy(env);e.rng = np.random.default_rng(seed * 31 + s);r = np.random.default_rng(seed * 37 + s)
            if BRANCH_CRN:                                    # (the same events draw alike in every option's rollout)
                e.crn = seed * 31 + s;e.crn_n = {}
            tp.last = dict(keep);e.act(uid, c if c is not None else tp.choose_task(e, uid, e.candidates(uid), mode, r))
            tp.play(e, r, mode);T[j] += (e.t if e.success else e.H + 600.) / k   # (a timeout counts as the horizon + 10 min)
    tp.last = keep
    return np.clip(T[0] - T, -BRANCH_CLIP, BRANCH_CLIP)                        # seconds saved, saturated (a timeout tail must not own the mean)


def episode(a):
    """One episode; returns its decisions and its end (mode 'train'), or its end only ('greedy': argmax, 'sample':
    sampled with the episode's own seed, so evaluations are paired and repeatable). a[12] (train): branch spec
    (k seeds) or None: then each set's first decision with a FORM candidate, and one more at a random time, are
    branched (`_branch`) and recorded in D['vine'] as (decision index, candidate indices, values)."""
    ckpt, lay, seed, mode, radio, horizon, tiers = a[:7];start = a[7] if len(a) > 7 else None;reconfig = a[8] if len(a) > 8 else 'primitive'
    plans = a[9] if len(a) > 9 else False
    p3 = a[10] if len(a) > 10 else None;commit = a[11] if len(a) > 11 else None;vine = a[12] if len(a) > 12 else None
    greedy = mode == 'greedy';record = mode == 'train'
    tp = _policy(ckpt);rng = np.random.default_rng(seed + 17);tp.last = {}
    over = TIERS[tiers] if p3 is None else (lambda i, b, r: 3 if r.random() < p3 else (1 if r.random() < .5 else 2))
    env = Env(System(SPEC), lay, seed=seed, horizon=horizon, comm_range=radio, tier_override=over, start=start, reconfig=reconfig,
              share_plans=plans, commit=commit)
    D = dict(uid=[], t=[], g=[], X=[], m=[], a=[], logp=[], c=[], cum=[], phi=[], phic=[], kind=[]);cum = 0.;n = 0
    if not record and tp.head is not None:          # evaluation: exactly the deployed policy (TeamPolicy.choose: the head
        while not env.done and n < 6000:            # with the checkpoint's switching margin, the actor with its watchdog)
            for uid in env.decision_units():
                env.act(uid, tp.choose(env, uid, env.candidates(uid), mode, rng));n += 1
            cum += env.advance()
        return dict(t=env.t, cum=cum, success=env.success, delivered=env.stats['delivers'], layout=lay['seed'], seed=seed, decisions=n,
                    radio=radio, p3=p3, start=start, commit=commit, s0={})
    V_, firsts, t_extra = [], set(), float(rng.uniform(60., 1500.))
    SR, SDec, sbudget = [], [], 8                 # structural head: branch records, its decisions (for the log), branches left
    S0 = {}                                       # per set: (state, options, names, choice) at its first decision (free starts)
    lastsig = {}                                  # per set: the carriability pattern at its last branched decision
    while not env.done and n < 6000:
        for uid in env.decision_units():
            cs = env.candidates(uid)
            opts = compose.options(cs, env, uid, tp.remote) if tp.head is not None else []
            if opts:                                  # the structural head decides first
                q = tp.struct(env, uid, opts)
                if compose.must_form(env, uid, opts):         # (liveness: as TeamPolicy.choose)
                    q = q.copy();q[0] = -np.inf
                j = compose.pick(q, 'greedy' if greedy else 'sample', rng, tp.temp, tp.eps, stay_prior=tp.prior)
                fam = uid.split(':')[0];first = fam not in firsts;firsts.add(fam)
                if record:
                    SDec.append((env.t == 0., compose.name(opts[j])))
                    if env.t == 0. and fam not in S0:                   # the set's start state and what it chose there
                        S_, C_ = compose.features(env, uid, opts, tp.set_feat);S0[fam] = (S_, C_, [compose.name(o) for o in opts], compose.name(opts[j]))
                    if vine and sbudget > 0:                  # branched where the group's carriability pattern changes (its
                        S_, C_ = compose.features(env, uid, opts, tp.set_feat)    # composition, which tiers it can / cannot carry of the
                        sig = (tuple(np.round(S_[2:5] * 3).astype(int)), tuple(S_[5:11] > 0))   # known floor boxes): the start,
                    if vine and sbudget > 0 and (first or sig != lastsig.get(fam)):            # a first tier-3 box, the last
                        lastsig[fam] = sig;sbudget -= 1                                        # carriable box gone, a merge...
                        SR.append((S_, C_, _branch_s(env, tp, uid, opts, vine['k'], seed + n, vine.get('mode', 'sample')), env.t == 0., [compose.name(o) for o in opts]))
                if j:
                    env.act(uid, opts[j]);n += 1;continue
            kept, X, m, g, lg = tp.task(env, uid, cs)
            p = np.exp(lg - lg.max());p /= p.sum()
            j = int(np.argmax(p)) if greedy else int(rng.choice(len(p), p=p))
            if record and vine and tp.head is None and any(c['kind'] == 'FORM' for c in kept):      # (legacy flat branching)
                fam = uid.split(':')[0];first = fam not in firsts;extra = t_extra is not None and env.t >= t_extra
                if first or extra:
                    firsts.add(fam);t_extra = None if extra else t_extra
                    alts, Q = _branch(env, tp, uid, kept, lg, vine['k'], seed + len(D['a']))
                    V_.append((len(D['a']), alts, Q, first, [kept[i]['kind'] for i in alts]))
            if record:
                D['uid'].append(uid);D['t'].append(env.t);D['g'].append(g);D['X'].append(X);D['m'].append(m);D['a'].append(j)
                D['logp'].append(float(np.log(p[j] + 1e-12)));D['c'].append(F.critic(env, uid));D['cum'].append(cum)
                ph_i, ph_c = _phi(env);D['phi'].append(ph_i);D['phic'].append(ph_c)
                D['kind'].append(kept[j]['kind'])
            env.act(uid, kept[j]);n += 1
        cum += env.advance()
    end = dict(t=env.t, cum=cum, success=env.success, delivered=env.stats['delivers'], layout=lay['seed'], seed=seed, decisions=n,
               radio=radio, p3=p3, start=start, commit=commit, s0={f: (v[2], v[3]) for f, v in S0.items()})
    if not record:
        return end
    out = {k: (np.array(v) if k not in ('uid', 'kind') else v) for k, v in D.items()};out['vine'] = V_;out['srec'] = SR;out['sdec'] = SDec;out['s0'] = S0
    return out, end


STRUCT = ('FORM', 'COUPLE', 'DECOUPLE', 'ACCEPT', 'REJECT')     # structural (team-composition) decisions
SHAPE = {'mode': 'chain', 'w': None}                              # potential: the chain (info / carry parts) or the VOI estimate (voi.py fit)


def _phi(env):
    """The shaping potential's two parts at this state: (info, carry) for the chain, (-T_est / H, 0) for VOI."""
    if SHAPE['mode'] == 'voi':
        import voi
        return -voi.estimate(env, SHAPE['w']) / env.H if not env.done else 0., 0.
    return env.potential(None, 'info'), env.potential(None, 'carry')


# ---------------------------------------------------------------- advantages
def gae(D, end, V, tau, beta=1., beta_c=None):
    """Per agent (uid) sequences: R_k = d(cum) + d(Phi) to its next decision (to the end for its last), lambda_k =
    exp(-dt_k / tau), gamma 1, V of the next decision (0 at the end). beta weighs the information part of the potential
    (reachable without carrying: gates.py g4b), beta_c the carrying part (aboard, tower, delivered; default beta)."""
    beta_c = beta if beta_c is None else beta_c
    phi = lambda i: beta * D['phi'][i] + beta_c * D['phic'][i]
    n = len(D['a']);A = np.zeros(n, np.float32);R = np.zeros(n, np.float32)
    seqs = {}
    for i, u in enumerate(D['uid']):
        seqs.setdefault(u, []).append(i)
    for idx in seqs.values():
        adv = 0.
        for k in range(len(idx) - 1, -1, -1):
            i = idx[k]
            if k == len(idx) - 1:
                r = (end['cum'] - D['cum'][i]) + (0. - phi(i));vn = 0.;lam = 0.
            else:
                j = idx[k + 1];r = (D['cum'][j] - D['cum'][i]) + (phi(j) - phi(i));vn = V[j]
                lam = math.exp(-(D['t'][j] - D['t'][i]) / tau)
            delta = r + vn - V[i];adv = delta + lam * adv if k < len(idx) - 1 else delta
            A[i] = adv;R[i] = adv + V[i]
    return A, R


def parts(D, end, V, beta, beta_c):
    """Diagnosis: each decision's one-step TD error split by source: time cost, information-potential change,
    carrying-potential change, the drop of the potential to 0 at the agent's last decision, the critic's change
    V(next) - V(this); and whether the episode succeeded."""
    n = len(D['a']);out = {k: np.zeros(n) for k in ('time', 'info', 'carry', 'drop', 'dV', 'last', 'err')};out['ok'] = np.full(n, float(end['success']))
    out['err'] = (end['cum'] - D['cum']) - (beta * D['phi'] + beta_c * D['phic']) - V   # exact shaped return-to-go - critic
    seqs = {}
    for i, u in enumerate(D['uid']):
        seqs.setdefault(u, []).append(i)
    for idx in seqs.values():
        for k, i in enumerate(idx):
            if k == len(idx) - 1:
                out['last'][i] = 1.
                out['time'][i] = end['cum'] - D['cum'][i];out['drop'][i] = -(beta * D['phi'][i] + beta_c * D['phic'][i]);out['dV'][i] = -V[i]
            else:
                j = idx[k + 1];out['time'][i] = D['cum'][j] - D['cum'][i];out['dV'][i] = V[j] - V[i]
                out['info'][i] = beta * (D['phi'][j] - D['phi'][i]);out['carry'][i] = beta_c * (D['phic'][j] - D['phic'][i])
    return out


# ---------------------------------------------------------------- evaluation
ARMS = 'four'                                                      # start arms: 'free2' (free 1/2, HA+C 1/4, H+C+A 1/4) or 'four' (+ docked locked 1/4)


FAMS = ('M1', 'M2')                                                # the sets of the training layouts (main: from the layout file)
RADIOS = (1., 2., 3.)                                              # --radios: the radio ranges a scenario draws from


def scenario(rnd, kind):
    """A training episode's regime. mixA (user 10-23, option a): radio 1/2/3 m, tier-3 share U(0, .5); each set starts
    docked and free (1/2), or committed to H-A + C for 300 s (1/4) or to H + C + A for 240 s (1/4)."""
    if kind != 'mixA':
        raise ValueError(kind)
    starts, commit = {}, {}
    for f in FAMS:
        r = rnd.random()                                  # free 1/4, docked and locked 1/4 (the randomized 'stay' arm), HA+C 1/4, H+C+A 1/4
        if ARMS == 'free2':
            starts[f], commit[f] = (None, 0.) if r < .5 else ('HA+C', 300.) if r < .75 else ('H+C+A', 240.)
        elif ARMS == 'splitheavy':                        # curriculum: split play first (HA+C 1/2, free 1/4, H+C+A 1/4)
            starts[f], commit[f] = ('HA+C', 300.) if r < .5 else (None, 0.) if r < .75 else ('H+C+A', 240.)
        else:
            starts[f], commit[f] = (None, 0.) if r < .25 else (None, 300.) if r < .5 else ('HA+C', 300.) if r < .75 else ('H+C+A', 240.)
    return rnd.choice(RADIOS), rnd.uniform(0., .5), starts, commit


def evaluate(pool, ckpt, lays, seeds, radio, horizon, mode='greedy', tiers='nominal', start=None, reconfig='primitive', plans=False):
    rows = pool.map(episode, [(ckpt, l, s, mode, radio, horizon, tiers, start, reconfig, plans) for l in lays for s in seeds])
    for (li, l), r in zip([(li, l) for li, l in enumerate(lays) for s in seeds], rows):
        r['li'] = li
    return rows


def paired(ours, ref):
    """Mean relative time change vs a reference (episodes both succeed), bootstrap 95% CI; success counts."""
    R = {(r['layout'], r['seed']): r for r in ref};d = []
    for r in ours:
        q = R.get((r['layout'], r['seed']))
        if q and q['success'] and r['success']:
            d.append(r['t'] / q['t'] - 1)
    if not d:
        return dict(n=0)
    rnd = random.Random(0);bs = sorted(np.mean(rnd.choices(d, k=len(d))) for _ in range(2000))
    return dict(n=len(d), mean=float(np.mean(d)), lo=float(bs[50]), hi=float(bs[1949]))


def rule_reference(radio, horizon, lays, seeds, pool, tiers='nominal', start=None, plans=False):
    out = {}
    for name in (('P2',) if start else ('P0', 'P1', 'P2')):     # (from a split start only P2's rules apply)
        out[name] = pool.map(_rule_job, [(name, l, s, radio, horizon, tiers, start, plans) for l in lays for s in seeds])
    return out


def _rule_job(a):
    from rules import Docked, SplitD3, SplitPursuit, run
    name, lay, seed, radio, horizon, tiers = a[:6];start = a[6] if len(a) > 6 else None;plans = a[7] if len(a) > 7 else False
    env = Env(System(SPEC), lay, seed=seed, horizon=horizon, comm_range=radio, tier_override=TIERS[tiers], start=start, share_plans=plans)
    r = run(env, dict(P0=Docked, P1=SplitPursuit, P2=SplitD3)[name]())
    return dict(t=env.t, success=env.success, layout=lay['seed'], seed=seed)


# ---------------------------------------------------------------- training
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True);ap.add_argument('--updates', type=int, default=300)
    ap.add_argument('--episodes', type=int, default=64);ap.add_argument('--train', default=str(HERE / 'layouts/train_b10_6to7.5.json'))
    ap.add_argument('--dev', default=str(HERE / 'layouts/dev_b10_6to7.5.json'));ap.add_argument('--radio', type=float, default=1.)
    ap.add_argument('--horizon', type=float, default=3600.);ap.add_argument('--tau', type=float, default=120.)
    ap.add_argument('--lr', type=float, default=3e-4);ap.add_argument('--clr', type=float, default=1e-3)
    ap.add_argument('--ent', type=float, default=.01);ap.add_argument('--epochs', type=int, default=4)
    ap.add_argument('--mb', type=int, default=4096);ap.add_argument('--clip', type=float, default=.2)
    ap.add_argument('--eval-every', type=int, default=50);ap.add_argument('--procs', type=int, default=14)
    ap.add_argument('--seed', type=int, default=0);ap.add_argument('--tiers', default='nominal', choices=TIERS)
    ap.add_argument('--start', default=None)                     # e.g. 'HA+C': every set starts split (diagnostic)
    ap.add_argument('--start-mix', default=None)                 # training starts, e.g. 'HCA:.4,H+C+A:.3,HA+C:.3' (eval: --start)
    ap.add_argument('--reconfig', default='primitive', choices=('primitive', 'form'))
    ap.add_argument('--plans', action='store_true')                  # contacts share intentions (destination, ETA)
    ap.add_argument('--scenario', default=None)                       # per-episode regime mix (e.g. mixA); overrides radio/tiers/starts
    ap.add_argument('--eval-radios', default=None)                    # extra in-loop evaluation radios, e.g. '3'
    ap.add_argument('--shape', type=float, default=.2)              # information-part weight (gates.py g4b: 1.0 fails)
    ap.add_argument('--shape-carry', type=float, default=1.)        # carrying-part weight (aboard, tower, delivered)
    ap.add_argument('--explore-cap', type=int, default=None)          # EXPLORE candidates kept (features.CAP; diagnosis)
    ap.add_argument('--vtarget', default='gae', choices=('gae', 'mc'))  # critic target: lambda-return (bootstraps itself) or exact return
    ap.add_argument('--vtau', type=float, default=None)               # critic's lambda-return horizon (s) if not the actor's tau
    ap.add_argument('--vine-eps', type=int, default=0)               # episodes per update whose structural decisions are branched
    ap.add_argument('--vine-k', type=int, default=2);ap.add_argument('--vine-w', type=float, default=1.)
    ap.add_argument('--vine-every', type=int, default=1)
    ap.add_argument('--ppo-exclude', default='none', choices=('none', 'struct'))   # 'struct': FORM/COUPLE/DECOUPLE/ACCEPT/REJECT not in the PPO loss
    ap.add_argument('--struct', action='store_true')                  # compose.py: a value head decides the team's composition (FORM) first
    ap.add_argument('--s-temp', type=float, default=30.);ap.add_argument('--s-eps', type=float, default=.1)   # Boltzmann temperature (s), floor
    ap.add_argument('--s-prior', type=float, default=30.)             # seconds added to staying while sampling (exploration shape only)
    ap.add_argument('--s-switch', type=float, default=10.)            # greedy: reconfigure only when it saves more than this (s)
    ap.add_argument('--start-arms', default='four', choices=('free2', 'four', 'splitheavy'))
    ap.add_argument('--curriculum', type=int, default=0)             # updates with 'splitheavy' start arms before --start-arms applies
    ap.add_argument('--s-start-w', type=float, default=1.)            # loss weight of start-state records in the head's regression
    ap.add_argument('--s-mc', action='store_true')                   # start-option value from the randomized locked starts of recent updates (per regime bucket)
    ap.add_argument('--s-mc-window', type=int, default=6)            # updates pooled for that comparison (fresh: the policy moves)
    ap.add_argument('--shape-mode', default='chain', choices=('chain', 'voi'))   # voi: potential = -estimated remaining time / H (results/voi_fit.json), use --shape 1 --shape-carry 0
    ap.add_argument('--set-feat', action='store_true')                # head state: supply / demand of the whole set (compose.state)
    ap.add_argument('--merge', action='store_true')                   # meet-to-merge options for the composition head (compose.merges)
    ap.add_argument('--radios', default='1,2,3')                     # radio ranges of the scenario ('inf': shared knowledge)
    ap.add_argument('--branch-crn', action='store_true')               # common random numbers in branch rollouts (sim._rand)
    ap.add_argument('--branch-clip', type=float, default=900.)       # branch target saturation (s)
    ap.add_argument('--branch-mode', default='greedy', choices=('greedy', 'sample'))   # branch rollouts: the deployment rule (greedy + watchdog + switch) or the exploratory sampler
    ap.add_argument('--s-buffer', type=int, default=40);ap.add_argument('--s-lr', type=float, default=3e-4);ap.add_argument('--s-epochs', type=int, default=4)
    ap.add_argument('--c1', default='on', choices=('on', 'zero'))      # requirement co-location features (zero: ablation, same widths)
    ap.add_argument('--vine-loss', default='reg', choices=('reg', 'ce', 'pg'));ap.add_argument('--vine-temp', type=float, default=60.)   # T in s
    ap.add_argument('--vine-success', type=float, default=.8)        # branch only once training success reaches this (before: all time out)
    a = ap.parse_args()
    if a.explore_cap:
        F.CAP['EXPLORE'] = a.explore_cap;F.K = sum(F.CAP.values())
    out = HERE / 'runs' / a.run;out.mkdir(parents=True, exist_ok=True)
    (out / 'args.json').write_text(json.dumps(vars(a), indent=1))
    torch.manual_seed(a.seed);rnd = random.Random(a.seed)
    dev = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    F.C1 = a.c1
    global ARMS, BRANCH_CLIP, BRANCH_CRN, FAMS, RADIOS;ARMS = a.start_arms;BRANCH_CLIP = a.branch_clip;BRANCH_CRN = a.branch_crn
    FAMS = tuple(sorted({m.split(':')[0] for m in load_layouts(a.train)[0]['robots']}))   # (every layout of a file: the same sets)
    RADIOS = tuple(float('inf') if r == 'inf' else float(r) for r in a.radios.split(','))
    if a.shape_mode == 'voi':
        import voi
        SHAPE['mode'] = 'voi';SHAPE['w'] = np.array([json.load(open(HERE / 'results/voi_fit.json'))['weights'][k] for k in voi.NAMES])
    actor, critic = Actor().to(dev), Critic().to(dev)
    head = compose.SHead(temp=a.s_temp) if a.struct else None;replay = compose.Replay(a.s_buffer);mc = []   # (the head trains on the CPU)
    oh = torch.optim.Adam(head.parameters(), lr=a.s_lr, weight_decay=1e-4) if head else None          # (no evidence -> the cost prior)
    oa, oc = torch.optim.Adam(actor.parameters(), lr=a.lr), torch.optim.Adam(critic.parameters(), lr=a.clr)

    def snap():
        return dict(actor={k: v.cpu() for k, v in actor.state_dict().items()}, struct={k: v.cpu() for k, v in head.state_dict().items()} if head else None,
                    s_temp=a.s_temp, s_eps=a.s_eps, s_prior=a.s_prior, s_switch=a.s_switch, c1=a.c1, merge=a.merge, set_feat=a.set_feat)
    ov = torch.optim.Adam(actor.parameters(), lr=a.lr)              # the branch step's own moments (its scale must not slow PPO's)
    train = load_layouts(a.train);devl = load_layouts(a.dev);log = open(out / 'log.jsonl', 'a')
    with Pool(a.procs) as pool:
        radios = [a.radio] + ([float(x) for x in a.eval_radios.split(',')] if a.eval_radios else [])
        refs = {r: rule_reference(r, a.horizon, devl, (1000, 1001), pool, a.tiers, a.start, a.plans) for r in radios};ref = refs[a.radio]
        (out / 'rules_dev.json').write_text(json.dumps({str(k): v for k, v in refs.items()}))
        last_ok = 0.
        for up in range(a.updates + 1):
            if up % a.eval_every == 0:
                for radio in radios:
                    for mode in (('greedy', 'sample') if radio == a.radio else ('greedy',)):
                        ev = evaluate(pool, snap(), devl, (1000, 1001), radio, a.horizon, mode, a.tiers, a.start, a.reconfig, a.plans)
                        rep = dict(update=up, eval=mode, radio=radio, success=sum(r['success'] for r in ev), n=len(ev),
                                   mean_t=float(np.mean([r['t'] for r in ev])), **{f'vs_{k}': paired(ev, v) for k, v in refs[radio].items()})
                        log.write(json.dumps(rep) + '\n');log.flush();print('EVAL', json.dumps(rep), flush=True)
                torch.save(dict(snap(), critic=critic.state_dict(), update=up), out / f'ckpt_{up}.pt')
            if up == a.updates:
                torch.save(dict(snap(), critic=critic.state_dict(), update=up), out / f'ckpt_{up}.pt');break
            t0 = time.time();state = snap()
            ARMS = 'splitheavy' if up < a.curriculum else a.start_arms
            mix = [(None if k == 'HCA' else k, float(v)) for k, v in (x.split(':') for x in a.start_mix.split(','))] if a.start_mix else [(a.start, 1.)]
            jobs = []
            for e_ in range(a.episodes):
                vine = dict(k=a.vine_k, mode=a.branch_mode) if e_ < a.vine_eps and last_ok >= a.vine_success and up % a.vine_every == 0 else None
                if a.scenario:
                    radio, p3, starts, commit = scenario(rnd, a.scenario)
                    jobs.append((state, rnd.choice(train), rnd.randrange(10 ** 8), 'train', radio, a.horizon, a.tiers, starts, a.reconfig,
                                 a.plans, p3, commit, vine))
                else:
                    jobs.append((state, rnd.choice(train), rnd.randrange(10 ** 8), 'train', a.radio, a.horizon, a.tiers,
                                 rnd.choices([m for m, _ in mix], weights=[w for _, w in mix])[0], a.reconfig, a.plans, None, None, vine))
            eps = pool.map(episode, jobs);t1 = time.time()
            C = torch.from_numpy(np.concatenate([D['c'] for D, _ in eps])).to(dev)
            with torch.no_grad():
                V = critic(C).cpu().numpy()
            As, Rs, k0 = [], [], 0
            for D, end in eps:
                n = len(D['a']);A, R = gae(D, end, V[k0:k0 + n], a.tau, a.shape, a.shape_carry);As.append(A);k0 += n
                if a.vtarget == 'mc':                     # the exact shaped return-to-go (the potential telescopes to 0 at the end)
                    R = ((end['cum'] - D['cum']) - (a.shape * D['phi'] + a.shape_carry * D['phic'])).astype(np.float32)
                elif a.vtau:                              # a longer lambda for the critic's target only
                    R = gae(D, end, V[k0 - n:k0], a.vtau, a.shape, a.shape_carry)[1]
                Rs.append(R)
            A = torch.from_numpy(np.concatenate(As)).to(dev);R = torch.from_numpy(np.concatenate(Rs)).to(dev)
            G = torch.from_numpy(np.concatenate([D['g'] for D, _ in eps])).to(dev)
            X = torch.from_numpy(np.concatenate([D['X'] for D, _ in eps])).to(dev)
            M = torch.from_numpy(np.concatenate([D['m'] for D, _ in eps])).to(dev)
            act = torch.from_numpy(np.concatenate([D['a'] for D, _ in eps])).long().to(dev)
            old = torch.from_numpy(np.concatenate([D['logp'] for D, _ in eps])).float().to(dev)
            An = (A - A.mean()) / (A.std() + 1e-8);N = len(A);stats = []
            W = torch.from_numpy(np.array([0. if (a.ppo_exclude == 'struct' and k in STRUCT) else 1. for D, _ in eps for k in D['kind']],
                                          np.float32)).to(dev)     # decisions the PPO loss trains (structural ones may be left to the branches)
            VR, k0 = [], 0                                # branched structural decisions: (batch index, candidates, value gaps)
            for D, _ in eps:
                for i, alts, Q, first, kinds_ in D['vine']:
                    q = np.array(Q);VR.append((k0 + i, torch.tensor(alts, device=dev), torch.tensor(q / (float(A.std()) + 1e-8), device=dev).float(), first, q, kinds_))
                k0 += len(D['a'])
            for _ in range(a.epochs):
                perm = torch.randperm(N, device=dev)
                for s in range(0, N, a.mb):
                    b = perm[s:s + a.mb]
                    dist = torch.distributions.Categorical(logits=actor(G[b], X[b], M[b]))
                    lp = dist.log_prob(act[b]);ratio = torch.exp(lp - old[b])
                    pl = -(torch.min(ratio * An[b], ratio.clamp(1 - a.clip, 1 + a.clip) * An[b]) * W[b]).sum() / W[b].sum().clamp(min=1.)
                    ent = dist.entropy().mean();oa.zero_grad();(pl - a.ent * ent).backward()
                    nn.utils.clip_grad_norm_(actor.parameters(), .5);oa.step()
                    vl = ((critic(C[b]) - R[b]) ** 2).mean();oc.zero_grad();vl.backward()
                    nn.utils.clip_grad_norm_(critic.parameters(), .5);oc.step()
                    stats.append((pl.item(), vl.item(), ent.item(), ((ratio - 1) - (lp - old[b])).mean().item()))
                if VR:                                    # all-action gradient on the branched decisions, within the branched set J:
                    vi = torch.tensor([r[0] for r in VR], device=dev);lg_ = actor(G[vi], X[vi], M[vi])   # pi(a|J) (Q(a) - E_pi(.|J) Q);
                    pj = [torch.softmax(lg_[n_, r[1]], -1) for n_, r in enumerate(VR)]                  # options outside J get no push
                    if a.vine_loss == 'reg':                  # logits within J regressed on Q / T (centred): the expected target
                        lv = torch.stack([(((lg_[n_, r[1]] - lg_[n_, r[1]].mean()) - torch.tensor((r[4] - r[4].mean()) * a.horizon / a.vine_temp,
                                           device=dev).float()) ** 2).sum() for n_, r in enumerate(VR)]).mean()   # is the true Q / T
                    elif a.vine_loss == 'pg':
                        lv = -torch.stack([(p_ * (r[2] - (p_.detach() * r[2]).sum())).sum() for p_, r in zip(pj, VR)]).mean()
                    else:                                 # policy-improvement target softmax(Q / T) within J: cross-entropy, whose
                        lv = torch.stack([-(torch.softmax(torch.tensor(r[4] * a.horizon / a.vine_temp, device=dev).float(), -1)   # gradient
                                            * torch.log(p_ + 1e-8)).sum() for p_, r in zip(pj, VR)]).mean()                         # does not vanish as pi -> 0
                    ov.zero_grad();(a.vine_w * lv).backward();nn.utils.clip_grad_norm_(actor.parameters(), .5);ov.step()
            ends = [e for _, e in eps];kinds = {};advk = {}
            allk = [k for D, _ in eps for k in D['kind']];An_ = An.cpu().numpy()
            for k, v in zip(allk, An_):
                kinds[k] = kinds.get(k, 0) + 1;advk.setdefault(k, []).append(float(v))
            ev_ = 1 - float(((R - torch.from_numpy(V).to(dev)) ** 2).mean() / (R.var() + 1e-8))
            P, k0 = {}, 0                                 # the advantage's sources per kind, success / timeout episodes
            for D, end in eps:
                n = len(D['a']);[P.setdefault(key, []).append(v) for key, v in parts(D, end, V[k0:k0 + n], a.shape, a.shape_carry).items()];k0 += n
            P = {key: np.concatenate(v) for key, v in P.items()};P['A'] = A.cpu().numpy();kk = np.array(allk);src = {}
            for k in sorted(set(allk)):
                for s, tag in ((1., 'ok'), (0., 'to')):
                    sel = (kk == k) & (P['ok'] == s)
                    if sel.any():
                        src[f'{k}|{tag}'] = dict(n=int(sel.sum()), **{key: round(float(P[key][sel].mean()), 4) for key in ('time', 'info', 'carry', 'drop', 'dV', 'A', 'last', 'err')},
                                                   A_notlast=round(float(P['A'][sel & (P['last'] == 0)].mean()), 4) if (sel & (P['last'] == 0)).any() else None)
            src['A_std'] = round(float(A.std()), 4)
            G = P['err'] + V                              # exact shaped return-to-go: the critic's real quality (ev is vs its own target)
            src['ev_true'] = round(1 - float(P['err'].var() / (G.var() + 1e-8)), 4);src['err_mean'] = round(float(P['err'].mean()), 4)
            if VR:                                        # what the branches said: is a FORM best, and its gain over staying (s)
                gap = [((r[4][[q_ for q_, kd in enumerate(r[5]) if kd == 'FORM']].max() - r[4][-1]) * a.horizon, r[3]) for r in VR
                       if r[5][-1] != 'FORM' and 'FORM' in r[5]]
                src['vine'] = dict(n=len(VR), first=sum(r[3] for r in VR), form_best=round(float(np.mean([g_ > 0 for g_, _ in gap] or [0.])), 3),
                                   timeouts=int(sum((r[4] < -1.).sum() for r in VR)), med_s_first=round(float(np.median([g_ for g_, f_ in gap if f_] or [0.])), 1),
                                   gain_s_first=round(float(np.mean([g_ for g_, f_ in gap if f_] or [0.])), 1),
                                   gain_s_other=round(float(np.mean([g_ for g_, f_ in gap if not f_] or [0.])), 1))
            rep = dict(src=src,update=up, success=sum(e['success'] for e in ends) / len(ends), mean_t=float(np.mean([e['t'] for e in ends])),
                       ret=float(np.mean([e['cum'] for e in ends])), decisions=N, pl=float(np.mean([s[0] for s in stats])),
                       vl=float(np.mean([s[1] for s in stats])), ent=float(np.mean([s[2] for s in stats])),
                       kl=float(np.mean([s[3] for s in stats])), ev=ev_, kinds={k: round(v / N, 3) for k, v in sorted(kinds.items())},
                       adv={k: round(float(np.mean(v)), 3) for k, v in sorted(advk.items())},
                       sim_s=round(t1 - t0, 1), learn_s=round(time.time() - t1, 1))
            if head is not None:                          # the structural head: its decisions this update, its replay, its fit
                recs = [r for D, _ in eps for r in D['srec']]
                if a.s_mc:                                # the start option's value from a randomized experiment inside training:
                    for D, end in eps:                    # sets locked docked vs locked HA+C / H+C+A (mixA), recent updates only
                        T_ = end['t'] if end['success'] else a.horizon + 600.;b_ = (end['radio'], round((end['p3'] or 0.) * 4) / 4)
                        for fam in FAMS:
                            st_ = (end['start'] or {}).get(fam);lock = (end.get('commit') or {}).get(fam, 0.)
                            if lock <= 0.:                # a free start that stayed is a 'stay' arm: at t = 0 the head sees the radio
                                if (D['s0'].get(fam) or (None,) * 4)[3] != 'stay':   # (binned) but not the tier mix, so the choice is
                                    continue              # random with respect to it; a free start that split is not an arm
                                st_ = None
                            mc.append((up, b_, 'C+HA' if st_ == 'HA+C' else (st_ or 'stay'), T_))
                    mc[:] = [m_ for m_ in mc if m_[0] > up - a.s_mc_window]
                    agg = collections.defaultdict(list)
                    for _, b_, comp, T_ in mc:
                        agg[(b_, comp)].append(T_)
                    n_mc = 0
                    for D, end in eps:
                        b_ = (end['radio'], round((end['p3'] or 0.) * 4) / 4)
                        for fam, (S_, C_, names, _) in D['s0'].items():
                            if len(agg.get((b_, 'stay'), [])) >= 8 and all(len(agg.get((b_, nm), [])) >= 8 for nm in names if nm != 'stay'):
                                base = float(np.mean(agg[(b_, 'stay')]))
                                gaps = np.array([0. if nm == 'stay' else np.clip(base - float(np.mean(agg[(b_, nm)])), -600., 600.) for nm in names])
                                recs.append((S_, C_, gaps, True, names));n_mc += 1
                replay.add(up, recs);sloss = compose.train(head, oh, replay, a.s_temp, a.s_epochs, start_w=a.s_start_w)
                fit = []                                  # how the head fits its own start targets (diagnosis): predicted vs target gap, s
                with torch.no_grad():
                    for S_, C_, g_, st_, names in recs:
                        if st_ and 'C+HA' in names:
                            q_ = head(torch.from_numpy(S_)[None], torch.from_numpy(C_)[None])[0].numpy();j_ = names.index('C+HA')
                            fit.append(((q_[j_] - q_[0]) * a.s_temp, g_[j_]))
                sdec = [d for D, _ in eps for d in D['sdec']];starts = [d for d in sdec if d[0]]
                gaps = {}
                for S_, C_, g_, st_, names in recs:
                    if st_:
                        for nm, gg in zip(names, g_):
                            gaps.setdefault(nm, []).append(float(gg))
                if a.s_mc:
                    gaps_mc = {f'{b_[0]:.0f}m/p3={b_[1]:.2f}': round(float(np.mean(agg[(b_, 'stay')]) - np.mean(agg[(b_, 'C+HA')])), 0)
                               for b_ in sorted({k_[0] for k_ in agg}) if len(agg.get((b_, 'stay'), [])) >= 8 and len(agg.get((b_, 'C+HA'), [])) >= 8}
                rep['S'] = dict(n=len(sdec), form_share=round(float(np.mean([d[1] != 'stay' for d in sdec])), 3) if sdec else None,
                                mc=dict(records=n_mc, pool=len(mc), split_gain_s=gaps_mc) if a.s_mc else None,
                                start_hist={k_: round(v_ / len(starts), 2) for k_, v_ in sorted(collections.Counter(d[1] for d in starts).items())} if starts else {},
                                branched=len(recs), replay=len(replay), loss=round(sloss, 4) if sloss is not None else None,
                                start_fit=dict(pred_s=round(float(np.mean([f_[0] for f_ in fit])), 1), target_s=round(float(np.mean([f_[1] for f_ in fit])), 1), n=len(fit)) if fit else None,
                                start_gap_s={k_: round(float(np.mean(v_)), 1) for k_, v_ in sorted(gaps.items())})
            log.write(json.dumps(rep) + '\n');log.flush();last_ok = rep['success']
            if up % 5 == 0:
                print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in rep.items()}), flush=True)


if __name__ == '__main__':
    main()

"""Option C training: the composition head alone, over B0's task layer (planned.Planned), at B0's events.

Each update: episodes on training layouts (one set or more; radio from --radios; tier-3 share U(0, .5) as mixA) with
the head sampling (Boltzmann, stay prior, eps floor); at each event of a set the options (stay, switch) are each played
to the end from copies of the state (paired, common random numbers, k rollouts, the head greedy after), and the head
regresses q(switch) - q(stay) on the seconds saved (clipped). Evaluation: the greedy head on dev layouts against P0
(always docked) and D3 (B0's d3 rule), paired. Usage: head_train.py --run NAME --train L.json --dev D.json [...]

Several team sizes in one model (10-31): --train and --dev take several layout files, each FILE[@radios[@weight]]
(e.g. train_mj5.json@inf train_b10r1_6to7.5.json@1,2,3@2; without @ the --radios, weight 1); an episode draws its file
in proportion to the weights, then a layout and a radio of that file; evaluation reports each dev file. The rules are evaluated once (their runs are the
same at every evaluation: fixed seeds), the head at every evaluation."""
import argparse
import copy
import gc
import hashlib
import json
import os
import random
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import torch

import compose
import planned
from ppo import TIERS
from sim import Env, System, load_layouts, HERE

SPEC = json.loads((HERE / 'systems/mascot.json').read_text())
ARMS = ('learned', 'P0', 'D3', 'B0')        # evaluated each eval_every: the head, docked, B0's d3 rule, B0's own chooser
_HEAD = _SIG = None


def _head(state):
    """One head per process, reloaded with `state` (one head, or an ensemble: compose.load_head)."""
    global _HEAD, _SIG
    sig = [(k, tuple(v.shape)) for k, v in state.items()]
    if _HEAD is None or _SIG != sig:
        torch.set_num_threads(1);_HEAD = compose.load_head(state);_SIG = sig
    else:
        _HEAD.load_state_dict(state);_HEAD.eval()
    return _HEAD


HORIZON = 4200.      # v2 time limit (user 11-23, V2_LOG_KO.md 6: base policy 99 % of dev missions; v1 3600)


def make_env(lay, seed, radio, p3=None, tiers='nominal', horizon=HORIZON):
    """FASTSIM_SENSE=b0: the simulator sensing as B0's stack does (b0sense.Env, systems/mascot_b0sense.json)."""
    over = TIERS[tiers] if p3 is None else (lambda i, b, r: 3 if r.random() < p3 else (1 if r.random() < .5 else 2))
    if os.environ.get('FASTSIM_SENSE') == 'b0':
        import b0sense
        return b0sense.Env(System(b0sense.B0SPEC), lay, seed=seed, horizon=horizon, comm_range=radio, tier_override=over, share_plans=True,
                           reconfig='primitive')
    return Env(System(SPEC), lay, seed=seed, horizon=horizon, comm_range=radio, tier_override=over, share_plans=True, reconfig='primitive')


STILL_WORK = ('look', 'acquire', 'release', 'couple', 'align', 'decouple', 'form')
MOVING = ('travel', 'approach', 'stage', 'back')


def state_of(u):
    """'move' | 'work' (still: look, acquire, release, couple) | 'still' (plan, wait, idle) for a unit this tick."""
    ph = u.phases[0]['kind'] if u.phases else '-'
    if ph in MOVING or (u.motion and ph not in STILL_WORK and ph not in ('plan', 'wait')):
        return 'move'
    if ph in STILL_WORK:
        return 'work'
    return 'still'


def tick_acc(env, acc):
    """Count each module's state_of seconds at every simulator tick (after the env's own tick hook). 11-03: the earlier
    count took the state at the start of an advance() -- right after a decision, the 4.5 s plan phase -- for the whole
    interval up to the next decision anywhere (a single unit: a whole option), so standing still was overcounted
    (P0 with one set: 100 % 'still')."""
    prev = env.tick_hook;dt = env.dt

    def hook(e):
        if prev:
            prev(e)
        for u in e.units.values():
            st = state_of(u)
            for m in u.members:
                acc.setdefault(m, {'move': 0., 'work': 0., 'still': 0.})[st] += dt
    env.tick_hook = hook
    return prev


SIM = [0.]       # simulated seconds played in this process: the training budget's unit (11-05)


def code_hash():
    """Every module of this directory a mission imports, B0's compose.py, the system descriptions."""
    import b0sense  # noqa: F401  (imported by make_env only at the first mission)
    fs = sorted({f for m in list(sys.modules.values()) for f in [Path(getattr(m, '__file__', None) or '/')]
                 if f.is_absolute() and f.parent == HERE and f.suffix == '.py'}) + [Path(planned._b0().__file__)]
    h = hashlib.sha1()
    for f in fs + sorted((HERE / 'systems').glob('*.json')):
        h.update(f.name.encode() + f.read_bytes())
    return h.hexdigest()[:12]


def settings():
    """The simulator's settings (environment) and the code: in every cache of runs and every checkpoint (11-05)."""
    return dict(sense=os.environ.get('FASTSIM_SENSE'), ring=os.environ.get('FASTSIM_RING_FIX', '1'),
                commit=os.environ.get('FASTSIM_COMMIT', '0'), seeds='world', code=code_hash())


def env_seed(lay, s):
    """The env seed of a world's repeat s (11-05): from the layout's seed and its number of sets, so the random draws
    (shading, heavy boxes, lidar tilt) differ between worlds and files; it was 1000 + s for every world (the same
    draws in all of them)."""
    return int(lay['seed']) * 100 + 10 * len({m.split(':')[0] for m in lay['robots']}) + s


def play(env, pol, k_max=20000, acc=None):
    """The mission to its end; a failure counts horizon + 600 s. acc ({}): each module's seconds by state_of, per tick."""
    gc.collect()      # (11-05: the env copies of earlier rollouts are reference cycles; uncollected they raised a pool
    #                  worker by ~40 MB a mission, to ~2 GB at 40 tasks. Results unchanged: checked bit for bit)
    k = 0;t0 = env.t
    prev = tick_acc(env, acc) if acc is not None else None
    while not env.done and k < k_max:
        for uid in env.decision_units():
            env.act(uid, pol.choose(env, uid, env.candidates(uid)));k += 1
        env.advance()
    if acc is not None:
        env.tick_hook = prev
    SIM[0] += env.t - t0
    return env.t if env.success else env.H + 600.


def rollout(env, base, uid, fam, form, ev, salt):
    """From a copy of the state at a decision of uid: the set wants `form` (no new ask at these events), then the
    episode to its end with the chooser `base` (the greedy head, or planned.hold; common random numbers: salt)."""
    e = copy.deepcopy(env);e.crn = salt;e.crn_n = {}
    p = planned.Planned(base)
    p.force(e, uid, form, ev)                         # (the set's want: in the deciding unit's own knowledge)
    e.act(uid, p.choose(e, uid, e.candidates(uid)))
    return play(e, p)


def at_uniform(n, m, seed, p=1.):
    """Where a mission is branched: min(m, Binomial(n, p)) of its n decisions (by their order), uniform without
    replacement (11-05; it was the first ones: ~90 % of the composition's at t = 0)."""
    g = np.random.default_rng([int(seed), 8])
    return set(g.choice(n, min(m, int(g.binomial(n, p))), replace=False).tolist()) if n else set()


def episode(a):
    """Two passes of the same mission (the head's sampling has its own rng, the branching rollouts run on copies: the
    same trajectory): the first counts its decisions, the second branches at min(branch, n) of them, uniform."""
    state, lay, seed, radio, p3, branch, k, temp, eps, prior, clip, *bn = a
    head = _head(state);s0 = SIM[0]
    base = planned.hold if bn == ['hold'] else planned.HeadChooser(head, mode='greedy')    # (--base; 'head' as before)

    def run(at):
        rng = np.random.default_rng(seed + 7);recs = [];dec = []
        env = make_env(lay, seed, radio, p3)

        def rec(env_, uid, now, names, S, C):
            dec.append((env_.t, now, names))
            if len(dec) - 1 in at:
                fam = uid.split(':')[0];ev = planned.events(env_, uid)
                T = {f: np.mean([rollout(env_, base, uid, fam, f, ev, seed * 101 + len(recs) * 13 + s) for s in range(k)]) for f in names}
                gaps = np.clip(np.array([T[names[0]] - T[f] for f in names]), -clip, clip)
                recs.append((S, C, gaps, env_.t == 0., names))
        pol = planned.Planned(planned.HeadChooser(head, temp, 'sample', rng, eps, prior, rec=rec))
        return env, play(env, pol), recs, dec
    env, t, recs, dec = run(set())
    at = at_uniform(len(dec), branch, seed)
    if at:
        env, t, recs, dec2 = run(at)
        same = dec2 == dec
    else:
        same = True
    return dict(t=t, ok=env.success, recs=recs, dec=dec, same=same, sim_s=SIM[0] - s0,
                split0=any(x[2] == 'DECOUPLED' and x[0] <= 30. for x in env.log),
                switches=sum(1 for x in env.log if x[2] in ('DECOUPLED',)) // 2)


def evaluate(a):
    state, li, lay, seed, radio, tiers, who = a
    env = make_env(lay, seed, radio, None, tiers)
    if who == 'learned':
        pol = planned.Planned(planned.HeadChooser(_head(state), mode='greedy'))
    else:
        pol = planned.Planned({'P0': planned.fixed('HCA'), 'D3': planned.d3_rule, 'B0': planned.b0_rule, 'S1': planned.split_once, 'MIX': planned.mix_rule, 'MIX2': planned.mix2_rule, 'SDF': planned.split_dock_found}[who])
    t = play(env, pol)
    return dict(li=li, seed=seed, radio=radio, tiers=tiers, who=who, ok=env.success, t=t)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True);ap.add_argument('--train', nargs='+', required=True);ap.add_argument('--dev', nargs='+', required=True)
    ap.add_argument('--radios', default='inf');ap.add_argument('--updates', type=int, default=100);ap.add_argument('--episodes', type=int, default=48)
    ap.add_argument('--branch', type=int, default=6);ap.add_argument('--k', type=int, default=2);ap.add_argument('--clip', type=float, default=300.)
    ap.add_argument('--temp', type=float, default=30.);ap.add_argument('--eps', type=float, default=.1);ap.add_argument('--prior', type=float, default=30.)
    ap.add_argument('--keep', type=int, default=20);ap.add_argument('--lr', type=float, default=1e-3);ap.add_argument('--epochs', type=int, default=4)
    ap.add_argument('--eval-every', type=int, default=10);ap.add_argument('--eval-layouts', type=int, default=48)
    ap.add_argument('--procs', type=int, default=14);ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--arms', default=','.join(ARMS[1:]))   # the rules evaluated beside the head (P0 first: the reference)
    ap.add_argument('--init', default=None)                 # continue from a checkpoint (head_<u>.pt): its head; updates
    ap.add_argument('--start', type=int, default=0)         # numbered on from --start (replay and optimizer start fresh)
    ap.add_argument('--rules', default=None)                # a file of the rules' evaluation runs, shared by every seed
                                                            # (written by the first run that computes them)
    ap.add_argument('--ens', type=int, default=1)           # heads in the ensemble (1: one head, as before; 8.63: 5)
    ap.add_argument('--base', default='head', choices=('head', 'hold'))   # the rollouts' continuation (8.63: hold)
    a = ap.parse_args()
    arms = ('learned',) + tuple(a.arms.split(','))
    out = HERE / 'runs' / a.run;out.mkdir(parents=True, exist_ok=True);log = open(out / 'log.jsonl', 'a')
    torch.manual_seed(a.seed);rnd = random.Random(a.seed)
    head = compose.EnsHead(a.ens, temp=a.temp) if a.ens > 1 else compose.SHead(temp=a.temp)
    if a.init:
        head.load_state_dict(torch.load(a.init, map_location='cpu')['struct'])
    opt = torch.optim.Adam(head.parameters(), a.lr, weight_decay=1e-4);rep = compose.Replay(a.keep, a.seed)
    files = lambda specs, n=None: [(Path(f).stem, load_layouts(f)[:n], [float(r) for r in (rs.partition('@')[0] or a.radios).split(',')],
                                    float(rs.partition('@')[2] or 1.)) for f, _, rs in (x.partition('@') for x in specs)]   # (float() parses 'inf')
    trains, devs = files(a.train), files(a.dev, a.eval_layouts);rules = {}
    meta = dict(dev=a.dev, eval_layouts=a.eval_layouts, arms=list(arms[1:]), **settings())
    if a.rules and Path(a.rules).exists():
        d = json.loads(Path(a.rules).read_text())
        assert d['meta'] == meta, ('the rules file was made for other dev sets', d['meta'], meta)
        rules = {(k[0], k[1], k[2], float(k[3]), k[4], k[5]): v for k, v in d['runs']}
    snap = lambda: {k_: v.detach().clone() for k_, v in head.state_dict().items()}
    with Pool(a.procs, maxtasksperchild=40) as pool:     # (11-05: workers recycled, memory bounded)
        for up in range(a.start, a.updates + 1):
            if up % a.eval_every == 0:
                st = snap();todo = [(fi, li, s, r, ti, w) for fi, (_, dev, radios, _) in enumerate(devs) for li in range(len(dev)) for s in (0, 1)
                                    for r in radios for ti in ('nominal',) for w in arms if w == 'learned' or (fi, li, s, r, ti, w) not in rules]
                rows = []
                for key, x in zip(todo, pool.map(evaluate, [(st, li, devs[fi][1][li], env_seed(devs[fi][1][li], s), r, ti, w) for fi, li, s, r, ti, w in todo], chunksize=2)):
                    x['fi'] = key[0]
                    if x['who'] == 'learned':
                        rows.append(x)
                    else:
                        rules[key] = x
                rows += list(rules.values());ev = {}
                if a.rules and not Path(a.rules).exists():
                    Path(a.rules).write_text(json.dumps(dict(meta=meta, runs=[[list(k), v] for k, v in rules.items()])))
                for fi, (stem, _, _, _) in enumerate(devs):
                    for ti in ('nominal',):
                        idx = {(x['who'], x['li'], x['seed'], x['radio']): x for x in rows if x['tiers'] == ti and x['fi'] == fi}
                        keys = {(x['li'], x['seed'], x['radio']) for x in rows if x['tiers'] == ti and x['fi'] == fi}
                        keys = [k_ for k_ in keys if all(idx[(w, *k_)]['ok'] for w in arms)]
                        m = {w: float(np.mean([idx[(w, *k_)]['t'] for k_ in keys])) for w in arms}
                        (ev.setdefault(stem, {}) if len(devs) > 1 else ev)[ti] = dict(
                            n=len(keys), **{w: round(100 * (m[w] / m['P0'] - 1), 2) for w in m},
                            ok={w: sum(x['ok'] for x in rows if x['tiers'] == ti and x['fi'] == fi and x['who'] == w) for w in arms})
                log.write(json.dumps(dict(update=up, eval=ev)) + '\n');log.flush()
                print(json.dumps(dict(update=up, eval=ev)), flush=True)
                torch.save(dict(struct=st, s_temp=a.temp, update=up, set_feat=True, planned=True, args=vars(a), **settings()), out / f'head_{up}.pt')
            if up == a.updates:
                break
            t0 = time.time();st = snap()
            jobs = []
            for _ in range(a.episodes):
                _, train, radios, _ = (rnd.choices(trains, weights=[t[3] for t in trains])[0] if len(set(t[3] for t in trains)) > 1
                                       else rnd.choice(trains)) if len(trains) > 1 else trains[0]   # (one file, equal weights: the draws as before)
                jobs.append((st, rnd.choice(train), rnd.randrange(10 ** 8), rnd.choice(radios), None, a.branch, a.k, a.temp, a.eps, a.prior, a.clip, a.base))
            eps = pool.map(episode, jobs, chunksize=1)
            recs = [r for e in eps for r in e['recs']];rep.add(up, recs)
            loss = compose.train(head, opt, rep, a.temp, a.epochs) if len(rep) else None
            dec = [d for e in eps for d in e['dec']]
            row = dict(update=up, t=float(np.mean([e['t'] for e in eps])), ok=float(np.mean([e['ok'] for e in eps])), recs=len(recs), replay=len(rep),
                       loss=loss, decisions=len(dec) / len(eps), split_at_start=float(np.mean([e['split0'] for e in eps])),
                       gap_mean=float(np.mean([r[2][1] for r in recs])) if recs else None, at_t0=float(np.mean([r[3] for r in recs])) if recs else None,
                       same=float(np.mean([e['same'] for e in eps])), sim_s=round(sum(e['sim_s'] for e in eps)), wall_s=round(time.time() - t0, 1))
            log.write(json.dumps(row) + '\n');log.flush()
            if up % 5 == 0:
                print(json.dumps(row), flush=True)


if __name__ == '__main__':
    main()

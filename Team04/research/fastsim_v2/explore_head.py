"""The learned exploration (the owner's method, step 1 of learning B0's layers one at a time; user 11-01): whenever
B0's task layer explores (planned.Planned's explorer plug-in), which of the unit's EXPLORE candidates it takes. The
candidates are the fast simulator's (sim.Env.candidates: the best four 0.5 m blocks by unlooked cells / (1 + path
distance), then the best block of each sector), the first one B0's choice; so the policy decides exactly as often as
B0 does, and explorer=None is B0's exploration (the reference every result is paired with).

A value head over the candidates: q(own, candidate) per candidate (features.own and features.candidate, the unit's own
knowledge only, and four region terms below), the first offered the reference. Trained on counterfactual branch
targets (explore_train.py): at a recorded exploring decision a few candidates are each played to the end from copies
of the state (common random numbers; the rest of the mission by the same policy), and the head regresses
q(c) - q(first) on the seconds c saves against the first (clipped); the composition is chosen by a given head.

Region terms (what a block's neighbourhood holds, as the unit knows it), within REGION_M of the block's centre:
unlooked free cells (its own looked and dead maps), unnamed things known there, the tower's distance from the block,
and how many other modules were last known (or planned) there.

The same head over every skill-use choice (step 3, planned's tasker plug-in: task_feats, TD): the region terms around
where the choice goes (a box, a thing, the tower; waiting: where the unit stands) and one bundling term, the known boxes
on the floor that would fit aboard after the choice."""
import math

import numpy as np
import torch
import torch.nn as nn

import compose
import features as F
import ring

REGION_M = 1.5
SD = F.OWN + 3            # the unit's own vector + whether it is a scout (v2: carries no class; v1: C alone), carries, the set's units apart
CD = F.CF + 4             # the candidate's vector + the four region terms
TD = CD + 1               # (every skill-use choice) + the bundling term
TOWER = 8                 # the goal's room (tower(): 11-02, user: the landmark's room shapes the transport strategy)
TD2 = TD + TOWER


def state(env, uid):
    u = env.units[uid];fam = uid.split(':')[0]
    apart = len(env.believed_set(uid))                            # (11-05: the set's units as this unit knows them)
    return np.concatenate([F.own(env, uid), [float(not F.carries(env, u.ut)), float(bool(u.cargo)), apart / 3.]]).astype(np.float32)


def _disk(env, xy, r):
    g = env.grid;i, j = g.cell_of(*xy);k = int(math.ceil(r / g.cell))
    i0, i1, j0, j1 = max(0, i - k), min(g.occ.shape[0], i + k + 1), max(0, j - k), min(g.occ.shape[1], j + k + 1)
    I, J = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
    return (slice(i0, i1), slice(j0, j1)), ((I - i) ** 2 + (J - j) ** 2) * g.cell ** 2 <= r * r


def where(u, c):
    """Where a choice goes: its target; a box or thing as known; delivering: the tower; else where the unit stands."""
    if 'target' in c:
        return c['target']
    o = c.get('obj')
    if o == 'goal':
        return u.know.goal_unknown['xy']
    if o is not None:
        return u.know.objs[o]['xy']
    return u.know.goal['xy'] if c['kind'] == 'DELIVER' else (u.x, u.y)


def region(env, uid, c):
    u = env.units[uid];k = u.know;xy = where(u, c)
    (si, sj), disk = _disk(env, xy, REGION_M)
    un = (~k.occ[si, sj] & ~k.looked[si, sj] & ~k.dead[si, sj] & disk).sum() / max(1, disk.sum())   # (not known blocked)
    things = sum(1 for o, r in k.objs.items() if r['state'] == 'floor' and r['cls'] is None and math.dist(r['xy'], xy) <= REGION_M)
    diag = math.hypot(env.grid.sx, env.grid.sy)
    tower = min(math.dist(k.goal['xy'], xy), diag) / diag if k.goal is not None else 1.
    near = 0
    for m, (x, y, t) in k.last.items():
        if m in u.members:
            continue
        pl = k.plan.get(m)
        if pl is not None and pl[3] >= t:
            x, y = pl[0], pl[1]
        near += math.dist((x, y), xy) <= REGION_M
    return [float(un), min(1., things / 3.), tower, min(1., near / 3.)]


def option(env, uid, c):
    return np.concatenate([F.candidate(env, uid, c), region(env, uid, c)]).astype(np.float32)


def feats(env, uid, cands):
    return state(env, uid), np.stack([option(env, uid, c) for c in cands])


def fit_after(env, u, c):
    """Known boxes on the floor, not another unit's claim, that would fit aboard after c (a box loaded: with it aboard;
    delivering: empty), over the boxes in all."""
    k = u.know;cap = env.sys.unit(u.ut)['capacity'];used = {}
    aboard = [] if c['kind'] == 'DELIVER' else [env.objects[o]['cls'] for o in u.cargo] + ([c['cls']] if c['kind'] == 'ACQUIRE' else [])
    for t in aboard:
        for key, v in env.sys.requires(t).items():
            used[key] = used.get(key, 0.) + v
    n = sum(1 for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None and o != c.get('obj')
            and not (o in k.claims and k.claims[o][0] != u.uid)
            and all(cap.get(key, 0.) - used.get(key, 0.) >= v - 1e-9 for key, v in env.sys.requires(r['cls']).items()))
    return n / F.N_SCALE


def tower(env, u):
    """The goal's room as u sees it (zeros while it does not know the goal or the room is not modelled): bearings free
    for a pair and for the train, the train's longest free arc, the train's bearings at the start (how tight the goal
    is), the lines still to come, known tier 3 boxes on the floor, boxes not found yet, and whether everything to come
    still fits (ring.room, as B0 checks it)."""
    k = u.know
    if not env.ring or k.goal is None:
        return np.zeros(TOWER, np.float32)
    f2, f3 = ring.free(env, 2, laid=k.laid), ring.free(env, 3, laid=k.laid);lines = ring.lines_to_come(env, k, but=set(u.cargo))
    found = sum(1 for o, r in k.objs.items() if r['cls'] is not None)
    t3 = sum(1 for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] == 3)
    n = len(u.ut) if u.ut in ('HA', 'HCA') else 2
    return np.array([f2.sum() / ring.N, f3.sum() / ring.N, ring.longest(f3) / ring.N, sum(env.L['ring']['3']) / ring.N, len(lines) / 10.,
                     t3 / 3., min(1., env.unfound(u.uid) / F.N_SCALE), float(ring.room(env, k, lines, n)) if lines else 1.], np.float32)


def task_feats2(env, uid, cands):
    """task_feats with the goal's room (tower) on every row."""
    S, C = task_feats(env, uid, cands)
    return S, np.concatenate([C, np.repeat(tower(env, env.units[uid])[None], len(C), 0)], 1)


def task_feats(env, uid, cands):
    u = env.units[uid]
    return state(env, uid), np.stack([np.concatenate([option(env, uid, c), [fit_after(env, u, c)]]).astype(np.float32) for c in cands])


class ExHead(nn.Module):
    """q per candidate: one MLP over [own, candidate] (permutation-invariant over candidates); cd: CD (exploration) or
    TD (every skill-use choice)."""
    def __init__(self, h=128, temp=30., cd=CD):
        super().__init__();self.q = compose.mlp(SD + cd, h, 1, 2);self.temp = temp;self.cd = cd

    def forward(self, s, c):                  # s (B, SD), c (B, M, CD) -> (B, M)
        return self.q(torch.cat([s[:, None].expand(-1, c.shape[1], -1), c], -1))[..., 0]


class Mean(nn.Module):
    """The mean q of several heads (fits of the same records with other seeds: less variance)."""
    def __init__(self, heads):
        super().__init__();self.heads = nn.ModuleList(heads);self.cd = heads[0].cd

    def forward(self, s, c):
        return torch.stack([h(s, c) for h in self.heads]).mean(0)


def one_block(cands):
    """Every choice but the EXPLORE blocks after the first offered (B0's): the skill use learned, not where to explore."""
    ex = [c for c in cands if c['kind'] == 'EXPLORE'][1:]
    return [c for c in cands if not any(c is x for x in ex)]


class Explorer:
    """The learned exploration as planned's explorer(env, uid, cands) -> one of cands, or (feats=task_feats) the learned
    skill use as its tasker. Greedy: the best q unless within tie_s seconds of the first offered (then B0's); sampling
    (training): Boltzmann with an eps floor, as compose.pick. blocks False: one_block first. rec(env, uid, cands, S, C):
    a decision to branch on (training).

    once (the base's semantics kept, t0 11-02): a deviation from the first offered is followed by the first offered at the
    unit's next decision (its memory env.dev_last: copied with the state in rollouts), and WAIT is no deviation (only the
    base's own). Why: the rollout labels value a deviation as 'once, then the base'; the greedy head applied at every
    decision postponed the base's action again and again (t0: B0 loads -> head WAIT 323 times in one mission; B0 loads,
    delivers, names -> head explores), its one-step cost a few seconds, within the labels' noise."""
    def __init__(self, head, mode='greedy', rng=None, temp=30., eps=.1, tie_s=1., rec=None, feats=feats, blocks=True, once=False,
                 gates=None):
        self.head, self.mode, self.rng, self.temp, self.eps, self.tie, self.rec = head, mode, rng, temp, eps, tie_s, rec
        self.feats, self.blocks, self.once, self.gates = feats, blocks, once, gates
        self.n = [0, 0]          # (decisions it chose in, deviations from the first offered)

    def q(self, env, uid, cands):
        S, C = self.feats(env, uid, cands)
        with torch.no_grad():
            return self.head(torch.from_numpy(S)[None], torch.from_numpy(C)[None])[0].numpy(), S, C

    def __call__(self, env, uid, cands):
        if not self.blocks:
            cands = one_block(cands)
        if self.once:
            cands = [c for i, c in enumerate(cands) if i == 0 or c['kind'] != 'WAIT']
            last = env.__dict__.setdefault('dev_last', {})
            if last.pop(uid, False):
                return cands[0]
        if len(cands) == 1:
            return cands[0]
        q, S, C = self.q(env, uid, cands)
        if self.rec is not None:
            self.rec(env, uid, cands, S, C)
        if self.gates is not None:      # (seconds added to a deviation's q by (the first offered's kind, its kind): es_tune)
            q = q.copy();k0 = cands[0]['kind']
            q[1:] += np.array([self.gates.get((k0, c['kind']), 0.) for c in cands[1:]], np.float32)
        # q is in seconds (the regression targets): in temperature units for pick, so tie_s is seconds (11-02: before,
        # q went in unscaled and a margin m acted as m / 30 s; margin-0 choices unchanged)
        j = compose.pick(q / self.temp, self.mode, self.rng, self.temp, self.eps, self.tie, stay_prior=0.)
        self.n[0] += 1;self.n[1] += int(j != 0)
        if self.once and j:
            env.dev_last[uid] = True
        return cands[j]


class Replay:
    """The last `keep` updates' branch records: (S, C, gaps, evaluated mask)."""
    def __init__(self, keep):
        self.keep, self.d = keep, []

    def add(self, up, recs):
        self.d = [x for x in self.d if x[0] > up - self.keep] + [(up, r) for r in recs]

    def __len__(self):
        return len(self.d)


def train(head, opt, replay, epochs=4, mb=64, rng=None):
    """Regress q(c) - q(first) on the clipped seconds saved, over the evaluated candidates."""
    rng = rng or np.random.default_rng(0);data = [r for _, r in replay.d];total = 0.;n = 0
    for _ in range(epochs):
        for b in np.array_split(rng.permutation(len(data)), max(1, len(data) // mb)):
            batch = [data[i] for i in b];M = max(len(r[1]) for r in batch);B = len(batch)
            S = torch.from_numpy(np.stack([r[0] for r in batch]));C = torch.zeros(B, M, head.cd);G = torch.zeros(B, M);W = torch.zeros(B, M)
            for j, (s_, c_, g_, m_) in enumerate(batch):
                C[j, :len(c_)] = torch.from_numpy(c_);G[j, :len(g_)] = torch.from_numpy(g_);W[j, :len(m_)] = torch.from_numpy(m_)
            q = head(S, C);d = q - q[:, :1]
            loss = ((d - G) ** 2 * W).sum() / W.sum().clamp(min=1.)
            opt.zero_grad();loss.backward();opt.step();total += float(loss.detach()) * B;n += B
    return total / max(1, n)


def _check():
    """Self-check: the head learns a synthetic rule (the candidate whose first feature is largest saves 60 s)."""
    torch.manual_seed(0);rng = np.random.default_rng(0);head = ExHead();opt = torch.optim.Adam(head.parameters(), 3e-3)
    rep = Replay(10 ** 6)
    recs = []
    for _ in range(600):
        M = int(rng.integers(3, 8));C = rng.random((M, CD)).astype(np.float32);S = rng.random(SD).astype(np.float32)
        g = (60. * (C[:, 0] - C[0, 0])).astype(np.float32);recs.append((S, C, g, np.ones(M, np.float32)))
    rep.add(0, recs)
    for _ in range(30):
        loss = train(head, opt, rep, epochs=1)
    ok = 0
    for _ in range(200):
        M = 6;C = rng.random((M, CD)).astype(np.float32);S = rng.random(SD).astype(np.float32)
        with torch.no_grad():
            q = head(torch.from_numpy(S)[None], torch.from_numpy(C)[None])[0].numpy()
        ok += int(np.argmax(q) == np.argmax(C[:, 0]))
    assert ok >= 170, ok

    class Last(nn.Module):              # (once: a head that always prefers the last candidate)
        cd = 1

        def forward(self, s_, c_):
            return c_[..., 0]
    env = type('E', (), {})();cands = [dict(kind='ACQUIRE'), dict(kind='WAIT'), dict(kind='EXPLORE')]
    f = lambda env_, uid, cs: (np.zeros(1, np.float32), np.arange(len(cs), dtype=np.float32)[:, None])
    ex = Explorer(Last(), feats=f, tie_s=0., once=True)
    picks = [ex(env, 'u', cands)['kind'] for _ in range(4)]
    assert picks == ['EXPLORE', 'ACQUIRE', 'EXPLORE', 'ACQUIRE'], picks      # no WAIT deviation; the base's after one
    print(f'explore_head self-check: final loss {loss:.1f}, picks the best of 6 in {ok}/200; once {picks}')


if __name__ == '__main__':
    _check()

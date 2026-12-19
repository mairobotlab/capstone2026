"""Structural decisions: the team's composition, learned apart from the task decisions (Learning-Structure-Research-
Analysis-KO.md section 5). Wherever a FORM is possible (a group of one set's units within coupling range and free to
reconfigure, or the start), the options are the reachable compositions (FORM candidates built from the system
description) and staying as is. A value head scores every option from the group's merged belief in the C1
representation: which known boxes the group can carry, which it cannot, and what each composition would make
carriable. It is trained by regression on counterfactual branch returns (seconds saved versus staying), accumulated
over updates in a replay buffer, and acted on by Boltzmann sampling with a floor while training and by argmax (ties
go to staying) when evaluated. Nothing here is MASCOT-specific: compositions, capabilities and costs come from the
system description."""
import math

import numpy as np
try:                                              # (torch: the head's training and torch inference; the numpy backend
    import torch                                  #  of policy.py runs without it -- the mission node, the Pis)
    import torch.nn as nn
except ImportError:
    torch = nn = None

import features as F
import ring

SD, CD = 24, 18            # widths: the state and one option (option features 14: a MERGE, i.e. remote; 15: the goal's room;
#                            16-17: the set's rank among the sets, other sets known able to carry the hardest class). v2: the
#                            set's and the option's units as capabilities (F.set_cap) for module letters and type counts
AGE = F.AGE


def mlp(i, h, o, n=2):
    layers = [];d = i
    for _ in range(n):
        layers += [nn.Linear(d, h), nn.ReLU()];d = h
    return nn.Sequential(*layers, nn.Linear(d, o))


class SHead(nn.Module if nn is not None else object):
    """q(option | state) in units of the temperature (seconds / temp): the known reconfiguration cost as a prior
    (-cost / temp, so with no evidence an option looks exactly as costly as it is) plus a learned residual."""
    def __init__(self, h=128, temp=30., cd=CD):
        super().__init__();self.q = mlp(SD + cd, h, 1, 2);self.temp = temp;self.cd = cd     # (cd 18: heads before MERGE)

    def forward(self, s, c, b=0):             # s (B, SD), c (B, M, CD) -> (B, M)   (b: EnsHead's; one head is not relative)
        return self.q(torch.cat([s[:, None, :].expand(-1, c.shape[1], -1), c], -1)).squeeze(-1) - c[..., 1] * 120. / self.temp


class EnsHead(nn.Module if nn is not None else object):
    """m heads, each fitted on its own bootstrap of the records (11-05 design, research log 8.63): an option's value over
    staying is the smallest of the m (staying 0), so the greedy chooser switches only when every head says it saves
    time -- against the selection bias of picking the best of noisy estimates (8.62)."""
    def __init__(self, m=5, h=128, temp=30., cd=CD):
        super().__init__();self.members = nn.ModuleList([SHead(h, temp, cd) for _ in range(m)]);self.temp = temp;self.cd = cd

    def forward(self, s, c, b=0):
        """v2 (V2_LOG_KO.md 24): relative to option b, the base policy's answer (planned.HeadChooser's anchor; staying,
        option 0, when the base stays -- as always in v1)."""
        q = torch.stack([h(s, c) for h in self.members])
        return (q - q[..., b:b + 1]).min(0).values


def load_head(state, temp=30.):
    """A head from its state dict: an ensemble (keys members.<i>.) or one head."""
    m = len({k.split('.')[1] for k in state if k.startswith('members.')})
    w = state['members.0.q.0.weight' if m else 'q.0.weight'];cd = w.shape[1] - SD     # (heads of an earlier option width: HC2 19)
    h = EnsHead(m, w.shape[0], temp, cd) if m else SHead(w.shape[0], temp, cd)
    h.load_state_dict(state);h.eval()
    return h


def options(cs, env=None, uid=None, remote=False):
    """The structural options at a decision: [None (stay)] + the FORM candidates, or [] when no FORM is possible. With
    env and uid, compositions that only lose capability are dropped: a target that can carry none of the known floor
    boxes the group can carry now, while making none newly carriable, is dominated while boxes remain (C1 as a
    constraint: capability stays where the known demand is)."""
    forms = [c for c in cs if c['kind'] == 'FORM']
    if forms and env is not None:
        k = env.units[uid].know;boxes = _known_floor(k);group = forms[0]['group']
        now = [env.units[g].ut for g in group if g in env.units];cn = _carry(env, now, boxes)
        classes = [int(t) for t in env.sys.s['object_classes']]       # (the mission's classes, from the descriptor; the
        carrier = lambda types: any(F._can(env, ty, t) for ty in types for t in classes)   # group's knowledge only below)
        left = bool(boxes) or not env.searched(uid)              # (v2: known boxes on the floor, or the search not over)
        if carrier(now) and left:                                                       # never give up the group's last carrier
            forms = [c for c in forms if carrier(list(c['target']))]                   # while anything is left to carry
        if any(cn):
            keep = []
            for c in forms:
                ct = _carry(env, list(c['target']), boxes)
                if any(a and not t for a, t in zip(cn, ct)) and not any(t and not a for a, t in zip(cn, ct)):
                    continue
                keep.append(c)
            forms = keep
    mer = merges(cs, env, uid) if remote and env is not None else []
    return [None] + forms + mer if forms or mer else []


def merges(cs, env, uid):
    """Meet-to-merge options of a unit alone (no unit of its set within coupling range): MERGE with a module of its
    set it can reach (a RENDEZVOUS candidate: last-known or predicted pose) into a composition with fewer units that
    makes a known floor box newly carriable (C1). Cost: the travel there plus the FORM. Weighed when the unit's
    carriability pattern changed, every 2 min, or always in a liveness state (everything found, nothing carriable)."""
    u = env.units[uid];k = u.know;fam = uid.split(':')[0]
    if u.cargo or env.t < env.cool.get(fam, 0.) or env.t < env.commit.get(fam, 0.):
        return []
    if any(c['kind'] == 'FORM' and len(c['group']) > 1 for c in cs):      # (a unit of its set is here: FORM decides)
        return []
    boxes = _known_floor(k);st = _set_types(env, uid, [uid]);cn = _carry(env, st, boxes)   # (capability of the whole set)
    sig = (tuple(sorted(st)), tuple(sorted({b for b, a in zip(boxes, cn) if a})), tuple(sorted({b for b, a in zip(boxes, cn) if not a})))
    stuck = bool(boxes) and not any(cn) and env.searched(uid)            # (v2: the search over, not every object known)
    last = env.consult.get(uid)
    if last is not None and last[0] == sig and env.t - last[1] < 120. and not stuck:
        return []
    out, seen = [], set()
    for c in cs:
        if c['kind'] != 'RENDEZVOUS' or c['module'].split(':')[0] != fam:
            continue
        ty = k.types.get(c['module'], (None,))[0]
        if ty is None or ty in seen:
            continue
        seen.add(ty);union = tuple(sorted([u.ut, ty]));rest = list(st)
        for t in (u.ut, ty):
            rest.remove(t) if t in rest else None
        for T, cost in env._forms(union).items():
            ct = _carry(env, list(T) + rest, boxes)
            if len(T) < len(union) and any(t and not a for a, t in zip(cn, ct)):
                out.append(dict(kind='MERGE', module=c['module'], xy=c['target'], target=T, group=[uid], dist=c['dist'],
                                cost=env.sys.run_s(u.n, c['dist']) + cost))
    if out:
        env.consult[uid] = (sig, env.t)
    return out


def must_form(env, uid, opts):
    """Liveness (the descriptor's capacities on the group's own knowledge): every object has been found, some are
    still on the floor and unclaimed by units outside the group, the group can carry none of them, and a reachable
    composition can. Staying can then never end the mission: the stay option is masked (q = -inf)."""
    if len(opts) < 2:
        return False
    k = env.units[uid].know;group = opts[1]['group']
    members = {m for g in group if g in env.units for m in env.units[g].members}
    if not env.searched(uid):                                 # (v2: the search over, not every object known)
        return False
    ids = [o for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None
           and not (o in k.claims and k.claims[o][0] not in members and env.t - k.claims[o][1] < 300.)]   # (claims: 5 min)
    can = lambda types: [any(F._can(env, ty, k.objs[o]['cls']) and env.approaches(o, ty) for ty in types) for o in ids]
    now = _set_types(env, uid, group)                         # (the whole set: a lone scout is not stuck while its set's
    if not ids or any(can(now)):                              # carrier can carry something; carrying = capacity and room
        return False                                          # to approach it: a box only a shorter unit reaches counts)
    return any(any(can(_after(env, uid, group, c))) for c in opts[1:])


def _after(env, uid, group, c):
    """The set's unit types after option c (a FORM changes its group; a MERGE its unit and the partner's)."""
    st = _set_types(env, uid, group)
    ins = [env.units[g].ut for g in group if g in env.units] if c['kind'] == 'FORM' else \
        [env.units[uid].ut, env.units[uid].know.types.get(c['module'], (None,))[0]]
    for t in ins:
        st.remove(t) if t in st else None
    return st + list(c['target'])


def _set_types(env, uid, group):
    """The unit types of the decider's whole set as it knows them: its group's units now, and the composition each other
    module of its set was in when last met (one entry per unit)."""
    fam = uid.split(':')[0];members = {m for g in group if g in env.units for m in env.units[g].members}
    out = [env.units[g].ut for g in group if g in env.units];k = env.units[uid].know;seen = set(members)
    for m, (ty, _) in sorted(k.types.items()):
        if m.split(':')[0] == fam and m not in seen and ty:
            out.append(ty);seen |= {f'{fam}:{L}' for L in ty}
    return out


def _known_floor(k):
    return [r['cls'] for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None]


def _carry(env, types, boxes):
    return [any(F._can(env, ty, t) for ty in types) for t in boxes]


def _roles(env, u):
    """What lets sets that decide alike take different roles (10-31: two sets, one docked and one split beat a
    planner per set by 11-30 pp): the set's rank among the sets (its family's place in sorted order, 0..1; as an
    agent index in MARL), and whether another set is known to be in a composition that can carry the hardest class
    (from the compositions this unit last met them in)."""
    fams = sorted({m.split(':')[0] for m in u.know.last} | {g.split(':')[0] for g in env.units})
    fam = u.uid.split(':')[0];rank = fams.index(fam) / max(1, len(fams) - 1) if fam in fams else 0.
    top = max(int(t) for t in env.sys.s['object_classes'])
    other = any(F._can(env, ty, top) for m, (ty, _) in u.know.types.items() if m.split(':')[0] != fam and ty)
    return [rank, float(other)]


def _room(env, u, target):
    """Whether the composition's carriers can lay every line still to come at the goal (its room: ring.room, B0's
    tower_room; the cargo aboard a line of its own): the largest carrier's size, or with none (scouts apart) the
    smallest carrier the descriptor has. 1 where the goal's room is not modelled or the goal is not known."""
    k = u.know
    if not env.ring or k.goal is None:
        return 1.
    lines = ring.lines_to_come(env, k) + ([[env.objects[o]['cls'] for o in u.cargo]] if u.cargo else [])
    if not lines:
        return 1.
    classes = [int(t) for t in env.sys.s['object_classes']]
    sizes = [len(ty) for ty in target if any(F._can(env, ty, t) for t in classes)]
    n = max(sizes) if sizes else min(len(ty) for ty in env.sys.s['units'] if any(F._can(env, ty, t) for t in classes))
    return float(ring.room(env, k, lines, n))


def state(env, uid, group, set_level=False):
    """The group's belief at this decision (SD): time, radio, the group's module letters, supply and demand per tier
    (known floor boxes the group can / cannot carry), the set's modules outside the group, cargo, goal, exploration."""
    u = env.units[uid];k = u.know;fam = uid.split(':')[0];n = F.N_SCALE
    bel = env.believed_set(uid)                    # (11-05, information fix: the set as this unit knows it; `group` unused)
    types = [b['ut'] for b in bel]
    boxes = _known_floor(k);can = _carry(env, types, boxes)                                              # (set_level: what
    sup = [sum(1 for b, c in zip(boxes, can) if b == t and c) / n for t in (1, 2, 3)]                   # the whole set can carry)
    dem = [sum(1 for b, c in zip(boxes, can) if b == t and not c) / n for t in (1, 2, 3)]
    members = {m for b in bel for m in b['members']}
    out = [m for m in k.last if m.split(':')[0] == fam and m not in members]
    dist = min((math.dist((u.x, u.y), k.last[m][:2]) for m in out), default=5.)
    age = min((env.t - k.last[m][2] for m in out), default=AGE)
    others = [v for m, v in k.last.items() if m.split(':')[0] != fam]
    free = ~k.occ;cov = float((k.looked & free).sum() / max(1, free.sum()))        # (its own map: walls/furniture it sensed)
    unnamed = sum(1 for o, r in k.objs.items() if r['state'] == 'floor' and r['cls'] is None)
    v = [env.t / F.TIME_S, min(env.r_comm, 5.) / 5. if math.isfinite(env.r_comm) else 1.,
         *F.set_cap(env, types), *sup, *dem,
         len(out) / 3., min(dist, 5.) / 5., min(1., age / AGE),
         sum(b['cargo'] for b in bel) / 3., float(k.goal is not None), 1. - cov,
         len(boxes) / n, min(1., unnamed / 10.), 1. if others else 0.,
         min(1., (env.t - max(v[2] for v in others)) / AGE) if others else 1.,
         sum(1 for b in boxes if b == 3) / max(1, len(boxes)), float(env.t == 0.)]
    assert len(v) == SD
    return np.array(v, np.float32)


def option(env, uid, group, c):
    """One option's vector (CD): stay flag, cost, the composition's unit types and size, the known boxes it gains and
    loses per tier against the current group, whether it can carry tier 3, its units without H (free scouts)."""
    u = env.units[uid];k = u.know;n = F.N_SCALE
    now = [b['ut'] for b in env.believed_set(uid)];target = list(c['target']) if c else now      # (as this unit knows the set)
    if c is not None and c['kind'] == 'MERGE':                # (a MERGE is weighed against the whole set's capability)
        now = _set_types(env, uid, group);target = _after(env, uid, group, c)
    boxes = _known_floor(k);cn, ct = _carry(env, now, boxes), _carry(env, target, boxes)
    gain = [sum(1 for b, a, t in zip(boxes, cn, ct) if b == tier and not a and t) / n for tier in (1, 2, 3)]
    loss = [sum(1 for b, a, t in zip(boxes, cn, ct) if b == tier and a and not t) / n for tier in (1, 2, 3)]
    v = [float(c is None), c['cost'] / 120. if c else 0., *F.set_cap(env, target), *gain, *loss,
         float(any(F._can(env, ty, 3) for ty in target)), sum(1 for ty in target if not F.carries(env, ty)) / 3.,
         float(c is not None and c['kind'] == 'MERGE'), _room(env, u, target), *_roles(env, u)]
    assert len(v) == CD
    return np.array(v, np.float32)


def features(env, uid, opts, set_level=False):
    group = next(c['group'] for c in opts if c)
    return state(env, uid, group, set_level), np.stack([option(env, uid, group, c) for c in opts])


def name(c):
    return 'stay' if c is None else ('merge:' if c['kind'] == 'MERGE' else '') + '+'.join(sorted(c['target']))


def pick(q, mode, rng, temp, eps=.1, tie_s=1., stay_prior=0., base=0):
    """Which option: 'greedy' = the best, staying (index 0) preferred within tie_s seconds; otherwise Boltzmann over q
    (already in temperature units) with stay_prior seconds added to staying (the behaviour policy leaves a composition
    only on evidence; the regression targets do not depend on it) and eps uniform (no option goes extinct).
    base: the option the tie and the prior go to (v2, V2_LOG_KO.md 24: the base policy's answer; 0 = staying, as before)."""
    if mode == 'greedy':
        j = int(np.argmax(q));return base if q[j] - q[base] < tie_s / temp else j
    q = np.array(q, float);q[base] += stay_prior / temp;ok = np.isfinite(q)       # (a masked option gets no exploration mass)
    p = np.exp(q - q.max());p /= p.sum();p = (1 - eps) * p + eps * ok / ok.sum()
    return int(rng.choice(len(q), p=p))


class Replay:
    """Branch records (state, options, seconds saved vs staying per option, at start?, option names) from the last
    `keep` updates; each record carries its bootstrap counts (Poisson 1) for up to 16 ensemble heads."""
    def __init__(self, keep, seed=0):
        self.keep = keep;self.data = [];self.rng = np.random.default_rng([seed, 5])

    def add(self, up, recs):
        self.data += [(up, *r, self.rng.poisson(1., 16).astype(np.float32)) for r in recs];self.data = [d for d in self.data if d[0] > up - self.keep]

    def __len__(self):
        return len(self.data)


def train(head, opt, replay, temp, epochs=4, mb=64, rng=None, start_w=1.):
    """Regress q(option) - q(stay) on seconds saved / temp over the replay; start-state records weighted start_w (they
    are few against the mid-mission ones and decide the most); an EnsHead's member i weighs each record by its
    bootstrap count i. Returns the mean loss (None if empty)."""
    data = replay.data
    if not data:
        return None
    heads = list(getattr(head, 'members', [head]))
    rng = rng or np.random.default_rng(0);M = max(len(d[2]) for d in data);losses = []
    for _ in range(epochs):
        perm = rng.permutation(len(data))
        for s in range(0, len(perm), mb):
            batch = [data[i] for i in perm[s:s + mb]];B = len(batch)
            S = torch.from_numpy(np.stack([d[1] for d in batch]));C = torch.zeros(B, M, CD);G = torch.zeros(B, M);W = torch.zeros(B, M)
            for b, (_, s_, c_, g_, st_, *_) in enumerate(batch):
                C[b, :len(c_)] = torch.from_numpy(c_);G[b, :len(g_)] = torch.from_numpy(np.asarray(g_, np.float32));W[b, 1:len(c_)] = start_w if st_ else 1.
            loss = 0.
            for i, h in enumerate(heads):
                Wi = W * torch.tensor([d[6][i] for d in batch])[:, None] if len(heads) > 1 else W
                if Wi.sum() > 0:
                    q = h(S, C);loss = loss + (((q - q[:, :1]) - G / temp) ** 2 * Wi).sum() / Wi.sum()
            if not torch.is_tensor(loss):
                continue
            opt.zero_grad();loss.backward()
            for h in heads:
                nn.utils.clip_grad_norm_(h.parameters(), 1.)
            opt.step();losses.append(loss.item() / len(heads))
    return float(np.mean(losses))


if __name__ == '__main__':
    # Self-check: the regression recovers gaps that depend on the option's features, and greedy picking prefers staying
    # within the tie.
    torch.manual_seed(0);rng = np.random.default_rng(0);head = SHead(32);opt = torch.optim.Adam(head.parameters(), 3e-3)
    rep = Replay(10)

    def case(x):
        C = rng.random((4, CD)).astype(np.float32);C[:, 0] = 0.;C[0, 0] = 1.;C[:, 2:6] = np.eye(4);C[:, 1] = x
        return C, np.array([0., 80., -40., 20.]) + 30. * x * np.array([0., 1., 1., 1.])
    for up in range(10):
        recs = []
        for _ in range(30):
            S = rng.random(SD).astype(np.float32);C, true = case(rng.random(4).astype(np.float32))
            recs.append((S, C, true + rng.normal(0., 60., 4), False, None))
        rep.add(up, recs)
    for _ in range(60):
        l = train(head, opt, rep, 30., 1, 64, rng)
    gaps = np.zeros(4)
    for _ in range(40):                       # (averaged over probe states: the noise is 60 s per record)
        S = rng.random(SD).astype(np.float32);C, true = case(np.full(4, .5, np.float32))
        with torch.no_grad():
            q = head(torch.from_numpy(S)[None], torch.from_numpy(C)[None])[0].numpy()
        gaps += (q - q[0]) * 30. / 40
    print('loss', round(l, 3), 'recovered gaps (s)', gaps.round(0), 'true', true.round(0))
    assert all(abs(gaps[j] - true[j]) < 30 for j in (1, 2, 3)), gaps
    assert pick(np.array([0., .02, -1.]), 'greedy', rng, 30.) == 0 and pick(np.array([0., 2., -1.]), 'greedy', rng, 30.) == 1
    print('ok')
    # the ensemble: trains, its saving is every member's smallest (staying 0), and it reloads from its state dict
    ens = EnsHead(3, 32);eo = torch.optim.Adam(ens.parameters(), 3e-3)
    for _ in range(30):
        train(ens, eo, rep, 30., 1, 64, rng)
    S, C = torch.from_numpy(rng.random((2, SD)).astype(np.float32)), torch.from_numpy(np.stack([case(np.full(4, .5, np.float32))[0]] * 2))
    with torch.no_grad():
        qe, qm = ens(S, C), torch.stack([h(S, C) for h in ens.members])
        assert torch.allclose(qe, (qm - qm[..., :1]).min(0).values) and (qe[:, 0] == 0).all() and (qe[:, 1] > 0).all(), qe
        assert torch.equal(load_head(ens.state_dict())(S, C), qe) and isinstance(load_head(head.state_dict()), SHead)
    print('ensemble ok', (qe[0] * 30.).numpy().round(0))

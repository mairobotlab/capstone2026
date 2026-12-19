"""Observation and critic features for learners on the fast simulator.

Actor (decentralized): the unit's own state from its own knowledge, and one vector per candidate option (kind, path
distance, and what the kind needs: tier and claim of a box, tries of a thing, unseen cells of a block, the age of a
peer's last-known pose and the information surplus over it (IR2), the unit types a coupling makes or a split leaves).
Critic (centralized, privileged, per agent: Mac-IAICC): the agent's own vector, the true boxes left (relative to the
agent), every unit, the team's union knowledge and the potential.
"""
import math

import numpy as np

KINDS = ('WAIT', 'EXPLORE', 'ACQUIRE', 'INSPECT', 'DELIVER', 'COUPLE', 'DECOUPLE', 'RENDEZVOUS', 'ACCEPT', 'REJECT', 'FORM', 'RALLY')
UTYPES = ('H', 'C', 'A', 'HC', 'CA', 'HA', 'HCA')
CAP = dict(WAIT=1, EXPLORE=10, ACQUIRE=5, INSPECT=5, DELIVER=1, COUPLE=3, DECOUPLE=2, RENDEZVOUS=5, ACCEPT=1, REJECT=1, FORM=4, RALLY=1)
K = sum(CAP.values())          # 28 candidate slots
AGE = 600.                     # s: ages and times are scaled by this
N_SCALE = 20.                  # v2 (11-23): counts are scaled by this fixed number (v2's largest object count), not by the
#                                mission's count (v1: n_objects), which no unit knows
TIME_S = 3600.                 # s: the mission-time feature's scale; fixed, never the episode horizon (an evaluation that
                               # runs a longer horizon must not show the policy a different clock than training did)
NB, NU = 10, 5                 # critic: boxes and other units described
C1 = 'on'                      # requirement co-location features: 'on', 'zero' (same width, zeroed: ablation), 'off' (old checkpoints)
OWN_C1, CF_C1 = 10, 2          # their widths in the own vector and in a FORM candidate's vector


def _can(env, ut, cls):
    cap = env.sys.unit(ut)['capacity']
    return all(cap.get(k, 0.) >= v - 1e-9 for k, v in env.sys.requires(cls).items())


UCAP = 4                       # v2: a unit type's input width (cap_vec)


def cap_vec(env, ut):
    """v2 (user 11-23, decision (d)): a unit type as what it can do, not which it is -- [modules / 3, can carry class 1,
    2, 3] from the system description; None or a type the description does not have: zeros. Both systems alike (MASCOT's
    H, C and A alone are the same, as are HC and CA; s-bot's robots are interchangeable)."""
    if ut is None or ut not in env.sys.s['units']:
        return np.zeros(UCAP, np.float32)
    return np.array([env.sys.unit(ut)['modules'] / 3.] + [float(_can(env, ut, t)) for t in (1, 2, 3)], np.float32)


def set_cap(env, types):
    """v2: units of a group or composition -- [units / 3, units that can carry class 1, 2, 3 / 3]."""
    return [len(types) / 3.] + [sum(float(_can(env, ty, t)) for ty in types) / 3. for t in (1, 2, 3)]


def carries(env, ut):
    return any(_can(env, ut, t) for t in (1, 2, 3))


def _commit_pair(env, fam):
    """Two commitment slots: this set and the most committed other (named order; with one or two sets exactly the
    former M1, M2 slots)."""
    fams = sorted({w.uid.split(':')[0] for w in env.units.values()} | {'M1', 'M2'});others = [f for f in fams if f != fam]
    return sorted([fam, max(others, key=lambda f: (env.commit.get(f, 0.), f))])


def _onehot(v, vals):
    o = np.zeros(len(vals), np.float32)
    if v in vals:
        o[vals.index(v)] = 1.
    return o


def _fits(env, u):
    cap = env.sys.unit(u.ut)['capacity'];used = {}
    for o in u.cargo:
        for k, v in env.sys.requires(env.objects[o]['cls']).items():
            used[k] = used.get(k, 0.) + v
    return [float(all(cap.get(k, 0.) - used.get(k, 0.) >= v - 1e-9 for k, v in env.sys.requires(t).items())) for t in (1, 2, 3)], used


def own(env, uid):
    """The unit's own vector (33), from its own knowledge."""
    u = env.units[uid];k = u.know;sx, sy = env.grid.sx, env.grid.sy
    fits, used = _fits(env, u);cap = env.sys.unit(u.ut)['capacity'].get('passage_m', 0.)
    named = [o for o, r in k.objs.items() if isinstance(o, int) and r['cls'] is not None]
    floor = [o for o in named if k.objs[o]['state'] == 'floor']
    unnamed = [o for o, r in k.objs.items() if r['state'] == 'floor' and r['cls'] is None]
    free = ~k.occ;cov = float((k.looked & free).sum() / max(1, free.sum()))        # (its own map: walls/furniture it sensed)
    fam = uid.split(':')[0];mods = [m for m in k.last if m.split(':')[0] == fam and m not in u.members]
    # v2 P7 (11-23, V2_LOG_KO.md 14): the two peer slots in order of the module's own type (MASCOT: its letter, the order
    # sorted(mods) gave), then most recently met, then nearest -- never a robot's number (s-bot: all 'R'; two robots of one
    # unit have the same record, so equal keys give equal slots)
    mods = sorted(mods, key=lambda m: (env.sys.utype([m]), -k.last[m][2], math.dist((u.x, u.y), k.last[m][:2])))
    peer = []
    for m in mods[:2]:
        x, y, t = k.last[m];peer += [min(1., (env.t - t) / AGE), min(1., math.dist((u.x, u.y), (x, y)) / 5.)]
    peer += [0.] * (4 - len(peer))
    others = [v for m, v in k.last.items() if m.split(':')[0] != fam]
    oth = [1. if others else 0., min(1., (env.t - max(v[2] for v in others)) / AGE) if others else 1.]
    v = np.concatenate([cap_vec(env, u.ut), [u.n / 3., used.get('passage_m', 0.) / max(cap, 1e-6) if cap else 0.], fits,
                        [float(k.goal is not None), float(k.goal_unknown is not None), len(named) / N_SCALE,
                         len(floor) / N_SCALE, min(1., len(unnamed) / 10.), cov, env.t / TIME_S,
                         u.x / (sx / 2), u.y / (sy / 2), math.sin(u.th), math.cos(u.th), sx / 10., sy / 10.,
                         min(env.r_comm, 5.) / 5. if math.isfinite(env.r_comm) else 1.], peer, oth,
                        [sum(1 for c in k.claims.values() if c[0] == uid) / 3.]])
    if C1 != 'off':                # C1: demand this unit cannot serve, whether its set can, and what its peers are
        extra = np.zeros(OWN_C1, np.float32)
        if C1 == 'on':
            n = N_SCALE
            dem = [sum(1 for o in floor if k.objs[o]['cls'] == t and not fits[t - 1]) / n for t in (1, 2, 3)]
            types = {u.ut} | {ty for m, (ty, _) in k.types.items() if m.split(':')[0] == fam and m not in u.members}
            setcap = [float(any(_can(env, ty, t) for ty in types)) for t in (1, 2, 3)]
            pt = []
            for m in mods[:2]:                                    # (v2 P7: the order above)
                ty = k.types.get(m, (None, 0.))[0];pt += [float(ty is not None and carries(env, ty)), float(ty is not None and _can(env, ty, 3))]
            pt += [0.] * (4 - len(pt))
            extra[:] = dem + setcap + pt
        v = np.concatenate([v, extra])
    return v.astype(np.float32)


OWN = 30 + OWN_C1              # (v2: the unit's type as cap_vec, 4 wide; v1 a one-hot over UTYPES, 7)
RV = 8                         # rendezvous block (6 before the 'predicted' flag; v2: what the two would make, cap_vec)
EX = 6                         # explore block: unseen cells, rank, nearest teammate (last-known or predicted), its age, dx, dy
CF = len(KINDS) + 2 + 6 + 2 + EX + RV + 2 * UCAP + 2 + CF_C1


def compat(total):
    """Use the feature layout an older checkpoint was trained with, given its actor's input width CF + OWN:
    84 = before the C1 features (cf 51), 82/80/79/78 = cf 49/47/46/45 (before sector candidates / teammate features /
    RALLY / the rendezvous 'predicted' flag). Call in the process that builds features, before Actor()."""
    global KINDS, RV, EX, CF, K, CAP, OWN, C1
    if total == CF + OWN:
        return
    cf = total - 33
    if cf not in (51, 49, 47, 46, 45):
        raise ValueError(f'unknown actor input width {total}')
    C1 = 'off';OWN = 33
    if cf != 51:
        CAP = dict(CAP, EXPLORE=4)                            # (before the sector candidates)
        EX = 4 if cf == 49 else 2                             # (49: before dx, dy; 47: before the teammate features)
        if cf in (46, 45):
            KINDS = tuple(k for k in KINDS if k != 'RALLY')
        RV = 6 if cf == 45 else 7
    CF = len(KINDS) + 2 + 6 + 2 + EX + RV + 14 + 2;K = sum(CAP[k] for k in KINDS);assert CF == cf


def candidate(env, uid, c):
    """One candidate's vector (CF)."""
    u = env.units[uid];k = u.know;diag = math.hypot(env.grid.sx, env.grid.sy)
    f = np.zeros(CF, np.float32);i = 0
    f[:len(KINDS)] = _onehot(c['kind'], KINDS);i = len(KINDS)
    d = c.get('dist', 0.);f[i:i + 2] = (min(d, diag) / diag, min(d, 3.) / 3.) if c['kind'] != 'FORM' else (min(c['cost'] / 120., 1.), min(c['cost'] / 60., 1.));i += 2
    if c['kind'] == 'ACQUIRE':
        f[i:i + 3] = _onehot(c['cls'], (1, 2, 3));f[i + 3] = float(c['claimed']);f[i + 4] = min(1., c['age'] / AGE);f[i + 5] = min(1., c['err'] / .1)
    i += 6
    if c['kind'] == 'INSPECT':
        f[i:i + 2] = (c['tries'] / 6., float(c['obj'] == 'goal'))
    i += 2
    if c['kind'] == 'EXPLORE':
        f[i:i + 2] = (c['cells'] / 25., c['rank'] / 4.)
        if EX > 2:                                            # spread out: how near is the nearest known teammate
            near, age = 5., AGE
            for m, (x, y, t) in k.last.items():
                if m in u.members:
                    continue
                pl = k.plan.get(m)
                if pl is not None and pl[3] >= t:
                    x, y = pl[0], pl[1]
                dm = math.dist(c['target'], (x, y))
                if dm < near:
                    near, age = dm, env.t - t
            f[i + 2:i + 4] = (min(near, 5.) / 5., min(1., age / AGE))
        if EX > 4:                                            # where the block lies from the unit (spatial reasoning)
            f[i + 4:i + 6] = ((c['target'][0] - u.x) / env.grid.sx, (c['target'][1] - u.y) / env.grid.sy)
    i += EX
    if c['kind'] == 'RENDEZVOUS':
        m = c['module'];t_m = k.last[m][2]
        surplus = sum(1 for o, r in k.objs.items() if isinstance(o, int) and r['cls'] is not None and r['t'] > t_m)
        mt = k.types.get(m, (env.sys.utype([m]), 0.))[0]               # (v2: what u and m would make docked, not m's letter;
        #                                                                 P7: a module never met alone is its system's one-module type)
        f[i:i + UCAP] = cap_vec(env, env.sys.couple_map.get((u.ut, mt)) or env.sys.couple_map.get((mt, u.ut)))
        f[i + UCAP:i + RV] = (float(m.split(':')[0] == uid.split(':')[0]), min(1., c['age'] / AGE),
                           min(1., surplus / 5.) + .2 * float(k.goal is not None and k.goal['t'] > t_m), float(c.get('predicted', False)))[:RV - 3]
    i += RV
    if c['kind'] in ('COUPLE', 'ACCEPT', 'REJECT'):
        res = c.get('result') or (env.requests.get(uid, {}).get('result'))
        partner = env.units.get(c.get('partner'))
        f[i:i + UCAP] = cap_vec(env, res);f[i + UCAP:i + 2 * UCAP] = cap_vec(env, partner.ut if partner else None)
    elif c['kind'] == 'DECOUPLE':
        a, b = c['into'];f[i:i + UCAP] = cap_vec(env, a);f[i + UCAP:i + 2 * UCAP] = cap_vec(env, b)
    elif c['kind'] == 'FORM':                     # the composition it makes and the one it leaves (v2: capabilities)
        for t in c['target']:
            f[i:i + UCAP] += .5 * cap_vec(env, t)
        for g in c['group']:
            f[i + UCAP:i + 2 * UCAP] += .5 * cap_vec(env, env.units[g].ut)
    i += 2 * UCAP
    f[i] = len(u.cargo) / 3. if c['kind'] == 'DELIVER' else 0.
    f[i + 1] = float(c.get('lead') == uid) if c['kind'] == 'COUPLE' else 0.
    if c['kind'] == 'FORM' and C1 == 'on':        # C1: known boxes the target composition can carry and the group cannot, and the reverse
        now = [env.units[g].ut for g in c['group'] if g in env.units];n = N_SCALE
        boxes = [r['cls'] for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None]
        f[i + 2] = sum(1 for t in boxes if not any(_can(env, ty, t) for ty in now) and any(_can(env, ty, t) for ty in c['target'])) / n
        f[i + 3] = sum(1 for t in boxes if any(_can(env, ty, t) for ty in now) and not any(_can(env, ty, t) for ty in c['target'])) / n
    return f


def candidates(env, uid, cs):
    """At most CAP[kind] candidates per kind (the nearest), their vectors (K x CF) and mask; returns (kept, X, mask)."""
    by = {}
    for c in cs:
        by.setdefault(c['kind'], []).append(c)
    kept = []
    for kind in KINDS:
        kept += sorted(by.get(kind, []), key=lambda c: c.get('dist', 0.))[:CAP[kind]]
    X = np.zeros((K, CF), np.float32);m = np.zeros(K, bool)
    for j, c in enumerate(kept):
        X[j] = candidate(env, uid, c);m[j] = True
    return kept, X, m


CRIT = OWN + 5 + 4 + 9 + NB * 8 + NU * 11 + 2 + 2


def critic(env, uid):
    """Privileged per-agent vector (CRIT): own, the truth left to do, team knowledge, boxes and units around."""
    u = env.units[uid];sx, sy = env.grid.sx, env.grid.sy;n = env._n_truth;fam = uid.split(':')[0]   # (PPO's privileged critic: truth)
    left = [o for o, ob in enumerate(env.objects) if ob['state'] != 'delivered']
    tiers = [sum(1 for o in left if env.objects[o]['cls'] == t) / n for t in (1, 2, 3)]
    team = np.zeros_like(env.grid.occ);goal = 0.;known = set()
    for v in env.units.values():
        team |= v.know.looked;goal = max(goal, float(v.know.goal is not None))
        known |= {o for o, r in v.know.objs.items() if isinstance(o, int) and r['cls'] is not None and r['state'] == 'floor'}
    cov = float((team & env.free_cells).sum() / max(1, env.free_cells.sum()))
    types = np.zeros(len(UTYPES), np.float32)
    for v in env.units.values():
        types[UTYPES.index(v.ut)] += 1. / 3.
    boxes = sorted(left, key=lambda o: math.dist((u.x, u.y), env.objects[o]['xy']))[:NB];B = np.zeros((NB, 8), np.float32)
    for j, o in enumerate(boxes):
        ob = env.objects[o];r = u.know.objs.get(o)
        B[j] = ((ob['xy'][0] - u.x) / sx, (ob['xy'][1] - u.y) / sy, *_onehot(ob['cls'], (1, 2, 3)),
                float(r is not None and r['cls'] is not None), float(o in known), float(ob['state'] == 'aboard'))
    others = sorted((v for v in env.units.values() if v.uid != uid), key=lambda v: math.dist((u.x, u.y), (v.x, v.y)))[:NU]
    U = np.zeros((NU, 11), np.float32)
    for j, v in enumerate(others):
        cap = env.sys.unit(v.ut)['capacity'].get('passage_m', 0.);_, used = _fits(env, v)
        U[j] = ((v.x - u.x) / sx, (v.y - u.y) / sy, *_onehot(v.ut, UTYPES), used.get('passage_m', 0.) / cap if cap else 0.,
                float(v.uid.split(':')[0] == uid.split(':')[0]))
    return np.concatenate([own(env, uid), tiers, [(n - len(left)) / n, sum(1 for o in left if env.objects[o]['state'] == 'aboard') / n],
                           [cov, len(known) / n, goal, 0.], types, [len(env.units) / 6., float('HCA' in [v.ut for v in env.units.values()])],
                           B.ravel(), U.ravel(), [env.t / TIME_S, env.potential()],
                           [min(1., max(0., env.commit.get(f, 0.) - env.t) / 300.) for f in _commit_pair(env, fam)]]).astype(np.float32)

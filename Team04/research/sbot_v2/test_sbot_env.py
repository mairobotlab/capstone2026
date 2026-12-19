"""Checks of the s-bot environment model against the hardware numbers it was built from (systems/sbot.json 'sources')
and of the behaviours that differ from a MASCOT module. v2 P7 (11-23, V2_LOG_KO.md 14): identical robots R1-R3 (unit
types R, RR, RRR), v2 dev worlds; checks 11 and 12 of v1 (a chain coupled in a cut-off spot, v1 dev world 7 and train world
9 at given times) are dropped: their worlds, rules and times were v1's (Env._settle itself is unchanged); 14-15 are new.
Run from research/sbot_v2: /home/leesg17/mascot_work/venv-learn/bin/python -B test_sbot_env.py"""
import math
import sys

import numpy as np

import sbot_env as S
from sbot_env import sim

SYS = S.System(S.SPEC)


def world(boxes, robots, segments=(), start='1+1+1', seed=1, tower=(1.8, 1.8), perm=None, radio=1.):
    """robots: the start places of the chain's robots, front first (named R1, R2, R3, or as perm numbers them)."""
    lay = dict(arena=[4., 4.], segments=[list(s) for s in segments], circles=[], tower=list(tower), seed=7,
               boxes=[dict(x=x, y=y, tier=t, yaw=0., upright=True) for x, y, t in boxes],
               units=[['M1:H', 'M1:C', 'M1:A']], robots={'M1:' + k: list(v) for k, v in zip('HCA', robots)})
    return S.Env(SYS, lay, seed=seed, horizon=2000., comm_range=radio, start=start, share_plans=True, reconfig='primitive', perm=perm)


def run(env, choose, until, k_max=400):
    for _ in range(k_max):
        if until(env) or env.done:
            return
        for uid in env.decision_units():
            env.act(uid, choose(env, uid, env.candidates(uid)))
        env.advance()
    raise AssertionError('not reached: ' + repr(env.log[-5:]))


def pick(kind, **kw):
    def f(env, uid, cs):
        for c in cs:
            if c['kind'] == kind and all(c.get(k) == v for k, v in kw.items()):
                return c
        return next((c for c in cs if c['kind'] in ('ACCEPT',)), None) or dict(kind='WAIT')
    return f


FAR = ((0., 0., 0.), (-1.5, -1.5, 0.), (-1.5, 1.5, 0.))

# 1. free driving: 232 cm in about 15 s (ICRA 2006 p. 2561), 387 cm in about 25 s (p. 1320)
t15, t25 = SYS.run_s(1, 2.32), SYS.run_s(1, 3.87)
assert abs(t15 - 15.) < .3 and abs(t25 - 25.) < .3, (t15, t25)
print(f'1 free driving: 2.32 m in {t15:.2f} s, 3.87 m in {t25:.2f} s')

# 2. a robot connects to a teammate from 50 cm: mean 20.7 s (T-RO 2006 pp. 1123-1124)
env = world([(1.7, -1.7, 1)], ((0., 0., 0.), (-.5, 0., 0.), (-1.5, -1.5, 0.)))    # (an object far off: a world without one ends at once)
run(env, lambda e, u, cs: pick('COUPLE', result='RR', lead='M1:R1')(e, u, cs) if u == 'M1:R2' else pick('ACCEPT')(e, u, cs),
    lambda e: e.stats['couples'] or e.stats['failures'].get('COUPLE_FAILED'))
tc = next(x[0] for x in env.log if x[2] in ('COUPLED',))
assert env.units['M1:R1'].ut == 'RR' and env.units['M1:R1'].members == ['M1:R1', 'M1:R2'], env.units
assert 20.7 + .5 <= tc <= 20.7 + 3., tc
print(f'2 connect to a teammate from 0.5 m: done at {tc:.1f} s (20.7 s + the 0.5 s decision and tick rounding)')

# 3. a robot grips an object from 50 cm: mean 34.9 s (T-RO 2006 p. 1122); only what its group can pull is offered
env = world([(.5, 0., 1), (0., 1., 2), (0., -1., 3)], FAR)
u = env.units['M1:R1'];assert not u.know.objs, 'a green object 0.5 m away and things 1 m away are not seen'
u.know.objs[0] = dict(xy=env.objects[0]['xy'], t=0., cls=1, err=.03, state='floor')
cs = env.candidates('M1:R1')
assert sorted(c['cls'] for c in cs if c['kind'] == 'ACQUIRE') == [1], cs
run(env, pick('ACQUIRE', obj=0), lambda e: e.stats['acquires'] or e.stats['failures'].get('ACQUIRE_FAILED'))
ta = env.t
assert env.stats['acquires'] == 1 and 4.5 + 34.9 <= ta <= 4.5 + 34.9 + 6., (ta, env.log)   # (+ lining up on the record's 3 cm error)
assert not [c for c in env.candidates('M1:R1') if c['kind'] == 'ACQUIRE'], 'one object at a time'
print(f'3 grip from 0.5 m: aboard at {ta:.1f} s (34.9 s + the 4.5 s decision + lining up); then no second object')

# 4. pulling: 3 robots with the 2000 g object, about 207 cm in 25 s; 2 robots with the 813 g object, about 145 cm in 15 s
for start, uid, cls, d, T in ((None, 'M1:R1', 3, 2.07, 25.), ('2+1', 'M1:R1', 2, 1.45, 15.)):
    env = world([(1.5, 1.5, cls)], ((-1.5, 0., 0.), (-1.65, 0., 0.), (-1.8, 0., 0.)), start=start)
    u = env.units[uid];u.cargo = [0];u.option = dict(kind='DELIVER')
    env._plan_travel(u, (u.x + d, u.y), 0.)
    dt = u.motion[-1][1] - u.motion[0][0]
    assert abs(dt - T) < 1., (start, dt)
    print(f'4 pulling: {u.n} robots, class {cls}: {d} m in {dt:.1f} s (share of free speed {env.pull_frac(u)})')

# 5. one gripper opening gives 2 + 1 (the chain's end robot lets go); capability by group size
env = world([(1., 0., 1), (0., 1., 2), (0., -1., 3)], ((0., 0., 0.), (-.15, 0., 0.), (-.3, 0., 0.)), start=None)
u = env.units['M1:R1'];assert u.ut == 'RRR' and [c['into'] for c in env.candidates('M1:R1') if c['kind'] == 'DECOUPLE'] == [('RR', 'R')]
for o in range(3):
    u.know.objs[o] = dict(xy=env.objects[o]['xy'], t=0., cls=env.objects[o]['cls'], err=.03, state='floor')
assert sorted(c['cls'] for c in env.candidates('M1:R1') if c['kind'] == 'ACQUIRE') == [1, 2, 3]
run(env, pick('DECOUPLE', into=('RR', 'R')), lambda e: e.stats['decouples'])
td = env.t
assert sorted((v.ut, tuple(v.members)) for v in env.units.values()) == [('R', ('M1:R3',)), ('RR', ('M1:R1', 'M1:R2'))], env.units
assert 1.75 + .5 <= td <= 1.75 + .5 + 2., td
assert sorted(c['cls'] for c in env.candidates('M1:R1') if c['kind'] == 'ACQUIRE') == [1, 2]
assert sorted(c['cls'] for c in env.candidates('M1:R3') if c['kind'] == 'ACQUIRE') == [1]
print(f'5 one opening: RRR -> RR + R (the end robot) at {td:.1f} s; the pair is offered classes 1-2, the single class 1')

# 6. colours: red (class 2) is seen to 0.7 m, the others to 0.35 m; not through a wall; infrared maps a wall only from 15 cm
env = world([(.6, 0., 2), (0., .6, 1), (0., -.3, 3), (-.3, 0., 1)], FAR)
assert set(env.units['M1:R1'].know.objs) == {0, 2, 3}, env.units['M1:R1'].know.objs.keys()
env = world([(.5, 0., 2), (-.5, 0., 2)], FAR, segments=[(.25, -1., .25, 1.)])
k = env.units['M1:R1'].know
assert 1 in k.objs and 0 not in k.objs, k.objs.keys()
i, j = env.grid.cell_of(.25, 0.)
assert not k.occ[i, j], 'a wall 0.25 m away is beyond the infrared range'
env = world([(1.7, -1.7, 1)], ((.1, 0., 0.), (-1.5, -1.5, 0.), (-1.5, 1.5, 0.)), segments=[(.25, -1., .25, 1.)])
env._lidar()
assert env.units['M1:R1'].know.occ[i, j], 'a wall 0.15 m away is sensed'
print('6 sensing: red seen to 0.7 m, other colours to 0.37 m, nothing behind a wall; a wall enters the map from 0.15 m')

# 7. a mission to its end: the three connected, on the greedy task rule of sim.py's self-check (v2 dev world 0, 1 set)
lay = sim.load_layouts(S.FAST / 'layouts/v2_dev_1set.json')[0]
env = S.make_env(lay, 1, 1., tiers='no3')


def greedy(e, uid, cs):
    return next((c for c in cs if c['kind'] == 'DELIVER'), None) or \
        min((c for c in cs if c['kind'] == 'ACQUIRE' and not c['claimed']), key=lambda c: c['dist'], default=None) or \
        next((c for c in cs if c['kind'] == 'INSPECT' and c['tries'] < 3), None) or \
        next((c for c in cs if c['kind'] == 'EXPLORE'), None) or cs[0]


import time
t0 = time.time();n = 0
while not env.done:
    for uid in env.decision_units():
        env.act(uid, greedy(env, uid, env.candidates(uid)));n += 1
    env.advance()
print(f'7 mission (dev world 0, no class 3, three connected, greedy): success {env.success}, {env.t:.0f} s simulated, '
      f'{n} decisions, {time.time() - t0:.1f} s wall, {env.stats}')
assert env.success, env.stats


# 8. the candidates equal the plain construction: sim.Env.candidates as it is, its EXPLORE part replaced by sim.Env's own
#    loop with B's threshold, claims by member robots as the unit's own (the vectorised sums and the one-block trick
#    change nothing); checked at every decision of two missions
def reference(env, uid):
    out = sim.Env.candidates(env, uid);u = env.units[uid]
    for c in out:
        if c['kind'] == 'ACQUIRE' and c['claimed'] and u.know.claims[c['obj']][0] in u.members:
            c['claimed'] = False
    if out[0]['kind'] in ('ACCEPT', 'REJECT'):
        return out
    kg = env.kgrid(u);g, src = kg.field(env.sys.unit(u.ut)['radius_m'], u.x, u.y);dist = g['cache'][src][0]
    B = env.BLOCK;un = ~u.know.occ & ~u.know.looked & ~u.know.dead;nx, ny = un.shape;blocks = [];ex = []
    for bi in range(0, nx, B):
        for bj in range(0, ny, B):
            c = int(un[bi:bi + B, bj:bj + B].sum())
            if c >= env.sys.s['sensing']['explore_min_cells']:
                cx, cy = env.grid.xy(min(bi + B // 2, nx - 1), min(bj + B // 2, ny - 1))
                i, j = kg.nearest_free(g, cx, cy);d = float(dist[g['idx'][i, j]])
                if math.isfinite(d):
                    blocks.append((c / (1. + d), c, d, (cx, cy), (bi, bj)))
    blocks.sort(reverse=True)
    for k, (score, c, d, xy, blk) in enumerate(blocks[:4]):
        ex.append(dict(kind='EXPLORE', target=xy, cells=c, dist=d, rank=k, block=blk, sector=env.sector(xy)))
    best = {}
    for score, c, d, xy, blk in blocks[4:]:
        best.setdefault(env.sector(xy), (score, c, d, xy, blk))
    for k, (score, c, d, xy, blk) in sorted(best.items()):
        if all(o.get('block') != blk for o in ex):
            ex.append(dict(kind='EXPLORE', target=xy, cells=c, dist=d, rank=4 + k, block=blk, sector=k))
    rest = [c for c in out if c['kind'] != 'EXPLORE']
    return rest[:1] + ex + rest[1:]


n = 0
for f, radio in (('layouts/v2_dev_1set.json', 1.), ('layouts/v2_dev_2set.json', 2.)):
    lay = sim.load_layouts(S.FAST / f)[3];env = S.make_env(lay, 5, radio, tiers='nominal')
    while not env.done:
        for uid in env.decision_units():
            cs = env.candidates(uid)
            assert cs == reference(env, uid), (f, env.t, uid)
            n += 1
            env.act(uid, greedy(env, uid, cs))
        env.advance()
print(f'8 candidates equal the plain construction at all {n} decisions of two missions')

# 9. seeing the goal again is not news: a unit that sees it every second does not cancel a far set-mate's exploring
#    (review 11-19: sim.Env's merge counts a newer goal record as news; before the fix the far unit replanned every second)
lay = dict(arena=[10., 4.], segments=[], circles=[], tower=[4.5, 0.], seed=7, boxes=[dict(x=4.5, y=1.5, tier=1, yaw=0., upright=True)],
           units=[['M1:H', 'M1:C', 'M1:A']], robots={'M1:H': [3.6, 0., 0.], 'M1:C': [-4.5, 0., 0.], 'M1:A': [-4.5, 1.5, 0.]})
env = S.Env(SYS, lay, seed=1, horizon=2000., comm_range=float('inf'), start='1+1+1', share_plans=True, reconfig='primitive')
for _ in range(80):
    for uid in env.decision_units():
        cs = env.candidates(uid)
        env.act(uid, next((c for c in cs if c['kind'] == 'EXPLORE'), cs[0]) if uid == 'M1:R2' else dict(kind='WAIT'))
    env.advance()
assert env.units['M1:R2'].know.goal is not None    # (it learned the goal at the first contact)
done = sum(1 for x in env.log if x[1] == 'M1:R2' and x[2] == 'EXPLORE' and x[3] == 'OK')
n = env.stats['failures'].get('CONTACT', 0)          # (a cancel is not logged: sim.Env._cancel clears the option first)
assert done >= 5 and n <= 2, (done, n, env.stats)
print(f'9 the goal seen again every second by another unit: the far unit finished {done} explorations, {n} cancelled')

# 10. a looked cell's centre is within the range, and a look from a block's centre covers the whole block
R = S.SPEC['sensing']['camera_range_m']
env = world([], FAR)
g = env.grid;rng = np.random.default_rng(0)
for _ in range(300):
    x, y = rng.uniform(-1.7, 1.7, 2)
    (si, sj), m = env.view(float(x), float(y), 0.)
    I, J = np.nonzero(m);d = np.hypot(g.X[si][:, sj][I, J] - x, g.Y[si][:, sj][I, J] - y)
    assert (d <= R + 1e-9).all(), d.max()
bi, bj = 10, 15;cx, cy = g.xy(bi + 2, bj + 2)
(si, sj), m = env.view(cx, cy, 0.);cover = np.zeros(g.occ.shape, bool);cover[si, sj] |= m
assert cover[bi:bi + 5, bj:bj + 5].all(), cover[bi:bi + 5, bj:bj + 5]
print(f'10 looked cells: centres within {R} m (300 random looks); a block centre sees its 25 cells')
# 13. a decision judges the room to grasp on what the unit knows (research log 8.81: with fresh caches the leak test found
#     4 of 312 decisions whose ACQUIRE heading and distance followed walls the unit had not sensed). v2 dev world 0, box 0:
#     a wall the unit does not know on one face's run-in removes that face for the skill, not for the unit's decision;
#     once the unit knows the wall, its decision loses the face too. Moving the true box within the record's error
#     changes nothing for the decision.
env = S.make_env(sim.load_layouts(S.FAST / 'layouts/v2_dev_1set.json')[0], 1000, float('inf'));g = env.grid
u = env.units['M1:R1'];k = u.know;o = 0;ox, oy = env.objects[o]['xy']
k.objs[o] = dict(xy=(ox + .03, oy - .02), t=0., cls=env.objects[o]['cls'], err=.03, state='floor')
dec0, true0 = env.approaches(o, u.ut, known=k), env.approaches(o, u.ut)
th = true0[0];wi, wj = g.cell_of(ox - .35 * math.cos(th), oy - .35 * math.sin(th));W = (slice(wi - 1, wi + 2), slice(wj - 1, wj + 2))
assert not k.occ[W].any() and not g.static[W].any(), (wi, wj)          # (3 x 3 cells: across both the true and the believed line)
g.static = g.static.copy();g.static[W] = True;env._appr = {}
dec1, true1 = env.approaches(o, u.ut, known=k), env.approaches(o, u.ut)
assert th not in true1 and dec1 == dec0, (true0, true1, dec0, dec1)
k.occ = k.occ.copy();k.occ[W] = True
dec2 = env.approaches(o, u.ut, known=k)
assert th not in dec2 and set(dec2) <= set(dec0), (dec0, dec2)
env.objects[o]['xy'] = (ox - .04, oy + .03);env._appr = {}
assert env.approaches(o, u.ut, known=k) == dec2
print(f'13 room to grasp: an unknown wall removes a face for the skill ({len(true0)} -> {len(true1)}) and not for the decision '
      f'({len(dec0)} -> {len(dec1)}); once known, the decision has {len(dec2)}; the true box moved within its error: no change')


import planned  # noqa: E402

# 14. identical robots (v2 P7): names in chain order or renumbered; a set-mate's unit as last heard is the robots met
#     together (the single, after the end robot let go and a contact, believes the pair RR where it stands) whatever the
#     numbers; the set's meeting point is where the chain's front started
for perm in (None, (2, 0, 1)):
    env = world([(1.7, -1.7, 1)], ((0., 0., 0.), (-.15, 0., 0.), (-.3, 0., 0.)), start=None, perm=perm)
    n = ['M1:R%d' % ((i if perm is None else perm[i]) + 1) for i in range(3)]
    assert list(env.units) == [n[0]] and env.units[n[0]].members == n and env.L['units'] == [n], (env.units, env.L['units'])
    run(env, pick('DECOUPLE', into=('RR', 'R')), lambda e: e.stats['decouples'])
    for uid in env.decision_units():
        env.act(uid, dict(kind='WAIT'))
    env.advance()                                         # (contacts)
    b = env.believed_set(n[2])
    assert [(x['ut'], sorted(x['members'])) for x in b] == [('R', [n[2]]), ('RR', sorted(n[:2]))], b
    assert math.dist((b[1]['x'], b[1]['y']), (0., 0.)) < 1e-9 and env.rally_point(n[2]) == (0., 0.), b
env = world([(1.7, -1.7, 1)], ((0., 0., 0.), (1., 1., 0.), (1., 1., 0.)), start='1+1+1', radio=float('inf'))
for uid in env.decision_units():                          # (two single robots at one spot: no collisions are modelled)
    env.act(uid, dict(kind='WAIT'))
env.advance()
assert [x['ut'] for x in env.believed_set('M1:R1')] == ['R', 'R', 'R'] and planned.form_of(env, 'M1:R1') == '1+1+1'
print('14 robots named in chain order or renumbered; the single believes the pair RR at its place; two robots at one spot '
      'stay two; the meeting point is the front\'s start')

# 15. units decide in the order they came about (sim.Env: by uid = robot number); the same under renumbering
for perm in (None, (2, 1, 0)):
    env = world([(1.7, -1.7, 1)], FAR, start='1+1+1', perm=perm)
    env.pending = set(env.units)
    assert env.decision_units() == list(env.units) and [env.units[u].x for u in env.decision_units()] == [0., -1.5, -1.5], env.decision_units()
print('15 decision order: the units\' own order (chain order of their making), not their numbers')
print('all checks passed')

"""Checks of system B's rule model for identical robots (sbot_planned.py, v2 P7, V2_LOG_KO.md 14): one scenario per
executor rule (X1, X2, R1, R4, the regroup decision, the forced regroup, the lost partner, R6, R9, the idle rally) and
the composition vocabulary (start compositions, hold and the rules on s-bot's names), in small hand-made worlds.
Run from research/sbot_v2: /home/leesg17/mascot_work/venv-learn/bin/python -B test_sbot_planned.py"""
import math

import sbot_planned as P  # (first: puts the fastsim modules on the path)
import planned
import sbot_rules as SR
from sbot_env import Env, SPEC, System

SYS = System(SPEC)
LINE = ((0., 0.), (-.15, 0.), (-.3, 0.))          # chain places 0, 1, 2 (front first), as a layout's H, C, A


def world(boxes, places=LINE, start=None, radio=1., tower=(1.8, 1.8), perm=None, sets=1):
    lay = dict(arena=[4., 4.], segments=[], circles=[], tower=list(tower), seed=7,
               boxes=[dict(x=x, y=y, tier=t, yaw=0., upright=True) for x, y, t in boxes], units=[], robots={})
    for k in range(1, sets + 1):
        names = [f'M{k}:{L}' for L in 'HCA'];lay['units'].append(names)
        lay['robots'].update({n: [p[0] + 2.5 * (k - 1), p[1], 0.] for n, p in zip(names, places)})
    return Env(SYS, lay, seed=1, horizon=3000., comm_range=radio, start=start, share_plans=True, reconfig='primitive', perm=perm)


def know(env, uid, o, t=None):
    ob = env.objects[o];t = env.t if t is None else t
    env.units[uid].know.objs[o] = dict(xy=ob['xy'], t=t, t0=t, cls=ob['cls'], err=.03, state='floor')


def step(env, pol, until, k_max=400):
    for _ in range(k_max):
        if until(env):
            return
        for uid in env.decision_units():
            env.act(uid, pol.choose(env, uid, env.candidates(uid)))
        env.advance()
    raise AssertionError('not reached: ' + repr(env.log[-6:]))


def types(env):
    return sorted(u.ut for u in env.units.values())


def owner(env, place, perm=None):
    """The uid of the unit holding the robot that started at chain place `place`."""
    name = f'M1:R{(place if perm is None else perm[place]) + 1}'
    return next(u for u in env.units.values() if name in u.members)


def want_all(pol, env, w):
    for uid in env.units:
        pol._set(env, uid, w)


FAR = ((0., 0.), (-1.5, -1.5), (-1.5, 1.5))

# C0 names, unit types, start compositions (review fix S0): every unit believes the start composition at t = 0, with the
#    robots numbered in chain order or otherwise
for perm in (None, (2, 0, 1)):
    for st, want, tys in ((None, '3', ['RRR']), ('2+1', '2+1', ['R', 'RR']), ('1+1+1', '1+1+1', ['R', 'R', 'R'])):
        env = world([(1.7, -1.7, 1)], start=st, perm=perm)
        assert types(env) == tys and all(planned.form_of(env, uid) == want for uid in env.units), (st, perm, types(env))
    env = world([(1.7, -1.7, 1)], start='2+1', perm=perm)
    pair = next(u for u in env.units.values() if u.n == 2)
    assert pair.members == [f'M1:R{(0 if perm is None else perm[0]) + 1}', f'M1:R{(1 if perm is None else perm[1]) + 1}'], pair.members
assert planned.ladder(env) == ('3', '2+1', '1+1+1')
print('C0 robots R1-R3 in chain order (or renumbered), types R/RR/RRR; starts 3, 2+1 (the front pair), 1+1+1 believed at t = 0')

# X1 3 -> 2+1: the chain's end robot lets go (one opening); 2+1 -> 1+1+1: the pair opens; 3 -> 1+1+1: both in turn
env = world([(1.7, -1.7, 1)]);pol = P.SPlanned(planned.fixed('2+1'))
step(env, pol, lambda e: types(e) != ['RRR'])
assert types(env) == ['R', 'RR'] and env.stats['decouples'] == 1 and env.t <= .5 + 1.75 + 1., (types(env), env.t)
assert owner(env, 2).members == ['M1:R3'] and owner(env, 0).members == ['M1:R1', 'M1:R2'], env.units
t1 = env.t;pol = P.SPlanned(planned.fixed('1+1+1'));want_all(pol, env, '1+1+1')
step(env, pol, lambda e: types(e) == ['R', 'R', 'R'])
assert env.stats['decouples'] == 2 and env.t - t1 <= .5 + 1.75 + 1., env.log
env = world([(1.7, -1.7, 1)]);pol = P.SPlanned(planned.fixed('1+1+1'))
step(env, pol, lambda e: types(e) == ['R', 'R', 'R'])
assert env.stats['decouples'] == 2 and env.stats['couples'] == 0, env.log
print(f'X1 3 -> 2+1: the end robot lets go ({t1:.0f} s); 2+1 -> 1+1+1: the pair opens; 3 -> 1+1+1: both in turn at {env.t:.0f} s')

# X2a 2+1 -> 3: the single robot drives to the pair, the pair waits where it is (in radio contact; out of it: L below)
for perm in (None, (1, 2, 0)):
    env = world([(1.7, -1.7, 1)], ((0., 0.), (-.15, 0.), (-1., .8)), start='2+1', perm=perm, radio=float('inf'))
    pol = P.SPlanned(planned.fixed('3'));pr = owner(env, 0, perm);xy = (pr.x, pr.y)
    step(env, pol, lambda e: types(e) == ['RRR'])
    u = next(iter(env.units.values()))
    assert env.stats['couples'] == 1 and math.dist((u.x, u.y), xy) < .02 and u.members[:2] == pr.members, (env.log, (u.x, u.y), u.members)
print('X2a 2+1 -> 3: the single drives to the pair and joins (the pair stays put), also renumbered')

# X2b 1+1+1 -> 2+1: the two nearest join, the one nearer the set's start waits; the third works on
for perm in (None, (2, 1, 0), (1, 0, 2)):
    env = world([(1.7, -1.7, 1), (-1.75, .9, 1)], ((0., 0.), (-1.6, 1.2), (-.6, .3)), start='1+1+1', perm=perm)
    w0 = owner(env, 0, perm);d0 = owner(env, 2, perm);third = owner(env, 1, perm);xy = (w0.x, w0.y)
    know(env, third.uid, 1)                       # (a tier 1 box near the third: it works on it)
    pol = P.SPlanned(planned.fixed('2+1'))
    step(env, pol, lambda e: types(e) == ['R', 'RR'])
    pr = next(u for u in env.units.values() if u.n == 2)
    assert sorted(pr.members) == sorted(w0.members + d0.members) and pr.members[0] == w0.members[0], pr.members
    assert math.dist((pr.x, pr.y), xy) < .02, ((pr.x, pr.y), xy)
    o = env.units[third.uid].option or {}
    assert any(x[1] == third.uid and x[2] == 'ACQUIRE' for x in env.log) or o.get('then', o).get('kind') == 'ACQUIRE', (env.log, o)
print('X2b 1+1+1 -> 2+1: the nearest two join, the one nearer the start waits; the third pulls its box (any numbering)')

# X2c 1+1+1 -> 3 through 2+1
env = world([(1.7, -1.7, 1)], ((0., 0.), (-1., .8), (-.5, -.6)), start='1+1+1');pol = P.SPlanned(planned.fixed('3'))
seen = []
step(env, pol, lambda e: seen.append(types(e)) or types(e) == ['RRR'])
assert ['R', 'RR'] in seen and env.stats['couples'] == 2, (seen, env.log)
print('X2c 1+1+1 -> 3 through 2+1')

# R1 a single robot pulls a light box it knows and is offered nothing heavier
env = world([(1., 0., 1), (0., 1., 2)], FAR, start='1+1+1');pol = P.SPlanned(planned.hold)
u0 = owner(env, 0).uid;know(env, u0, 0);know(env, u0, 1)
cs = env.candidates(u0);c = pol.choose(env, u0, cs)
assert {x['obj'] for x in cs if x['kind'] == 'ACQUIRE'} == {0} and c['kind'] == 'ACQUIRE' and c['obj'] == 0, c
print('R1 a single robot is offered the light box only')

# R3 every composition is an option from every composition
seen = []
env = world([(1.7, -1.7, 1)], start='2+1');pol = P.SPlanned(lambda e, u, now, opts: seen.append((now, list(opts))) or now)
pol.choose(env, owner(env, 0).uid, env.candidates(owner(env, 0).uid))
assert seen[0] == ('2+1', ['3', '2+1', '1+1+1']), seen
print('R3 from 2+1 the options are', seen[0][1])

# R4 the single of 2+1 relays a box only a pair can pull, once; a light box it pulls itself
env = world([(1.6, -1.6, 2), (1.6, 1.6, 1)], ((-1.5, 0.), (-1.65, 0.), (1., 0.)), start='2+1', radio=1.)
pol = P.SPlanned(planned.hold);want_all(pol, env, '2+1');s = owner(env, 2).uid;pr = owner(env, 0)
env.t = 50.;know(env, s, 0)
c = pol.choose(env, s, env.candidates(s))
assert c['kind'] == 'RENDEZVOUS' and c['module'] in pr.members, c
k = env.units[s].know
for m in pr.members:
    k.last[m] = (-1.5, 0., 60.)
env.t = 70.                                         # (met the pair at 60 s: the box is old news now)
c = pol.choose(env, s, env.candidates(s))
assert c['kind'] != 'RENDEZVOUS', c
del k.objs[0];know(env, s, 1)
c = pol.choose(env, s, env.candidates(s))
assert c['kind'] == 'ACQUIRE' and c['obj'] == 1, c
print('R4 the single relays a pair-only box once, and pulls a light box itself')

# H hold and the redock rule on s-bot's names: apart, a tier 1 known -> stay (a robot pulls it); tier 2 -> 2+1; tier 3 only
#   -> 3; 2+1 with tier 3 only -> 3 (the decision point); 3 -> stay. The rules: S1, A3, D3, SDF, MIX, P0 at t = 0
env = world([(1., 0., 1), (0., 1., 2), (-1., -1., 3)], FAR, start='1+1+1');u0 = owner(env, 0).uid;opts = list(planned.ladder(env))
ans = {}
for name, objs in (('t1', (0, 1, 2)), ('t2', (1, 2)), ('t3', (2,))):
    env.units[u0].know.objs.clear()
    for o in objs:
        know(env, u0, o)
    ans[name] = (planned.hold(env, u0, '1+1+1', opts), planned.hold(env, u0, '2+1', opts), planned.hold(env, u0, '3', opts),
                 planned.redock(env, u0))
assert ans == {'t1': ('1+1+1', '2+1', '3', '1+1+1'), 't2': ('2+1', '2+1', '3', '2+1'), 't3': ('3', '3', '3', '3')}, ans
env.t = 0.
first = {n: r(env, u0, '3', opts) for n, r in SR.RULES.items() if n != 'HOLD'}
assert first == dict(P0='3', S1='2+1', A3='1+1+1', D3='2+1', SDF='2+1', MIX='3',   # v2 P8 (11-23, V2_LOG_KO.md 15): H1's
                     H1none='3', H1split='2+1', H1apart0='1+1+1', FIXsplit='2+1', FIXapart='1+1+1'), first   # arms (M1)
assert planned.d3_rule(env, u0, '2+1', opts) == '3' and SR.apart(.5)(env, u0, '3', opts) == '1+1+1'      # (tier 3 only known)
print('H hold:', ans, '; the rules at t = 0:', first)

# E the moment the boxes known all need three is a decision (planned.events): under hold the pair docks before its
#   search is over; a chooser that keeps 2+1 there (as the learned one may) stays split
for keep in (False, True):
    env = world([(1.6, -1.6, 3), (-1.7, 1.7, 1)], ((0., 0.), (-.15, 0.), (-1., -1.)), start='2+1', radio=float('inf'))
    ch = (lambda e, u, now, o: '2+1' if now == '2+1' else planned.hold(e, u, now, o)) if keep else planned.hold
    pol = P.SPlanned(ch);u0 = owner(env, 0).uid
    pol.choose(env, u0, env.candidates(u0));assert pol.want_of(env, u0) == '2+1'
    env.t = 10.;know(env, u0, 0)
    pol.choose(env, u0, env.candidates(u0))
    assert pol.want_of(env, u0) == ('2+1' if keep else '3') and not env.searched(u0), (keep, pol.rec(env, u0))
print('E tier 3 only known: hold answers 3 at once (search not over), a keeping chooser stays 2+1')

# F forced regroup: search over, nothing to do -- the pair regroups for an unclaimed tier 3 box, not for one another set
#   claimed; a robot apart for a tier 2 box (no robot of 1+1+1 pulls it) asks with fewer units only (hold: 2+1)
for claimed, expect in ((False, '3'), (True, '2+1')):
    env = world([(1.6, -1.6, 3)], ((0., 0.), (-.15, 0.), (-1., -1.)), start='2+1', radio=float('inf'))
    pol = P.SPlanned(lambda e, u, now, o: now if now in o else planned.hold(e, u, now, o))    # (keeps; asked: hold)
    u = owner(env, 0)
    for w in env.units.values():
        w.know.looked[:] = True
    know(env, u.uid, 0);u.know.goal = dict(xy=env.goal_xy, t=0., t0=0., err=.015)
    if claimed:
        u.know.claims[0] = ('M2:R1', 0.)
    want_all(pol, env, '2+1')
    pol.choose(env, u.uid, env.candidates(u.uid))
    assert pol.want_of(env, u.uid) == expect, (claimed, pol.rec(env, u.uid))
env = world([(1.6, -1.6, 2)], FAR, start='1+1+1', radio=float('inf'))
asked = []
pol = P.SPlanned(lambda e, u, now, o: asked.append(list(o)) or (now if now in o else planned.hold(e, u, now, o)))
for w in env.units.values():
    w.know.looked[:] = True
u0 = owner(env, 0).uid;know(env, u0, 0);env.units[u0].know.goal = dict(xy=env.goal_xy, t=0., t0=0., err=.015)
want_all(pol, env, '1+1+1');pol.rec(env, u0)['ev'] = planned.events(env, u0)
pol.choose(env, u0, env.candidates(u0))
assert asked == [['3', '2+1']] and pol.want_of(env, u0) == '2+1', (asked, pol.rec(env, u0))
print('F forced: the pair for an unclaimed tier 3 (not a claimed one); a robot apart for a tier 2, asked [3, 2+1] -> 2+1')

# L lost partner (E1's equivalent): 2+1 -> 3, the single out of radio. The pair (waiter) does the work it has; with none it
#   goes toward where it believes the single is, gives that place up once there with nobody, then goes to the start
env = world([(-1.2, 0., 1)], ((0., 0.), (-.15, 0.), (1.5, 1.5)), start='2+1', radio=.5)
pol = P.SPlanned(planned.fixed('3'));pr = owner(env, 0);s = owner(env, 2)
pol._set(env, pr.uid, '3');know(env, pr.uid, 0)
c = pol.choose(env, pr.uid, env.candidates(pr.uid))
assert c['kind'] == 'ACQUIRE' and c['obj'] == 0, c
del pr.know.objs[0]
c = pol.choose(env, pr.uid, env.candidates(pr.uid))
assert c['kind'] == 'RENDEZVOUS' and c['module'] in s.members, c
pr.x, pr.y = 1.4, 1.4;s.x, s.y = -1.5, -1.5                       # (there; the single went elsewhere, unheard)
c = pol.choose(env, pr.uid, env.candidates(pr.uid))
assert c['kind'] == 'RALLY', c
pr.x, pr.y = 0., 0.
c = pol.choose(env, pr.uid, env.candidates(pr.uid))
assert c['kind'] == 'WAIT', c
print('L the waiter out of radio: its work first, then toward the single, given up there, then the start')

# E2 (review fix, shared layer): a join under way is locked -- the driver's COUPLE locks its record, and a teammate's newer
#   record wanting otherwise does not reverse it on contact
env = world([(1.7, -1.7, 1)], ((0., 0.), (-1., 1.), (-.5, 0.)), start='1+1+1', radio=float('inf'))
pol = P.SPlanned(planned.hold);want_all(pol, env, '2+1');w0, th, dr = owner(env, 0).uid, owner(env, 1).uid, owner(env, 2).uid
for uid in env.units:
    pol.rec(env, uid)['ev'] = planned.events(env, uid)
c = pol.choose(env, dr, env.candidates(dr))
assert c['kind'] == 'COUPLE' and c['lead'] == w0 and c['result'] == 'RR' and 'lock' in pol.rec(env, dr), (c, pol.rec(env, dr))
env.t = 5.;pol._set(env, th, '1+1+1');env._contacts()
assert pol.want_of(env, dr) == '2+1', pol.rec(env, dr)
print('E2 the driver of a join locks it (COUPLE to the waiter); a newer different want of the third does not reverse it '
      f'(the unlocked waiter took the newer want: {pol.want_of(env, w0)}, as E2 merges for MASCOT)')

# R6 which boxes: no 'hold' plan
env = world([(1., 0., 1), (0., 1., 2), (-1., 0., 1)])
for o in range(3):
    know(env, 'M1:R1', o)
env.units['M1:R1'].know.goal = dict(xy=env.goal_xy, t=0., t0=0., err=.015)
seen = []
pol = P.SPlanned(planned.hold, allocator=lambda e, uid, opts: seen.append(opts) or None)
pol.choose(env, 'M1:R1', env.candidates('M1:R1'))
assert seen and len(seen[0]) > 2 and not any(p and p.get('hold') for p in seen[0]), seen
print(f'R6 which boxes: {len(seen[0]) - 1} plans, none held')

# R9 a stay and a change decided at the same second: after a contact both want the change; two changes: the more docked
env = world([(1.7, -1.7, 1)], ((0., 0.), (-.15, 0.), (.5, .5)), start='2+1', radio=1.)
pol = P.SPlanned(planned.hold);env.t = 100.;pr, s = owner(env, 0).uid, owner(env, 2).uid
pol._set(env, s, '2+1');pol.rec(env, s)['t'] = 100.     # (a stay at 100 s)
pol._set(env, pr, '3')                                    # (a change at 100 s)
env._contacts()
assert pol.want_of(env, s) == pol.want_of(env, pr) == '3', (pol.rec(env, s), pol.rec(env, pr))
env = world([(1.7, -1.7, 1)], FAR, start='1+1+1', radio=float('inf'));pol = P.SPlanned(planned.hold);env.t = 100.
a, b = owner(env, 0).uid, owner(env, 1).uid
pol._set(env, a, '2+1');pol._set(env, b, '3')
env._contacts()
assert pol.want_of(env, a) == pol.want_of(env, b) == '3', (pol.rec(env, a), pol.rec(env, b))
print('R9 a change outranks a stay of the same second; of two changes the more docked')

# claims: a box claimed by a robot now in the unit is the unit's own
env = world([(1., 0., 1)], ((0., 0.), (-1.5, -1.5), (-.15, 0.)), start='2+1')
pr = owner(env, 0);know(env, pr.uid, 0);pr.know.claims[0] = (pr.members[1], 0.)
assert [x['claimed'] for x in env.candidates(pr.uid) if x['kind'] == 'ACQUIRE'] == [False]
pr.know.claims[0] = ('M2:R1', 0.)
assert [x['claimed'] for x in env.candidates(pr.uid) if x['kind'] == 'ACQUIRE'] == [True]
print('claims: a member robot\'s claim is the unit\'s own, another set\'s is not')

# I idle rally: a unit with nothing to do and no set-mate in radio contact goes to the set's start; in contact it waits
env = world([], ((1., 1.), (-1.5, -1.5), (1.5, -1.5)), start='1+1+1', radio=.5);pol = P.SPlanned(planned.hold)
for w in env.units.values():
    w.know.looked[:] = True
u0 = owner(env, 1).uid                              # (the set's start: where the chain's front robot started, (1, 1))
c = pol.choose(env, u0, env.candidates(u0))
assert c['kind'] == 'RALLY' and c['target'] == (1., 1.), c
env.r_comm = float('inf')
assert pol.choose(env, u0, env.candidates(u0))['kind'] == 'WAIT'
print('I idle rally: to the start out of radio, waits in contact')
print('all rule-model checks passed')

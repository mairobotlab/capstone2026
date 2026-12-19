"""Gates before learning on the fast simulator (Learning-Framework-Structural-Audit-KO.md, section 6).

G1 communication and knowledge layer: merge within one tick in radio range and never out of it, relay over hops with
alignment error growing per hop, a received box record and a received goal are enough to acquire and deliver, news
interrupts an interruptible option, coupling needs physical proximity whatever the radio, peers' last-known poses only
change on contact. White-box checks on hand-made layouts (empty arena). Usage: gates.py g1
"""
import math
import sys

from sim import Env, System, HERE

SPEC = HERE / 'systems/mascot.json'


def layout(trains, boxes=(), tower=(2.5, 2.5), arena=(8., 8.)):
    """trains: {family: (x, y, heading)} docked H-C-A trains; boxes: [(x, y, tier)]."""
    robots, units = {}, []
    for f, (x, y, th) in trains.items():
        ms = [f'{f}:H', f'{f}:C', f'{f}:A']
        for k, m in enumerate(ms):
            robots[m] = (x - .15 * k * math.cos(th), y - .15 * k * math.sin(th), th)
        units.append(ms)
    return dict(seed=0, arena=list(arena), robots=robots, units=units, segments=[], circles=[], suspects=[],
                boxes=[dict(x=x, y=y, tier=t, yaw=0., upright=True) for x, y, t in boxes], tower=tower)


def env(lay, r=1.):
    e = Env(System(str(SPEC)), lay, seed=0, horizon=600., comm_range=r)
    e.pending.clear()                      # the test drives the units itself
    e._next_lidar = 1e9                    # no lidar: what a unit knows is only what the test gives it
    return e


def record(e, uid, o):
    ob = e.objects[o]
    e.units[uid].know.objs[o] = dict(xy=ob['xy'], t=e.t, cls=ob['cls'], err=.015, state='floor')


def tick(e, n=1):
    for _ in range(n):
        e.t += 1.;e._contacts()


def run_option(e, uid, c, limit=600):
    """Act c for uid and advance until uid decides again (other units hold still)."""
    e.act(uid, c);e._next_lidar = 1e9
    for _ in range(limit):
        e.pending.discard(next(iter(set(e.units) - {uid}), None))
        e.advance()
        if uid in e.pending or e.done:
            return
    raise AssertionError('option did not end')


def g1():
    out = []
    # 1 merge in range within one tick, never out of range
    for d, expect in ((.8, True), (3., False)):
        e = env(layout({'M1': (0., 0., 0.), 'M2': (0., d, 0.)}, boxes=[(-3., -3., 1)]))
        record(e, 'M1:H', 0);tick(e)
        assert (0 in e.units['M2:H'].know.objs) == expect, (d, e.units['M2:H'].know.objs)
    out.append('merge: 1 tick in range, none at 3 m')
    # 2 relay over two hops; alignment error grows per hop; last-known poses only on contact
    e = env(layout({'M1': (-3., 0., 0.), 'M2': (-2.4, 0., 0.), 'M3': (3., 0., 0.)}, boxes=[(-3., -3., 1)]))
    record(e, 'M1:H', 0);tick(e)
    k2, k3 = e.units['M2:H'].know, e.units['M3:H'].know
    assert 0 in k2.objs and 0 not in k3.objs
    assert 'M1:H' not in k3.last and k2.last['M1:H'][2] == e.t       # other sets' poses: known only from contacts
    u2 = e.units['M2:H'];u2.x = 2.4;tick(e)
    assert 0 in k3.objs and k3.objs[0]['err'] > k2.objs[0]['err'] > .015, (k2.objs[0], k3.objs[0])
    a = e.sys.s['communication']['align_sigma_m']
    assert abs(k3.objs[0]['err'] - (.015 + 2 * a)) < 1e-9 and k3.last['M1:H'][2] == 1.  # relayed: M1 as M2 last saw it
    out.append('relay: 2 hops, err %.3f m, peer pose relayed with its time' % k3.objs[0]['err'])
    # 3 a received box record is enough to acquire it (M2 never sensed it)
    e = env(layout({'M1': (-3., 2., 0.), 'M2': (-3., 2.8, 0.)}, boxes=[(1.5, -2., 1)]))
    record(e, 'M1:H', 0);tick(e)
    cs = [c for c in e.candidates('M2:H') if c['kind'] == 'ACQUIRE']
    assert cs, 'no ACQUIRE from a received record'
    u2 = e.units['M2:H'];u2.x, u2.y = -3., -1.;tick(e)                    # out of M1's range: no further help
    e.sys.s['acquire']['success'] = 1.
    run_option(e, 'M2:H', cs[0])
    assert e.units['M2:H'].cargo == [0], (e.units['M2:H'].cargo, e.log[-3:])
    out.append('acquire from a received record: ok')
    # 4 a received goal is enough to deliver
    e = env(layout({'M1': (2., 2., 0.), 'M2': (2., 2.8, 0.)}, boxes=[(-3., -3., 1)], tower=(3., 3.)))
    e.units['M1:H'].know.goal = dict(xy=e.goal_xy, t=0., err=.015)
    e.units['M2:H'].cargo = [0];e.objects[0].update(state='aboard', holder='M2:H');e._update_map()
    assert not [c for c in e.candidates('M2:H') if c['kind'] == 'DELIVER']
    tick(e)
    cs = [c for c in e.candidates('M2:H') if c['kind'] == 'DELIVER']
    assert cs, 'no DELIVER from a received goal'
    e.sys.s['release']['success'] = 1.
    run_option(e, 'M2:H', cs[0])
    assert e.objects[0]['state'] == 'delivered' and e.success, e.objects[0]
    out.append('deliver to a received goal: ok')
    # 5 news interrupts an interruptible option; coverage alone does not
    e = env(layout({'M1': (0., 0., 0.), 'M2': (-3., -3., 0.)}, boxes=[(3., -3., 1)]), r=1.)
    ex = next(c for c in e.candidates('M2:H') if c['kind'] == 'EXPLORE')
    e.act('M2:H', ex);e.pending.clear()
    while e.units['M2:H'].option['kind'] == 'PLAN':
        e.t += 1.;[e._phase_done(u, u.phases[0]) for u in list(e.units.values()) if u.phases and u.phases[0]['end'] <= e.t]
    record(e, 'M1:H', 0);e.units['M1:H'].know.looked[:5, :5] = True
    u1 = e.units['M1:H'];u2 = e.units['M2:H'];u1.x, u1.y = u2.x, u2.y + .5;tick(e)
    assert 'M2:H' in e.pending and e.stats['failures'].get('CONTACT', 0) == 1, (e.pending, e.stats['failures'])
    out.append('news interrupts EXPLORE: ok')
    # 6 coupling needs physical proximity whatever the radio
    for d, expect in ((3., False), (.6, True)):
        e = env(layout({'M1': (0., 0., 0.)}), r=math.inf)
        dec = next(c for c in e.candidates('M1:H') if c['kind'] == 'DECOUPLE' and tuple(c['into']) == ('H', 'CA'))
        e.act('M1:H', dec);e.pending.clear()
        for _ in range(30):
            e.t += 1.
            for u in list(e.units.values()):
                while u.uid in e.units and u.phases and u.phases[0]['end'] <= e.t:
                    e._phase_done(u, u.phases[0])
        e.pending.clear();ca = e.units['M1:C'];ca.x = e.units['M1:H'].x - d
        has = any(c['kind'] == 'COUPLE' for c in e.candidates('M1:C'))
        assert has == expect, (d, has)
    out.append('couple offered at 0.6 m, not at 3 m (radio inf)')
    # 7 any sequence of choices keeps the units consistent (a uniform random policy on dev layouts, both radios)
    import random
    from sim import load_layouts
    lays = load_layouts(HERE / 'layouts/dev_b10_6to7.5.json');n = 0
    for i in range(12):
        for r in (1., math.inf):
            e = Env(System(str(SPEC)), lays[i], seed=500 + i, horizon=1500., comm_range=r);rnd = random.Random(i);mods = sum(v.n for v in e.units.values())
            while not e.done:
                for uid in e.decision_units():
                    e.act(uid, rnd.choice(e.candidates(uid)));n += 1
                    for k, v in e.units.items():
                        assert k == v.members[0] and v.ut == ''.join(m.split(':')[1] for m in v.members), (k, v.ut, v.members)
                    assert sum(v.n for v in e.units.values()) == mods
                e.advance()
    out.append('random choices keep units consistent: %d decisions, 24 episodes' % n)
    return out


def g4b(beta=None, margin=.25):
    """Shaping must not pay a policy that never delivers: the potential reachable with nothing aboard (full coverage,
    the goal known, every object named by a unit able to carry it) times the shaping weight beta must stay below
    margin x the failure penalty (the timeout's -1). beta=1 broke this (0.85 vs 1: form_nom/no3 collapsed into
    exploring without carrying); the learner's default is set from this bound."""
    from sim import Env as E
    w = dict(cov=.3, goal=.1, detected=.05, known=.2, capable=.2)   # Env.INFO: the terms reachable without carrying
    nodeliver = w['cov'] + w['goal'] + w['detected'] + w['known'] + w['capable']   # (the carrying part needs real loads)
    out = []
    for b in ((beta,) if beta is not None else (1., .2)):
        ok = b * nodeliver < margin
        out.append(('PASS' if ok else 'FAIL') + f' beta {b}: no-delivery potential {b * nodeliver:.2f} vs {margin} x failure penalty')
    return out


if __name__ == '__main__':
    which = sys.argv[1] if len(sys.argv) > 1 else 'g1'
    for line in dict(g1=g1, g4b=g4b)[which]():
        print(line if which == 'g4b' else 'PASS ' + line)

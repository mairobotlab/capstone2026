"""sim2sim: the fast simulator's learned team policy (policy.TeamPolicy) driving the mission stack -- mission.Mission
units and m2's reconfigurations, the same code in the 2D world (mission2d.Arena2D) and in MuJoCo (the ROS mission
node) -- in place of B0's decisions (Mission.decide, compose.choose).

At each decision of a unit the team's shared knowledge (one MASCOT: its units share the map and the objects, B0) is
mirrored into a fast-simulator state (Mirror: the world's walls and furniture, the boxes and the tower where the
mission believes them, the units where it believes them, what they carry, the floor the camera looked at); the policy
chooses on the mirror as it was trained to, and the choice runs as the mission's own action:

    ACQUIRE o   Mission.load(o)         DELIVER     Mission.deliver(tower)     INSPECT o   Mission.inspect(o)
    EXPLORE     Mission.explore_step()  RENDEZVOUS  go next to that module     RALLY       go to the start
    WAIT        stand 10 s              FORM T      leave the phase; m2.split / merge / regroup / regroup3 to T

Only the compositions m2 can make are offered (H-C-A, H-A + C, H + C + A). Usage (2D): sim2sim.py <ckpt.pt>
<layouts.json> [n]: each layout's MuJoCo world (from its seed, trials.mission_world) run in the 2D world with the
learned policy and with B0's planner, judged on the truth."""
import copy
import math
import sys
import threading

import numpy as np

import worlds
from sim import Env, System, Knowledge as FKnow, HERE

NAMES = {'head': 'M1:H', 'chest': 'M1:C', 'abdomen': 'M1:A', 'head2': 'M2:H', 'chest2': 'M2:C', 'abdomen2': 'M2:A'}
GIVE_UP = 6                                      # (mission.GIVE_UP: load failures + refusals after which B0 sets a box aside)
FORMS = {('HCA',): 'HCA', ('C', 'HA'): 'HA+C', ('A', 'C', 'H'): 'H+C+A'}
WAIT_S = 10.
COOL_S = 60.                                     # (couple.form_cooldown_s)


def _tf(T, xy):
    c, s = math.cos(T[2]), math.sin(T[2]);return (T[0] + c * xy[0] - s * xy[1], T[1] + s * xy[0] + c * xy[1])


class Mirror:
    """The team's belief as a fast-simulator state. layout: worlds.from_world(world) (its static map is used; its
    boxes and tower are not); T: the mission's map frame in the world (identity in the 2D world, where the map is the
    world; the head's start pose under ROS, where the map starts at the head). head: the set's head (ROS name).

    Two sets (10-31): the other set's units are in the mirror where this set last met them within radio range (the
    team's link: mission_node.TeamLink.contact, their message then), or where they started if never, and only what
    was met is known of them (k.last, k.types: as the fast simulator's contacts pass it)."""

    def __init__(self, layout, spec, T=(0., 0., 0.), head='head'):
        self.L, self.spec, self.T, self.head = layout, spec, T, NAMES[head]
        self.rally = tuple(layout['robots'][self.head][:2])  # the set's start (its head's), world: the agreed meeting point
        self.t0 = None              # the mission clock at its first decision: the fast simulator's t = 0 (11-01: MuJoCo's
                                    # first decision comes ~4.6 s into the run, so the start flag (compose.state) and
                                    # split_once's start (env.t == 0) never held there; the 2D world starts at 0)

    def build(self, team):
        m0 = team.first;kb = m0.kb;t = max(u.train.now() for u in team.live)
        if self.t0 is None:
            self.t0 = t
        t -= self.t0
        mine = [c for u in team.live for c in u.carried]
        objs = [o for o in kb.objects if o['kind'] in ('box', 'unknown') and o.get('state') not in ('laid', 'at_tower')
                and (o.get('state') != 'aboard' or any(o is c for c in mine))]   # (aboard another set: gone, below)
        tower = kb.tower()
        lay = dict(self.L)
        lay['boxes'] = [dict(x=_tf(self.T, o['xy'])[0], y=_tf(self.T, o['xy'])[1], tier=o.get('tier') or 1,
                             yaw=float(o.get('face', 0.)) + self.T[2], upright=bool(o.get('standing', True))) for o in objs]
        lay['tower'] = _tf(self.T, tower['xy']) if tower is not None else (1e3, 1e3)   # (unknown: off the map)
        robots, units = {}, []
        for u in team.live:
            ms = [NAMES[r] for r in u.members];units.append(ms)
            x, y, th = u.loc.pose[:3];X, Y = _tf(self.T, (x, y))
            for i, r in enumerate(ms):                # (members behind the head on its axis: the fast simulator's pitch)
                robots[r] = (X - i * .15 * math.cos(th + self.T[2]), Y - i * .15 * math.sin(th + self.T[2]), th + self.T[2])
        fam = self.head.split(':')[0];met = getattr(getattr(team, 'link', None), 'contact', {})
        for d in met.values():                          # the other sets where last met
            for v in d['units']:
                ms = [NAMES[r] for r in v['members']];units.append(ms)
                robots.update({r: (*xy, 0.) for r, xy in zip(ms, v['robots'])})
        for ms in self.L['units']:                      # (never met: where they started)
            if ms[0].split(':')[0] != fam and not any(m in robots for m in ms):
                units.append(list(ms));robots.update({m: tuple(self.L['robots'][m]) for m in ms})
        lay['robots'], lay['units'] = robots, units
        env = Env(System(self.spec), lay, seed=0, horizon=7200., comm_range=float('inf'), share_plans=True, reconfig='form')
        env.t = t;env.n_objects = kb.n;idx = {}
        k = FKnow(env.grid.occ.shape)
        for i, o in enumerate(objs):
            idx[i] = o;aboard = o.get('state') == 'aboard'
            env.objects[i].update(state='aboard' if aboard else 'floor', shade=None)
            gave_up = o.get('skip') or o.get('fails', 0) + o.get('refused', 0) >= GIVE_UP   # (B0 cannot act on it now)
            if not aboard and not gave_up:              # what B0 learned of it travels with it: its looks, from where
                k.objs[i] = dict(xy=env.objects[i]['xy'], t=t, cls=o.get('tier') if o['kind'] == 'box' else None, err=.03, state='floor',
                                 tries=o.get('tries', 0), views=tuple(v + self.T[2] for v in o.get('views', ())))
        if tower is not None:
            k.goal = dict(xy=lay['tower'], t=t, err=.03)
        g = m0.loc.grid;inv = (-self.T[0] * math.cos(self.T[2]) - self.T[1] * math.sin(self.T[2]),
                                self.T[0] * math.sin(self.T[2]) - self.T[1] * math.cos(self.T[2]), -self.T[2])
        X, Y = env.grid.X, env.grid.Y;c, s = math.cos(inv[2]), math.sin(inv[2])
        mx, my = inv[0] + c * X - s * Y, inv[1] + s * X + c * Y   # fast cells' centres in the mission's map frame
        ij = np.floor((np.stack([mx, my], -1) - g.origin) / g.res).astype(int)
        ok = (ij[..., 0] >= 0) & (ij[..., 1] >= 0) & (ij[..., 0] < m0.looked.shape[0]) & (ij[..., 1] < m0.looked.shape[1])
        k.looked[ok] = m0.looked[ij[..., 0][ok], ij[..., 1][ok]]
        for u in env.units.values():
            for r in u.members:
                if r.split(':')[0] == fam:
                    k.last[r] = (u.x, u.y, t);k.types[r] = (u.ut, t)
        for d in met.values():                          # (what is known of the others: as they were when met)
            for v in d['units']:
                ms = [NAMES[r] for r in v['members']]
                for r, xy in zip(ms, v['robots']):
                    tm = max(0., d['t'] - self.t0);k.last[r] = (*xy, tm);k.types[r] = (env.sys.utype(ms), tm)
        for mu in team.live:
            uid = NAMES[mu.members[0]];fu = env.units[uid]
            if getattr(mu, 'acting', None) and mu is not getattr(team, 'deciding', None):
                fu.option = dict(kind='BUSY');env.pending.discard(uid)   # (its action runs on: no FORM takes it)
            fu.cargo = [i for i, o in idx.items() if any(o is c for c in mu.carried)]
            for i in fu.cargo:
                env.objects[i]['holder'] = uid
        done = [o for o in kb.objects if o['kind'] == 'box' and o.get('state') in ('laid', 'aboard')]   # (mine and theirs)
        for j, o in enumerate(done):                   # boxes laid or aboard: named, gone from the floor (what is still
            k.objs[f'done{j}'] = dict(xy=_tf(self.T, o['xy']), t=t, cls=o.get('tier'), err=.03, state='gone')   # to find)
        if env.ring and tower is not None:             # the lines laid at the tower block the bearings near them (ring.py):
            lines = []                                 # boxes laid along one bearing (within 10 deg) are one line
            for o in [o for o in done if o.get('state') == 'laid']:
                b = math.atan2(_tf(self.T, o['xy'])[1] - lay['tower'][1], _tf(self.T, o['xy'])[0] - lay['tower'][0])
                ln = next((ln for ln in lines if abs((ln[0] - b + math.pi) % (2 * math.pi) - math.pi) < math.radians(10.)), None)
                if ln is None:
                    lines.append([b, [o.get('tier') or 1]])
                else:
                    ln[1].append(o.get('tier') or 1)
            env.laid = [(b, tuple(sorted(t_, reverse=True))[:3], 3 if 3 in t_ else 2) for b, t_ in lines]
        for u in env.units.values():
            u.know = k.copy()
        env._update_map();env.rally_point = lambda uid: self.rally
        appr = env.approaches                               # where the fast simulator finds no room to line up, the box's
        env.approaches = lambda o, ut: [t for t in appr(o, ut) if t is not None] or \
            [lay['boxes'][o]['yaw'] + k * math.pi / 2 for k in range(4)]   # four faces: whether it can be approached is
                                                            # B0's to find (its planner; its load failures take the box out)
        B = env.BLOCK
        for bi, bj in getattr(team, 'dead_blocks', ()):     # blocks an EXPLORE went to look at: what is still unseen there
            for u in env.units.values():                    # is not to be seen from where the unit can stand (as the fast
                u.know.dead[bi:bi + B, bj:bj + B] |= ~u.know.looked[bi:bi + B, bj:bj + B]   # simulator marks it)
        env.cool[fam] = getattr(team, 'no_form_until', 0.) - self.t0   # (a reconfiguration m2 could not make: the fast
                                                                # simulator's FORM cooldown before the next try)
        return env, idx


class Learned:
    """The policy's decisions for the team's units (Mission.decide replaced): ask(m) -> the action to run, as decide
    returns it; a FORM sets team.want and returns an action that does nothing."""

    def __init__(self, tp, mirror, team):
        self.tp, self.mirror, self.team, self.lock = tp, mirror, team, threading.Lock()
        self.log = []

    def _to_map(self, xy):
        T = self.mirror.T;c_, s_ = math.cos(-T[2]), math.sin(-T[2]);dx, dy = xy[0] - T[0], xy[1] - T[1]
        return (c_ * dx - s_ * dy, s_ * dx + c_ * dy)

    def _explore(self, m, xy, blk):
        from mascot_mission.plan import facing_align, leaving, viewing
        res = m.nav.go(None, None, m.objects, update=lambda: (leaving(viewing(xy, apart_deg=0.)), facing_align(xy, m.body)))
        if res['ok'] and res['legs'] == 0:
            m.stand()                                       # (arrived at once: look here)
        if not hasattr(self.team, 'dead_blocks'):
            self.team.dead_blocks = set()
        self.team.dead_blocks.add(blk)
        if not res['ok']:
            m.train.spend(WAIT_S)

    def decide(self, m):
        act = self._decide(m)

        def run():
            m.acting = True
            try:
                return act()
            finally:
                m.acting = False
        return run

    def _decide(self, m):
        with self.lock:
            self.team.deciding = m
            env, idx = self.mirror.build(self.team);uid = NAMES[m.members[0]]
            cs = [c for c in env.candidates(uid) if c['kind'] != 'FORM' or tuple(sorted(c['target'])) in FORMS]
            c = self.tp.choose(env, uid, cs, 'greedy', None)
        self.log.append((round(m.train.now(), 1), m.name, c['kind'], c.get('obj', c.get('module', c.get('target')))))
        kb, k = m.kb, c['kind']
        if k == 'FORM':
            self.team.want = FORMS[tuple(sorted(c['target']))];return lambda: None
        if k == 'ACQUIRE':
            return lambda: m.load(idx[c['obj']])
        if k == 'DELIVER':
            return lambda: m.deliver(kb.tower())
        if k == 'INSPECT':
            o = idx.get(c['obj']) if c['obj'] != 'goal' else None
            return (lambda: m.inspect(o)) if o is not None else (lambda: m.explore_step())
        if k == 'EXPLORE':                                  # go where HEAD's camera sees the block's middle, look
            xy, blk = self._to_map(c['target']), tuple(c['block'])
            return lambda: self._explore(m, xy, blk)
        if k in ('RENDEZVOUS', 'RALLY'):
            mxy = self._to_map(c['target'])
            return lambda: _go_near(m, mxy)
        return lambda: m.train.spend(WAIT_S)


def _go_near(m, xy, r=.3):
    """Go where the head (members[0], the point the mirror and the policy see) is within r of xy (map frame),
    keeping clear of what the mission keeps clear of."""
    off = m.body.head_offset()
    goal = lambda p, X, Y, A: np.hypot(X + off * np.cos(A) - xy[0], Y + off * np.sin(A) - xy[1]) <= r
    res = m.nav.go(goal, None, m.objects)
    if not res['ok']:
        m.train.spend(WAIT_S)


def run_learned(team, m, learned):
    """The phases of run_planned, with the policy deciding inside each (every unit's Mission.decide) and asking for
    the next composition (team.want): H-C-A as one Mission; H-A + C and H + C + A, each unit in its own thread
    (world.together); a FORM ends the phase and m2 makes the composition. Returns (why, the last Mission or None)."""
    from mascot_mission.m2 import split, merge, regroup, regroup3
    form, units = 'HCA', [m]
    for u in team.live:
        u.decide = lambda u=u: learned.decide(u)
    while True:
        team.want = None
        whys = _phase(team, units)
        want = team.want
        if want not in (None, form) and any(u.carried for u in units):   # (a box came aboard after the FORM was chosen:
            continue                                                       #  no reconfiguration with cargo; go on)
        if want is None or want == form:
            return next((w for w in whys.values() if w), 'phase ended'), units[0]
        cool = lambda: setattr(team, 'no_form_until', max(u.train.now() for u in team.live) + COOL_S)
        if form == 'HCA':
            got = split(team, units[0], three=want == 'H+C+A')
            if got is None:                           # no room to split here: go on docked (and not ask again at once)
                cool();continue
            units, form = list(got), want
        elif form == 'HA+C' and want == 'HCA':
            got = merge(team, *units)
            if got is None:
                return 'merge failed', None
            cool()
            units, form = [got], 'HCA'
        elif form == 'H+C+A':
            mh, mc, ma = units
            got = regroup3(team, mh, mc, ma) if want == 'HCA' else regroup(team, mh, ma)
            if got is None:
                return 'regroup failed', None
            units, form = ([got] if want == 'HCA' else [got, mc]), want
        else:
            cool();continue                           # (no way from here to there in m2: go on as it is)
        for u in team.live:
            u.decide = lambda u=u: learned.decide(u)


def _phase(team, units):
    """Every unit steps (its Mission.step: the policy's decide) until the mission ends or a FORM is asked for."""
    world, out = team.world, {}
    if len(units) == 1:
        m = units[0]
        while team.want is None:
            why = m.step()
            if why:
                out[m.name] = why;break
        return out

    def run(m):
        try:
            world.begin(m.train);m.train.turn()
            while team.want is None:
                why = m.step()
                if why:
                    out[m.name] = why
                    if why.startswith('all laid') or 'time limit' in why:
                        team.want = team.want or 'done'
                    return
        except BaseException as e:
            out['error'] = e
        finally:
            world.done(m.train)
    with world.together([u.train for u in units]):
        ths = [threading.Thread(target=run, args=(u,), daemon=True) for u in units]
        for th in ths:
            th.start()
        for th in ths:
            th.join()
    if 'error' in out:
        raise out['error']
    if team.want == 'done':
        team.want = None
    return out


def load_head(path):
    """A composition head (option C) from head_train's .pt or its .npz export: a callable head(S, C) -> q."""
    import policy
    if str(path).endswith('.npz'):
        ck = policy.load_npz(path)
    else:
        import torch
        ck = torch.load(path, map_location='cpu')
        ck = dict(ck, struct={k: v.numpy() for k, v in ck['struct'].items()})
    import compose
    return policy._NpHead(ck['struct'], ck.get('s_temp', 30.), ck['struct']['q.0.weight'].shape[1] - compose.SD)


def learned_choose(team, head, spec, layout, T=(0., 0., 0.), set_head='head'):
    """Option C: compose.choose's place in m2.run_planned -- at its events the learned head picks the team (H-C-A or
    H-A + C) on the mirrored belief, as planned.HeadChooser does in the fast simulator. head: the head, or the name of
    a rule of planned (P0, S1, MIX, MIX2, D3, SDF: the fast simulator's baselines on the same mirror)."""
    import planned
    from rules import all_found
    if 'ring' not in layout:                          # the tower's room (ring.py), as the head was trained with it
        import ring
        layout = dict(layout, ring=ring.layout_ring(layout))
    rules = dict(P0=planned.fixed('HCA'), S1=planned.split_once, MIX=planned.mix_rule, MIX2=planned.mix2_rule, D3=planned.d3_rule,
                 SDF=planned.split_dock_found)
    mirror, log = Mirror(layout, spec, T, set_head), []
    hc = rules[head] if isinstance(head, str) else planned.HeadChooser(head, mode='greedy')

    def choose(snap):
        env, _ = mirror.build(team)
        uid = next(u for u, w in env.units.items() if mirror.head in w.members)
        now = snap.team if snap.team in planned.FORMS else 'HA+C'
        opts = list(planned.NEXT[now])                # (what B0's run_planned can change to from now)
        if now == 'H+C+A' and all_found(env, env.units[uid]):   # the search apart over: the three again or H-A + C
            opts = ['HCA', 'HA+C']                    # (run_planned: anything but H-C-A regroups to H-A + C)
        want = hc(env, uid, now, opts)
        log.append((round(env.t, 1), now, want));return want
    choose.log = log
    return choose


def run_2d(w, seed, tp=None, layout=None, limit=3600., head=None, fixed=None):
    """One mission in the 2D world as m2.run_m2_2d runs B0's planner (planned=True: its setup and its judge on the
    truth); with tp, the policy's run_learned in run_planned's place; with fixed ('HCA'), run_planned with that team
    always (P0); else B0's own choose, its choices logged. Returns run_m2_2d's dict (+ decisions)."""
    worlds._setup()
    import json
    from mascot_mission import m2
    spec = json.loads((HERE / 'systems/mascot.json').read_text())
    keep, dec = m2.run_planned, []
    if head is not None:                              # option C: B0's run_planned, the learned head choosing the team
        def planned(team, m, choose, estimate=None):
            ch = learned_choose(team, head, spec, layout or worlds.from_world(w))
            out = keep(team, m, ch, estimate);dec.extend(ch.log);return out
        m2.run_planned = planned
    elif fixed is not None or tp is None:
        def planned(team, m, choose, estimate=None):
            def ch(snap):
                want = fixed or choose(snap);dec.append((None, snap.team, want));return want
            return keep(team, m, ch, estimate)
        m2.run_planned = planned
    else:
        def planned(team, m, choose, estimate=None):
            learned = Learned(tp, Mirror(layout or worlds.from_world(w), spec), team)
            why, last = run_learned(team, m, learned);dec.extend(learned.log)
            return why, last, any(e[2] == 'FORM' for e in learned.log), {}
        m2.run_planned = planned
    try:
        out = m2.run_m2_2d(w, seed, planned=True, limit=limit)
    finally:
        m2.run_planned = keep
    out.pop('team', None);out.pop('arena', None);out['decisions'] = dec
    return out


def _job(a):
    seed, ck, who = a
    worlds._setup()
    import types
    sys.modules.setdefault('mascot_sim.trials', types.SimpleNamespace(_sim_dir=lambda: worlds.REPO / 'software/simulation'))
    from mascot_mission.trials import mission_world
    import os
    os.environ.setdefault('MASCOT_BOXES', '5');os.environ.setdefault('MASCOT_TOWER_CLEAR', '1.0')
    w = mission_world(seed)
    import policy
    head = load_head(ck) if who == 'learned' and HEAD_MODE else None   # option C: the learned head choosing the team
    tp = policy.load(ck) if who == 'learned' and not HEAD_MODE else None   # (.pt with torch, or the exported .npz)
    try:
        r = run_2d(w, seed, tp, head=head, fixed='HCA' if who == 'P0' else None)
    except Exception as e:                            # (a crash is a result: reported, not hidden)
        import traceback
        return dict(seed=seed, who=who, ok=False, why='CRASH ' + repr(e), tb=traceback.format_exc()[-1500:], t=None, delivered=0, n=len(w['boxes']), danger=[])
    r.pop('log', None);r.pop('docks', None);r.pop('ends', None)
    return dict(seed=seed, who=who, **{k: r[k] for k in ('ok', 'why', 't', 'delivered', 'n', 'danger', 'split')}, ndec=len(r['decisions']),
                kinds={k: sum(1 for d in r['decisions'] if d[2] == k) for k in {d[2] for d in r['decisions']}})


HEAD_MODE = False                                # (main: argv[5] == 'head')

if __name__ == '__main__':
    import json
    from multiprocessing import Pool
    ck, lf = sys.argv[1], sys.argv[2];n = int(sys.argv[3]) if len(sys.argv) > 3 else 6;procs = int(sys.argv[4]) if len(sys.argv) > 4 else 6
    HEAD_MODE = len(sys.argv) > 5 and sys.argv[5] == 'head'
    seeds = [l['seed'] for l in json.load(open(lf))['layouts']][:n]
    WHO = sys.argv[6].split(',') if len(sys.argv) > 6 else ('learned', 'B0')   # (e.g. P0: always docked)
    with Pool(procs) as p:
        R = p.map(_job, [(s, ck, who) for s in seeds for who in WHO], chunksize=1)
    json.dump(R, open(f'results/sim2sim_2d_{ck.replace("/", "_").replace(".pt", "")}_{lf.split("/")[-1].replace(".json", "")}.json', 'w'))
    for s in seeds:
        if tuple(WHO) != ('learned', 'B0'):
            for r in [r for r in R if r['seed'] == s]:
                print(f"seed {s}: {r['who']} ok {r['ok']} t {r['t']} ({r['delivered']}/{r['n']}, {r['why'][:60]}, danger {r['danger']}, choices {r.get('kinds')})")
            continue
        a, b = [r for r in R if r['seed'] == s and r['who'] == 'learned'][0], [r for r in R if r['seed'] == s and r['who'] == 'B0'][0]
        print(f"seed {s}: learned ok {a['ok']} t {a['t']} ({a['delivered']}/{a['n']}, {a['why'][:60]}, danger {a['danger']}, {a.get('ndec')} decisions {a.get('kinds')}) | "
              f"B0 ok {b['ok']} t {b['t']} ({b['delivered']}/{b['n']}, {b['why'][:40]})")
        if 'tb' in a:
            print(a['tb'])

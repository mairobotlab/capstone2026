"""Rule-based team policies for the fast simulator (baselines and the N0 gate). Not learned.

P0 docked: every set stays in its start train and works greedily (deliver, acquire the nearest capable box, explore).
P1 split-pursuit: every set splits its train into two units that explore apart; a unit that knows a box goes to its
partner's last-known position (Pursuit, IR2's baseline), they couple back into the full train, then work as P0.
Both use only the unit's own knowledge (decentralized), never the simulator's truth.
"""
import math

import ring


CARRY_S = 120.       # v2: s a unit carrying may look on for one more box (planned.HOLD_S's limit; V2_DESIGN_KO.md 9 pitfall 3)


def searched(env, u, cs=None):
    """v2 (11-23): nothing left for u to look at as it knows (sim.Env.searched: all reachable floor seen, things looked
    at again up to 6 times). v1 asked whether every object was named and the goal known, which needs the object count
    no unit knows in v2."""
    return env.searched(u.uid, cs)


def _flat(by):
    return [c for cs in by.values() for c in cs]


def _carry_on(env, u, cs=None, limit=True):
    """B0 Mission.carry_on: carrying, nothing known fits: look on for a box still to be found that may ride along
    (the search not over, room left for a tier 2, the goal known), and the goal's room taking it (bundle_ok, where the
    layout carries the goal's room: ring.py). v2: at most CARRY_S after the first box aboard was loaded (a lone train
    would otherwise carry its load until it had seen all the floor). limit=False: whether looking on is possible at
    all (v2 D1, user 11-23, V2_LOG_KO.md 17: where the learned carry decision is asked)."""
    if searched(env, u, cs) or u.know.goal is None or (limit and u.t_load is not None and env.t - u.t_load >= CARRY_S):
        return False
    cap = env.sys.unit(u.ut)['capacity'];req = env.sys.requires(2);used = {}
    for o in u.cargo:
        for k, v in env.sys.requires(env.objects[o]['cls']).items():
            used[k] = used.get(k, 0.) + v
    if not all(cap.get(k, 0.) - used.get(k, 0.) >= v - 1e-9 for k, v in req.items()):
        return False
    return not env.ring or ring.bundle_ok(env, u)


def _greedy(env, u, cs, carry_on=False, explore=None, carry=None):
    """B0's M1 decisions: a box more aboard while one fits (ponytail: the nearest that fits, not B0's fewest-trips
    packing), else deliver (or, alone, look on for one that may ride along); load the nearest; name a thing; explore
    while something is missing. explore(cands): which of the EXPLORE candidates to take when exploring (None: the
    first offered, the best by unlooked cells / (1 + distance): B0's). carry(rule) -> bool (v2 D1, V2_LOG_KO.md 17):
    a carrier that could look on (_carry_on without the time limit) asks it, with the rule's answer, whether to;
    None: the rule's answer (alone and within CARRY_S)."""
    explore = explore or (lambda cands: cands[0])
    by = {}
    for c in cs:
        by.setdefault(c['kind'], []).append(c)
    acq = [c for c in by.get('ACQUIRE', []) if not c['claimed']]      # offered only when it fits what is aboard
    if acq and u.cargo and env.ring:                  # B0: a box more aboard only while the goal keeps room for the
        acq = [c for c in acq if ring.bundle_ok(env, u, c['obj'])]   # lines to come (Mission.decide, bundle_ok)
    if acq:
        return min(acq, key=lambda c: c['dist'])
    if u.cargo and 'DELIVER' in by:
        if 'EXPLORE' in by and (carry_on or carry is not None):
            rule = carry_on and _carry_on(env, u, cs)
            if carry is not None and _carry_on(env, u, cs, limit=False):
                rule = carry(rule)
            if rule:                                    # B0 explore_step: things to name first
                return _inspect(by) or _inspect(by, more=True) or explore(by['EXPLORE'])
        return by['DELIVER'][0]
    ins = _inspect(by, goal_first=bool(u.cargo))
    if ins:
        return ins
    if not searched(env, u, cs):       # B0: a thing seen from one side only is likelier the missing box than new floor
        return _inspect(by, more=True) or (explore(by['EXPLORE']) if 'EXPLORE' in by else by['WAIT'][0])
    return by['WAIT'][0]


def _inspect(by, goal_first=False, more=False):
    """Name an unidentified thing (3 tries, each from another side; more: up to 6 while something is still missing,
    B0's re-looks at box-sized things); the tower first when carrying."""
    ins = [c for c in by.get('INSPECT', []) if c['tries'] < (6 if more else 3)]
    if goal_first:
        g = [c for c in ins if c['obj'] == 'goal']
        if g:
            return g[0]
    return min(ins, key=lambda c: c['dist']) if ins else None


class Docked:
    name = 'P0_docked'

    def choose(self, env, uid, cs):
        if cs[0]['kind'] in ('ACCEPT', 'REJECT'):
            return cs[0]
        return _greedy(env, env.units[uid], cs, carry_on=len(env.units) == 1)


class SplitPursuit:
    name = 'P1_split_pursuit'

    def __init__(self, split=('H', 'CA'), full='HCA', retry_s=60.):
        self.split, self.full, self.retry_s = tuple(split), full, retry_s
        self.split_done = set();self.last_try = {}

    def choose(self, env, uid, cs):
        u = env.units[uid];fam = uid.split(':')[0]
        if cs[0]['kind'] in ('ACCEPT', 'REJECT'):
            return cs[0]                                   # own set's coupling: accept
        if u.ut == self.full and fam not in self.split_done:
            self.split_done.add(fam)
            return next(c for c in cs if c['kind'] == 'DECOUPLE' and tuple(c['into']) == self.split)
        if u.ut == self.full or env.sys.unit(u.ut)['capacity'].get('passage_m', 0) > 0:
            return _greedy(env, u, cs)
        knows_box = any(isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None for o, r in u.know.objs.items())
        if knows_box:
            cp = [c for c in cs if c['kind'] == 'COUPLE' and c['result'] == self.full]
            if cp:
                return cp[0]
            rv = [c for c in cs if c['kind'] == 'RENDEZVOUS' and c['module'].split(':')[0] == fam]
            if rv and env.t - self.last_try.get(uid, -1e9) >= 0:
                self.last_try[uid] = env.t
                return min(rv, key=lambda c: c['age'])
        by = {}
        for c in cs:
            by.setdefault(c['kind'], []).append(c)
        ins = _inspect(by)
        if ins:
            return ins
        if not searched(env, u, _flat(by)):
            return _inspect(by, more=True) or by.get('EXPLORE', by['WAIT'])[0]
        return by['WAIT'][0]


class SplitD3:
    """P2 (after B0's d3): each set forms H-A + C. H-A carries what fits (tiers 1-2) at once; C scouts and, holding
    news newer than its last contact with H, goes to H's last-known position (Pursuit). When only boxes needing the
    full train are known, the set regroups (H-A -> H + A, H + C -> HC, HC + A -> HCA) and works as P0."""
    name = 'P2_d3_pursuit'

    def __init__(self):
        self.stage = {}        # family -> 'form' | 'work' | 'regroup' | 'full'

    def _by(self, cs):
        by = {}
        for c in cs:
            by.setdefault(c['kind'], []).append(c)
        return by

    def _couple(self, by, result):
        c = [x for x in by.get('COUPLE', []) if x['result'] == result]
        return c[0] if c else None

    def _go(self, by, module, env, uid):
        rv = [c for c in by.get('RENDEZVOUS', []) if c['module'] == module]
        return rv[0] if rv else None

    def _scout(self, env, u, by):
        ins = _inspect(by)
        if ins:
            return ins
        if not searched(env, u, _flat(by)):
            return _inspect(by, more=True) or by.get('EXPLORE', by['WAIT'])[0]
        return by['WAIT'][0]

    def choose(self, env, uid, cs):
        u = env.units[uid];fam = uid.split(':')[0];by = self._by(cs)
        st = self.stage.setdefault(fam, 'form')
        if cs[0]['kind'] in ('ACCEPT', 'REJECT'):
            return cs[0]
        H, C, A = fam + ':H', fam + ':C', fam + ':A'
        ident = {o: r for o, r in u.know.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None}
        if u.ut == 'HCA':
            if st == 'form':
                return next(c for c in cs if c['kind'] == 'DECOUPLE' and tuple(c['into']) == ('H', 'CA'))
            self.stage[fam] = 'full';return _greedy(env, u, cs)
        if u.ut == 'CA':
            return next(c for c in cs if c['kind'] == 'DECOUPLE' and tuple(c['into']) == ('C', 'A'))
        if u.ut == 'HA' and st == 'form':             # H-A exists: the set works (checked before 'form' below)
            self.stage[fam] = st = 'work'
        if st == 'form':
            if u.ut in ('H', 'A'):
                c = self._couple(by, 'HA')
                if c:
                    return c
                if u.ut == 'A':
                    return self._go(by, H, env, uid) or by['WAIT'][0]
                return by['WAIT'][0]
            return self._scout(env, u, by)            # C starts scouting
        if u.ut == 'HA':
            fits = [c for c in by.get('ACQUIRE', []) if not c['claimed']]
            need_full = any(r['cls'] == 3 for r in ident.values())
            if not u.cargo and not fits and need_full:
                self.stage[fam] = 'regroup'
                if any(x['kind'] == 'RENDEZVOUS' and x['module'] == C for x in cs) and not self._near(env, u, C):
                    return self._go(by, C, env, uid)
                return next(c for c in cs if c['kind'] == 'DECOUPLE')
            return _greedy(env, u, cs)
        if u.ut == 'C':
            if st == 'regroup':
                return self._couple(by, 'HC') or self._go(by, H, env, uid) or by['WAIT'][0]
            last_h = u.know.last.get(H, (0, 0, -1))[2]
            news = any(r['t'] > last_h for r in ident.values()) or (u.know.goal and u.know.goal['t'] > last_h)
            if news:
                g = self._go(by, H, env, uid)
                if g:
                    return g
            return self._scout(env, u, by)
        if u.ut == 'H':                                 # regrouping: take C behind
            return self._couple(by, 'HC') or self._go(by, C, env, uid) or by['WAIT'][0]
        if u.ut == 'HC':
            return self._couple(by, 'HCA') or self._go(by, A, env, uid) or by['WAIT'][0]
        if u.ut == 'A':
            return self._couple(by, 'HCA') or self._go(by, H, env, uid) or by['WAIT'][0]
        return _greedy(env, u, cs)

    def _near(self, env, u, module):
        v = env.units.get(env_owner(env, module))
        return v is not None and env._contact(u, v)


class ScatterGather:
    """P3 / P4 (after B0's three / three3): every set splits into H, C, A at once; each module scouts on its own
    (names things, explores) until it has found all it can (every object named and the goal known, or nothing left to
    look at), then goes to the set's rally point (its start) and waits; when the three meet there they dock: P4 into
    H-C-A, which then works docked (P0); P3 into H-A + C, which then work as P2 (H-A carries, C relays, regroup for
    tier 3). Decentralized: each module decides from its own knowledge (it learns the others' finds on contact)."""
    name = 'P4_three3'

    def __init__(self, then='HCA'):
        self.then = then;self.stage = {};self.d3 = SplitD3()
        self.name = 'P4_three3' if then == 'HCA' else 'P3_three'

    def _done(self, env, u, by):
        return searched(env, u, _flat(by))

    def choose(self, env, uid, cs):
        u = env.units[uid];fam = uid.split(':')[0];by = self.d3._by(cs)
        if cs[0]['kind'] in ('ACCEPT', 'REJECT'):
            return cs[0]
        st = self.stage.setdefault(fam, 'scout')
        if st == 'full':
            return _greedy(env, u, cs, carry_on=False)
        if st == 'work':
            self.d3.stage[fam] = self.d3.stage.get(fam, 'work') if self.d3.stage.get(fam) not in (None, 'form') else 'work'
            return self.d3.choose(env, uid, cs)
        if u.ut in ('HCA', 'CA') and st == 'scout':
            return next(c for c in cs if c['kind'] == 'DECOUPLE' and tuple(c['into']) in (('H', 'CA'), ('C', 'A')))
        mine = [v for v in env.units.values() if v.uid.split(':')[0] == fam]
        if st == 'scout':
            if not self._done(env, u, by):
                return _inspect(by) or _inspect(by, more=True) or (by['EXPLORE'][0] if 'EXPLORE' in by else by['WAIT'][0])
            if 'RALLY' in by:
                return by['RALLY'][0]
            if len(mine) == 3 and all(v.n == 1 for v in mine) and all(env._contact(a, b, env.sys.s['couple']['range_m'])
                                                                     for a in mine for b in mine if a is not b):
                self.stage[fam] = st = 'gather'
            else:
                return by['WAIT'][0]
        # gather: dock into the target, one coupling at a time
        types = sorted(v.ut for v in mine)
        if self.then == 'HCA' and types == ['HCA'] or self.then == 'HA+C' and types == ['C', 'HA']:
            self.stage[fam] = 'full' if self.then == 'HCA' else 'work'
            return self.choose(env, uid, cs)
        want = ('HC', 'HCA') if self.then == 'HCA' else ('HA',)
        for res in want:
            c = self.d3._couple(by, res)
            if c:
                return c
        return by['WAIT'][0]


class ScatterThenDock(ScatterGather):
    """Scatter early, briefly: at the start nothing is known, so the carrier has nothing to carry anyway. The set
    splits into H, C, A, each explores its own sectors (as ScatterPlus) for at most T s (or until it has found all it
    can), then all go to the rally point and dock into H-C-A, which works docked (P0) with the merged knowledge."""

    def __init__(self, T=120.):
        super().__init__('HCA');self.T = T;self.name = f'scatter{int(T)}_dock'
        self._sp = ScatterPlus()

    def _done(self, env, u, by):
        return env.t >= self.T or self._sp._done(env, u, by)

    def choose(self, env, uid, cs):
        u = env.units[uid];fam = uid.split(':')[0];by = self.d3._by(cs)
        if self.stage.get(fam, 'scout') == 'scout' and u.n == 1 and cs[0]['kind'] not in ('ACCEPT', 'REJECT') and \
                not self._done(env, u, by):
            mine = self._sp._mine(env, uid)
            ins = [c for c in by.get('INSPECT', []) if c['tries'] < 3 and (not isinstance(c['obj'], int) or env.sector(u.know.objs[c['obj']]['xy']) in mine)]
            if ins:
                return min(ins, key=lambda c: c['dist'])
            ex = [c for c in by.get('EXPLORE', []) if c['sector'] in mine]
            if ex:
                return max(ex, key=lambda c: c['cells'] / (1. + c['dist']))
        return super().choose(env, uid, cs)


def _believed(u, module):
    """Where u thinks module is: its predicted destination if shared and recent, else its last-known pose."""
    x, y, t = u.know.last.get(module, (0., 0., -1.))
    pl = u.know.plan.get(module)
    return (pl[0], pl[1]) if pl is not None and pl[3] >= t else (x, y)


class D3Plus(SplitD3):
    """D3+ (a competent P2): C scouts away from H-A (of the offered blocks, sector ones included, the one with most
    unseen cells for its distance, weighed up by its distance from H-A's believed place) and goes to H-A at once only
    with news H-A can use (a box it can carry, the goal); news of boxes needing the full train only once H-A is
    likely out of work (its backlog at their last contact x 120 s has passed). H-A explores when it has nothing to do
    (as P2). Decentralized: own knowledge only."""
    name = 'D3plus'

    def __init__(self):
        super().__init__();self.backlog = {}           # family -> (time of C's last contact with H, H-A's backlog then)

    def _far(self, env, u, by, module):
        ins = _inspect(by)
        if ins:
            return ins
        if searched(env, u, _flat(by)):
            return by['WAIT'][0]
        ex = by.get('EXPLORE', [])
        if ex:
            p = _believed(u, module)
            return max(ex, key=lambda c: c['cells'] / (1. + c['dist']) * (.5 + min(math.dist(c['target'], p), 3.) / 3.))
        return _inspect(by, more=True) or by['WAIT'][0]

    def choose(self, env, uid, cs):
        u = env.units[uid];fam = uid.split(':')[0];H = fam + ':H'
        st = self.stage.get(fam, 'form')
        if u.ut != 'C' or st not in ('form', 'work') or cs[0]['kind'] in ('ACCEPT', 'REJECT'):
            return super().choose(env, uid, cs)
        by = self._by(cs);last_h = u.know.last.get(H, (0, 0, -1))[2]
        if self.backlog.get(fam, (None,))[0] != last_h:   # a new contact: what H-A had to do then (merged knowledge)
            self.backlog[fam] = (last_h, sum(1 for o, r in u.know.objs.items() if isinstance(o, int) and r['state'] == 'floor'
                                             and r['cls'] is not None and r['cls'] <= 2))
        ident = [r for o, r in u.know.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None and r['t'] > last_h]
        usable = any(r['cls'] <= 2 for r in ident) or (u.know.goal and u.know.goal['t'] > last_h)
        idle = env.t - last_h > 120. * self.backlog[fam][1]
        if st == 'work' and (usable or (ident and idle)):
            g = self._go(by, H, env, uid)
            if g:
                return g
        return self._far(env, u, by, H)


class ScatterPlus(D3Plus):
    """SCATTER+ (a competent P3): every set splits into H, C, A; each module explores its own sectors (2 of the
    arena's 6 around the centre; the second set's assignment turned by 3); H and A go to the rally point once their
    sectors are done (or everything is found) and dock into H-A, which carries at once; C keeps scouting and relays
    as D3+, and the set regroups for boxes needing the full train as P2."""
    name = 'SCATTERplus'
    OWN = {'H': (0, 1), 'C': (2, 3), 'A': (4, 5)}

    def _mine(self, env, uid):
        fam = uid.split(':')[0];off = 3 * (int(fam[1:]) - 1)
        return {(k + off) % env.SECTORS for k in self.OWN[uid.split(':')[1]]}

    def _done(self, env, u, by):
        mine = self._mine(env, u.uid)
        ins = [c for c in by.get('INSPECT', []) if c['tries'] < 3 and isinstance(c['obj'], int)
               and env.sector(u.know.objs[c['obj']]['xy']) in mine]
        return searched(env, u, _flat(by)) or (not ins and not [c for c in by.get('EXPLORE', []) if c['sector'] in mine])

    def choose(self, env, uid, cs):
        u = env.units[uid];fam = uid.split(':')[0];by = self._by(cs)
        st = self.stage.setdefault(fam, 'scatter')
        if cs[0]['kind'] in ('ACCEPT', 'REJECT'):
            return cs[0]
        if st != 'scatter':
            return super().choose(env, uid, cs)
        if u.ut in ('HCA', 'CA'):
            return next(c for c in cs if c['kind'] == 'DECOUPLE' and tuple(c['into']) in (('H', 'CA'), ('C', 'A')))
        if u.ut == 'HA':                                  # H-A formed: from here the set works as D3+
            self.stage[fam] = 'work';return super().choose(env, uid, cs)
        mine = self._mine(env, uid)
        if u.ut == 'C' or not self._done(env, u, by):
            ins = [c for c in by.get('INSPECT', []) if c['tries'] < 3 and (not isinstance(c['obj'], int) or env.sector(u.know.objs[c['obj']]['xy']) in mine)]
            if ins:
                return min(ins, key=lambda c: c['dist'])
            ex = [c for c in by.get('EXPLORE', []) if c['sector'] in mine]
            if ex:
                return max(ex, key=lambda c: c['cells'] / (1. + c['dist']))
            if u.ut == 'C':
                return self._far(env, u, by, fam + ':H')
        c = self._couple(by, 'HA')                        # H and A: done -> meet at the rally point and dock
        if c:
            return c
        return by['RALLY'][0] if 'RALLY' in by else by['WAIT'][0]


def env_owner(env, module):
    for uid, u in env.units.items():
        if module in u.members:
            return uid
    return None


def run(env, policy, max_decisions=20000):
    k = 0
    while not env.done and k < max_decisions:
        for uid in env.decision_units():
            env.act(uid, policy.choose(env, uid, env.candidates(uid)));k += 1
        env.advance()
    return dict(success=env.success, t=env.t, decisions=k, **{x: env.stats[x] for x in ('contacts', 'merges', 'couples', 'decouples', 'acquires', 'delivers')},
                failures=env.stats['failures'])

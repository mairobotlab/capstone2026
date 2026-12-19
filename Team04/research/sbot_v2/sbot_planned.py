"""System B's rule model (its base policy) for three IDENTICAL robots: MASCOT's rule model (planned.Planned) with an
executor of its own. v2 P7 (11-23, V2_LOG_KO.md 10; V2_DESIGN_KO.md 4 and 9: "the executor is the system's layer:
MASCOT the role-based one it has, s-bot a new one for identical robots"). v1 borrowed MASCOT's H, C, A roles.

Kept from planned.Planned (inherited): when the three decisions are asked (dock or split at the set's events: the start,
a box named, a box gone, the goal known, the nearest composition carrying a known box changing -- planned.events; where
to look at every EXPLORE choice; which boxes when a unit is empty and has no plan), the plug-ins that answer them (chooser,
explorer, allocator; tasker), the set's wanted composition kept in each unit's own knowledge and passed on by contact,
the lock of a reconfiguration under way (review fixes E2, E3: Planned._choose, sim.Knowledge.merge_from), the late
fallback to the set's start (REGROUP_S), the chase that gives a stale place up (E1: Planned._chase), the task rule
(rules._greedy). The compositions and the choosers' answers are the system's (systems/sbot.json 'compositions': 3,
2+1, 1+1+1; planned.ladder = docked, split, apart; planned.hold and the rules on it, the redock rule planned.redock).

The executor decides by sizes and positions, never by a robot's number (sbot_env names the robots R1-R3 in chain order;
test_sbot_symmetry renumbers them):
  X1 splits: the set wants more units -- a unit of more than one robot, with nothing aboard, opens: 3 -> 2+1 the chain's
     end robot lets go (RRR -> RR + R), 2+1 -> 1+1+1 the pair opens (RR -> R + R), 3 -> 1+1+1 both in turn.
  X2 joins: the set wants fewer units -- 2+1 -> 3 the single robot drives to the pair and joins it, the pair waits;
     1+1+1 -> 2+1 the two nearest robots (as the unit believes the set) join, the one nearer the set's meeting point (its
     start, which all know) waits and the other drives; 1+1+1 -> 3 through 2+1. A robot not in the join works on (R1).
     Within coupling range either of the two may ask (COUPLE, the waiter leading). Lost partner (E1's equivalent; MASCOT's
     H-A waited for a C out of radio): a waiter out of radio contact with its driver does the work it has, else goes
     toward where it believes the driver is (given up once there with nobody: Planned._chase), then to the meeting point;
     a driver goes toward its waiter the same way; late (REGROUP_S) both go to the meeting point and join there. A partner
     carrying a box (as last heard) cannot join before it has delivered: meanwhile the unit works or searches on (MASCOT's
     C-scout fix, V2_LOG_KO.md 12.1).
  R1 every unit works: the task rule for what it can pull (a single robot pulls tier 1).
  R4 relay: a unit with a larger set-mate unit (the single robot of 2+1) goes to it with news it cannot use itself: a
     box only a larger unit pulls, or the goal -- first named after its last contact with that unit.
  Regroup: a decision point as MASCOT's (planned.events); the base policy hold answers the nearest composition that pulls
     them (planned.redock), a learned chooser may answer otherwise. Forced only when the unit's search is over and it has
     nothing to do (as MASCOT's stuck carrier and its units apart): with nothing aboard and no work, a unit that knows a
     box no unit of its composition can pull (claimed by no other unit) is asked again with only the compositions of
     fewer units; docked with no progress (boxes left it cannot load) it is asked with staying no option (T7).
  R6 which boxes: no 'hold' plan (one object at a time: nothing can ride along).
  R9 a change of the wanted composition outranks a stay decided at the same second (knowledge merges keep only a
     strictly newer record; two units of a set deciding at one second otherwise kept different wants for good); of two
     changes at one second the more docked composition wins (v1: the deciding robot's letter).
  Idle rally: a unit smaller than its set with nothing to do and no set-mate in radio contact goes to the set's meeting
     point (MASCOT: a C or A; here any unit, there are no roles).
Two mission-layer conventions of B live in sbot_env.Env.candidates: a claim made by a robot now in the unit is the
unit's own, and exploration blocks are offered with one unlooked cell."""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FAST = HERE.parent / 'fastsim_v2'
if str(FAST) not in sys.path:
    sys.path.insert(0, str(FAST))
import features as F  # noqa: E402
import planned  # noqa: E402
import ring  # noqa: E402
from planned import _searched, _work, comps, form_of, ladder  # noqa: E402
from rules import _greedy  # noqa: E402


def alloc_cands_s(env, u, acq, k=7):
    """planned.alloc_cands without the 'hold' plan (R6)."""
    return [p for p in planned.alloc_cands(env, u, acq, k) if p is None or not p.get('hold')]


def stranded(env, u, now):
    """A box u knows on the floor that no unit of composition `now` can pull and no other unit has claimed (the forced
    regroup's need; v1 R5 'needs_more': by u's own size). A claim counts as the task rule counts it (sim.Env.candidates'
    'claimed': until news comes; a claim by a robot now in u is u's own, as sbot_env.Env.candidates); with a shorter
    expiry a set split and docked again without end around a box the other set had claimed and delivered (v1)."""
    k = u.know;types = comps(env)[now]
    return any(isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None and not any(F._can(env, ty, r['cls']) for ty in types)
               and not (o in k.claims and k.claims[o][0] not in u.members) for o, r in k.objs.items())


def news(env, u, mods):
    """What u knows that the unit of robots `mods` may not (R4): a box first named after u's last contact with it that u
    cannot pull, or the goal first known after it."""
    k = u.know;last = max(k.last.get(m, (0., 0., -1.))[2] for m in mods)
    if k.goal is not None and k.goal.get('t0', k.goal['t']) > last:
        return True
    return any(isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None and r.get('t0', r['t']) > last
               and not F._can(env, u.ut, r['cls']) for o, r in k.objs.items())


class SPlanned(planned.Planned):
    name = 'sbot_planned'

    def _set(self, env, uid, w):
        """planned.Planned._set; a change outranks a stay decided at the same tick, and of two changes at one tick the
        more docked composition (R9). Knowledge merges take only a strictly newer record: on v1 dev world 6 (one set) H-A
        changed to H-C-A and C re-asserted H-A + C at the same second, so each kept its own want for good."""
        r = self.rec(env, uid);old = r['w']
        super()._set(env, uid, w)
        if r['w'] != old:
            L = ladder(env);r['t'] = env.t + 1e-3 * (len(L) - L.index(r['w']))

    def _plan(self, env, u, cs):
        """planned.Planned._plan with alloc_cands_s (R6)."""
        p = self.plans.get(u.uid)
        if p is None and (self.allocator is None or u.cargo):
            return None
        acq = {c['obj']: c for c in cs if c['kind'] == 'ACQUIRE' and not c['claimed']
               and not (u.cargo and env.ring and not ring.bundle_ok(env, u, c['obj']))}
        if p is None:
            if not acq:
                return None
            opts = alloc_cands_s(env, u, list(acq.values()))
            c = self.allocator(env, u.uid, opts)
            if not any(c is x for x in opts):
                raise ValueError(f'allocator returned {c!r} for {u.uid}: not one of its plans')
            if c is None:
                return None
            p = self.plans[u.uid] = dict(boxes=list(c['boxes']), hold=c.get('hold', False))
        b = p['boxes']
        while b and b[0] not in acq:
            b.pop(0)
        if b:
            return acq[b[0]]
        del self.plans[u.uid]
        return next((c for c in cs if c['kind'] == 'DELIVER'), None) if u.cargo else None

    def _idle_rally(self, env, u, c, cs):
        """A unit smaller than its set with nothing to do and no set-mate in radio contact goes to the set's meeting point
        (planned.Planned._idle_rally: a C or A)."""
        fam = u.uid.split(':')[0]
        mates = [v for v in env.units.values() if v is not u and v.uid.split(':')[0] == fam]
        if c['kind'] == 'WAIT' and mates and not self.fixed and not any(env._contact(u, v) for v in mates):
            return next((x for x in cs if x['kind'] == 'RALLY'), c)
        return c

    def _choose1(self, env, uid, cs):
        u = env.units[uid];by = self._by(cs)
        if cs[0]['kind'] in ('ACCEPT', 'REJECT'):     # (a regroup late: no docking away from the set's start)
            return by['REJECT'][0] if self._late(env, uid) and by.get('REJECT') and self._away(env, u) else cs[0]
        self.ask(env, uid)
        D, S, X = ladder(env);C = comps(env)
        now = form_of(env, uid);want = self.want_of(env, uid, D);free = not u.cargo
        # ---- stuck: asked again (T7 docked; forced regroup in the others), search over and nothing to do
        if free and now == want and not self.fixed and not _work(cs) and _searched(env, u, cs):
            if now == D and planned._floor_free(env, uid) and not any(c['kind'] == 'INSPECT' for c in cs):
                opts = [f for f in planned.nxt(D, env) if f != D]
                w = self.chooser(env, uid, D, opts);self._set(env, uid, w if w in opts else D)
            elif now != D and stranded(env, u, now):
                opts = [f for f in planned.nxt(now, env) if len(C[f]) < len(C[now])]
                w = self.chooser(env, uid, now, opts);self._set(env, uid, w if w in opts else (S if S in opts else opts[0]))
                self.rec(env, uid)['committed'] = False
            want = self.want_of(env, uid, D)
        # ---- toward the wanted composition, with nothing aboard (X1, X2)
        if free and now is not None and want != now:
            c = self._reconfig(env, u, by, cs, now, want)
            if c is not None:
                return c
        # ---- work (R1), the relay first (R4)
        explore = lambda xs: self._explore(env, uid, xs)  # noqa: E731
        big = max((b for b in env.believed_set(uid)[1:] if len(b['ut']) > u.n), key=lambda b: len(b['ut']), default=None)
        if big is not None:
            m = big['members'][0]
            g = self._chase(env, u, by, m) if free and news(env, u, big['members']) else None
            if g is not None:
                return self._task(env, u, cs, g, rv=m)
            c = self._plan(env, u, cs)
            return c if c is not None else self._task(env, u, cs, _greedy(env, u, cs, explore=explore, carry=self._cf(env, u, cs)), rv=m)
        c = self._plan(env, u, cs)
        if c is not None:
            return c
        return self._task(env, u, cs, _greedy(env, u, cs, carry_on=len(env.units) == 1, explore=explore, carry=self._cf(env, u, cs)))

    def _reconfig(self, env, u, by, cs, now, want):
        """The step u takes toward `want` (X1, X2); None: u works on meanwhile."""
        C = comps(env)
        if len(C[want]) > len(C[now]):               # X1: open (the only split the description gives each size)
            return (by.get('DECOUPLE') or [None])[0] if u.n > 1 else None
        pair = self._join(env, u)
        if pair is None or not (pair[0]['me'] or pair[1]['me']):
            return None                                # (not in this join: works on)
        waiter, driver = pair;me_w = waiter['me'];other = driver if me_w else waiter;m = other['members'][0]
        res = env.sys.couple_map.get((waiter['ut'], driver['ut']))
        for c in by.get('COUPLE', []):                 # (within coupling range: the waiter leads, either may ask)
            if c['result'] == res and c['lead'] == (u.uid if me_w else c['partner']) and \
                    set(env.units[c['partner']].members) & set(other['members']):
                return c
        if self._late(env, u.uid) and by.get('RALLY'):
            return by['RALLY'][0]
        if other['cargo']:                             # (it delivers first: work or search on meanwhile)
            return None
        if me_w:
            if self._near(env, u, m):                  # (in radio contact: it comes)
                return by['WAIT'][0]
            if _work(cs):                              # (E1: out of radio, the work it has first)
                return None
        return self._chase(env, u, by, m) or by['WAIT'][0]

    def _join(self, env, u):
        """The next join of u's set as u believes it: (waiter, driver), believed-unit dicts (sim believed_set) -- of the
        pairs of units that can couple, the nearest; the larger unit waits, of two equal the one nearer the set's meeting
        point (then the smaller x, y). Positions and sizes only."""
        bel = env.believed_set(u.uid);rp = env.rally_point(u.uid)
        pairs = [(a, b) for i, a in enumerate(bel) for b in bel[i + 1:] if env.sys.couple_map.get((a['ut'], b['ut']))]
        if not pairs:
            return None
        a, b = min(pairs, key=lambda p: math.dist((p[0]['x'], p[0]['y']), (p[1]['x'], p[1]['y'])))
        key = lambda v: (-len(v['ut']), math.dist((v['x'], v['y']), rp), v['x'], v['y'])  # noqa: E731
        return (a, b) if key(a) <= key(b) else (b, a)

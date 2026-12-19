"""Option C (user 10-30): B0's phases and task layer with the composition chosen by a chooser -- a learned head or a
fixed rule -- at B0's events (m2.run_planned: the start, a box named or laid, the tower found). The compositions are
B0's three (compose.TEAMS, the user 10-30: none left out): H-C-A, H-A + C, and H, C, A apart searching, then H-A + C or
H-C-A (B0's regroup / regroup3); the changes are those B0's task layer makes (NEXT: H-A + C does not go apart).

Planned(chooser) is a fast-simulator team policy (reconfig 'primitive', as the rules). Per set it keeps the wanted
composition ('HCA' or 'HA+C'); the units act as B0's D3 does (rules.SplitD3): H-C-A works docked (B0's M1 greedy);
H-A carries what fits, C scouts (names things, explores) and goes to H with news; the split is H|CA, C|A, A docks
behind H; the regroup to H-C-A is H|A, C behind H, A behind H-C. Only the wanting changes: at each event of a set the
chooser(env, uid, now, options) returns the wanted composition; a switch with cargo aboard waits until it is gone (as
run_planned splits and merges only with nothing carried).

    fixed(form): the chooser that always wants one composition (P0 = fixed('HCA'), D3 = fixed('HA+C'), with the
                 regroup only when H-A has nothing it can carry and a box needs the three: d3_rule)
    b0_rule:     B0's own chooser (mascot_mission.compose.choose: its time estimates, margin, the tower's room) on
                 what the unit knows
    HeadChooser(head, temp, ...): the learned value head over the options (compose.SHead; set-level features)

Planned(chooser, explorer): the exploration plug-in (software/docs/comparison_candidate.md). Whenever B0's layer
explores (rules._greedy for trains and pairs, Planned._scout for a scout or a unit apart), explorer(env, uid, cands)
picks which of the unit's EXPLORE candidates it takes and must return one of them (the object itself); None: the first
offered, the best by unlooked cells / (1 + distance), as B0. Code that builds its own Planned (training rollouts:
head_train.rollout, plan_baseline) must pass the same explorer.

Planned(chooser, explorer, tasker): the skill-use plug-in (step 3 of learning B0's layers, user 11-01). At every decision
B0's task rule makes (rules._greedy for trains and pairs, _scout and the scout's news for units apart), tasker(env, uid,
cands) picks among task_cands -- B0's own choice first (made with the explorer), then loading another box, delivering,
naming a thing, exploring any offered block, waiting, the scout going to its H -- and must return one of them. The
engineered limits stay: no box another unit claimed, aboard only what the goal keeps room for (ring.bundle_ok), a thing
named in at most 6 tries, nothing explored or named once everything is found. None: B0's choice.

Planned(..., allocator=f): the work allocation plug-in (level 2, user 11-02: the trip, not each option). When a carrier
(H-A, H-C-A) is empty, has no plan and may load a box now, allocator(env, uid, plans) picks one of alloc_cands -- None
(B0's own way, no plan) first, then ordered bundles of the boxes it may load that fit together -- and the plan is then
followed by the level-1 rules: its boxes in order (one no longer offered -- claimed, gone, no room -- dropped), then
deliver. A plan already set is followed with or without an allocator (rollouts set one and go on as B0).
v2 D1 (user 11-23: looking on while carrying is a decision, V2_LOG_KO.md 17): a carrier with something aboard that knows
no box it could add, could look on (the search not over, the goal known, room for a tier 2, the goal's room taking it:
rules._carry_on without its limit) and is offered EXPLORE, asks allocator(env, uid, [None, CARRY]) at every CHECK_S
since its first box aboard was loaded (and when what is aboard changes): None = the rule's answer (look on only alone or
on a held trip, within CARRY_S / HOLD_S), CARRY = the other answer (dict(kind='CARRY', go, key, cs)); the answer holds
until the next check. Without an allocator nothing is asked (the rule model is unchanged).
"""
import itertools
import math
import os

import numpy as np

import compose
import features as F
import ring
from rules import _carry_on, _flat, _greedy, _inspect, env_owner, searched

FORMS = ('HCA', 'HA+C', 'H+C+A')   # (MASCOT's names; the generic parts below read the system's own: comps(env))
REGROUP_S = 180.     # s after which a regroup not come about goes to the set's start (B0 2D: regroup 130, merge 193 s)
MERGE_AT = 'here'    # where H-A + C regroup to H-C-A: 'here' (H|A where it stands when the room check lets it, as
#                      B0's merge spot is near; fid2d 34 worlds: time fast/2D 1.105 vs 1.124 at 'rally', the set's start)
CHECK_S = 60.        # v2 D1: s between a carrier's look-on decisions (rules.CARRY_S = 2 checks: the rule's answer
#                      changes only at a check)
HOLD_S = 120.        # s a held trip may look on for more before delivering (11-02: unbounded, a train held a box and
#                      explored 166 times to 3199 s -- B0 1375 s -- never hearing at 1 m that the rest was found)
NEXT = {'HCA': FORMS, 'HA+C': FORMS, 'H+C+A': FORMS}   # v2 (V2_DESIGN_KO.md 4, P4): every change among the three (v1:
#                                                         B0's run_planned, HA+C -> H+C+A not done: compose.estimate inf;
#                                                         now H-A with nothing aboard undocks H|A, Planned._choose1)
# 11-03 commitment option (user: '엄격하게 진행'; FASTSIM_COMMIT=1): 'HA+C!' = H-A + C and stay so for the rest of the
# mission -- the chooser is not asked again for the set; only B0's own regroup (the carrier has nothing it can carry and
# the search is over: a tier 3 needs the three) still docks it, which ends the commitment. Why: under one-step rollouts a
# split mid-mission was valued -154 s on average (j1, research log 8.48) because the continuing chooser docked again at
# the next event; a commitment makes 'split and keep it' a choice the rollouts can value as it will be executed.
COMMIT = os.environ.get('FASTSIM_COMMIT', '0') == '1'
# v2 (user 11-23, V2_LOG_KO.md 5): when H-A + C docks again for a box only the three carry. 'known' (the user's choice):
# the boxes the unit knows (unclaimed) are tier 3 only (redock's answer HCA) -- a decision (an event: events()), the base
# policy hold and the rules on it answering H-C-A at once, the learned policy free to keep H-A + C and search on (user:
# '결정 시점'); the count-free form of v1's 'all found'. Either way H-A + C docks when H-A has nothing it can carry and its
# search is over (B0's stuck carrier, forced). 'search': only that (made S1 25-37 % slower on dev, forced at 'known' then).
REGROUP = os.environ.get('FASTSIM_V2_REGROUP', 'known')
NEXT_C = {'HCA': FORMS + ('HA+C!',), 'HA+C': ('HCA', 'HA+C', 'HA+C!'), 'H+C+A': FORMS + ('HA+C!',)}


def comps(env):
    """v2 P7 (11-23, V2_LOG_KO.md 10): the set's compositions from the system description ('compositions': name -> its
    unit types, most docked first): MASCOT H-C-A, H-A + C, H + C + A; s-bot 3, 2+1, 1+1+1."""
    return env.sys.s['compositions']


def ladder(env):
    """v2 P7: (docked, split, apart) -- the system's compositions by their number of units (MASCOT: HCA, HA+C, H+C+A)."""
    c = comps(env)
    return tuple(sorted(c, key=lambda f: len(c[f])))


def nxt(now, env=None):
    """The compositions the chooser may answer from `now`. v2 P7: with env, every composition of the env's system (as
    NEXT, every change among the three); without env (callers outside the rule model: leak_test, the MuJoCo bridges) or
    with COMMIT (MASCOT's 'HA+C!'), MASCOT's tables as before."""
    if COMMIT or env is None:
        return (NEXT_C if COMMIT else NEXT)[now]
    return tuple(comps(env))


def form_of(env, who):
    """The set's composition: as unit `who` (an uid) believes it (11-05, information fix); a set name: the truth (reports).
    v2 P7: the names from the system description (comps)."""
    types = sorted(b['ut'] for b in env.believed_set(who)) if ':' in who else \
        sorted(u.ut for u in env.units.values() if u.uid.startswith(who + ':'))
    return next((f for f, ts in comps(env).items() if sorted(ts) == types), None)   # (None: in between)


def events(env, uid):
    """What may change the choice (m2.events): boxes named, delivered, the tower known -- as this unit knows them."""
    k = env.units[uid].know
    return (sum(1 for o, r in k.objs.items() if isinstance(o, int) and r['cls'] is not None),
            sum(1 for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'gone'), k.goal is not None,
            redock(env, uid))          # (v2, user 11-23: the known objects becoming tier 3 only is an event too)


class Planned:
    name = 'planned'

    def __init__(self, chooser, explorer=None, tasker=None, allocator=None):
        self.chooser, self.explorer, self.tasker, self.allocator = chooser, explorer, tasker, allocator
        self.plans = {}                               # uid -> the boxes still to load on its trip, then deliver
        self.carry_dec = {}                           # uid -> ((check, cargo), look on?): v2 D1, the answer till the next
        self.fixed = getattr(chooser, 'fixed', False)  # True: no regroup by the task layer either (K1 fixed teams, 11-03;
        #                                               v2 P8, 11-23, V2_LOG_KO.md 15: a chooser may carry it, first_kept)
        # (11-05, information fix: the set's wanted composition is no longer a dict here that every unit of the set
        #  read at once; each unit keeps it in its own Knowledge, passed on only by contact -- see rec())

    def rec(self, env, uid):
        """uid's view of its set's wanted composition, in its own Knowledge: w (None: not asked yet, docked), since (when
        w last changed), ev (the events it was last asked at), committed (a committed H-A + C), t (last update)."""
        k = env.units[uid].know;fam = uid.split(':')[0];r = k.want.get(fam)
        if r is None:
            r = k.want[fam] = dict(w=None, since=0., ev=None, committed=False, t=0.)
        return r

    def want_of(self, env, uid, default=None):
        w = self.rec(env, uid)['w']
        return default if w is None else w

    def force(self, env, uid, w, ev):
        """A branch rollout's option: uid's set wants w from now, these events answered (ask() does not ask again)."""
        r = self.rec(env, uid);r['ev'] = ev;self._set(env, uid, w)

    def _explore(self, env, uid, cands):
        """The EXPLORE candidate uid takes (the exploration plug-in; None: the first offered, B0's)."""
        if self.explorer is None:
            return cands[0]
        c = self.explorer(env, uid, cands)
        if not any(c is x for x in cands):
            raise ValueError(f'explorer returned {c!r} for {uid}: not one of its EXPLORE candidates')
        return c

    def _plan(self, env, u, cs):
        """The carrier's trip (the allocation plug-in): its next box, or deliver once they are aboard; None: B0's way."""
        p = self.plans.get(u.uid)
        if p is None and (self.allocator is None or u.cargo):
            return None
        acq = {c['obj']: c for c in cs if c['kind'] == 'ACQUIRE' and not c['claimed']
               and not (u.cargo and env.ring and not ring.bundle_ok(env, u, c['obj']))}
        if p is None:
            if not acq:
                return None
            opts = alloc_cands(env, u, list(acq.values()))
            c = self.allocator(env, u.uid, opts)
            if not any(c is x for x in opts):
                raise ValueError(f'allocator returned {c!r} for {u.uid}: not one of its plans')
            if c is None:
                return None
            p = self.plans[u.uid] = dict(boxes=list(c['boxes']), hold=c.get('hold', False))
        b = p['boxes']
        while b and b[0] not in acq:                      # (loaded, or no longer offered: off the plan)
            b.pop(0)
        if b:
            return acq[b[0]]
        if p['hold'] and u.cargo and (env.t - p.setdefault('t0', env.t) < HOLD_S   # (carry on, at most HOLD_S: one more may
                                      or self._carry_late(env, u, cs)):         #  ride along; v2 D1: or on, as asked)
            c = _greedy(env, u, cs, carry_on=True, explore=lambda xs: self._explore(env, u.uid, xs), carry=self._cf(env, u, cs))
            if c['kind'] != 'DELIVER':
                return c
        del self.plans[u.uid]
        return next((c for c in cs if c['kind'] == 'DELIVER'), None) if u.cargo else None

    def _carry(self, env, u, cs, rule):
        """v2 D1 (V2_LOG_KO.md 17): look on (True) or deliver, asked of the allocator at every CHECK_S since u's first
        box aboard was loaded and when what is aboard changes; rule: the rule's answer (option None). Without an
        allocator the rule's answer, unless a rollout set this check's answer (alloc_rpi.rollout)."""
        key = (int((env.t - u.t_load) // CHECK_S) if u.t_load is not None else 0, tuple(u.cargo))
        r = self.carry_dec.get(u.uid)
        if r is not None and r[0] == key:
            return r[1]
        if self.allocator is None:
            return rule
        o = self.allocator(env, u.uid, [None, dict(kind='CARRY', go=not rule, key=key, cs=cs)])
        if o is not None and o.get('kind') != 'CARRY':
            raise ValueError(f'allocator returned {o!r} for {u.uid}: not one of its carry answers')
        go = rule if o is None else o['go']
        self.carry_dec[u.uid] = (key, go)
        return go

    def _cf(self, env, u, cs):
        """The carry hook for rules._greedy (v2 D1): None without an allocator and no answer set for u (the rule)."""
        return None if self.allocator is None and u.uid not in self.carry_dec else (lambda rule: self._carry(env, u, cs, rule))

    def _carry_late(self, env, u, cs):
        """v2 D1: a held trip past HOLD_S looks on only if asked to (the rule: deliver)."""
        return ((self.allocator is not None or u.uid in self.carry_dec) and any(c['kind'] == 'EXPLORE' for c in cs)
                and any(c['kind'] == 'DELIVER' for c in cs) and _carry_on(env, u, cs, limit=False) and self._carry(env, u, cs, False))

    def _task(self, env, u, cs, first, rv=None):
        """The skill-use decision (the task plug-in; None: B0's choice `first`)."""
        if self.tasker is None:
            return first
        cands = task_cands(env, u, cs, first, rv)
        c = self.tasker(env, u.uid, cands)
        if not any(c is x for x in cands):
            raise ValueError(f'tasker returned {c!r} for {u.uid}: not one of its candidates')
        return c

    def _by(self, cs):
        by = {}
        for c in cs:
            by.setdefault(c['kind'], []).append(c)
        return by

    def _couple(self, by, result):
        c = [x for x in by.get('COUPLE', []) if x['result'] == result]
        return c[0] if c else None

    def _go(self, by, module):
        rv = [c for c in by.get('RENDEZVOUS', []) if c['module'] == module]
        return rv[0] if rv else None

    def _chase(self, env, u, by, module):
        """v2 review fix (11-23, V2_LOG_KO.md 11.3 E1): RENDEZVOUS to where u believes `module` is; once u stands there
        (RENDEZVOUS no longer offered) out of radio contact, that place is given up (Knowledge.stale) until newer news
        of the module (its last pose or plan changes), u goes once to the set's start (the rally point, where a unit
        that has lost its set-mates goes) and then None (the caller's own work). Before: C chased H's stale place
        again after every look, without end (audit 7.3)."""
        k = u.know;info = [k.last.get(module), k.plan.get(module) if env.share_plans else None]
        st = k.stale.get(module)
        if st is not None and st[0] != info:
            del k.stale[module];st = None
        if st is None:
            g = self._go(by, module)
            if g is not None or self._near(env, u, module):
                return g
            st = k.stale[module] = [info, False]
        if not st[1]:
            if by.get('RALLY'):
                return by['RALLY'][0]
            st[1] = True
        return None

    def _scout(self, env, u, by):
        ins = _inspect(by)
        if ins:
            return ins
        if not searched(env, u, _flat(by)):
            return _inspect(by, more=True) or (self._explore(env, u.uid, by['EXPLORE']) if 'EXPLORE' in by else by['WAIT'][0])
        return by['WAIT'][0]

    def ask(self, env, uid):
        """At the set's events (and its first decision): the chooser's wanted composition. Asked only while the set
        is in one of the two compositions (between, it finishes what it does)."""
        now = form_of(env, uid);r = self.rec(env, uid)
        if now is None or (r['w'] is not None and now != r['w']) or r['committed']:   # (between, or on the way to the
            return                                     # wanted one: B0 splits and merges as one procedure; or committed:
        ev = events(env, uid)                          # not asked again)
        if hasattr(self.chooser, 'event'):             # (a chooser's own decision point: apart's threshold, D2)
            ev = ev + (self.chooser.event(env, uid),)
        if r['ev'] == ev:
            return
        r['ev'] = ev;r['t'] = env.t
        opts = nxt(now, env)                           # (v2 P7: the env's system's compositions)
        w = self.chooser(env, uid, now, list(opts))
        self._set(env, uid, w if w in opts else now)     # (a fixed chooser's team the task layer cannot go to now)

    def _set(self, env, uid, w):
        """uid's set wants w ('HA+C!': H-A + C, committed), as uid knows it from now on."""
        r = self.rec(env, uid)
        if w.endswith('!'):
            w = w[:-1];r['committed'] = True
        if r['w'] != w:
            r['since'] = env.t;r.pop('lock', None)       # (a new want: nothing of it under way yet, E2)
        r['w'] = w;r['t'] = env.t

    def choose(self, env, uid, cs):
        return self._choose(env, uid, cs)

    def _idle_rally(self, env, u, c, cs):
        """(11-05, honest radio) a C or A with nothing to do and no set-mate in contact goes to the set's meeting point,
        its start; the set's decisions reach it only by contact there. v2 P7: a method of its own (MASCOT's roles; the
        s-bot executor has its own, sbot_planned.SPlanned._idle_rally)."""
        fam = u.uid.split(':')[0]
        if c['kind'] == 'WAIT' and 'H' not in u.ut and u.ut != 'HCA' and not self.fixed and \
                not any(self._near(env, u, f'{fam}:{L}') for L in 'HCA' if f'{fam}:{L}' not in u.members):
            rally = [x for x in cs if x['kind'] == 'RALLY']
            if rally:
                c = rally[0]
        return c

    def _choose(self, env, uid, cs):
        c = self._choose1(env, uid, cs);u = env.units[uid];fam = uid.split(':')[0]
        c = self._idle_rally(env, u, c, cs)
        # v2 review fix (11-23, V2_LOG_KO.md 11.3 E2): a unit that undocks or docks toward its set's wanted composition
        # has started it physically: its record is locked until REGROUP_S after that start (the late fallback), so a
        # teammate's record merged on contact does not reverse it (sim.Knowledge.merge_from); reached: unlocked. The lock
        # lives in the unit's own knowledge (copied into the units it splits into or docks with). The REGROUP_S clock
        # (since) restarts at that first physical step too: H-A now waits for C's contact before it undocks (E1), and with
        # the clock from the want's start 40 of 248 regroup undocks (2-3 sets, dev 0-11) were "late" at once, H and A
        # driving to the rally point instead of docking with the C beside them (review counters, V2_LOG_KO.md 12).
        r = u.know.want.get(fam)
        if r is not None and r['w'] is not None:
            if form_of(env, uid) == r['w']:
                r.pop('lock', None)
            elif c['kind'] in ('DECOUPLE', 'COUPLE') and 'lock' not in r:
                r['since'] = env.t;r['lock'] = env.t + REGROUP_S
        return c

    def _choose1(self, env, uid, cs):
        u = env.units[uid];fam = uid.split(':')[0];by = self._by(cs)
        if cs[0]['kind'] in ('ACCEPT', 'REJECT'):     # (a regroup late: no docking away from the set's start)
            return by['REJECT'][0] if self._late(env, uid) and by.get('REJECT') and self._away(env, u) else cs[0]
        self.ask(env, uid)
        want = self.want_of(env, uid, 'HCA');H, C, A = fam + ':H', fam + ':C', fam + ':A'
        if u.ut == 'HCA':
            if want == 'HCA' and not u.cargo and _searched(env, u, cs) and _floor_free(env, uid) and not _work(cs) and \
                    not any(c['kind'] == 'INSPECT' for c in cs):                               # no progress docked (boxes
                w = self.chooser(env, uid, 'HCA', [f for f in nxt('HCA') if f != 'HCA'])   # left it cannot load): asked
                self._set(env, uid, w if w in nxt('HCA') else 'HCA');want = self.want_of(env, uid, 'HCA')   # again, staying no option
            if want in ('HA+C', 'H+C+A') and not u.cargo:     # (H+C+A: then C|A, and A stays apart)
                return next(c for c in cs if c['kind'] == 'DECOUPLE' and tuple(c['into']) == ('H', 'CA'))
            c = self._plan(env, u, cs)
            if c is not None:
                return c
            return self._task(env, u, cs, _greedy(env, u, cs, carry_on=len(env.units) == 1, explore=lambda xs: self._explore(env, uid, xs),
                                                   carry=self._cf(env, u, cs)))
        if u.ut == 'CA':
            return next(c for c in cs if c['kind'] == 'DECOUPLE' and tuple(c['into']) == ('C', 'A'))
        if u.ut == 'HA':
            if want == 'HA+C' and not u.cargo and not _work(cs) and _searched(env, u, cs) and not self.fixed:
                self._set(env, uid, 'HCA');want = 'HCA'   # B0's run_units: the carrier stuck (nothing it can carry) and the scout
                self.rec(env, uid)['committed'] = False   # (ends a commitment)
                                                  # done (everything found, or nothing left to look at: two sets apart
                                                  # do not know all the other laid) -> run_planned merges (B0's task layer)
            if want == 'H+C+A' and not u.cargo:   # v2: apart (H|A; C is apart already)
                return next(c for c in cs if c['kind'] == 'DECOUPLE' and tuple(c['into']) == ('H', 'A'))
            if want == 'HCA' and not u.cargo:     # regroup where there is room (B0's merge goes to a merge spot):
                dec = [c for c in cs if c['kind'] == 'DECOUPLE']   # MERGE_AT 'here': H|A where it stands when the
                if self._near(env, u, C):                          # room check lets it; else (and 'rally') the set's
                    if MERGE_AT == 'here' and dec:                 # start, where the three stood docked, then H|A
                        return dec[0]
                    rally = by.get('RALLY')
                    if rally:
                        return rally[0]
                    return dec[0]
                # v2 review fix (11-23, V2_LOG_KO.md 11.3 E1): C out of radio (it cannot hear the want; H|A in place left
                # H and A waiting up to 1049 s): H-A undocks only in contact with C; until then it does the work it has,
                # else goes toward C (where it believes C is, given up once reached with nobody there) or to the set's
                # start (the rally point; at once when the regroup is late), and waits there.
                if not _work(cs):
                    return (None if self._late(env, uid) else self._chase(env, u, by, C)) or (by.get('RALLY') or by['WAIT'])[0]
            c = self._plan(env, u, cs)
            if c is not None:
                return c
            return self._task(env, u, cs, _greedy(env, u, cs, explore=lambda xs: self._explore(env, uid, xs), carry=self._cf(env, u, cs)))
        if u.ut in ('H', 'C', 'A') and want == 'H+C+A':  # apart, every unit searches (m2.run_explorers) until all
            if not searched(env, u, cs):                                                          # is found or nothing
                return self._task(env, u, cs, self._scout(env, u, by))                            # is left to look at;
            if self.fixed:                                                                         # (fixed team: stays apart)
                return by['WAIT'][0]
            w = self.chooser(env, uid, 'H+C+A', ['HCA', 'HA+C'] + (['HA+C!'] if COMMIT else []))  # then the three again
            self._set(env, uid, w if w in ('HCA', 'HA+C', 'HA+C!') else 'HA+C');want = self.want_of(env, uid, 'HCA')  # or H-A + C (B0:
            #                                                                                       regroup3 / regroup)
        if u.ut in ('A', 'C') and self._late(env, uid) and by.get('RALLY') and want in ('HA+C', 'HCA') and \
                not (u.ut == 'C' and want == 'HA+C'):  # a regroup late: to the set's start, where the three stood
            return by['RALLY'][0]                       # docked, and dock there
        if u.ut == 'C':                           # (v2 review fix E1: a chase of H's believed place gives up once
            if want == 'HCA':                     #  there with nobody: _chase) regrouping: behind H
                hb = next((b for b in env.believed_set(uid) if H in b['members']), None)
                if hb is not None and hb['cargo'] and not searched(env, u, cs):
                    # v2 (11-23, after the review fixes, V2_LOG_KO.md 12.1): H's unit, as C last heard, still carries a box
                    # (it cannot dock before it has delivered, and may still be looking for the goal) -- C searches on
                    # instead of waiting or chasing (B0 3 sets, dev world 11: C waited from 175 to 1741 s)
                    return self._task(env, u, cs, self._scout(env, u, by), rv=H)
                return self._couple(by, 'HC') or self._chase(env, u, by, H) or by['WAIT'][0]
            k = u.know;last_h = k.last.get(H, (0, 0, -1))[2]
            ident = [r for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None]
            news = any(r['t'] > last_h for r in ident) or (k.goal and k.goal['t'] > last_h)
            g = self._chase(env, u, by, H) if news else None
            return self._task(env, u, cs, g or self._scout(env, u, by), rv=H)
        if u.ut == 'H':                           # split: wait for A; regroup: wait for C to come behind
            if want == 'HA+C':
                return self._regroup(env, u, A, by, 'HA')
            return self._regroup(env, u, C, by, 'HC')
        if u.ut == 'A':
            if want == 'HA+C':
                return self._couple(by, 'HA') or self._go(by, H) or by['WAIT'][0]
            return self._couple(by, 'HCA') or self._go(by, H) or by['WAIT'][0]
        if u.ut == 'HC':
            return self._regroup(env, u, A, by, 'HCA')
        return self._task(env, u, cs, _greedy(env, u, cs, explore=lambda xs: self._explore(env, uid, xs), carry=self._cf(env, u, cs)))

    def _late(self, env, uid):
        """A regroup (or split) to the wanted composition not come about in REGROUP_S (as uid believes the set is)."""
        r = self.rec(env, uid)
        return form_of(env, uid) != r['w'] and env.t - r['since'] > REGROUP_S

    def _away(self, env, u):
        return math.dist((u.x, u.y), env.rally_point(u.uid)) > .5

    def _regroup(self, env, u, module, by, result):
        """u waits for `module` to dock behind it (COUPLE into `result`). A regroup not come about in REGROUP_S (no way
        for the partner to get behind u where it stands: the couplings fail NO_WAY) goes to the set's start, where the
        three stood docked (B0's regroup goes where there is room: merge_spot), and docks there."""
        if self._late(env, u.uid) and by.get('RALLY'):
            return by['RALLY'][0]
        return self._couple(by, result) or by['WAIT'][0]

    def _near(self, env, u, module):
        v = env.units.get(env_owner(env, module))
        return v is not None and env._contact(u, v)


def alloc_cands(env, u, acq, k=7):
    """Trip plans for an empty carrier: None (B0's way) first, then ordered bundles of the boxes it may load now (acq:
    its offered, unclaimed ACQUIRE candidates; the 6 nearest) that fit its capacity together, each in nearest-next order
    from the unit, ranked by path per box (the path to the first, then straight legs between boxes and to the tower
    when known); the k best, the nearest single and B0's nearest-first fill always among them; for the train, with
    the goal known and something still missing, also the nearest single held (hold: carry on after it, B0's
    single-unit rule, before delivering: the train's bearings at the goal are few)."""
    cap = env.sys.unit(u.ut)['capacity'];by = {c['obj']: c for c in acq};k_ = u.know
    req = lambda o: env.sys.requires(k_.objs[o]['cls'])
    xy = lambda o: tuple(k_.objs[o]['xy'])
    near = sorted(by, key=lambda o: by[o]['dist'])[:6]

    def fits(objs):
        used = {}
        for o in objs:
            for key, v in req(o).items():
                used[key] = used.get(key, 0.) + v
        return all(cap.get(key, 0.) >= v - 1e-9 for key, v in used.items())

    def order(objs):
        rest = sorted(objs, key=lambda o: by[o]['dist']);seq = [rest.pop(0)]
        while rest:
            nxt = min(rest, key=lambda o: math.dist(xy(seq[-1]), xy(o)));rest.remove(nxt);seq.append(nxt)
        return seq

    def length(seq):
        L = by[seq[0]]['dist'] + sum(math.dist(xy(a), xy(b)) for a, b in zip(seq, seq[1:]))
        return L + (math.dist(xy(seq[-1]), k_.goal['xy']) if k_.goal is not None else 0.)
    plans = {}
    for r in (1, 2, 3):
        for comb in itertools.combinations(near, r):
            if fits(comb):
                seq = order(comb);plans[tuple(seq)] = dict(kind='PLAN', boxes=seq, length=length(seq), n=len(seq), first=by[seq[0]], chain=False,
                                                           hold=False)
    chain = [near[0]]                                   # (B0's way as a plan: nearest first, then the nearest that fits)
    while True:
        more = [o for o in near if o not in chain and fits(chain + [o])]
        if not more:
            break
        chain.append(min(more, key=lambda o: math.dist(xy(chain[-1]), xy(o))))
    plans[tuple(chain)]['chain'] = True
    best = sorted(plans.values(), key=lambda p_: p_['length'] / p_['n'])[:k]
    for must in ((near[0],), tuple(chain)):
        if must in plans and not any(p_ is plans[must] for p_ in best):
            best.append(plans[must])
    if u.ut == 'HCA' and k_.goal is not None and not searched(env, u):    # (the train: load the nearest and keep looking
        best.append(dict(plans[(near[0],)], hold=True))                   #  for more to ride along, its room being scarce)
    return [None] + best


def task_cands(env, u, cs, first, rv=None):
    """The choices at a decision of B0's task rule, B0's own (`first`) first: a box not claimed by another unit (carrying,
    one the goal keeps room for: ring.bundle_ok), delivering, naming a thing (fewer than 6 tries), exploring any offered
    block -- these two only while something is missing --, waiting; with rv (the scout): going to that module."""
    missing = not searched(env, u, cs);out = [first]
    for c in cs:
        k = c['kind']
        if c is first or not (k in ('WAIT', 'DELIVER') or (k == 'EXPLORE' and missing) or (k == 'INSPECT' and missing and c['tries'] < 6)
                              or (k == 'RENDEZVOUS' and c['module'] == rv)
                              or (k == 'ACQUIRE' and not c['claimed'] and not (u.cargo and env.ring and not ring.bundle_ok(env, u, c['obj'])))):
            continue
        out.append(c)
    return out


def _searched(env, u, cs):
    """The search is over for u (B0: run_explorers / explore end when everything is found or nothing is left to look
    at): v2, rules.searched (nothing left to look at, things at most 6 tries)."""
    return searched(env, u, cs)


def _work(cs):
    """Something the carrier can do as the task rule does it: deliver, or load a box no other unit has claimed (a
    claim on a box the other set has laid stays, with radio 1 m, until news comes: _greedy leaves such boxes)."""
    return any(c['kind'] == 'DELIVER' or (c['kind'] == 'ACQUIRE' and not c.get('claimed')) for c in cs)


def _floor(u):
    """Boxes this unit knows on the floor (named)."""
    return [o for o, r in u.know.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None]


CLAIM_S = 300.       # s a claim by a unit of another set keeps a box off this set's composition rules (redock)


def _floor_free(env, uid):
    """The named floor boxes uid knows, less those a unit of another set claimed in the last CLAIM_S (redock's filter).
    v2 review fix (11-23, V2_LOG_KO.md 11.3 E5): the docked set's "no progress" test reads this, not _floor: boxes
    another set has claimed made a set with nothing to do swap H-C-A and H-A + C every 170 s at the end (audit 7.7)."""
    k = env.units[uid].know;fam = uid.split(':')[0]
    return [o for o in _floor(env.units[uid])
            if not (o in k.claims and k.claims[o][0].split(':')[0] != fam and env.t - k.claims[o][1] < CLAIM_S)]


def fixed(form):
    return lambda env, uid, now, options: form


def docked(env, uid, now, options):
    """v2 P7: fixed(the system's docked composition) -- P0 on any system (MASCOT: fixed('HCA'))."""
    return ladder(env)[0]


def split_once(env, uid, now, options):
    """Diagnostic rule (10-31, what HC3 was found to do): split at the start; afterwards keep the composition the set
    is in (the task layer's own merge, B0's stuck carrier, still docks it); asked with staying no option, H-A + C.
    v2 P7: 'split' = the system's middle composition (ladder: MASCOT H-A + C, s-bot 2+1)."""
    S = ladder(env)[1]
    if env.t == 0. and S in options:
        return S
    return hold(env, uid, now, options)


def hold(env, uid, now, options):
    """Keep the composition the set is in (asked with staying no option: H-A + C if it can) -- the composition head's
    rollout base policy (11-05 design, research log 8.63): a label is then the value of one switch. v2 (user 11-23,
    V2_DESIGN_KO.md 9 decision (a)): apart (H + C + A), at a decision with a carriable object known -- named, on the
    floor, not claimed by a unit of another set in the last 300 s -- the nearest composition that carries it: H-A + C
    for a tier 1 or 2, H-C-A when only tier 3 are known (redock). And as H-A + C, when only tier 3 are known: H-C-A
    (REGROUP 'known', user 11-23). The learned policy may answer otherwise at both (it may search on first).
    v2 P7: in the system's own compositions -- apart, or (REGROUP 'known') in any composition, the redock rule from now
    (redock(env, uid, now): only when no unit of now carries any object known); staying no option: the middle one.
    MASCOT's answers unchanged (apart: H-A + C for a tier 1 or 2, else H-C-A; H-A + C with tier 3 only known: H-C-A)."""
    _, S, X = ladder(env)
    w = redock(env, uid, now) if now == X or REGROUP == 'known' else None
    if w in options:
        return w
    return now if now in options else (S if S in options else options[0])


def redock(env, uid, now=None):
    """The nearest composition carrying an object uid knows (redock rule): MASCOT 'HA+C' (a tier 1 or 2), 'HCA' (tier 3
    only) or None (none known). v2 P7 (11-23, V2_LOG_KO.md 10): from the system description -- among its compositions,
    the one with the most units (the fewest dockings) of which a unit can carry at least one object known (named, on the
    floor, not claimed by another set in CLAIM_S). With `now`: None if a unit of now carries one already, else only
    compositions with fewer units than now (MASCOT: equal to the above apart; H-A + C: 'HCA' iff only tier 3 known;
    H-C-A: None). Without now (events(): when the answer changes): as MASCOT's rule always was, so its events stay."""
    k = env.units[uid].know
    tiers = {k.objs[o]['cls'] for o in _floor_free(env, uid)}
    if not tiers:
        return None
    C = comps(env)
    carry = lambda f: any(F._can(env, ty, t) for ty in C[f] for t in tiers)   # noqa: E731
    if now is not None and carry(now):
        return None
    return next((f for f in sorted(C, key=lambda f: -len(C[f])) if (now is None or len(C[f]) < len(C[now])) and carry(f)), None)


def tier3_only(env, uid, now, options):
    """v2 review fix (11-23, V2_LOG_KO.md 11.3 R1): the task layer's tier-3-only regroup -- in H-A + C, the boxes uid knows
    (unclaimed by other sets) are tier 3 only (redock: 'HCA') -- answered H-C-A by every rule chooser, as hold does
    (REGROUP 'known'; the v2 form of v1's stuck-carrier regroup that every rule had). K2 (diag/k1k2.k2_rule) keeps its
    tuned m; the learned chooser is asked at the same event and is free. Docked (H-C-A) at such a moment the answer is
    the same, H-C-A (stay): B0 docked by this rule otherwise split again at once, before loading the tier 3 box (2-3 sets,
    dev 0-11: 87 re-splits, review counters V2_LOG_KO.md 12); hold, S1, SDF and D3 stay docked there anyway.
    v2 P7: in the system's compositions -- split or docked, and the objects known need the docked set (redock from the
    split composition answers the docked one; MASCOT: tier 3 only, as before; s-bot: tier 3 only too)."""
    D, S, _ = ladder(env)
    return now in (S, D) and REGROUP == 'known' and D in options and redock(env, uid, S) == D


def split_dock_found(env, uid, now, options):
    """Diagnostic rule (10-31, the user's question: dock the three once everything is found, so C does not stand
    idle): split at the start; once the set knows every box and the tower, the three again; otherwise as it is. v2: "knows
    every box" = the asking unit's search is over (at its events); and the task layer's tier-3-only regroup (R1).
    v2 P7: the system's split and docked compositions (ladder)."""
    D, S, _ = ladder(env)
    if env.t == 0. and S in options:
        return S
    if tier3_only(env, uid, now, options):
        return D
    if now == S and searched(env, env.units[uid]) and D in options:
        return D
    return now if now in options else (S if S in options else options[0])


def mix_rule(env, uid, now, options):
    """Two sets, asymmetric roles (the fast simulator's M2split idea on B0's task layer): the first set stays docked,
    the others split once. (v2 P7: docked = the system's, ladder)"""
    return (docked if uid.startswith('M1:') else split_once)(env, uid, now, options)


def mix2_rule(env, uid, now, options):
    """Three sets or more: the first two stay docked, the others split once."""
    return (docked if uid.split(':')[0] in ('M1', 'M2') else split_once)(env, uid, now, options)


def d3_rule(env, uid, now, options):
    """B0's D3 as a chooser (software/ros2/src/mascot_mission/mascot_mission/m2.py run_d3: "split, H-A carries while C
    scouts, the three dock again for what H-A cannot carry, and on as H-C-A"): split at the start; the three again once
    the boxes the unit knows (unclaimed by other sets) are tier 3 only (redock, R1); then H-C-A for good.
    v2 review fix (11-23, V2_LOG_KO.md 11.3 R2): it split again whenever no tier 3 was known (no source for that: neither
    run_d3 nor rules.SplitD3 re-splits; up to 4 cycles per set), and counted tier 3 boxes another set had claimed.
    v2 P7: the system's split and docked compositions (ladder; redock from the split one, as tier3_only)."""
    D, S, _ = ladder(env)
    if now == D:
        return S if env.t == 0. else D
    return D if now == S and redock(env, uid, S) == D else S     # (its own trigger: REGROUP aside)


def first_split(env, uid, now, options):
    """v2 P8 (11-23, V2_LOG_KO.md 15): H1's split arm (V2_DESIGN_KO.md 5 H1: one set's start composition differs, the
    other sets start docked, all under the same redock rule) -- the first set (M1) answers the split composition at t = 0
    (MASCOT H-A + C, s-bot 2+1), then hold; the other sets hold from docked. The no-split arm is hold from the docked start,
    the all-apart arm apart(theta). One set: the same answers as split_once (S1)."""
    S = ladder(env)[1]
    if env.t == 0. and uid.startswith('M1:') and S in options:
        return S
    return hold(env, uid, now, options)


def first_kept(k):
    """v2 P8 (11-23, V2_LOG_KO.md 15): H1's descriptive fixed arms (no regroup) -- the first set (M1) wants ladder[k] (1:
    split, 2: apart) from the start and keeps it, the other sets docked; the chooser carries fixed = True, which Planned
    reads (no regroup by the task layer either, as K1's fixed teams, diag/k1k2)."""
    def ch(env, uid, now, options):
        L = ladder(env)
        return L[k] if uid.startswith('M1:') else L[0]
    ch.fixed = True
    return ch


class apart:
    """v2 review fix (11-23, V2_LOG_KO.md 11.3 D2; user decision 11.1 (d)): H1's all-apart arm as a family. The first set
    (M1) goes apart at the start (H + C + A at t = 0) and stays apart, every unit searching, while the asking unit's seen
    share (sim.Env.seen_share: the share C1's estimate reads) is below theta; from then on -- and for the other sets
    throughout -- as hold (the redock rule: the nearest composition that carries a box it knows; docked sets stay docked).
    A unit whose search is over is asked with staying no option (Planned._choose1) and answers as hold too, so theta = 1
    is "apart until the search is over" and theta = 0 is hold started apart (the rule before). The threshold being
    reached is a decision point of its own (event(), read by Planned.ask), so theta means what it says. Tuned per
    condition like K2 (diag/k2v2.py --family apart); H1 compares against the best theta."""
    def __init__(self, theta):
        self.theta = theta

    def event(self, env, uid):
        return uid.startswith('M1:') and env.seen_share(uid) >= self.theta

    def __call__(self, env, uid, now, options):
        X = ladder(env)[2]                    # (v2 P7: the system's apart composition)
        if uid.startswith('M1:') and X in options and (env.t == 0. or now == X and env.seen_share(uid) < self.theta):
            return X
        return hold(env, uid, now, options)


def option(env, uid, now, form):
    """The head's option for wanting `form` (None: stay as `now`), as compose.option reads it: a FORM of the set's
    units into the target, its cost the reconfiguration's estimate plus, for units apart, the travel to meet."""
    if form == now:
        return None
    commit = form.endswith('!');form = form.rstrip('!')
    fam = uid.split(':')[0];units = [u for u in env.units.values() if u.uid.startswith(fam + ':')]
    bel = env.believed_set(uid)                                   # (11-05: the set as this unit knows it, not as it is)
    cur = tuple(sorted(b['ut'] for b in bel));target = tuple(sorted(comps(env)[form]))   # (v2 P7: from the description)
    cost = env._forms(cur).get(target, 300.)
    if len(bel) > 1:                                              # the travel to meet: to the nearest other unit as last heard
        me = bel[0];o = min(bel[1:], key=lambda b: math.dist((me['x'], me['y']), (b['x'], b['y'])))
        cost += env.sys.run_s(1, math.dist((me['x'], me['y']), (o['x'], o['y'])))
    return dict(kind='FORM', target=target, cost=cost, group=[u.uid for u in units], dist=0., commit=commit)


class HeadChooser:
    """The learned value head as the chooser: q of staying and of switching (set-level features); greedy within
    tie_s seconds keeps the anchor; sampling (training) is Boltzmann with stay_prior seconds on the anchor and an eps
    floor. v2 defect fix (V2_LOG_KO.md 24, 11-25): the anchor -- what the chooser answers without evidence: the ensemble's
    smallest gain, the greedy tie, the sampling prior -- is the base policy's answer (anchor(env, uid, now, options),
    hold: the composition head's rollout base), not staying. v1's hold always stayed, so the two were the same; v2's hold
    redocks at its events, where staying is a deviation from the base. anchor=None: staying (the v2 code before 11-25)."""
    def __init__(self, head, temp=30., mode='greedy', rng=None, eps=.1, stay_prior=30., tie_s=1., rec=None, anchor='hold'):
        self.head, self.temp, self.mode, self.rng, self.eps, self.prior, self.tie = head, temp, mode, rng, eps, stay_prior, tie_s
        self.rec = rec                                     # rec(env, uid, now, opts, S, C): a decision to branch on (training)
        self.anchor = hold if anchor == 'hold' else anchor

    def q(self, env, uid, opts, b=0):
        S, C = compose.features(env, uid, opts, True)
        if hasattr(self.head, 'cd') and not hasattr(self.head, 'parameters'):
            return self.head(S, C[:, :self.head.cd], b), S, C
        import torch
        with torch.no_grad():
            return self.head(torch.from_numpy(S)[None], torch.from_numpy(C[:, :self.head.cd])[None], b)[0].numpy(), S, C

    def __call__(self, env, uid, now, options):
        """The wanted composition among `options`; `now` not among them (the search apart is over: B0 regroups) ->
        staying is not an option (its q masked)."""
        alt = [f for f in options if f != now];names = [now] + alt
        opts = [None] + [option(env, uid, now, f) for f in alt]
        b = names.index(self.anchor(env, uid, now, options)) if self.anchor is not None else 0
        q, S, C = self.q(env, uid, opts, b)
        if now not in options:
            q = np.array(q, float);q[0] = -np.inf
        if self.rec is not None:
            self.rec(env, uid, now, names, S, C)
        j = compose.pick(q, self.mode, self.rng, self.temp, self.eps, self.tie, stay_prior=self.prior, base=b)
        return names[j]


_B0 = None


def _b0():
    """B0's own compose module (mascot_mission/compose.py), loaded by path: no ROS, no package import."""
    global _B0
    if _B0 is None:
        import importlib.util
        from pathlib import Path
        p = Path(__file__).resolve().parents[2] / 'software/ros2/src/mascot_mission/mascot_mission/compose.py'
        spec = importlib.util.spec_from_file_location('b0_compose', p);_B0 = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(_B0)
    return _B0


def b0_rule(env, uid, now, options):
    """B0's chooser (m2.snapshot -> compose.choose, all three teams, its margin) on what this unit knows: the units'
    places, the tower, the boxes named on the floor, how many are still to find, the things not named, the floor the
    cameras have not looked at, a box aboard, and the tower's room for the three docked (ring.room, B0's
    tower_room(lines, n=3)). After the search apart, anything but H-C-A is H-A + C (run_planned). v2: the number still to
    find is the unit's estimate (sim.Env.unfound), and the task layer's tier-3-only regroup comes first (R1)."""
    if tier3_only(env, uid, now, options):
        return 'HCA'
    B = _b0();fam = uid.split(':')[0];k = env.units[uid].know
    mine = env.believed_set(uid)                                  # (11-05: the set as this unit knows it)
    floor = [(tuple(r['xy']), r['cls']) for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is not None]
    found = sum(1 for o, r in k.objs.items() if r['cls'] is not None)
    things = sum(1 for o, r in k.objs.items() if isinstance(o, int) and r['state'] == 'floor' and r['cls'] is None)
    unseen = float((~k.occ & ~k.looked & ~k.dead).sum()) * env.grid.cell ** 2       # (its own map)
    lines = ring.lines_to_come(env, k) if env.ring else []
    room = k.goal is None or not lines or not env.ring or ring.room(env, k, lines, 3)
    snap = B.Snap(team=now, units={v['ut']: (v['x'], v['y']) for v in mine}, tower=None if k.goal is None else tuple(k.goal['xy']),
                  boxes=floor, unfound=env.unfound(uid), things=things, unseen_m2=unseen,      # (v2: estimated, decision (c))
                  aboard=any(v['cargo'] for v in mine), room_hca=bool(room))
    want = B.choose(snap)
    return want if want in options else ('HA+C' if 'HA+C' in options else options[0])

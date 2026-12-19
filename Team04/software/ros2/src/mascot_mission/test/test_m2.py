"""M2 in the 2D world: units that act at once keep their clocks in order; Undock and Dock as the skills do them."""
import math
import threading

import numpy as np

from test_localize import worldgen


def test_units_act_in_the_order_of_their_clocks():
    from mascot_mission.mission2d import Sched

    class Unit:
        def __init__(self):
            self.t = 0.0
    a, b = Unit(), Unit()
    sched, order = Sched([a, b]), []

    def act(u, steps):
        for d in steps:
            sched.at(u)
            order.append(('a' if u is a else 'b', u.t))
            u.t += d
        sched.leave(u)
    threads = [threading.Thread(target=act, args=(b, [2.0] * 4)), threading.Thread(target=act, args=(a, [3.0] * 3))]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert order == [('a', 0.0), ('b', 0.0), ('b', 2.0), ('a', 3.0), ('b', 4.0), ('a', 6.0), ('b', 6.0)]


def test_undock_backs_the_follower_off_and_dock_takes_it_back_only_from_where_it_was_tried():
    from mascot_mission.localize import compose, relative
    from mascot_mission.mission2d import CLEARANCE, Arena2D, MEMBERS
    w = worldgen().generate(3)
    r = w['robots']['head']
    head = (r['x'], r['y'], math.radians(r['heading_deg']))
    arena = Arena2D(w, np.random.default_rng(0))
    hca = arena.unit(MEMBERS, head)
    h, ca = arena.undock(hca, 'chest')
    assert h.members == ['head'] and ca.members == ['chest', 'abdomen'] and h.t == ca.t == 11.0
    gap = -relative(compose(h.sim.head, (-0.075, 0.0, 0.0)), compose(ca.sim.head, (0.075, 0.0, 0.0)))[0]
    assert abs(gap - CLEARANCE) < 0.01                                      # (a run is good to 3 %)
    code, hca = arena.dock(h, ca)                                           # 0.10 m behind, on the axis: validated
    assert code == 'OK' and hca.members == list(MEMBERS) and arena.log[-1]['validated']
    h, ca = arena.undock(hca, 'chest')
    ca.sim.head = compose(ca.sim.head, (0.0, 0.06, 0.0))                    # 6 cm off the axis: not even assumed
    code, unit = arena.dock(h, ca)
    assert code == 'NOT_FOUND' and unit is None and len(arena.units) == 2


def test_a_unit_does_not_retrace_into_another_that_came_since():
    """M2 seed 126: C, trapped after stepping aside, undid its moves into H-A, where A had run up meanwhile."""
    from types import SimpleNamespace
    from mascot_mission.mission import Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0), ['chest'])
    there = [(-0.35, 0.0, 0.0, 0.30, 0.24)]                         # a 2-train where it was 0.35 m back
    m.set_others(lambda: there)
    assert not m.nav.may_retrace('run', 0.35)                       # back where it came from: into it
    assert m.nav.may_retrace('run', -0.35)                          # (the other way: clear)
    there[:] = [(-1.5, 0.0, 0.0, 0.30, 0.24)]
    assert m.nav.may_retrace('run', 0.35)
    there[:] = [(0.5, 0.0, 0.0, 0.30, 0.24)]                        # one came ahead since its look along was planned
    assert not m.nav.motion_ok('run', 0.4) and m.nav.motion_ok('run', 0.1) and m.nav.motion_ok('turn', 1.5)


def test_a_failed_dock_is_tried_again_from_the_run_up():
    """MuJoCo M2 seed 84: the split's Dock (A behind H) came back MISALIGNED and the mission ended there."""
    from mascot_mission import m2
    from mascot_mission.mission2d import Arena2D
    real, calls = Arena2D.dock, []

    def flaky(self, lead, fol):                                     # the first Dock fails, the follower where it was
        calls.append(fol.members)
        return ('MISALIGNED', None) if len(calls) == 1 else real(self, lead, fol)
    Arena2D.dock = flaky
    try:
        res = m2.run_m2_2d(worldgen().generate(31), 31, d3=True)
    finally:
        Arena2D.dock = real
    assert res['split'] and res['ok'] and calls[:2] == [['abdomen'], ['abdomen']]
    tries = [e for e in res['log'] if e['what'] == 'dock']
    assert [e['code'] for e in tries][:2] == ['MISALIGNED', 'OK'] and [e['attempt'] for e in tries][:2] == [1, 2]


def test_the_three_apart_dock_again_and_carry_every_box_docked():
    """dock_all: after looking for everything apart, the three dock as H-C-A (regroup3), which carries every box."""
    from mascot_mission import m2
    res = m2.run_m2_2d(worldgen().generate(31), 31, d3=True, three=True, dock_all=True, one_per_trip=False)
    loads = [e for e in res['log'] if e['what'] == 'load' and e.get('code') == 'OK']
    assert res['ok'] and res['split'] and loads and {e['unit'] for e in loads} == {'HCA'}


def test_a_camera_does_not_name_things_through_another_unit():
    """MuJoCo M2 seed 20: C, backed off H after the split, named H's rear a lying tier-2 box 0.16 m before H."""
    from types import SimpleNamespace
    from mascot_mission.mission import Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0), ['chest'])
    m.set_others(lambda: [(0.20, 0.0, 0.0, 0.15, 0.24)])          # H, 5 cm before C's front, its rear to C
    assert not m.in_sight((0.323, 0.052))                           # the phantom: through H
    assert not m.in_sight((0.20, 0.03))                             # on H itself
    assert m.in_sight((0.10, 0.6)) and m.in_sight((-0.5, 0.3))      # beside and behind: clear


def test_the_nodes_timers_run_on_the_simulated_clock_after_it_moves():
    """Humble's rcl_wait woke an idle node ~1000 times a wall second between /clock messages (2026-10-08)."""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rosgraph_msgs.msg import Clock
    from mascot_mission.mission_node import every
    ctx = Context()
    rclpy.init(context=ctx, domain_id=231)
    try:
        node = Node('every_test', context=ctx, parameter_overrides=[Parameter('use_sim_time', value=True)])
        seen = []
        every(node, 0.1, lambda: seen.append(node.get_clock().now().nanoseconds))
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)

        def clock(t):                                               # as a /clock message sets it
            m = Clock()
            m.clock.sec, m.clock.nanosec = divmod(round(t * 1e9), 10 ** 9)
            node._time_source.clock_callback(m)
            ex.spin_once(timeout_sec=0.05)
        for k in range(1, 26):                                      # 20 ms a message for 0.5 s
            clock(0.02 * k)
        assert seen == [120_000_000, 220_000_000, 320_000_000, 420_000_000]
        clock(1.0)                                                  # a jump over several periods: once
        assert len(seen) == 5
        for t in (0.0, 0.05, 0.1):                                  # a reset takes the clock back: due a period on
            clock(t)
        assert seen[5:] == [100_000_000]
    finally:
        rclpy.shutdown(context=ctx)


def test_unfound_s_by_tier_counts_is_every_draw():
    """compose.unfound_s sums over how many of each tier; the same as over every one of the 3**k draws (the earlier
    code), to rounding."""
    import itertools
    from mascot_mission.compose import LENGTH, PASSAGE, C, unfound_s
    for n in (2, 3):
        for small in (False, True):
            for k in range(7):
                one, rider, total = C['trip_s'][n] + C['per_m'][n] * 3.0, C['extra_s'] + C['per_m'][n] * 1.5, 0.0
                for tiers in itertools.product((1, 2, 3), repeat=k):
                    used = []
                    for t in sorted((t for t in tiers if not (small and t == 3)), reverse=True):
                        i = next((i for i, u in enumerate(used) if u + LENGTH[t] <= PASSAGE[n] + 1e-9), None)
                        if i is None:
                            used.append(LENGTH[t])
                        else:
                            used[i] += LENGTH[t]
                    boxes = sum(1 for t in tiers if not (small and t == 3))
                    total += len(used) * one + (boxes - len(used)) * rider
                assert abs(unfound_s(n, k, small) - total / 3 ** k) < 1e-9, (n, k, small)


def test_the_v2_rules_redock_from_what_the_set_knows():
    """v2 P9 (research/fastsim_v2 planned.redock, hold, b0_rule, split_once): H-A + C with tier 3 only known docks
    (H-C-A); apart, the nearest composition carrying a box known; staying not offered: H-A + C; P0 stays docked."""
    from mascot_mission.m2 import Snap, b0_choose, hold, redock
    from mascot_mission.mission_node import rule_choose
    from mascot_mission.perceive2d import Knowledge
    kb = Knowledge()
    assert redock(kb) is None
    kb.objects = [dict(kind='box', tier=3), dict(kind='box', tier=1, state='laid'), dict(kind='box', tier=2, claimed='/m2')]
    assert redock(kb) == 'HCA'                          # (one laid, one another set goes for: not this set's to carry)
    kb.objects.append(dict(kind='box', tier=1))
    assert redock(kb) == 'HA+C'
    every = ('HCA', 'HA+C', 'H+C+A')

    def s(team, rd, options=every):
        return Snap(team=team, units={'HA': (0.0, 0.0), 'C': (1.0, 0.0)}, redock=rd, options=options)
    assert hold(s('HA+C', 'HCA')) == 'HCA' and hold(s('HA+C', 'HA+C')) == 'HA+C' and hold(s('HCA', 'HCA')) == 'HCA'
    assert hold(s('H+C+A', 'HA+C')) == 'HA+C' and hold(s('H+C+A', 'HCA')) == 'HCA' and hold(s('H+C+A', None)) == 'H+C+A'
    assert hold(s('H+C+A', None, ('HCA', 'HA+C'))) == 'HA+C' and hold(s('HCA', 'HA+C', ('HA+C', 'H+C+A'))) == 'HA+C'
    assert b0_choose(s('HA+C', 'HCA')) == 'HCA' and b0_choose(s('HCA', 'HCA')) == 'HCA'
    s1 = rule_choose('S1')
    assert s1(s('HCA', None)) == 'HA+C' and s1(s('HA+C', 'HCA')) == 'HCA' and s1(s('HA+C', 'HA+C')) == 'HA+C'
    assert rule_choose('P0')(s('HCA', 'HA+C', ('HA+C', 'H+C+A'))) == 'HCA'


def test_a_team_wanted_with_a_box_aboard_is_made_once_it_is_gone():
    """v2 P9 (research/fastsim_v2 planned.Planned.ask, _choose1): docked, the chooser asked at an event while a box is
    aboard answers H-A + C; the train delivers first, then splits -- the wish is not lost to the next step's ask (no event
    since: 'HCA'), nor asked again on the way."""
    from types import SimpleNamespace
    from mascot_mission import m2
    from mascot_mission.mission import Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0), ['head', 'chest', 'abdomen'])
    box = dict(id=1, xy=(1.0, 0.0), kind='box', tier=1, standing=True, looks=1)
    script = iter([('load', [box]), ('name', [box]), ('deliver', [])])
    done, asked, splits = [], [], []

    def step():
        what, aboard = next(script, ('end', []))
        if what == 'end':
            return 'all laid'
        if what == 'name':                            # (an event while the box is aboard)
            m.kb.objects.append(dict(id=2, xy=(2.0, 0.0), kind='box', tier=2, standing=True, looks=1))
        m.carried = aboard
        done.append(what)
        return ''
    m.step = step
    team = SimpleNamespace(first=m, live=[m])

    def choose(snap):
        asked.append((snap.team, snap.aboard))
        return 'HCA' if len(asked) == 1 else 'HA+C'
    keep = m2.split
    m2.split = lambda team_, m_, three=False: splits.append(list(done)) or None   # (no room: still docked, asked again)
    try:
        m2.run_planned(team, m, choose)
    finally:
        m2.split = keep
    assert splits == [['load', 'name', 'deliver']], splits   # (made once the box was gone, not while aboard nor never)
    assert len(asked) == 2, asked                            # (the start, the event; not again on the way)


def test_the_v2_comparison_rules_answer_as_the_fast_simulator_s():
    """v2 P9 (B2; research/fastsim_v2 planned: hold, first_split, apart, first_kept; results/v2 named.json and
    apart_selected.json): H1none holds from the docked start; H1split splits the first set only, once, at the start;
    H1apart sends the first set apart at the start and keeps it apart while the seen share is under theta (its own
    decision point: event), then holds; FIXsplit wants its start team always and is fixed; named picks the condition's
    selected rule. (The answers against the fast simulator's own functions: research/fastsim_v2/p9/test_rules_v2.py.)"""
    from types import SimpleNamespace
    from mascot_mission.m2 import Snap
    from mascot_mission.mission_node import rule_choose, v2_selected
    every = ('HCA', 'HA+C', 'H+C+A')

    def s(team, rd=None, seen=0.0, options=every):
        return Snap(team=team, units={}, redock=rd, seen=seen, options=options)
    for first in (True, False):
        none, split = rule_choose('H1none', first), rule_choose('H1split', first)
        assert none(s('HCA')) == 'HCA' and none(s('HCA', 'HA+C')) == 'HCA' and none(s('HA+C', 'HCA')) == 'HCA'
        assert split(s('HCA')) == ('HA+C' if first else 'HCA') and split(s('HCA')) == 'HCA'   # (the start only)
        assert split(s('H+C+A', 'HA+C')) == 'HA+C'                                             # (then hold)
        fix = rule_choose('FIXsplit', first)
        assert fix.fixed and fix(s('HCA')) == fix(s('HA+C', 'HCA')) == ('HA+C' if first else 'HCA')
    theta = v2_selected('apart', 1, float('inf'))[0]
    assert theta == 0.5 and v2_selected('apart', 2, 2.0) == [0.75] and v2_selected('apart', 2, 1.0) == [0.5]
    ap = rule_choose('H1apart', True, 1, float('inf'))
    assert ap.theta == theta and ap(s('HCA')) == 'H+C+A'                                         # (the start)
    assert ap(s('H+C+A', 'HA+C', seen=0.3)) == 'H+C+A'                                           # (under theta: apart)
    assert ap(s('H+C+A', 'HA+C', seen=0.6)) == 'HA+C' and ap(s('H+C+A', None, seen=0.6)) == 'H+C+A'   # (then hold)
    assert ap(s('H+C+A', None, seen=0.3, options=('HCA', 'HA+C'))) == 'HA+C'                     # (staying no option)
    team = lambda share: SimpleNamespace(first=SimpleNamespace(seen_share=lambda: share))
    assert not ap.event(team(0.49)) and ap.event(team(0.5))
    other = rule_choose('H1apart', False, 2, 2.0)
    assert other.theta == 0.75 and other(s('HCA')) == 'HCA' and not other.event(team(0.9))
    assert rule_choose('named', True, 1, 2.0).rule == 'H1apart' and rule_choose('named', False, 2, 1.0).rule == 'FIXsplit'


def test_run_planned_asks_at_a_chooser_s_own_event_and_a_fixed_team_is_never_merged():
    """v2 P9 (B2; planned.Planned.ask, Planned.fixed): docked, a chooser whose event changes (H1apart's threshold) is
    asked although nothing else happened; H-A + C whose carrier is stuck (nothing it can carry) merges back, unless the
    chooser is fixed (FIXsplit): then the set's mission ends there."""
    from types import SimpleNamespace
    from mascot_mission import m2
    from mascot_mission.mission import Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0), ['head', 'chest', 'abdomen'])
    steps, asked = [], []
    m.step = lambda: steps.append(1) or ('all laid' if len(steps) == 3 else '')
    team = SimpleNamespace(first=m, live=[m])

    def choose(snap):
        asked.append(len(steps))
        return 'HCA'
    choose.event = lambda team_: len(steps) >= 2               # (the threshold reached after the second step)
    m2.run_planned(team, m, choose)
    assert asked == [0, 2], asked                              # (the start; the event; nothing else happened)
    keep = (m2.split, m2.run_units, m2.merge)
    for fixed in (False, True):
        merged = []
        mha = SimpleNamespace(carried=[], train=SimpleNamespace(now=lambda: 0.0), limit=1e9)
        m2.split = lambda team_, m_, three=False: (mha, SimpleNamespace())
        m2.run_units = lambda team_, a, b, until=None: {'carrier': 'stuck: only boxes too long for this train'}
        m2.merge = lambda team_, a, b: merged.append(1) or None
        ch = (lambda snap: 'HA+C')
        if fixed:
            ch.fixed = True
        try:
            why = m2.run_planned(team, m, ch)[0]
        finally:
            m2.split, m2.run_units, m2.merge = keep
        assert (merged, why) == (([], 'stuck: only boxes too long for this train') if fixed else ([1], 'merge failed')), (fixed, merged, why)


def test_a_mission_told_the_arena_reckons_the_simulator_s_seen_share():
    """v2 P9 (B2; research/fastsim_v2 sim.Env.seen_share): told the arena, the share's floor is the arena's (not the
    floor mapped so far), and the lidar's part is the mapped floor within LIDAR_RANGE of LIDAR_HITS travel stands; untold,
    the share is phase A's."""
    from types import SimpleNamespace
    from mascot_mission.mission import LIDAR_RANGE, Mission
    train = SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0)
    told = Mission(train, ['head', 'chest', 'abdomen'], arena=(0.0, 0.0, 0.0, 8.0, 4.0))
    untold = Mission(train, ['head', 'chest', 'abdomen'])
    for m in (told, untold):
        g = m.loc.grid
        g.seen[np.abs(g.origin[0] + (np.arange(g.n) + 0.5) * g.res) <= 1.0, :] = True   # (mapped: a 2 m band)
    floor = told.arena_floor().sum()
    s0 = told.seen_share()
    assert s0 < 0.05 and abs(floor * told.loc.grid.res ** 2 - 32.0) < 0.5            # (the arena's floor, 8 x 4 m)
    told.sweep()
    told.log.append({})                                                               # (a new decision: no cache)
    assert told.seen_share() == s0                                                    # (one sweep: not registered yet)
    told.sweep()
    told.log.append({})
    s2 = told.seen_share()
    band = (told.loc.grid.seen & told.arena_floor()).sum() / floor                  # (the mapped band, all within 3 m)
    assert LIDAR_RANGE == 3.0 and abs(s2 - band) < 0.02, (s2, band)
    assert untold.seen_share() > 0.0 and untold.stands is None                        # (phase A: its mapped floor)

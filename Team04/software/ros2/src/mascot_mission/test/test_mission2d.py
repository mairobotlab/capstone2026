import math
"""M1 end to end in the 2D world (mission.Mission over mission2d.Train2D): a world it is known to finish, judged on the
truth; the battery over many worlds is simulation-side (see the validation notes)."""
import pytest

from mascot_mission.mission2d import run_2d
from test_localize import worldgen


def test_one_train_lays_every_box_by_the_tower_and_hits_nothing():
    w = worldgen().generate(3)
    r = run_2d(w, 3)
    assert r['ok'] and r['why'] == 'all delivered (truth)', {k: r[k] for k in ('why', 'delivered', 'n', 'danger', 'bumped')}
    assert not r['danger'] and not r['bumped']
    assert all(d <= 0.5 for d in r['far'])


def test_the_operators_stop_ends_the_mission_before_its_next_decision():
    import numpy as np
    from mascot_mission.mission import Mission
    from mascot_mission.mission2d import MEMBERS, Train2D
    w = worldgen().generate(3)
    train = Train2D(w, np.random.default_rng(3))
    m = Mission(train, MEMBERS, start=train.head0)
    asked = []
    m.halted = lambda: asked.append(train.t) or len(asked) > 3      # the Stop comes after 3 decisions
    assert m.run() == 'stopped by the operator'
    assert len(asked) == 4 and asked[-1] > asked[0] and train.t == asked[-1]   # it moved, then nothing after the Stop


def test_boxes_in_the_passage_move_only_when_a_gate_meets_them():
    from pytest import approx
    from mascot_mission.mission2d import Passage
    p = Passage()
    a, b = dict(tier=1), dict(tier=2)                    # 110 and 215 mm in a 385.5 mm passage
    p.boxes = [[a, 0.02], [b, 0.14]]
    p.run(-0.02)                                         # backing up 2 cm: on the floor, 2 cm further forward in it
    assert (p.boxes[0][1], p.boxes[1][1]) == (approx(0.04), approx(0.16))
    p.run(-0.10)                                         # the front gate meets b and pushes it, and b a
    assert (p.boxes[0][1], p.boxes[1][1]) == (approx(0.3855 - 0.215 - 0.11), approx(0.3855 - 0.215))
    p.run(0.5)                                           # forwards: the rear gate gathers them
    assert (p.boxes[0][1], p.boxes[1][1]) == (approx(0.0), approx(0.11))


def test_a_laid_box_is_found_again_where_it_was_laid_and_one_aboard_nowhere():
    from mascot_mission.perceive2d import Knowledge
    kb = Knowledge()
    kb.objects = [dict(id=1, xy=(0.0, 0.0), kind='box', state='aboard'), dict(id=2, xy=(1.0, 0.0), kind='box', state='laid')]
    assert kb.near((0.0, 0.0)) is None                   # aboard: no longer where it was found
    assert kb.near((1.15, 0.0))['id'] == 2               # laid: its place reckoned, a sighting 15 cm off is it,
    assert kb.near((1.40, 0.0))['id'] == 2               # and 40 cm off (MuJoCo worlds5 1: a tier 3 seen end on)
    assert kb.near((1.50, 0.0)) is None


def test_all_laid_only_with_no_box_left_to_bring():
    """MuJoCo worlds5 1: a laid box named again, loaded and laid twice: five laid, the fifth box found but never brought.
    v2 P9 (count-free): the mission ends 'all laid' only with nothing left to look at and no box known still to bring."""
    from types import SimpleNamespace
    from mascot_mission.mission import Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0), ['head', 'chest', 'abdomen'])
    m.explore_step = lambda: False                                   # nothing left to look at
    m.kb.objects = [dict(id=1, xy=(0.0, 0.0), kind='box', tier=1, state='laid'), dict(id=2, xy=(0.1, 0.0), kind='box', tier=1, state='laid'),
                    dict(id=3, xy=(2.0, 0.0), kind='box', tier=3, looks=1), dict(id=4, xy=(-1.0, 0.0), kind='tower', tier=0, looks=1)]
    assert m.decide() is not None                                    # the fifth box to bring: it goes for it
    m.kb.objects[2]['state'] = 'laid'
    assert m.decide() is None and m.why == 'all laid'


def test_loads_are_chosen_for_the_fewest_trips():
    from mascot_mission.mission import worth_loading
    b = [dict(tier=t, id=i) for i, t in enumerate((1, 1, 2, 2))]
    assert worth_loading(b[1:], b[1:], 0.110) == b[2:]    # a tier 1 aboard: a tier 2 next (1+2, 1+2), not 1+1, 2, 2
    assert worth_loading(b, b, 0.0) == b                  # empty: any box starts a best load


def test_fewest_trips_by_counts_is_every_order():
    """fewest_trips counts boxes per length; the same as next fit over every permutation (the earlier code)."""
    import itertools
    import random
    from mascot_mission.mission import fewest_trips

    def every_order(lengths, passage):
        best = len(lengths)
        for order in set(itertools.permutations(lengths)):
            n, used = 1, 0.0
            for L in order:
                if used + L > passage + 1e-9:
                    n, used = n + 1, 0.0
                used += L
            best = min(best, n)
        return best
    rng = random.Random(0)
    for _ in range(300):
        L = [rng.choice((0.110, 0.215, 0.320, 0.5)) for _ in range(rng.randrange(0, 8))]
        for passage in (0.2355, 0.3855):
            assert fewest_trips(L, passage) == every_order(L, passage), (L, passage)


def test_a_box_sighted_a_little_off_is_the_same_box_but_laid_ones_stay_apart():
    """MuJoCo seed 118: a look 10.6 cm off made a second entry for one box; each blocked the other's load."""
    from mascot_mission.perceive2d import Knowledge
    kb = Knowledge()
    kb.objects = [dict(id=1, xy=(0.0, 0.0), kind='box'), dict(id=2, xy=(0.08, 0.0), kind='unknown'),
                  dict(id=3, xy=(2.0, 0.0), kind='box', state='laid'), dict(id=4, xy=(2.2, 0.0), kind='box', state='laid')]
    assert kb.near((0.106, 0.0), kind='box')['id'] == 1         # the box, not the nearer unknown
    assert kb.near((0.106, 0.0))['id'] == 2                     # (no kind: the nearest, as before)
    assert kb.near((0.3, 0.0), kind='box') is None
    assert kb.near((2.19, 0.0), kind='box')['id'] == 4          # laid end to end: the nearest, not merged


def test_a_box_a_failed_load_may_have_pushed_over_is_kept_clear_until_seen():
    """Seed 169 in 2D: LoadBox tipped a box, lost it (its face in shade) and the mission, still taking it for standing,
    backed into it twice. Until seen again: all it can cover lying is kept clear, and a sighting that far off is it."""
    from types import SimpleNamespace
    from mascot_mission.mission import Mission, fallen_unseen
    from mascot_mission.perceive2d import Knowledge
    kb = Knowledge()
    box = dict(id=1, xy=(0.0, 0.0), kind='box', tier=3, standing=True, looks=0, fallen=0.0, moved=True)
    kb.objects = [box]
    discs = Mission.objects(SimpleNamespace(kb=kb, others=None, keep_off=None))
    cover = lambda p: any(math.dist(p, d[:2]) <= d[2] for d in discs)
    assert fallen_unseen(box) and cover((0.36, 0.0)) and cover((0.33, 0.14)) and not cover((-0.15, 0.0))
    assert kb.near((0.2, 0.05), kind='box') is box                  # where it lies: the same box
    box['looks'] = 1                                                # seen again: a box like any other
    assert not fallen_unseen(box) and len(Mission.objects(SimpleNamespace(kb=kb, others=None, keep_off=None))) == 1


def test_a_box_loadbox_failed_on_3_times_waits_while_boxes_are_missing():
    """MuJoCo seed 110: a box slid instead of tipping 5 times (2500 s) while two boxes were still to be found."""
    from types import SimpleNamespace
    from mascot_mission.mission import Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0), ['head', 'chest', 'abdomen'])
    explored, left = [], [True]                                     # (v2 P9, count-free: 'boxes missing' = the search
    m.explore_step = lambda: explored.append(1) or left[0]          #  not over, explore_step finds something)
    box = dict(id=1, xy=(1.0, 0.0), kind='box', tier=1, standing=True, looks=1, fails=3)
    m.kb.objects = [box, dict(id=2, xy=(-1.0, 0.0), kind='tower', tier=0, looks=1)]
    m.decide()
    assert explored == [1]                                          # something left to look at: look first
    left[0] = False
    assert m.decide() is not None and explored == [1, 1]            # nothing left to look at: try it again
    box['fails'] = 1
    left[0] = True
    m.decide()
    assert explored == [1, 1]                                       # under 3 failures: load it as before


def test_a_box_given_up_for_good_does_not_keep_the_unit_exploring():
    """MuJoCo final world 20: a ghost of a box already loaded failed 6 times (NOT_FOUND); still among the boxes H-A
    could carry, it kept H-A sweeping floor patches 800 s while C waited for the merge."""
    from types import SimpleNamespace
    from mascot_mission.mission import GIVE_UP, Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0), ['head', 'abdomen'])
    explored, left = [], [False]                                    # (v2 P9, count-free: the search ends with the
    m.explore_step = lambda: explored.append(1) or left[0]          #  floor and the things, explore_step)
    ghost = dict(id=2, xy=(1.0, 0.0), kind='box', tier=1, standing=False, looks=1, fails=GIVE_UP, skip=True)
    m.kb.objects = [dict(id=1, xy=(-1.0, 0.5), kind='box', tier=1, looks=1, state='laid'), ghost,
                    dict(id=3, xy=(-1.0, 0.0), kind='tower', tier=0, looks=1)]
    assert m.decide() is None and m.why == 'boxes found but not reachable'   # nothing left to look at, the one left
    left[0] = True                                                  # given up: no more search; floor still to see:
    assert m.decide() is not None and explored == [1, 1]            # the search goes on (for the floor, not the box)


def test_floor_known_clear_has_no_gaps_a_box_fits_in():
    """MuJoCo seed 110: one cell never looked at, 2 cm beside the train, kept it from backing out after a load."""
    from types import SimpleNamespace
    from mascot_mission.mission import Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0), ['head', 'chest', 'abdomen'])
    m.swept[...] = False
    m.looked[100:120, 100:120] = True
    m.looked[105, 105] = m.looked[110, 108:112] = False           # a cell, a strip one cell wide: no box fits
    m.looked[115:117, 115:117] = False                             # 2 x 2 cells: a 5 cm box fits
    k = m.known_floor()
    assert k[105, 105] and k[110, 108:112].all()
    assert not k[115:117, 115:117].any() and not k[99, 110] and k[100:115, 100:115].all()


def test_a_failed_load_forgets_where_the_box_stood_though_the_look_after_saw_it_lying():
    """Seed 118 in 2D: the look after a failed load saw the box lying, so its standing returns stayed mapped (a thing at
    its end, later under the train)."""
    from types import SimpleNamespace
    from pytest import approx
    from mascot_mission.mission import Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0, load_box=lambda box, **k: 'MISALIGNED',
                                skill_attempts=lambda: 2, skill_box=lambda est: None), ['head', 'chest', 'abdomen'])
    box = dict(id=1, xy=(1.0, 0.0), kind='box', tier=3, standing=True, looks=2)
    m.kb.objects = [box]
    ij = tuple(m.loc.grid.index((1.0, 0.0)))
    m.loc.grid.hits[ij] = 5                                         # where it stood: seen from two places
    m.nav.go = lambda *a, **k: dict(ok=True, legs=0, why='', time_s=0.0)
    m.skill_done = lambda before, back=0.0: box.update(standing=False, xy=(1.3, 0.0))   # the look after: lying on
    m.load(box)
    assert m.loc.grid.hits[ij] == 0 and box['fallen'] == approx(0.0)


def test_a_box_pushed_over_and_seen_lying_by_loadbox_is_taken_lying_there():
    """2D seed 12: LoadBox pushed the box over, then its back-up was refused (BLOCKED); kept clear as 'fallen' unseen,
    as far as it might have gone, it left no way to it in a pocket. LoadBox's camera saw it lying: it lies there."""
    from types import SimpleNamespace
    from mascot_mission.mission import Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0, load_box=lambda box, **k: 'BLOCKED',
                                skill_attempts=lambda: 1, skill_box=lambda est: (1.3, 0.02, 0.05, False)),
                ['head', 'chest', 'abdomen'])
    box = dict(id=1, xy=(1.0, 0.0), kind='box', tier=3, standing=True, looks=2, face=0.1, face_err=0.02)
    m.kb.objects = [box]
    m.nav.go = lambda *a, **k: dict(ok=True, legs=0, why='', time_s=0.0)
    m.skill_done = lambda before, back=0.0: None
    m.load(box)
    assert box['xy'] == (1.3, 0.02) and not box['standing'] and box['tipped'] and 'fallen' not in box and 'face' not in box



def test_loadbox_backs_up_only_with_room_behind():
    """LoadBox asks the rear lidar before a run backwards (load.py move, mirrored by Train2D.back): with the tower
    0.2 m behind the rear gate a 0.3 m back-up is refused; with nothing within reach it is made (2D seed 41: a blind
    shuffle reached the tower)."""
    import numpy as np
    from mascot_mission.mission2d import Train2D
    w = worldgen().generate(5)                              # (nothing within 1.2 m behind the train)
    head = w['robots']['head']
    h = math.radians(head['heading_deg'])
    t = Train2D(w, np.random.default_rng(5))
    t0 = t.sim.head
    assert t.back(0.3) and math.dist(t.sim.head[:2], t0[:2]) > 0.25
    xb = -0.075 - 0.30 - 0.2 - 0.025                        # the tower's centre 0.2 m behind the rear gate
    w['tower'].update(x=head['x'] + xb * math.cos(h), y=head['y'] + xb * math.sin(h))
    t = Train2D(w, np.random.default_rng(5))
    t0 = t.sim.head
    assert not t.back(0.3) and t.sim.head == t0 and t.log[-1]['what'] == 'BACK_REFUSED'


def test_a_thing_alone_with_no_colour_from_one_side_is_looked_at_again_but_not_a_tables_leg():
    """2D cur_r2: 8 of M1's 9 longest searches were a box or the tower named an obstacle, its face in shade, swept for
    35-71 times before it was looked at again (Mission._explore_step: lone things first, from 120 deg away)."""
    from types import SimpleNamespace
    from pytest import approx
    from mascot_mission.mission import Mission, dark_arc
    thing = lambda x, y: dict(xy=(x, y), kind='obstacle', source='lidar')
    o = thing(0.0, 0.0)
    me = SimpleNamespace(kb=SimpleNamespace(objects=[o, thing(0.6, 0.0), thing(0.0, 1.2), thing(0.6, 1.2)]))
    assert not Mission.lone(me, o)                       # a table's leg: one leg across, one along, square
    me.kb.objects = [o, thing(0.6, 0.0), thing(0.9, 0.9)]
    assert Mission.lone(me, o)                           # two things off, not square to each other from it
    me.kb.objects = [o, thing(0.36, 0.0)]
    assert not Mission.lone(me, o)                       # a chair's leg
    assert dark_arc(dict(dark_from=[0.0])) == 0.0
    assert math.degrees(dark_arc(dict(dark_from=[math.radians(350.0)], views=[math.radians(20.0)]))) == approx(30.0)
    assert math.degrees(dark_arc(dict(views=[0.0, math.radians(100.0), math.radians(200.0)]))) == approx(200.0)


def test_a_loaded_boxs_lidar_track_makes_no_new_thing():
    """Its track outlives it a few scans; the thing it made was named an obstacle where nothing stood (2D cur_r2: 8 %
    of the things the camera was sent to)."""
    from mascot_mission.perceive2d import Knowledge
    kb = Knowledge()
    kb.objects = [dict(id=1, xy=(1.0, 0.0), kind='box', state='aboard', loaded_from=(1.0, 0.0))]
    assert kb.vacated((1.04, 0.03)) and kb.vacated((1.0, 0.11)) and kb.vacated((1.29, 0.0))      # (MuJoCo worlds5 9, 5)
    assert not kb.vacated((1.5, 0.0))


def test_a_box_named_twice_is_one_once_loaded():
    """MuJoCo worlds5 5: LoadBox lost a tier 1 and placed it lying 0.5 m off; the camera named it again where it stood
    and that one was loaded; the first stayed a box to bring, 206 'load: no way', the merge 1800 s late."""
    from mascot_mission.perceive2d import Knowledge
    kb = Knowledge()
    loaded = dict(id=32, xy=(2.25, 3.39), kind='box', tier=1, state='aboard', loaded_from=(2.25, 3.39))
    ghost = dict(id=19, xy=(2.55, 3.22), kind='box', tier=1, standing=False)
    other = dict(id=8, xy=(2.25, 4.1), kind='box', tier=3)           # 0.71 m off: another box
    kb.objects = [ghost, loaded, other]
    objs = kb.objects
    assert kb.ghosts(loaded) == [ghost] and kb.objects == [loaded, other] and kb.objects is objs


def test_a_line_of_boxes_takes_less_room_round_the_tower_a_box_and_the_arcs_take_lines_in_turn():
    """Mission.line_halfangle (3-train, adaptive gap): tier 1 alone 33 deg, 1+1 46, 1+1+1 73 (three alone: 99);
    arcs_take: one line ends each free arc; the others' half-angles fit within the arcs."""
    import numpy as np
    from types import SimpleNamespace
    from pytest import approx
    from mascot_mission.mission import Mission, arcs_take
    from mascot_mission.plan import Body
    me = SimpleNamespace(radius=0.5, adaptive_gap=True, body=Body(3))
    deg = lambda t: math.degrees(Mission.line_halfangle(me, t))
    assert (deg([1]), deg([1, 1]), deg([1, 1, 1]), deg([1, 2]), deg([2, 1])) == (approx(33), approx(46), approx(73), approx(60), approx(73))
    r = math.radians
    free = np.zeros(72, bool)
    free[0:13] = True                                   # one arc, 60 deg from its first free bearing to its last
    assert arcs_take(free, [r(30), r(30), r(30)])       # 30 + 30 within, the third ends it
    assert not arcs_take(free, [r(30), r(35), r(43)])   # 30 + 35 > 60
    assert arcs_take(free, [r(64)])                     # three boxes in one line
    free[36:38] = True                                  # a second arc: one bearing's width (5 deg)
    assert arcs_take(free, [r(30), r(35), r(43)])       # 43 ends one arc, 35 the other: 30 within the first
    assert arcs_take(np.ones(72, bool), [r(90)] * 4) and not arcs_take(np.ones(72, bool), [r(90)] * 5)
    free = np.zeros(72, bool)
    free[16] = free[22:25] = True                       # 80 deg; 110-120 deg: two arcs 30 deg apart
    assert arcs_take(free, [r(46)]) and not arcs_take(free, [r(46), r(46)])   # (2D worlds5cal 113: two tier 3)


def test_the_room_kept_round_the_tower_is_what_the_planner_then_asks_of_a_line_laid():
    """2D worlds5cal 113: the half-angles by hand were 2-9 deg short of what plan.delivery_bearings then asked, and the
    fifth box had no bearing left. A line Mission.lay lays, kept clear of as Mission.objects does: the planner frees
    bearings from line_halfangle on, not before."""
    import numpy as np
    from types import SimpleNamespace
    from mascot_mission.grid import Grid
    from mascot_mission.mission import Mission, lying_discs
    from mascot_mission.plan import UNLOAD_GAP, Body, Planner, delivery_bearings
    from mascot_mission.sim2d import BOX_LEN
    for n, tiers in ((3, [3]), (3, [2, 1]), (2, [1, 1])):
        body = Body(n)
        me = SimpleNamespace(radius=0.5, adaptive_gap=True, body=body, carried=[dict(tier=t) for t in tiers])
        g = Mission.gap_max(me)                                       # the gates opened there, the train ran on
        me.loc = SimpleNamespace(pose=(g + body.unload_run + body.length / 2 + body.head_offset(), 0.0, 0.0))
        me.rear = lambda: Mission.rear(me)
        Mission.lay(me)
        grid = Grid(half=1.5)
        grid.seen[:] = True
        P = Planner(grid, body)
        P.search((1.2, 1.2, 0.0), lambda p, X, Y, A: np.zeros(X.shape, bool),
                 [d for o in me.carried for d in lying_discs(o['xy'], o['yaw'], BOX_LEN[o['tier']])])
        free = np.flatnonzero(delivery_bearings(P, (0.0, 0.0), UNLOAD_GAP, n=360))
        assert min(min(i, 360 - i) for i in free) == round(math.degrees(Mission.line_halfangle(me, tiers)))


def test_h_a_keeps_the_room_the_three_docked_need_for_a_tier_3_box_to_come():
    """2D worlds5cal 113 (M2): H-A laid its lines where its own body still had room, and the three docked, longer,
    found no bearing left for the last tier 3 box. Its reservation is now for the train that lays each line."""
    import numpy as np
    from types import SimpleNamespace
    from mascot_mission.mission import Mission
    from mascot_mission.plan import Body
    me = SimpleNamespace(radius=0.5, adaptive_gap=True, body=Body(2), carried=[dict(tier=1)])
    me.lines_to_come = lambda but=None: [[3]]
    free2, free3 = np.zeros(72, bool), np.zeros(72, bool)
    free2[0:30] = True                                          # H-A may back in at 0-145 deg
    free3[0:12] = True                                          # the three docked at 0-55 only
    me.free_bearings = lambda tower, n=None: free3 if n == 3 else free2
    me.line_halfangle = lambda t, back=None: Mission.line_halfangle(me, t, back)
    ok = Mission.delivery_within(me, None)
    assert ok[0] and ok[24] and not ok[6]                      # 30 deg: the three docked would have none left


def test_no_box_stands_where_the_robot_cannot_get_in(monkeypatch):
    """The user's rule (2026-10-16): no box between a wall and a chair, the robot cannot get in. Calibration world 115:
    a tier 1 0.75 m from the wall with chairs 0.52 and 0.9 m off, no line LoadBox could take; trials.mission_world
    moves it to a spot the docked train loads with a margin, and leaves the others where they were."""
    from mascot_mission import trials
    monkeypatch.setenv('MASCOT_BOXES', '5')
    monkeypatch.setenv('MASCOT_TOWER_CLEAR', '1.0')
    w = trials.mission_world(115)
    g = trials.true_grid(w)
    assert trials.loadable(w, 3, g, margin=True)
    w['boxes'][3].update(x=1.3418, y=1.658)                          # where worldgen had put it
    assert not trials.loadable(w, 3, g)
    assert all(trials.loadable(w, i, g) for i in (0, 1, 2, 4))


def test_the_three_docked_are_not_chosen_where_the_tower_leaves_them_no_room():
    """2D calibration world 113: the tower 1.0 m off two walls kept 135 deg free for the three docked (280 for H-A);
    the chooser stayed H-C-A, and the fifth box had no bearing. compose.choose leaves HCA out then."""
    from mascot_mission.compose import Snap, choose, estimate
    snap = Snap(team='HCA', units={'HCA': (0.0, 0.0)}, tower=(-0.6, -0.6), boxes=[((0.5, 0.5), 1), ((1.0, -1.0), 2)])
    assert choose(snap) == 'HCA'                                       # (the cheaper, with room)
    snap.room_hca = False
    assert estimate(snap, 'HCA') == math.inf and choose(snap) != 'HCA'


def test_the_chooser_keeps_h_a_for_small_boxes_and_counts_bundles_for_boxes_not_found():
    """A merge saving less than the margin is not made: H-A carries tiers 1 and 2 (MuJoCo calibration world 112: the
    three docked early pushed small boxes and unloaded short of the tower). Boxes not found yet ride along as the
    passage takes them (H-C-A: 2 + 1, 1 + 1 + 1; H-A: 1 + 1)."""
    from mascot_mission.compose import C, Snap, choose, estimate, unfound_s
    one = {n: C['trip_s'][n] + C['per_m'][n] * 3.0 for n in (2, 3)}
    assert unfound_s(3, 1) == pytest.approx(one[3]) and unfound_s(2, 1, small=True) == pytest.approx(2 / 3 * one[2])
    assert unfound_s(3, 3) < 3 * one[3] and unfound_s(2, 3, small=True) < 2 * one[2]   # (each a trip: no bundles)
    snap = Snap(team='HA+C', units={'HA': (0.0, 0.0), 'C': (1.0, 0.0)}, tower=(0.0, 0.5),
                boxes=[((0.8, 0.5), 1), ((0.0, 1.2), 2), ((1.0, 1.0), 3)])
    est = {t: estimate(snap, t) for t in ('HCA', 'HA+C')}
    assert 0 < est['HA+C'] - est['HCA'] < 60.0 and choose(snap) == 'HA+C'


def test_a_unit_hemmed_in_by_another_waits_instead_of_giving_up():
    """2D/MuJoCo worlds5 5: C, 0.35 m out beside A's run up to H at the split, had no way anywhere and stopped scouting
    for good. Another unit's body or way within 0.5 m of it: boxed in (wait and try again)."""
    from types import SimpleNamespace
    from mascot_mission.m2 import boxed_in
    m = SimpleNamespace(nav=SimpleNamespace(pivot=lambda: (0.0, 0.0, 0.0)), body=SimpleNamespace(length=0.15, width=0.24))
    m.others = lambda: [(0.0, 0.45, 0.0, 0.30, 0.24)]          # A's way 0.45 m aside (its edge 0.21 m off C's)
    assert boxed_in(m)
    m.others = lambda: [(0.0, 1.2, 0.0, 0.30, 0.24)]
    assert not boxed_in(m)
    m.others = None
    assert not boxed_in(m)


def test_unload_sees_the_tower_as_far_behind_as_the_mission_leaves_the_train():
    """Unload looked 1.2 m behind whatever the gap; at the two sets' 1.0 m delivery radius the mission leaves the train
    with the tower up to gap_max 0.8 + back-up + 0.35 m behind (plan.backing): MuJoCo 2026-11-14, 6 of 16 unloads saw
    nothing, unloaded where they stood and left 7 boxes 1.31-1.44 m from the tower. unload.tower_reach covers what
    backing allows for every gap, and with the tower's face 1.25 m behind the train now backs up to the gap."""
    import numpy as np
    from mascot_mission.mission2d import Train2D
    from mascot_mission.plan import BACKUP, TOWER_HALF
    from mascot_skills.unload import LONGEST, PASSAGE, tower_reach
    slack = PASSAGE[3] - 0.11                               # the most: three docked, one tier 1 box
    for g1 in (0.09, 0.30, 0.80, 1.30):                     # (the gate to the tower's face; 0.10 m for where it stopped)
        assert tower_reach(g1 - TOWER_HALF) >= g1 + max(BACKUP, slack + 0.02) + 0.35 - TOWER_HALF + 0.10
    assert tower_reach(0.40 - TOWER_HALF) == 1.2            # the one set's gaps: as before
    w = worldgen().generate(5)
    head = w['robots']['head']
    h = math.radians(head['heading_deg'])
    xb = -0.075 - 0.30 - 1.25 - 0.025                       # the tower's face 1.25 m behind the rear gate
    w['tower'].update(x=head['x'] + xb * math.cos(h), y=head['y'] + xb * math.sin(h))
    t = Train2D(w, np.random.default_rng(5))
    assert t.behind() is None                               # (the fixed 1.2 m)
    assert abs(t.behind(reach=tower_reach(0.8 - TOWER_HALF)) - 1.25) < 0.03
    t0 = t.sim.head
    t.unload(w['tower'], gap=0.8)                           # back to the gap (0.475 m), then the unload run forward
    went = (t.sim.head[0] - t0[0]) * math.cos(h) + (t.sim.head[1] - t0[1]) * math.sin(h)
    assert abs(went - (PASSAGE[3] + LONGEST[3] + 0.10 - (1.25 - 0.775))) < 0.04, went


def test_a_box_with_no_way_to_load_it_six_times_is_set_aside():
    """MuJoCo 11-15: 'load: no way' 40-166 times at one record, each skip cleared by the next look's progress(), until
    the time limit or 'stuck' (a pushed tier-3 box, a ghost record, a lying box seen 29 deg off its axis)."""
    from types import SimpleNamespace
    from mascot_mission.mission import GIVE_UP, Mission
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0), ['head', 'chest', 'abdomen'])
    explored = []
    m.explore_step = lambda: explored.append(1) and False          # (nothing left to look at)
    box = dict(id=1, xy=(1.0, 0.0), kind='box', tier=1, standing=False, yaw=0.0, looks=1, skip=True, no_way=GIVE_UP - 1)
    # (lying: a standing one gets one last try, tipped over, as before)
    m.kb.objects = [box, dict(id=2, xy=(-1.0, 0.0), kind='tower', tier=0, looks=1)]
    m.progress()
    assert 'skip' not in box                                        # under GIVE_UP: tried again after progress
    box.update(skip=True, no_way=GIVE_UP)
    m.progress()
    assert box['skip']                                              # set aside for good
    assert m.decide() is None and explored == [1] and m.why == 'boxes found but not reachable'


def test_a_blind_unload_leaves_the_boxes_on_the_floor_to_load_again():
    """MuJoCo 11-14/15: Unload saw nothing behind (the tower 0.2 m aside, or out of reach), left the boxes where it
    stood (1.06-1.44 m off a 1.0 m radius) and the mission counted them laid. Now they are floor boxes where reckoned,
    not taken for delivered by the tower's radius, and loaded again; a third blind unload in a row counts as before."""
    from types import SimpleNamespace
    import numpy as np
    from mascot_mission.mission import Mission
    from mascot_mission.mission2d import Train2D
    w = worldgen().generate(5)
    head = w['robots']['head']
    h = math.radians(head['heading_deg'])
    xb = -0.075 - 0.30 - 1.25 - 0.025                       # the tower's face 1.25 m behind: out of reach at gap 0.40
    w['tower'].update(x=head['x'] + xb * math.cos(h), y=head['y'] + xb * math.sin(h))
    t = Train2D(w, np.random.default_rng(5))
    assert t.unload(w['tower'], gap=0.40) == 'OK' and t.blind
    m = Mission(SimpleNamespace(odom=lambda: (0.0, 0.0, 0.0), now=lambda: 0.0), ['head', 'chest', 'abdomen'])
    box = dict(id=1, xy=(0.0, 0.0), kind='box', tier=1, standing=True, looks=1, state='aboard')
    m.kb.objects, m.carried = [box], [box]
    m.lay(blind=True)
    assert box['state'] is None and box['blind'] and [1] in m.lines_to_come()   # (v2 P9: still to bring; was all_laid)
    m.carried = [box]
    m.lay()
    assert box['state'] == 'laid' and not box['blind']

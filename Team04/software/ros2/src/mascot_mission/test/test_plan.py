"""The planner on hand-made maps: plans start exactly where the unit is and end where planned, keep clear of what is
mapped, back out of a gap tighter than it looked, turn by little where a full turn does not fit."""
import math

import numpy as np

from mascot_mission.grid import Grid
from mascot_mission.plan import Body, Planner, facing, facing_align, wrap
from mascot_mission.sim2d import World2D, body_hits


def open_map(half=1.5, obstacles=()):
    """A walled square, all seen; obstacles: (x, y) points mapped as occupied cells. Returns (grid, 2D world)."""
    g = Grid()
    c = g.origin[0] + (np.arange(g.n) + 0.5) * g.res
    X, Y = np.meshgrid(c, c, indexing='ij')
    inside = (np.abs(X) < half) & (np.abs(Y) < half)
    g.seen[:] = inside | (np.abs(X) < half + 0.05) & (np.abs(Y) < half + 0.05)
    g.lo[g.seen & ~inside] = 3.0
    g.near[g.seen & ~inside] = True                                  # seen from near: things (Grid.things)
    W = World2D()
    for x, y, hx, hy in ((half, 0, 0, half), (-half, 0, 0, half), (0, half, half, 0), (0, -half, half, 0)):
        W.seg.append((x - hx, y - hy, x + hx, y + hy)), W.seg_h.append(0.3), W.seg_tag.append('wall')
    for x, y in obstacles:
        g.lo[tuple(g.index((x, y)))] = 3.0
        g.near[tuple(g.index((x, y)))] = True
        W.circle(x, y, 0.012, 0.45, 'leg')
    W.freeze()
    return g, W


def run(start, plans):
    x, y, a = start
    poses = [start]
    for kind, v in plans:
        if kind == 'turn':
            a += v
        else:
            x, y = x + v * math.cos(a), y + v * math.sin(a)
        poses.append((x, y, a))
    return poses


def test_plan_starts_on_the_unit_and_ends_where_planned():
    g, W = open_map(obstacles=[(0.0, 0.3), (0.3, 0.3)])
    body = Body(3)
    start = (-0.8, -0.6, math.radians(7.0))                           # off every lattice heading
    target = (0.9, -0.5)                                              # room for LoadBox's moves (plan.fallen_askew)
    res = Planner(g, body).search(start, facing(target, 0.215), align=facing_align(target, body))
    assert res['ok'], res
    assert res['states'][0] == start
    assert res['plans'][0][0] == 'run' or abs(res['plans'][0][1]) > math.radians(5.0)   # no nudge onto a lattice
    end = run(start, res['plans'])[-1]
    assert math.dist(end[:2], res['states'][-1][:2]) < 1e-6
    head = (end[0] + body.head_offset() * math.cos(end[2]), end[1] + body.head_offset() * math.sin(end[2]))
    assert 0.45 <= math.dist(head, target) <= 0.85
    for p in run(start, res['plans']):                               # runs and turns, kinematically: nothing hit
        assert not body_hits(W, *p, body.length, body.width), p


def test_backs_out_of_a_gap_tighter_than_it_looked():
    g, W = open_map(obstacles=[(0.0, 0.155), (0.1, 0.155), (-0.1, 0.155)])   # legs 3.5 cm off the train's side
    body = Body(3)
    start = (0.0, 0.0, 0.0)
    P = Planner(g, body)
    res = P.search(start, facing((-0.9, -0.9), 0.11))
    assert res['ok'], res


def test_turns_by_little_where_a_full_turn_does_not_fit():
    legs = [(x, 0.33) for x in np.arange(-1.4, 1.41, 0.1)] + [(x, -0.33) for x in np.arange(-1.4, 1.41, 0.1)]
    g, W = open_map(obstacles=legs)                                  # a corridor 0.66 m wide: no whole circle fits
    body = Body(3)
    P = Planner(g, body)
    X, Y, rot, *_ = P.lattice(P.bounds(), (0.0, 0.0, 0.0))
    room, turn = P.free_states(P.clearance(P.blocked()), X, Y, rot)
    assert not turn[np.abs(Y) < 0.3].any()
    start = (-0.5, 0.0, math.radians(20.0))
    res = P.search(start, lambda p, X, Y, A: (np.abs(X - 0.8) < 0.03) & (np.abs(Y) < 0.03) & (np.abs(A) < 0.2))
    assert res['ok'], res
    assert all(abs(v) <= math.radians(27) for k, v in res['plans'] if k == 'turn')          # one heading at a time


def test_a_box_is_set_aside_with_its_spread_returns_not_a_leg_by_it():
    g = Grid()
    g.lo[160:163, 160:162] = 2.0                                     # a box's returns, spread over 3 x 2 cells
    g.lo[160, 170] = 2.0                                             # a leg 0.2 m from it
    g.near[g.lo > 1.0] = True
    b = g.blob((0.03, 0.03), 0.02)
    assert b[160:163, 160:162].all() and not b[160, 170]


def test_a_far_return_is_no_thing_until_seen_near():
    from mascot_mission.grid import RING
    g = Grid()
    far = (3.2, 0.0)                                                  # from RING on: the floor where a scan field
    for o in ((0.0, 0.0), (0.0, 1.0), (1.2, 0.0)):                    # tilted down meets it, hit again and again
        for _ in range(4):                                            # (turning), and rings seen from places apart
            g.update([o], [far])                                      # cross
    ij = tuple(g.index(far))
    assert math.dist(far, (1.2, 0.0)) >= RING and g.occupied()[ij] and not g.things()[ij]
    g.update([(2.0, 0.3)], [far])                                     # 1.24 m away: a thing at once
    assert g.things()[ij]



def test_the_room_kept_for_loadbox_is_what_loadbox_does():
    from mascot_skills import load
    from mascot_skills.load import FRONT_X, PARAMS
    from mascot_mission.plan import SHUFFLE_BACK, SHUFFLE_T1, SHUFFLE_TURNS, SHUFFLES, STANDOFF, blind_back
    assert (SHUFFLE_BACK, SHUFFLES, STANDOFF) == (PARAMS['shuffle_back_m'], PARAMS['shuffles'], PARAMS['standoff_m'])
    from mascot_mission.plan import BACKOFF, BEHIND_M
    assert BEHIND_M == PARAMS['behind_m']
    from mascot_skills.unload import PARAMS as UNLOAD
    end, run, aside = BACKOFF                                   # the back-off after a push: from where it ends, as
    assert math.isclose(end, 0.025 - PARAMS['tip_push_m'] + FRONT_X)   # far as the rear lidar is asked, as wide
    assert math.isclose(run, PARAMS['tip_push_m'] + PARAMS['tip_back_m'] + PARAMS['behind_m']) and aside == UNLOAD['tower_aside_m']
    assert SHUFFLE_T1 == load.SHUFFLE_T1
    assert blind_back(0.45) == 0.5 and math.isclose(blind_back(0.6), 0.3) and blind_back(0.9) == 0.3   # two shuffles
    # where it stands while the box is near, else from the lined-up pose; one between attempts at least
    assert math.isclose(SHUFFLE_TURNS, math.radians(PARAMS['max_turns_deg']))
    assert math.isclose(PARAMS['tip_back_m'] + FRONT_X + 0.025, 0.35)          # fallen_askew: HEAD after the push
    assert math.isclose(PARAMS['standoff_m'] + FRONT_X - 0.025, 0.40)          # and lined up with the fallen box


def test_a_start_just_above_margin_slides_on_past_what_is_beside_it():
    """Seed 192: the train stood 5.8 cm (room) by a table's leg, the next step along its axis 5.0, then more: with no
    allowance for the discs' ripple at a start above margin it could neither go on nor turn (trapped). Runs near the
    start keep its room less 1 cm, as a start below margin does."""
    g = Grid()
    g.seen[:] = True
    g.update([(0.0, 1.0)], [(0.0, 0.20)])                           # a leg: one near return
    P = Planner(g, Body(3))
    start, a = (-0.24, 0.055, math.radians(-12.0)), math.radians(-12.0)
    s = np.arange(0.0, 0.51, 0.01)
    room = P.room(P.clearance(P.blocked()), start[0] + s * math.cos(a), start[1] + s * math.sin(a), np.full(s.shape, a))
    assert P.margin < room[0] < P.margin + 0.01 and room[0] - 0.01 < room.min() < P.margin < room[-1]   # (the setup)
    end = (start[0] + 0.5 * math.cos(a), start[1] + 0.5 * math.sin(a))
    res = P.search(start, lambda p, X, Y, A: (np.hypot(X - end[0], Y - end[1]) < 0.03) & (np.abs(wrap(A - a)) < 0.1))
    assert res['ok'] and [k for k, _ in res['plans']] == ['run']


def test_loadbox_comes_from_elsewhere_where_it_saw_nothing():
    """MuJoCo seed 64: LoadBox never saw a box (its face in shade) three times from one side; avoid sends it round."""
    g = Grid()
    g.seen[:] = True
    P, body, box = Planner(g, Body(3)), Body(3), (0.0, 0.0)
    start = (1.3, 0.0, math.pi)                                         # east of the box, facing it
    bearing = lambda s: math.atan2(s[1] + body.head_offset() * math.sin(s[2]), s[0] + body.head_offset() * math.cos(s[2]))
    plain = P.search(start, facing(box, 0.11), [(*box, 0.065)])
    other = P.search(start, facing(box, 0.11, avoid=[0.0]), [(*box, 0.065)])
    assert plain['ok'] and abs(bearing(plain['states'][-1])) < math.radians(20)
    assert other['ok'] and abs(bearing(other['states'][-1])) >= math.radians(60)


def test_the_navigator_knows_it_is_back_where_it_stood():
    """MuJoCo seed 110: the goal moved with how the lying box looked from each pose, the train went round a loop of 8
    legs, 40 legs 4 times over; back where it stood 3 or more legs before, the goal stays (Navigator.go)."""
    from mascot_mission.navigate import back_at
    stood = [(0.0, 0.0, 0.0), (0.3, 0.0, 0.0), (0.3, 0.0, math.pi / 2), (0.3, 0.4, math.pi / 2)]
    assert back_at(stood, (0.02, 0.01, math.radians(3.0)))         # the first pose again, 4 legs on
    assert not back_at(stood, (0.3, 0.4, math.pi / 2))             # (where it stood a leg ago: not a loop)
    assert not back_at(stood, (0.02, 0.0, math.pi / 2))            # there, but turned: not the same pose


def test_a_unit_trapped_after_a_skill_backs_straight_out_the_way_it_came():
    """2D worlds5cal 111: Unload's run ended by a wall, no room to turn, the trail cleared; the floor known clear was
    the corridor the body had swept, and the planner's discs (2.2 cm past the body's sides) found none behind it.
    Navigator.back_out goes back along that corridor, not past what the map holds behind it."""
    from types import SimpleNamespace
    from pytest import approx
    from mascot_mission.navigate import BACK_OUT, Navigator
    g, _ = open_map()
    body = Body(3)
    head = (0.0, 0.0, 0.0)
    pivot = (-body.head_offset(), 0.0, 0.0)
    c = g.origin[0] + (np.arange(g.n) + 0.5) * g.res
    X, Y = np.meshgrid(c, c, indexing='ij')
    floor = (np.abs(Y) <= body.width / 2) & (X <= pivot[0] + body.length / 2) & (X >= pivot[0] - body.length / 2 - 0.5)
    nav = Navigator(SimpleNamespace(grid=g, pose=head), body, None, None)
    P = Planner(g, body)
    P.search(pivot, lambda p, X, Y, A: np.zeros(X.shape, bool), [], None, floor)
    back = np.array([pivot[0] - 0.1])
    assert P.room(P.floor_clr, back, np.array([0.0]), 0.0)[0] < -0.01      # the planner's own runs: none
    assert nav.back_out(P, floor) == approx(BACK_OUT)
    P.search(pivot, lambda p, X, Y, A: np.zeros(X.shape, bool), [(pivot[0] - body.length / 2 - 0.25, 0.0, 0.03)], None, floor)
    assert 0.0 < nav.back_out(P, floor) < 0.25 - P.tight                     # a thing 0.25 m behind: short of it


def test_a_unit_in_a_pocket_it_cannot_turn_in_goes_back_the_way_it_came():
    """2D worlds5cal 110: a lone module between a chair's legs and a wall, the map refined as it went in; no way to any
    goal and no room to turn where it stood, but a spot within the pocket to turn at (not trapped): 'no way' for 300 s.
    With no room to turn where it stands, it retraces its last motions too."""
    from types import SimpleNamespace
    from mascot_mission.navigate import Navigator
    legs = [(x, y) for x in np.arange(-0.05, 0.11, 0.05) for y in (0.175, -0.175)]        # by it: no room to turn
    legs += [(x, y) for x in np.arange(-0.4, -0.09, 0.05) for y in (0.14, -0.14)]        # behind: tighter (mapped late)
    room = [(x, y) for x in np.arange(0.1, 0.66, 0.025) for y in (0.3, -0.3)]            # ahead: a closed room to turn
    room += [(0.65, y) for y in np.arange(-0.3, 0.31, 0.025)] + [(0.1, y) for y in np.arange(0.175, 0.31, 0.025)]
    room += [(0.1, -y) for y in np.arange(0.175, 0.31, 0.025)]
    g, _ = open_map(obstacles=legs + room)
    body, made = Body(1), []
    loc = SimpleNamespace(grid=g, pose=(body.head_offset(), 0.0, 0.0), moved=lambda d: None, correct=lambda s, k=None: {})
    nav = Navigator(loc, body, lambda kind, v, then=(): made.append((kind, round(v, 3))) or (0.0, 0.0, 0.0), lambda: {})
    nav.trail = [('run', 0.25)]
    far = lambda p, X, Y, A: np.hypot(X - 1.0, Y - 1.0) < 0.1          # out of the corridor: no way from here
    res = nav.go(far)
    assert not res['ok'] and made[:1] == [('run', -0.25)]


def test_a_lying_box_has_a_goal_whatever_way_its_axis_lies():
    """The planner's 16 headings lie 18.4 or 26.6 deg apart: a goal asking for a heading within 10 deg of a lying box's
    axis had no state at all for 15 % of axes (and the M2 staging goal at 12 deg, seed 139)."""
    from mascot_mission.plan import ANGLE, Body, Planner, facing
    from mascot_mission.grid import Grid
    g = Grid(half=3.0)
    g.seen[...] = True
    P = Planner(g, Body(3))
    gap = sorted(math.degrees(a) % 360 for a in ANGLE)
    mid = math.radians((gap[0] + gap[1]) / 2)                       # in the middle of a 26.6 deg gap (0..26.6)
    res = P.search((0.0, 0.0, 0.0), facing((1.5, 0.0), 0.215, axis=mid), [], None)
    assert res['ok'], res['why']


def test_a_box_to_be_tipped_over_is_reached_lying_however_it_falls(monkeypatch):
    """LoadBox tip_only: the mission comes to the box lying afterwards. Of its three falls (along the push, ASKEW off
    it either way) those whose way back along the axis a table leg stands on are out of reach (2D seed 12: a box
    tipped by a wall could not be loaded lying), and the goal makes such a tipping pose dearer. (ASKEW 25 deg here:
    5, as LoadBox now pushes, puts all three ways back under one leg.)"""
    from mascot_mission import plan
    from mascot_mission.plan import ASKEW, TIP_UNREACHED, lying_reach
    monkeypatch.setitem(plan.ASKEW, 3, math.radians(25.0))
    reach = lambda legs: int(lying_reach(searched(legs), (0.0, 0.0), 0.32, np.array([0.0]))[0])
    def searched(legs):
        p = Planner(open_map(1.5, legs)[0], Body(3))
        p.search((-1.0, 0.0, 0.0), lambda p, X, Y, A: np.zeros(X.shape, bool))   # (sets its clearances)
        return p
    d = 0.65 + Body(3).head_offset()                       # the pivot before the fallen box's near end
    at = lambda f: (0.025 * math.cos(f) - d * math.cos(f), 0.025 * math.sin(f) - d * math.sin(f))
    assert reach([]) == 3
    assert reach([at(ASKEW[3])]) == 2 and reach([at(ASKEW[3]), at(-ASKEW[3])]) == 1
    p = searched([at(ASKEW[3])])
    cost = facing((0.0, 0.0), 0.32, tip_only=True)(p, np.array([-0.9]), np.array([0.0]), np.array([0.0]))
    assert cost[0] == TIP_UNREACHED                         # (one fall out of reach: dearer, still a goal)


def test_loadbox_shuffles_back_over_the_floor_the_train_stood_on():
    """2D worlds5cal 113: a box by a corner had one line left, and its shuffles' strip held a cell not looked at under
    the goal pose itself; the train covers that floor standing there before LoadBox starts (fallen_askew at=)."""
    from mascot_mission.plan import fallen_askew
    g, _ = open_map()
    body = Body(3)
    floor = np.ones(g.lo.shape, bool)
    floor[tuple(g.index((-0.2, 0.0)))] = False                          # under the goal body, behind the push
    P = Planner(g, body)
    P.search((-1.0, -1.0, 0.0), lambda p, X, Y, A: np.zeros(X.shape, bool), seen_floor=floor)   # (its floor base)
    box, a = (0.6, 0.0), np.array([0.0])
    pivot = (np.array([box[0] - 0.6 - body.head_offset()]), np.array([0.0]))   # HEAD 0.6 m before the box
    assert not fallen_askew(P, box, 0.215, a)[0]
    assert fallen_askew(P, box, 0.215, a, at=pivot)[0]


def test_a_standing_box_is_come_to_along_a_face_when_its_faces_are_known():
    """LoadBox pushes along the line it comes on only within FACE_LIMIT of a face's normal (load.py max_face_deg): a
    line within FACE_LIMIT - FACE_SAFE of the faces believed costs nothing more, one it may refuse REFUSE_S, one
    surely refused (over FACE_LIMIT + FACE_SAFE) is no goal; the search ends on a line it takes."""
    from mascot_mission.plan import FACE_LIMIT, FACE_SAFE, REFUSE_S
    from mascot_skills.load import PARAMS
    assert math.isclose(FACE_LIMIT, math.radians(PARAMS['max_face_deg']))
    g, W = open_map()
    body = Body(3)
    box, face = (0.6, 0.2), math.radians(35.0)
    P = Planner(g, body)
    P.search((-0.8, -0.6, 0.0), lambda p, X, Y, A: np.zeros(X.shape, bool))     # (sets its clearances)
    test, d = facing(box, 0.215, face=face), 0.6 + body.head_offset()
    for off, want in ((0.0, 0.0), (12.5, 0.0), (15.0, REFUSE_S), (18.0, np.inf)):
        a = face + math.radians(off)
        assert test(P, np.array([box[0] - d * math.cos(a)]), np.array([box[1] - d * math.sin(a)]), np.array([a]))[0] == want
    res = Planner(g, body).search((-0.8, -0.6, 0.0), facing(box, 0.215, face=face), align=facing_align(box, body))
    assert res['ok'], res
    x, y, a = res['states'][-1]
    hx, hy = x + body.head_offset() * math.cos(a), y + body.head_offset() * math.sin(a)
    line = math.atan2(box[1] - hy, box[0] - hx)
    assert abs(math.remainder(4 * (line - face), 2 * math.pi)) / 4 <= FACE_LIMIT - FACE_SAFE + math.radians(0.5)


def test_sample_is_map_coordinates_bilinear():
    """Planner.sample (the planner's clearance at exact points) as ndimage.map_coordinates order 1, mode constant."""
    from scipy import ndimage
    from mascot_mission.grid import Grid
    from mascot_mission.plan import Body, Planner
    g = Grid()
    P = Planner(g, Body(3))
    rng = np.random.default_rng(1)
    clr = rng.random(g.lo.shape)
    X = rng.uniform(g.origin[0] - 0.1, g.origin[0] + g.n * g.res + 0.1, (5, 3000))
    Y = rng.uniform(g.origin[1] - 0.1, g.origin[1] + g.n * g.res + 0.1, (5, 3000))
    uv = np.stack([(X - g.origin[0]) / g.res - 0.5, (Y - g.origin[1]) / g.res - 0.5]).reshape(2, -1)
    want = ndimage.map_coordinates(clr, uv, order=1, mode='constant', cval=0.0).reshape(X.shape)
    assert np.allclose(P.sample(clr, X, Y), want, atol=1e-12, rtol=0)

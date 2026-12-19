import math

from mascot_skills.load import FRONT_X, axis_mean, entry, lined_up, plan_to


def test_axis_mean_takes_either_way_along():
    assert min(axis_mean([math.radians(a) for a in (179.0, 1.0, 0.5)]), math.pi - 0.0) < math.radians(1.0) or \
        axis_mean([math.radians(a) for a in (179.0, 1.0, 0.5)]) > math.pi - math.radians(1.0)
    assert abs(axis_mean([math.radians(a) for a in (80.0, 100.0)]) - math.radians(90.0)) < 1e-9


def test_plan_to_moves_the_turning_point():
    """Turns about a point 0.15 m behind: the plan's turns and run, replayed, end at the target facing its way."""
    turn_x = 0.15
    for pose, target, th in (((0, 0, 0), (0.5, 0.2), 0.7), ((1.0, -0.3, 2.0), (0.4, 0.4), -1.2), ((0, 0, 0), (-0.4, 0.0), 0.0)):
        t1, run, t2 = plan_to(pose, target, th, turn_x)
        x, y, h = pose
        cx, cy = x - turn_x * math.cos(h), y - turn_x * math.sin(h)
        h += t1
        cx, cy = cx + run * math.cos(h), cy + run * math.sin(h)
        h += t2
        x, y = cx + turn_x * math.cos(h), cy + turn_x * math.sin(h)
        assert math.dist((x, y), target) < 1e-9 and abs(math.remainder(h - th, 2 * math.pi)) < 1e-9
        assert abs(t1) <= math.pi / 2 + 1e-9                  # never turns round for what is behind


def test_entry_is_in_front_of_the_near_end_along_the_axis():
    L, standoff = 0.215, 0.35
    x, y, h, nx, ny = entry((1.0, 0.5), math.radians(80), False, L, (0.0, 0.0), standoff)
    assert math.dist((nx, ny), (1.0 - math.cos(math.radians(80)) * L / 2, 0.5 - math.sin(math.radians(80)) * L / 2)) < 1e-9
    assert abs(h - math.radians(80)) < 1e-9 and abs(math.dist((x, y), (nx, ny)) - (standoff + FRONT_X)) < 1e-9
    across, off = lined_up((x, y, h), (1.0, 0.5), math.radians(80), False, (nx, ny))
    assert abs(across) < 1e-6 and off < 1e-6
    across, off = lined_up((x, y + 0.01, h + math.radians(3)), (1.0, 0.5), math.radians(80), False, (nx, ny))
    assert 21 < abs(across) < 26 and abs(off - 3.0) < 1e-6              # 3 deg at 0.425 m: 22 mm, and 10 mm at 80 deg: 2


def test_a_standing_box_is_pushed_only_near_a_face_normal():
    """Pushed within 20 deg of a face's normal a box falls straight over (MuJoCo: within 0.5 deg of the push), on a
    corner 23-38 deg askew: LoadBox pushes only within max_face_deg (its faces lined up: within 2 deg)."""
    from mascot_skills.load import PARAMS, corner_off
    face = math.radians(30.0)                                             # normals at 30, 120, 210, 300 deg
    assert abs(corner_off(face, math.radians(-50.0)) - 10.0) < 1e-9       # (300 = -60 deg: 10 off)
    assert abs(corner_off(face, math.radians(75.0)) - 45.0) < 1e-9        # a corner
    assert PARAMS['max_face_deg'] + 2.0 <= 20.0


def test_the_tower_is_the_nearest_thing_straight_behind():
    import math
    from mascot_base.robot import LASER_XYZ
    from mascot_skills.unload import REAR_X, nearest_behind
    to = lambda x, y: (math.hypot(x - LASER_XYZ[0], y), math.atan2(y, x - LASER_XYZ[0]))   # base_link -> (range, angle)
    beams = [to(REAR_X - 0.50, 0.02), to(REAR_X - 0.30, 0.40), to(0.40, 0.0), to(REAR_X - 0.90, -0.05), (math.inf, math.pi)]
    r, a = zip(*beams)                                   # behind, aside, ahead, farther behind, no return
    assert abs(nearest_behind(r, a, 1.2, 0.15) - 0.50) < 1e-9
    assert nearest_behind(r[1:3], a[1:3], 1.2, 0.15) is None
    assert nearest_behind(r[3:], a[3:], 0.8, 0.15) is None                                # beyond reach
    # v3 MJ (V2_LOG 45): a chair 0.5 m behind, the tower 0.9 m where the map puts it: the window skips the chair
    assert abs(nearest_behind(r, a, 1.2, 0.15, near=0.90 - 0.25) - 0.90) < 1e-9
    assert nearest_behind(r[:1], a[:1], 1.2, 0.15, near=0.65) is None                    # the tower unseen: none


def test_the_look_keeps_to_the_box_worked_on():
    from mascot_skills.load import pick
    q = lambda x, y, standing=False, unc=False, whole=True: (0.0, standing, unc, x, y, None, 0.5, whole)
    near = [q(1.0, 0.0), q(1.01, 0.0, unc=True), q(1.0, 0.01, whole=False)]
    other = q(1.9, 0.9, standing=True)                                   # a box of that colour further off
    assert pick(near + [other], (1.02, 0.0), 0.3) == [near[0]]           # near it: the whole, confirmed one
    moved = q(1.3, 0.2, unc=True)                                        # none within: the group nearest it,
    assert pick([other, moved], (1.0, 0.0), 0.3) == [moved]              # not the other box
    assert pick([], (1.0, 0.0), 0.3) == []


def test_unload_runs_what_is_left_after_a_stall():
    import types
    import mascot_skills.unload as U
    from mascot_interfaces.msg import TrainStatus
    st = lambda state, progress, reason='': TrainStatus(state=state, progress=progress, reason=reason)
    stall = 'the train has not moved 5.0 mm in 1.5 s'
    answers = [{'head': st('aborted', 0.70, stall), 'abdomen': st('aborted', 0.72, 'head stopped: ' + stall)},
               {'head': st('done', 0.095), 'abdomen': st('done', 0.095)}]
    runs = []

    def fake(node, members, distance_m=0.0, **kw):
        runs.append(round(distance_m, 3))
        return answers[len(runs) - 1]
    real, U.run_plan = U.run_plan, fake
    me = types.SimpleNamespace(members=['head', 'abdomen'], P=lambda k: 0.08,
                               get_logger=lambda: types.SimpleNamespace(info=lambda m: None))
    try:
        assert U.UnloadServer.move(me, 0.806) and runs == [0.806, 0.096]           # stalled: the rest, once
        runs.clear()
        answers[:] = [{'head': st('aborted', 0.3, 'head moved 45 mm, the train 12 mm'), 'abdomen': st('aborted', 0.2)}]
        assert not U.UnloadServer.move(me, 0.806) and runs == [0.806]               # dragged: not again
    finally:
        U.run_plan = real

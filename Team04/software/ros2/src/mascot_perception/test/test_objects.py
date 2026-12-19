import numpy as np

from mascot_perception.objects import ObjectTable


def test_box_leg_and_lying_box():
    t = ObjectTable()
    for k in range(5):                                          # the lidar sees two things
        t.lidar([[1.0, 0.0], [0.6, 0.5]], k, 0.1 * k)
    everywhere = lambda xy: True
    for k in range(3):                                          # the camera: a yellow standing box on the first, nothing on
        t.camera([([1.01, 0.0], 'tier2', True, True),           # the second, a lying red box the lidar cannot see
                  ([0.5, -0.4], 'tier1', False, True)], 1.0 + k, everywhere, (0.0, 0.0))
    o = {tuple(np.round(x['xy'], 1)): x for x in t.objects()}
    assert (o[(1.0, 0.0)]['kind'], o[(1.0, 0.0)]['tier'], o[(1.0, 0.0)]['standing']) == ('box', 2, True)
    assert o[(0.6, 0.5)]['kind'] == 'obstacle'
    assert (o[(0.5, -0.4)]['kind'], o[(0.5, -0.4)]['tier'], o[(0.5, -0.4)]['standing']) == ('box', 1, False)


def test_unsure_stays_unknown():
    t = ObjectTable()
    for k in range(3):
        t.lidar([[1.0, 0.0]], k, 0.0)
    t.camera([([1.0, 0.0], 'tier3', True, False)], 1.0, lambda xy: True, (0, 0))   # colour, sizes not confirmed: no vote, no empty
    t.camera([([1.0, 0.0], 'tier3', True, True)], 2.0, lambda xy: True, (0, 0))    # one confirmed look is not enough
    assert t.objects()[0]['kind'] == 'unknown'
    t.camera([([1.0, 0.0], 'tier2', True, True)], 3.0, lambda xy: True, (0, 0))    # and two that disagree are not either
    assert t.objects()[0]['kind'] == 'unknown'


def test_camera_range_off_still_joins_the_lidar_thing():
    t = ObjectTable()
    for k in range(3):
        t.lidar([[1.0, 0.2]], k, 0.0)                           # the lidar: precise
    for k in range(2):                                          # the camera: the same bearing, 90 mm too far (pitch error)
        t.camera([([1.088, 0.218], 'tier2', True, True)], 1.0 + k, lambda xy: True, (0.0, 0.0))
    (o,) = t.objects()
    assert (o['kind'], o['tier']) == ('box', 2) and np.linalg.norm(o['xy'] - [1.0, 0.2]) < 0.01


def test_a_lying_box_keeps_its_axis_across_the_ends():
    """Axes of a lying box seen at 179 and 1 deg are one axis (either end enters): about 0; a standing box has none."""
    import math
    t = ObjectTable()
    for k, a in enumerate((179.0, 1.0, 0.5)):
        t.camera([([1.0, 0.0], 'tier2', False, True, math.radians(a))], 1.0 + k, lambda xy: True, (0.0, 0.0))
        t.camera([([0.0, 1.0], 'tier1', True, True, None)], 1.0 + k, lambda xy: True, (0.0, 0.0))
    lying, standing = sorted(t.objects(), key=lambda o: o['xy'][1])
    assert lying['kind'] == 'box' and not lying['standing']
    assert min(lying['yaw'], math.pi - lying['yaw']) < math.radians(1.0)
    assert standing['standing'] and math.isnan(standing['yaw'])


def test_a_turn_the_odometry_slid_through_moves_every_thing_back_onto_the_lidar():
    """Docked, a turn slides the wheels: the same legs come 0.12 m off in the odometry. Re-anchored, they stay the same
    things with their looks (named after three in all); too few or disagreeing points move nothing."""
    t = ObjectTable()
    legs = np.array([[0.8, 0.1], [0.8, 0.5], [1.2, 0.1], [0.4, -0.6]])
    for k in range(3):
        t.lidar(legs, k, 0.1 * k)
    for k in range(2):
        t.camera([], 1.0 + k, lambda xy: True, (0.0, 0.0))     # two empty looks each before the turn
    slid = legs + [0.12, -0.05]
    assert np.allclose(t.reanchor(slid[:3]), [0.12, -0.05])
    t.lidar(slid, 3, 2.0)
    t.camera([], 3.0, lambda xy: True, (0.0, 0.0))              # the third, after it
    assert len(t.objects()) == 4 and all(o['kind'] == 'obstacle' for o in t.objects())
    assert t.reanchor(slid[:1]) is None                          # one point: cannot tell
    assert t.reanchor([slid[0] + [0.1, 0.0], slid[1] - [0.1, 0.0]]) is None   # two that disagree


def test_a_leg_in_a_box_colour_that_never_confirms_is_an_obstacle_after_four_close_looks():
    """A chair leg painted like a tier-3 box: the camera sees the colour, never a box's sizes. Three close looks leave it
    unknown, the fourth names it an obstacle; a box beside it, its sizes confirmed in two of the looks, stays a box."""
    t = ObjectTable()
    for k in range(3):
        t.lidar([[0.6, 0.0], [0.6, 0.4]], k, 0.1 * k)
    kind = lambda y: {round(o['xy'][1], 1): o['kind'] for o in t.objects()}[y]
    for k in range(4):
        t.camera([([0.6, 0.0], 'tier3', True, False), ([0.6, 0.4], 'tier3', True, k in (1, 2))], 1.0 + k,
                 lambda xy: True, (0.0, 0.0))
        if k == 2:
            assert kind(0.0) == 'unknown'
    assert (kind(0.0), kind(0.4)) == ('obstacle', 'box')

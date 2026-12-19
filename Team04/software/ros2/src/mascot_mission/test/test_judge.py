import math

from mascot_mission.judge import Judge, aboard, dangers, tilt_deg


def test_delivered_needs_near_still_and_off_board():
    j = Judge(tower=(0.0, 0.0), n_boxes=2)
    far = {'head': (3.0, 3.0, 0.0)}
    boxes = {0: (0.3, 0.0), 1: (2.0, 0.0)}
    assert not j.update(0.0, boxes, far)
    assert not j.update(2.9, boxes, far)          # still, but not for 3 s yet
    assert not j.update(3.1, boxes, far)          # box 0 done, box 1 far away
    assert j.count() == 1
    boxes[1] = (0.0, 0.45)                         # box 1 arrives
    assert not j.update(4.0, boxes, far)
    assert j.update(7.1, boxes, far)               # both still for 3 s
    boxes[0] = (0.3, 0.02)                         # nudged 2 cm: its 3 s start again
    assert not j.update(7.2, boxes, far)


def test_box_still_in_a_train_by_the_tower_is_not_delivered():
    j = Judge(tower=(0.0, 0.0), n_boxes=1)
    train = {'head': (0.25, 0.0, 0.0), 'chest': (0.40, 0.0, 0.0)}
    j.update(0.0, {0: (0.30, 0.0)}, train)
    assert not j.update(5.0, {0: (0.30, 0.0)}, train)   # inside HEAD's footprint
    assert aboard((0.30, 0.0), train['head']) and not aboard((0.30, 0.2), train['head'])
    turned = (0.25, 0.0, math.pi / 2)               # a module is wider (0.24 m) than long (0.16 m): turned, the wide side is along x
    assert aboard((0.38, 0.0), turned) and not aboard((0.25, 0.13), turned)


def test_dangers():
    robots = {'head': (0.0, 0.0, 0.0), 'chest': (2.6, 0.0, 0.0)}
    assert dangers(robots, {'head': 3.0, 'chest': 40.0}, arena=(2.5, 2.5)) == ['chest tipped 40 deg', 'chest left the arena']
    assert round(tilt_deg((1.0, 0.0, 0.0, 0.0))) == 0
    assert round(tilt_deg((math.cos(0.25), math.sin(0.25), 0.0, 0.0))) == 29       # 0.5 rad about x


def test_a_module_over_a_chair_leg_or_a_wall_is_a_contact():
    from mascot_mission.judge import MODULE_HALF
    from mascot_mission.sim2d import World2D, body_hits
    w = {'arena': {'size': [4.0, 4.0]}, 'tower': {'x': 1.5, 'y': 1.5}, 'boxes': [],
         'obstacles': [{'kind': 'chair', 'x': 0.0, 'y': 0.0, 'heading_deg': 0.0}]}
    W = World2D.from_world(w, robot_poses={})                  # (as trials.m1 builds it)
    hit = lambda x, y, a=0.0: body_hits(W, x, y, a, 2 * MODULE_HALF[0], 2 * MODULE_HALF[1])
    leg = (0.18, 0.18)                                         # a chair's leg: 2 cm in from its 0.40 m seat's corner
    assert hit(leg[0] + 0.08 + 0.012 - 0.005, leg[1]) == {'obs0'}           # the module's back 5 mm into the leg
    assert hit(leg[0] + 0.08 + 0.012 + 0.005, leg[1]) == set()              # 5 mm clear
    assert hit(2.0 - 0.07, 0.0) == {'wall'} and hit(2.0 - 0.09, 0.0) == set()       # its front 1 cm over, 1 cm clear


def test_each_stand_counts_its_last_pose():
    """The odometry's carry over a motion is published first, the scan match's correction 0.3-1 s after: a stand's
    error is the correction's (a judge that counted both read 0.21 m in seed 179 where the stands were within 0.1)."""
    from mascot_mission.judge import StandErrors
    s = StandErrors(keep=True)
    s.add(10.0, 0.20, 1.0, 'carried')
    s.add(10.6, 0.03, 0.2, 'corrected')                          # the same stand
    s.add(20.0, 0.12, 0.5, 'next')                               # the next one
    out = s.finish()
    assert out['n'] == 2 and out['max'] == 0.12 and out['over10cm'] == 1 and out['series'] == ['corrected', 'next']
    assert StandErrors().finish()['n'] == 0

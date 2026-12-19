"""Two sets (mission_node.TeamLink.merge): a box the other set tells of is the one this set already has when the two
places are within TeamLink.THEIRS (11-14, MuJoCo two-set run: the sets placed one standing box 0.24-0.44 m apart, beyond
perceive2d.SAME, and it became two boxes). Needs the ROS environment (mission_node imports rclpy)."""
import math

from mascot_mission.mission_node import TeamLink
from mascot_mission.perceive2d import SAME, Knowledge


class Link:
    """merge() without a node: this set's map is the world."""
    THEIRS = TeamLink.THEIRS
    _map = staticmethod(lambda p: p)


def heard(boxes, target=None):
    return dict(set='/m2', t=1.0, tower=None, boxes=boxes,
                units=[dict(members=['head2'], body=[], robots=[[9.0, 9.0]], target=target)])


def box(xy, state=None, came=None):
    return dict(xy=list(xy), tier=1, state=state, standing=True, came=came)


def test_a_box_told_within_theirs_is_the_one_known():
    kb = Knowledge()
    kb.objects.append(dict(id=1, xy=(1.0, 1.0), kind='box', tier=1, standing=True, looks=3, source='camera'))
    kb.next_id = 2
    off = (1.30, 1.0)                                            # their place for it: 0.30 m off, beyond SAME
    assert SAME < math.dist(off, (1.0, 1.0)) < TeamLink.THEIRS
    TeamLink.merge(Link(), kb, heard([box(off)], target=list(off)))
    assert [o['id'] for o in kb.objects if o['kind'] == 'box'] == [1], 'told again from 0.30 m off: still one box'
    assert kb.objects[0].get('claimed') == '/m2', 'what they go for is this box: not this set\'s to load'
    TeamLink.merge(Link(), kb, heard([box((5.0, 5.0), state='laid', came=list(off))]))
    assert len(kb.objects) == 1 and kb.objects[0]['state'] == 'laid', 'they loaded and laid it: this record, not a new one'


def test_a_box_further_off_is_another():
    kb = Knowledge()
    kb.objects.append(dict(id=1, xy=(1.0, 1.0), kind='box', tier=1, standing=True, looks=3, source='camera'))
    kb.next_id = 2
    TeamLink.merge(Link(), kb, heard([box((1.61, 1.0))]))        # worldgen's least distance between two boxes
    assert len([o for o in kb.objects if o['kind'] == 'box']) == 2


if __name__ == '__main__':
    test_a_box_told_within_theirs_is_the_one_known()
    test_a_box_further_off_is_another()
    print('ok')


def test_a_third_set_is_named_as_the_second_was():
    """v3 MJ: plan_sets' sets (trials.sets_of): one and two sets as before ('' and /m2), a third in /m3; the robots and
    tags of a third set appended (sim_bridge seeds each robot's noise by its index in ROBOTS)."""
    from mascot_base.robot import ROBOTS, TAG_IDS
    from mascot_mission.trials import sets_of
    one = ['head', 'chest', 'abdomen']
    assert sets_of(one) == ([one], {'head': ''})
    two = one + ['head2', 'chest2', 'abdomen2']
    assert sets_of(two) == ([one, two[3:]], {'head': '', 'head2': '/m2'})
    three = two + ['head3', 'chest3', 'abdomen3']
    assert sets_of(three) == ([one, two[3:], three[6:]], {'head': '', 'head2': '/m2', 'head3': '/m3'})
    assert ROBOTS[:6] == tuple(two) and ROBOTS[6:] == tuple(three[6:])
    assert len(set(TAG_IDS.values())) == len(TAG_IDS) and TAG_IDS['head3'] == 12 and TAG_IDS['chest3'] == 22

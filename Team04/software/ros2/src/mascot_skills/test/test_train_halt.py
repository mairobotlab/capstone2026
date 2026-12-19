import rclpy
from builtin_interfaces.msg import Time
from mascot_interfaces.msg import TrainPlan

from mascot_skills.train import TrainAgent


def _plan(node, pid):
    t = node.now() + 5.0
    return TrainPlan(id=pid, members=['head'], distance_m=0.1, angle_rad=0.0, v_max=0.25, a_max=0.3, w_max=0.5,
                     dw_max=0.5, start=Time(sec=int(t), nanosec=int((t % 1) * 1e9)))


def test_the_operators_stop_refuses_plans_until_resumed():
    rclpy.init(args=['--ros-args', '-p', 'robot:=head'])
    node = TrainAgent()
    try:
        node._plan(_plan(node, 1))
        assert node.state == 'ready'
        node._halt(None)                                  # the running plan stops at once
        assert node.state == 'aborted' and node.reason == 'halted by the operator'
        node._plan(_plan(node, 2))                        # and a new one is refused, with an answer
        assert node.state == 'aborted' and node.reason == 'halted by the operator'
        node.halted = False                               # /train/resume
        node._plan(_plan(node, 3))
        assert node.state == 'ready'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_the_next_motion_starts_together_once_every_member_holds():
    """A plan's motions in turn: each member holds the end of one until every member's hold is heard, all start the
    next JOIN_S after the last hold; one that hears the last hold too late stops the plan."""
    from mascot_skills.train import JOIN_S, LATE_S
    rclpy.init(args=['--ros-args', '-p', 'robot:=head'])
    node = TrainAgent()
    try:
        for pid, late, want in ((10, 0.0, 1), (11, JOIN_S + LATE_S + 0.05, 0)):
            m = _plan(node, pid)
            m.members, m.then_distance_m, m.then_angle_rad = ['head', 'chest'], [0.0], [0.5]
            node._plan(m)
            node.state, node.pose, node.p0 = 'running', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
            t0 = node.now()
            node.t_hold = t0
            node._join(t0 + 1.0)                          # chest's hold not heard: holding on
            assert node.seg == 0 and node.state == 'running'
            node.held_at['chest'] = (0, t0 + 0.1)
            node._join(t0 + 0.1 + JOIN_S + late)          # every hold heard: on to the turn, or stop if heard too late
            assert node.seg == want and node.state == ('running' if want else 'aborted')
            if want:
                assert node.moves[node.seg] == (0.0, 0.5) and abs(node.seg_start - (t0 + 0.1 + JOIN_S)) < 1e-6
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_a_member_near_its_end_holds_once_every_other_member_holds():
    """One held short of a turn's end by the others' brakes cannot move the train on: within JOIN_TOL it holds too."""
    import math
    rclpy.init(args=['--ros-args', '-p', 'robot:=head'])
    node = TrainAgent()
    try:
        for pid, short, want in ((20, math.radians(0.8), True), (21, math.radians(1.5), False)):
            m = _plan(node, pid)
            m.members, m.distance_m, m.angle_rad, m.then_distance_m, m.then_angle_rad = ['head', 'chest'], 0.0, 1.0, [0.2], [0.0]
            node._plan(m)
            t = node.now()
            node.state, node.seg_start, node.p0, node.mark = 'running', t - 5.0, (0.0, 0.0, 0.0), (t, 0.0)
            node.pose, node.progress, node.hist = (0.0, 0.0, 1.0 - short), 1.0 - short, [(t - 1.0, 1.0 - short)]
            node.said_at['chest'] = (1.0 - short, t, 0)        # chest reckons as we do, and holds the end
            node.held_at['chest'], node.heard['chest'] = (0, t - 0.1), t
            node._tick()
            assert (node.t_hold is not None) == want
    finally:
        node.destroy_node()
        rclpy.shutdown()

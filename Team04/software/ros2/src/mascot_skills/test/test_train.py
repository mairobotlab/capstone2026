import numpy as np

from mascot_skills.train import trapezoid


def test_profiles_end_where_asked_within_limits():
    for total, v, a in ((0.3, 0.08, 0.2), (-0.2, 0.08, 0.2), (0.01, 0.08, 0.2), (1.5708, 0.4, 1.0)):
        T, f = trapezoid(total, v, a)
        t = np.linspace(0, T, 400)
        s, sp = np.array([f(x) for x in t]).T
        assert abs(s[-1] - total) < 1e-9 and abs(sp[-1]) < 1e-9 and s[0] == 0.0
        assert np.all(np.abs(sp) <= v + 1e-9) and np.all(np.abs(np.diff(sp)) <= a * (t[1] - t[0]) + 1e-9)
        assert np.all(np.diff(s) * np.sign(total) >= -1e-12)          # never backwards


def test_speed_brakes_to_the_end_and_never_stalls():
    from mascot_skills.train import speed
    v, a, creep, react = 0.08, 0.1, 0.01, 0.3
    assert speed(0.3, 0.0, 0.0, v, a, creep, react) == creep               # starting: from creep up
    assert speed(0.3, 5.0, 0.08, v, a, creep, react) == v                  # far and under way: the planned speed
    s = [speed(left, 5.0, 0.0, v, a, creep, react) for left in (0.02, 0.01, 0.005, 0.0002)]
    assert s == sorted(s, reverse=True) and s[-1] == creep                 # slower towards the end, never below creep
    assert speed(0.02, 5.0, 0.08, v, a, creep, react) < speed(0.02, 5.0, 0.0, v, a, creep, react)   # moving: brake early
    assert speed(-0.004, 5.0, 0.0, v, a, creep, react) < 0                  # past the end: back
    for left in (0.004, 0.02, 0.1):                                        # smooth: run on react s, then braked: at
        u = speed(left, 5.0, 0.08, 1.0, a, creep, react, smooth=True)      # the end, whatever it moves at now
        assert u > creep and abs(u * react + u * u / (2 * a) - left) < 1e-9 and u == speed(left, 5.0, 0.0, 1.0, a, creep, react, smooth=True)


def test_progress_is_looked_up_at_the_time_it_was_measured():
    from mascot_skills.train import at
    hist = [(10.0, 0.00), (10.02, 0.002), (10.04, 0.004)]
    assert at(hist, 9.0) == 0.0 and at([], 10.0) == 0.0          # before we started: nothing moved
    assert abs(at(hist, 10.01) - 0.001) < 1e-12                   # between samples: linear
    assert at(hist, 10.02) == 0.002 and at(hist, 11.0) == 0.004   # exact, and after the last: the last
    assert at([(10.0, 0.0), (10.0, 0.001), (10.02, 0.002)], 10.0) == 0.0   # a clock that stood still a tick


def test_a_plan_stopped_at_its_start_is_sent_again_for_what_is_left():
    import mascot_skills.train as T
    from mascot_interfaces.msg import TrainStatus
    st = lambda r, state, progress, reason='': TrainStatus(robot=r, state=state, progress=progress, reason=reason)
    answers = [{'head': st('head', 'aborted', 0.0, 'not ready by the start: abdomen'),     # one way late: abdomen
                'abdomen': st('abdomen', 'aborted', 0.004, 'head stopped: not ready by the start: abdomen')},  # set off
               {'head': st('head', 'done', 0.548), 'abdomen': st('abdomen', 'done', 0.548)}]
    sent = []

    def once(node, members, distance_m, angle_rad, v_max, a_max, w_max, dw_max, lead_s, *rest):
        sent.append((distance_m, angle_rad, lead_s))
        return answers[len(sent) - 1]
    real, T._run_once = T._run_once, once
    T.STARTS['ready'][:] = []
    try:
        last = T.run_plan(None, ['head', 'abdomen'], distance_m=0.55)
        assert [round(d, 4) for d, _, _ in sent] == [0.55, 0.548] and all(s.state == 'done' for s in last.values())
        assert [lead for _, _, lead in sent] == [T.LEAD_S, 3 * T.LEAD_S]                         # again: outage-proof
        sent.clear()
        answers[:] = [{}, {'head': st('head', 'done', 0.3)}]                                      # nobody answered:
        T.run_plan(None, ['head'], distance_m=0.3)                                                # sent again
        assert len(sent) == 2
        sent.clear()
        answers[:] = [{'head': st('head', 'aborted', 0.02, 'head moved 45 mm, the train 12 mm')}]   # a real stop:
        T.run_plan(None, ['head'], distance_m=0.3)                                                # not sent again
        assert len(sent) == 1
        sent.clear()                                                            # the lead from how long the
        T.STARTS['ready'][:] = []                                               # answers took: lead_s until 8
        fail, done = ({'head': st('head', 'aborted', 0.0, 'not ready by the start: head')}, {'head': st('head', 'done', 0.3)})
        answers[:] = [done] * 3
        for _ in range(3):
            T.run_plan(None, ['head'], distance_m=0.3)
        assert [lead for _, _, lead in sent] == [T.LEAD_S] * 3
        sent.clear()
        answers[:] = [done, done, fail, done]
        T.STARTS['ready'][:] = [0.10] * 10                                      # quick answers: lead_s at least
        T.run_plan(None, ['head'], distance_m=0.3)
        T.STARTS['ready'][:] = [0.10] * 5 + [0.60] * 5                          # slow ones: their 90 % + 0.15 s
        T.run_plan(None, ['head'], distance_m=0.3)
        T.STARTS['ready'][:] = [2.0] * 10                                       # at most 3 x lead_s; a missed start:
        T.run_plan(None, ['head'], distance_m=0.3)                              # again at 3 x lead_s, and it counts
                                                                                # as a slow answer
        assert [round(lead, 3) for _, _, lead in sent] == [T.LEAD_S, 0.75, 1.5, 1.5]
        assert T.STARTS['ready'][-1] == 1.5 + 0.2
    finally:
        T._run_once = real
        T.STARTS['ready'][:] = []


def test_too_slow_is_judged_at_no_faster_than_the_limits_used_before():
    import math
    from mascot_skills.train import WATCH, trapezoid, watch_time
    assert watch_time(math.pi / 2, True, 0.25, 0.3, 0.5, 0.5) == trapezoid(math.pi / 2, WATCH[2], WATCH[3])[0]   # faster plan
    assert watch_time(0.3, False, 0.25, 0.3, 0.5, 0.5) == trapezoid(0.3, WATCH[0], WATCH[1])[0]
    assert watch_time(0.3, False, 0.04, 0.05, 0.5, 0.5) == trapezoid(0.3, 0.04, 0.05)[0]                        # slower: its own


def test_a_turn_is_measured_by_the_members_with_an_imu():
    from mascot_skills.train import train_measure
    said = {'head': 0.70, 'chest': 1.09, 'abdomen': 0.70}      # CHEST's wheels read 62.6 deg where the train turned 40
    assert train_measure(said, True, {'chest'}) == (0.70, True)
    assert abs(train_measure(said, False, {'chest'})[0] - 0.83) < 1e-9 and not train_measure(said, False, {'chest'})[1]
    assert train_measure({'chest': 1.0}, True, {'chest'}) == (1.0, False)            # none with an IMU: its own measure
    assert train_measure(said, True, set()) == (train_measure(said, False, set())[0], False)   # all with IMUs: as before

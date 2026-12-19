"""staged_bridge.Staged._look (11-14): a learned look with no reachable goal falls back to the rule's own sweep; it does
not tell the mission that no floor is left to look at (MuJoCo two sets: the docked set's mission ended 6 s after its
start). A look that works is unchanged. Run: python -B test_staged_bridge.py (conda env mascot, ROS sourced), or pytest."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import staged_bridge  # noqa: E402


class Nav:
    def __init__(self, ok):
        self.ok, self.asked = ok, 0

    def go(self, goal, align, objects, update=None):
        self.asked += 1
        return dict(ok=self.ok, legs=1, why='' if self.ok else 'no free goal state')


class Unit:
    body = objects = None

    def __init__(self, ok):
        self.nav, self.notes, self.done = Nav(ok), [], []

    def note(self, what, **kw):
        self.notes.append((what, kw))

    def aimed(self):
        self.done.append('aimed')

    def progress(self):
        self.done.append('progress')


class Mirror:
    def __init__(self):
        self.dead_blocks = set()

    def to_map(self, xy):
        return xy


def look(ok, sweep):
    s = staged_bridge.Staged.__new__(staged_bridge.Staged);s.mirror = Mirror()
    m = Unit(ok)
    return s._look(m, dict(target=(4.0, 2.0), block=(60, 35)), sweep), m, s


def test_no_way_to_the_look_falls_back_to_the_rule():
    swept = []
    out, m, s = look(False, lambda: swept.append(1) or True)
    assert out is True and swept == [1], "the rule's own sweep ran and its answer is returned"
    assert m.notes[0][0] == 'staged look' and m.notes[0][1]['ok'] is False and (60, 35) in s.mirror.dead_blocks
    out, _, _ = look(False, lambda: False)
    assert out is False, 'nothing left for the rule either: only then no floor is left'


def test_a_look_that_works_is_unchanged():
    swept = []
    out, m, _ = look(True, lambda: swept.append(1) or True)
    assert out is True and swept == [] and m.done == ['aimed', 'progress']


if __name__ == '__main__':
    test_no_way_to_the_look_falls_back_to_the_rule()
    test_a_look_that_works_is_unchanged()
    print('ok')

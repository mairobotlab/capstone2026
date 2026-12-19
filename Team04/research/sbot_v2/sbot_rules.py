"""System B's dock-or-split rules: MASCOT's rules that apply to three identical robots, plus the one B makes possible.
A rule is a chooser (env, uid, now, options) -> wanted composition, as planned.fixed. v2 P7 (11-23, V2_LOG_KO.md 10):
MASCOT's choosers themselves, which now read the system's compositions (planned.ladder: docked 3, split 2+1, apart
1+1+1 from systems/sbot.json) -- no copies with renamed compositions.

  P0    never split (planned.docked: the docked composition, 3)
  S1    2+1 at the start, then hold (planned.split_once)
  A3    1+1+1 at the start, then hold (B only: a robot apart pulls the light class; in MASCOT units apart pull nothing)
  D3    split at the start; 3 again once the boxes known need three (planned.d3_rule), then 3
  SDF   split at the start; 3 again once the search is over (planned.split_dock_found)
  MIX   the first set docked, the others split once (planned.mix_rule; two sets)
  HOLD  the rule model's own default (planned.hold: the redock rule), not a comparator
  apart(theta)  H1's all-apart arm (planned.apart: the first set 1+1+1 until its seen share reaches theta, then hold)
  H1none, H1split, H1apart0, FIXsplit, FIXapart  H1's arms (v2 P8: planned.hold, first_split, apart(0), first_kept)
Not used: B0 (MASCOT's own chooser: its time estimates are MASCOT's skills), MIX2 (three sets or more). K2 (diag/k1k2.k2_rule)
reads the composition vocabulary since P8 and is tuned per condition for s-bot (diag/k2v2.py --system sbot)."""
import sbot_planned  # noqa: F401  (puts the fastsim modules on the path)
import planned

apart = planned.apart


def split_all(env, uid, now, options):
    """A3: all apart at the start; afterwards as hold (the redock rule, the rule model's stuck regroup)."""
    X = planned.ladder(env)[2]
    if env.t == 0. and X in options:
        return X
    return planned.hold(env, uid, now, options)


RULES = dict(P0=planned.docked, S1=planned.split_once, A3=split_all, D3=planned.d3_rule, SDF=planned.split_dock_found,
             MIX=planned.mix_rule, HOLD=planned.hold)        # (HOLD: the rule model's own default, not a comparator)
# v2 P8 (11-23, V2_LOG_KO.md 15): H1's arms as MASCOT's (explore_train.RULES; not comparators) -- the first set's start
# composition differs (3, 2+1, 1+1+1), the other sets docked, the same redock rule; the descriptive fixed arms keep it
RULES.update(H1none=planned.hold, H1split=planned.first_split, H1apart0=planned.apart(0.), FIXsplit=planned.first_kept(1),
             FIXapart=planned.first_kept(2))

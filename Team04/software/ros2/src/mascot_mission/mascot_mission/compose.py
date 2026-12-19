"""Which team the robots form (M2), chosen again and again by the time the rest of the mission is estimated to take
from what is known then: the scripted baseline (B0) for a learned policy, which takes the place of choose().

Teams: HCA (the three docked: carries every tier, explores with one camera), HA+C (H-A carries tiers 1 and 2 while C
explores; the three dock again for a tier 3), H+C+A (the three apart explore, then H-A, as HA+C). A box's tier is
known only once its colour is seen; the number of boxes is known from the start; tiers are drawn evenly (worldgen:
1..3 uniform).

estimate(snap, team) adds up, for the team asked for from the team the robots form now: the change (split, regroup,
merge: their MuJoCo medians), the trips for the boxes known (each from where the carrier stands, nearest first: to the
box, LoadBox, to the tower, Unload), the search for the boxes not found yet (the explorers' rates; the last of k boxes
spread evenly over what is left to search is found, on average, after k/(k+1) of it), and the trips for those, the
expected tier 3 among them needing the three. Units that work at once (H-A carrying while C searches) overlap.
The constants (C) are fitted to the 2D world's fixed-team runs (calibrated to MuJoCo's clock) and say where from.
"""
import functools
import math
from dataclasses import dataclass, field

TEAMS = ('HCA', 'HA+C', 'H+C+A')
P_TIER = {1: 1 / 3, 2: 1 / 3, 3: 1 / 3}           # worldgen: tier = integers(1, 4)

# Historical cost estimates: not recalibrated for the 0.5 m/s ceiling selected on 2026-10-18.
# They remain the baseline's estimates, not validated predictions at the new speed.
C = dict(                            # 2D runs of 2026-10-14 (fit_time.py, fit_search.py: old 30 worlds and the 5-box ones)
    trip_s={2: 77.0, 3: 54.0},       # s a trip for a box known before takes besides its travel (163 H-A, 174 H-C-A trips)
    per_m={2: 18.9, 3: 24.8},        # s a metre of the straight way to the box and on to the tower adds
    extra_s=60.0,                    # s one more box in the same trip adds (its approach and LoadBox; the trip saved
                                     # is the Unload and the way back and out again)
    search_s=58.0,                   # s a search takes besides its floor (the three apart: 80 runs, residual sd 75 s)
    floor_s=18.7,                    # s an explorer takes per m2 of floor not seen yet (the things the lidar found added
                                     # nothing: they are looked at on the way); the lone robots run as fast as the trains
    explorers={'HCA': 1.0, 'HA+C': 1.5, 'H+C+A': 3.0},   # (HA+C: C, and H-A when it has nothing to carry: 2D medians
                                     # to the last box named, three 104-142 s, d3 167-187 s)
    split_s=48.0,                    # HCA -> HA+C (71 splits, p90 49)
    split3_s=25.0,                   # HCA -> H+C+A: the two undocks and C out
    regroup_s=132.0,                 # H+C+A -> HA+C (65 regroups, p90 173)
    regroup3_s=170.0,                # H+C+A -> HCA: H to a spot, C behind it, A behind H-C (m2.regroup3; to measure)
    merge_s=193.0,                   # HA+C -> HCA (79 merges, p90 239)
    margin=0.10, margin_s=60.0,      # change team only when the estimate says it saves this share of the rest or these
                                     # seconds, whichever is less (the user's rule, 2026-10-14: 10 % or 60 s; choose())
)


@dataclass
class Snap:
    team: str                        # the team the robots form now
    units: dict                      # unit name -> its pivot (x, y)
    tower: tuple = None              # (x, y) or None: not found yet
    boxes: list = field(default_factory=list)   # [((x, y), tier)] known and still to be laid
    unfound: int = 0                 # boxes not found yet
    things: int = 0                  # what the lidar found that no camera has named yet
    unseen_m2: float = 0.0           # floor no camera has seen yet, within what the map knows
    aboard: bool = False             # a box aboard: no undock now
    room_hca: bool = True            # the tower's free bearings take every line to come as the three docked lay them
                                     # (Mission.tower_room): else HCA leaves a box no bearing (2D calibration world
                                     # 113: a tower 1.0 m off two walls, 135 deg free for the three docked, 280 for H-A)


PASSAGE = {2: 0.2355, 3: 0.3855}     # m of boxes a carrier's passage takes (plan.PASSAGE_OF)
LENGTH = {1: 0.110, 2: 0.215, 3: 0.320}


def trips(n, start, tower, boxes):
    """s for a carrier of n modules standing at `start` to lay `boxes` [(xy, tier)]: nearest first, a box riding along
    with those aboard while the passage takes it (Mission.worth_loading bundles so)."""
    if not boxes:
        return 0.0
    tw = tower if tower is not None else start
    t, here, todo, used = 0.0, start, list(boxes), None
    while todo:
        fits = [b for b in todo if used is not None and used + LENGTH[b[1]] <= PASSAGE[n] + 1e-9]
        b = min(fits or todo, key=lambda b: math.dist(here, b[0]))
        todo.remove(b)
        if fits:                                    # rides along: no Unload, no way back between
            t += C['extra_s'] + C['per_m'][n] * math.dist(here, b[0])
            used += LENGTH[b[1]]
        else:
            if used is not None:                    # to the tower with what is aboard first
                t += C['per_m'][n] * math.dist(here, tw)
                here = tw
            t += C['trip_s'][n] + C['per_m'][n] * math.dist(here, b[0])
            used = LENGTH[b[1]]
        here = b[0]
    return t + C['per_m'][n] * math.dist(here, tw)


@functools.lru_cache(maxsize=None)
def unfound_s(n, k, small=False, avg_m=1.5):
    """s for a carrier of n modules to bring k boxes not found yet (avg_m from the tower; tiers drawn evenly; small:
    only those of tiers 1 and 2, the tier 3 ones left to the three), bundled as its passage takes them (first fit,
    longest first, as trips() would ride them along): a trip each bundle, a box riding along extra_s and its way from
    the one before (H-C-A: tiers 2 + 1 and 1 + 1 + 1 ride together; H-A: 1 + 1). Without this, every box not found
    yet counted a trip of its own, and the three docked, who bundle most, looked dearer than they are."""
    one = C['trip_s'][n] + C['per_m'][n] * 2 * avg_m
    rider = C['extra_s'] + C['per_m'][n] * avg_m
    total = 0.0
    for c3 in range(k + 1):                         # (by how many of each tier: the bundles depend on those only, and
        for c2 in range(k - c3 + 1):                # each count stands for k!/(c1! c2! c3!) of the 3**k draws; drawn
            c1 = k - c3 - c2                        # one by one, 15 boxes took minutes: 10-31, three sets)
            used = []
            for t in [3] * (0 if small else c3) + [2] * c2 + [1] * c1:    # (longest first)
                i = next((i for i, u in enumerate(used) if u + LENGTH[t] <= PASSAGE[n] + 1e-9), None)
                if i is None:
                    used.append(LENGTH[t])
                else:
                    used[i] += LENGTH[t]
            boxes = c1 + c2 + (0 if small else c3)
            draws = math.factorial(k) // (math.factorial(c1) * math.factorial(c2) * math.factorial(c3))
            total += draws * (len(used) * one + (boxes - len(used)) * rider)
    return total / 3 ** k


def search_s(snap, explorers):
    """s to find every box still to be found (and the tower) with this many explorers: the last of k boxes spread
    evenly over the floor left is found, on average, after k/(k+1) of it."""
    if snap.unfound == 0 and snap.tower is not None:
        return 0.0
    k = max(1, snap.unfound)
    return C['search_s'] + (k / (k + 1)) * C['floor_s'] * snap.unseen_m2 / explorers


def estimate(snap, team):
    """s the rest of the mission is expected to take if the robots form `team` from now on (as the module says)."""
    here = snap.units.get('HCA') or snap.units.get('HA') or snap.units.get('H') or next(iter(snap.units.values()))
    known12 = [b for b in snap.boxes if b[1] <= 2]
    known3 = [b for b in snap.boxes if b[1] == 3]
    k = snap.unfound
    tw = snap.tower if snap.tower is not None else here
    avg_m = 1.5                                     # m a box yet to be found lies from the tower, on average
    one_trip = {n: C['trip_s'][n] + C['per_m'][n] * 2 * avg_m for n in (2, 3)}
    p3 = 1.0 - (1.0 - P_TIER[3]) ** k               # one or more of them a tier 3
    tier3 = lambda: ((C['merge_s'] + trips(3, tw, tw, known3) + k * P_TIER[3] * one_trip[3]) * (1.0 if known3 else p3)
                     if (known3 or k) else 0.0)
    if team == 'HCA':
        if not snap.room_hca:                         # (it could not lay them all: H-A lays tiers 1 and 2, shorter)
            return math.inf
        change = {'HCA': 0.0, 'HA+C': C['merge_s'], 'H+C+A': C['regroup3_s']}[snap.team]
        return change + trips(3, here, tw, snap.boxes) + search_s(snap, C['explorers']['HCA']) + unfound_s(3, k)
    if team == 'HA+C':
        change = {'HCA': C['split_s'], 'HA+C': 0.0, 'H+C+A': C['regroup_s']}[snap.team]
        carry = trips(2, here, tw, known12) + unfound_s(2, k, small=True)
        return change + max(carry, search_s(snap, C['explorers']['HA+C'])) + tier3()
    if team == 'H+C+A':                               # the search, then H-A (and the three for a tier 3) or straight
        change = {'HCA': C['split3_s'], 'HA+C': math.inf, 'H+C+A': 0.0}[snap.team]   # to H-C-A (regroup3) for all
        ha = C['regroup_s'] + trips(2, tw, tw, known12) + unfound_s(2, k, small=True) + tier3()   # (H|A undock
        hca = (C['regroup3_s'] + trips(3, tw, tw, snap.boxes) + unfound_s(3, k)                  # mid-mission: not done)
               if snap.room_hca else math.inf)
        return change + search_s(snap, C['explorers']['H+C+A']) + min(ha, hca)
    raise ValueError(team)


def choose(snap, teams=TEAMS):
    """The team to form now: the cheapest by estimate(), if it saves C['margin'] of the rest or C['margin_s'] over
    staying as it is (a change costs minutes; estimates are rough); else the team as it is. With a box aboard the team
    stays. The margin keeps H-A + C until H-A has nothing left it can carry: the three dock for a tier 3. Without it
    (2026-10-17) the three docked once every box was known, 37 of 60 2D runs, -20.7 s a run in 2D; in MuJoCo the
    three docked then pushed small boxes instead of loading them and unloaded short of the tower (calibration world
    112, 2 of 5 delivered; current 676 s), as docking them by rule once every box was found had (2026-10-16: 112
    stuck, 101 +990 s). The 2D world does not fail the long train so."""
    if snap.aboard:
        return snap.team
    est = {t: estimate(snap, t) for t in teams}
    best = min(est, key=est.get)
    stay = est.get(snap.team, math.inf)
    return best if stay - est[best] >= min(C['margin'] * stay, C['margin_s']) else snap.team

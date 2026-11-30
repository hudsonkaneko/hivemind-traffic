"""Hive-mind MAPPO plan v01, Phase 1: who a car asks. Two rules, so Phase 2 can run them side by side.

- `nearest`: the user's rule. "it creates a list of the 5 closest cars if they are within a certain vicinity": the n
  nearest of our cars, by straight-line distance, within reach.
- `relevant`: the plan's rule. The cars that matter to the maneuver, most useful first: the cars either side of the
  gap the asker would arrive into, then the cars behind and ahead of those, then the asker's own leader and follower.
  A car in a lane that does not lead to the merge point is not asked, however near it is.

Both read only what a car can know from messages: each car's position, speed, and distance to the merge point along
its own lane (`to_point_m`, None when its lane does not lead there). A car whose last message is stale is treated as
a human driver and is never asked. Phase 0 found the user's rule picked the right car when it was in range (174 of
181), with 7 other cars of ours on the road.

Pure: no SUMO, no environment import.
"""
from __future__ import annotations

import math

REACH_M = 250.          # decision H-8
GROUP = 5               # the user's "5 closest cars"
FRESH_S = .5            # a message older than this is no message (the environment's own 0.5 s limit)
HEADWAY_S = 1.          # a car passing the point this long before the asker arrives is ahead of its gap
MOVING_M_S = .5


def in_reach(asker, cars, reach_m=REACH_M, fresh_s=FRESH_S):
    """[(distance, id)] of the cars that can be asked: fresh messages, within reach in a straight line; nearest
    first, the lower id on a tie."""
    out = []
    for vid, c in cars.items():
        if vid == asker['id'] or c.get('age_s', 0.) > fresh_s:
            continue
        d = math.hypot(c['x'] - asker['x'], c['y'] - asker['y'])
        if d <= reach_m:
            out.append((d, vid))
    return sorted(out)


def nearest(asker, cars, n=GROUP, reach_m=REACH_M, fresh_s=FRESH_S):
    """The user's rule: the n nearest cars of ours within reach."""
    return [vid for _, vid in in_reach(asker, cars, reach_m, fresh_s)[:n]]


def passing_s(car):
    """Seconds until a car reaches the merge point at its present speed, or None if its lane does not lead there or
    it is all but stopped."""
    if car.get('to_point_m') is None or car['speed'] < MOVING_M_S:
        return None
    return car['to_point_m'] / car['speed']


def relevant(asker, cars, eta_s, n=GROUP, reach_m=REACH_M, fresh_s=FRESH_S, headway_s=HEADWAY_S):
    """The plan's rule: up to n cars, ranked by how much they matter. `eta_s` is when the asker would reach the merge
    point if it did not wait.

    1. The stream is the cars in reach whose lane leads to the point, in the order they pass it.
    2. `behind` are those that pass after the asker would (less the headway): the first is the car behind the gap it
       would arrive into. `ahead` are the rest: the last is the car ahead of that gap.
    3. They are taken alternately, working outward from the asker's arrival: behind 1, ahead 1, behind 2, ahead 2, ...
       so the first two are the cars either side of the nearest gap and the next are the cars that feel it.
    4. Then the asker's own leader and follower, if they are ours and in reach."""
    reach = {vid for _, vid in in_reach(asker, cars, reach_m, fresh_s)}
    stream = sorted((p, vid) for vid in reach if (p := passing_s(cars[vid])) is not None)
    behind = [vid for p, vid in stream if p >= eta_s - headway_s]
    ahead = [vid for p, vid in reversed(stream) if p < eta_s - headway_s]
    out = []
    for i in range(max(len(behind), len(ahead))):
        out += behind[i:i + 1] + ahead[i:i + 1]
    out += [asker[k] for k in ('leader', 'follower') if asker.get(k) in reach and asker[k] not in out]
    return out[:n]


def compare(asker, cars, eta_s, n=GROUP, reach_m=REACH_M, fresh_s=FRESH_S):
    """Both rules on one situation, and what the user's rule left out of the plan's first choices: for Phase 2's
    side-by-side run and for the measurements."""
    a, b = nearest(asker, cars, n, reach_m, fresh_s), relevant(asker, cars, eta_s, n, reach_m, fresh_s)
    return dict(nearest=a, relevant=b, same=set(a) == set(b), missed_by_nearest=[v for v in b if v not in a])

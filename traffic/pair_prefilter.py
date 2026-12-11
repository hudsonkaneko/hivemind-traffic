"""Vectorization steps 1 and 2: pair route searches answered from one search per lane (exact, same driving).

The plan: documentation/vectorization-plan-v01.md. At 1,000 cars, 100% share, most of a step goes to route searches
between two cars: for each policy car, each lane beside it and each car near it, the rear-neighbour search
(environments/i110_merge_env.MergeLaneGraph.neighbor, backward) and the merge context's `_signed_progress`
(traffic/highway_merge_context.py) run a Dijkstra search over the lanes of *both cars' routes joined* (`allowed`).
Every pair is a new joined route, so the lane graph's caches miss and the search starts again from nothing.

Both only need one number per pair: the route distance from a start lane to the other car's lane, within a limit.
Here it comes from one search over the *whole* lane graph per start lane and direction (`reach`), kept for the run
(it does not depend on the route), with the shortest path to every lane it reaches:

1. **Step 1, no road (exact):** a search on part of a graph is never shorter than on the whole graph. A lane the
   whole graph does not reach within the limit is not reached on the joined route either: the original answer is
   "not connected" (`continue` / None), given without a search. Distances are compared with a margin of REACH_EPS
   (1e-6 m) on the side that keeps more pairs.
2. **Step 2, the shortest path is on the route (exact):** if every lane on the whole graph's shortest path to the
   other car's lane is a lane of the joined route, the joined route's search finds the same distance, to the bit.
   Dijkstra's answer is the smallest float sum over the paths it may use, each summed from the start in path order
   (float addition is monotone and lane lengths are not negative); the route's paths are some of the whole graph's,
   so its smallest sum is no smaller, and the whole graph's best path is one of them, so it is no larger. `reach`
   sums in the same order from the same zero as the cached `distances` (traffic/live_loop.cache_lane_graph), and
   the original's shift and limit test are then applied as they are. Testing a path is a few set lookups (a lane
   is on a route when its way is, or when it joins two consecutive ways of it: SandboxGraph.allowed's rule).
3. Otherwise (the best path leaves the route) the original search runs, as before.

Measured before writing this (1,000 cars, 100% share, 15 steps): 1,014,157 rear-neighbour pairs, of which 153,779
pass step 1; 1,225,394 merge-context pairs, of which 1,056,712 pass step 1 (its limit is 400 m or more) and go to
step 2.

`install()` is called by traffic/la_sandbox._install when its PAIR_PREFILTER is on (SHORTCUT here: step 2 as well).
No environment file is edited (their hashes are pinned); the replacements live in this process only and act on
SandboxGraph instances only. tests/test_pair_prefilter.py checks every answer against the original.
"""
from __future__ import annotations

import heapq
import math

REACH_EPS = 1e-6
SHORTCUT = True                # step 2; False: step 1 only
_ORIGINAL = {}
COUNTS = dict(rear_pairs=0, rear_no_road=0, rear_shortcut=0, progress_pairs=0, progress_no_road=0,
              progress_shortcut=0, fallback=0)


def reach(graph, lid, forward, bound):
    """({lane: distance}, {lane: the lane before it on the shortest path}) from `lid` over the whole lane graph,
    starting at 0 (the cached `distances`' zero shift: forward from the lane's start, backward from its end), every
    lane whose start is within `bound`. Kept per (lane, direction); a search kept with a larger bound answers a
    smaller one."""
    memo = graph.__dict__.setdefault('_reach', {})
    key = (lid, forward)
    kept = memo.get(key)
    if kept is not None and kept[0] >= bound:
        return kept[1], kept[2]
    bound = max(bound, kept[0] * 2. if kept else bound)
    lanes = graph.lanes
    adjacency = graph.successors if forward else graph.predecessors
    found, parent = {lid: 0.}, {}
    queue = [(0., lid)]
    while queue:
        cost, current = heapq.heappop(queue)
        if cost != found[current]:
            continue
        cost += lanes[current]['length']
        if cost > bound:
            continue
        for target in adjacency[current]:
            if cost < found.get(target, math.inf):
                found[target] = cost
                parent[target] = current
                heapq.heappush(queue, (cost, target))
    memo[key] = (bound, found, parent)
    return found, parent


def _pairs_of_lane(graph):
    pairs = graph.__dict__.get('_pairs_of_lane')
    if pairs is None:
        pairs = {}
        for pair, lanes in graph._bound_by_pair.items():
            for lane in lanes:
                pairs.setdefault(lane, []).append(pair)
        graph._pairs_of_lane = pairs
    return pairs


def _on_route(graph, parent, lane, start, route):
    """Whether every lane on the kept shortest path from `start` to `lane` (start left out: the search always
    allows it) is in graph.allowed(route)."""
    if lane == start:
        return True
    edges = set(route)
    pairs, lanes, pairs_of = None, graph.lanes, _pairs_of_lane(graph)
    while lane != start:
        if lanes[lane]['edge'] not in edges:
            if pairs is None:
                pairs = set(zip(route, route[1:]))
            if not any(pair in pairs for pair in pairs_of.get(lane, ())):
                return False
        lane = parent[lane]
    return True


def install():
    from environments import i110_merge_env as merge_env
    import traffic.highway_flow_context as flow_module
    import traffic.highway_merge_context as merge_module
    from traffic.la_sandbox import SandboxGraph

    neighbor = merge_env.MergeLaneGraph.neighbor
    if not getattr(neighbor, 'prefilter', False):
        _ORIGINAL['neighbor'] = neighbor

        def rear_neighbor(self, ego, states, lid, position, *, forward):
            """MergeLaneGraph.neighbor's backward search, each car's distance from `reach` (above) where that is
            exact, else from the original search. The rest is the original's code, line for line."""
            if forward or not isinstance(self, SandboxGraph):
                return neighbor(self, ego, states, lid, position, forward=forward)
            lanes = self.lanes
            length = lanes[lid]['length']
            near, parent = reach(self, lid, False, 130. + length + 1.)
            shift = -(length - position)
            candidates = []
            ego_id, ego_route = ego['id'], tuple(ego['route'])
            count = COUNTS
            for vid, other in states.items():
                if vid == ego_id:
                    continue
                count['rear_pairs'] += 1
                other_lane = other['lane_id']
                base = near.get(other_lane)
                if base is None or base + shift > 130. + REACH_EPS:
                    count['rear_no_road'] += 1
                    continue                          # no road within the limit: the original finds none either
                route = tuple(other['route']) + ego_route
                if SHORTCUT and _on_route(self, parent, other_lane, lid, route):
                    count['rear_shortcut'] += 1
                    value = base + shift
                    if not (other_lane == lid or value <= 130.):
                        continue
                else:
                    count['fallback'] += 1
                    distances = self.distances(lid, position, route, forward=False, limit=130.)
                    if other_lane not in distances:
                        continue
                    value = distances[other_lane]
                delta = value + lanes[other_lane]['length'] - other['lane_position']
                if delta < 0:
                    continue
                gap = max(0., delta - ego['length'])
                if gap <= 120:
                    candidates.append((gap, vid, other['speed']))
            if not candidates:
                return None
            gap, vid, speed = min(candidates)
            return dict(id=vid, bumper_gap_m=gap, relative_speed_m_s=speed - ego['speed'])
        rear_neighbor.prefilter = True
        merge_env.MergeLaneGraph.neighbor = rear_neighbor

    progress = merge_module._signed_progress
    if not getattr(progress, 'prefilter', False):
        _ORIGINAL['signed_progress'] = progress

        def signed_progress(graph, anchor, other, route, limit):
            """_signed_progress (as la_sandbox installs it): the forward search, then the backward one, each
            answered from `reach` where that is exact; the original wherever a best path leaves the joined route."""
            if not (isinstance(graph, SandboxGraph) and math.isfinite(limit) and anchor in graph.lanes):
                return progress(graph, anchor, other, route, limit)
            count = COUNTS
            count['progress_pairs'] += 1
            lid, lanes = other['lane_id'], graph.lanes
            combined = None
            ahead, parent = reach(graph, anchor, True, limit + 1.)
            base = ahead.get(lid)
            if base is not None and base <= limit + REACH_EPS:
                combined = tuple(other['route']) + tuple(route)
                if not (SHORTCUT and _on_route(graph, parent, lid, anchor, combined)):
                    count['fallback'] += 1
                    return progress(graph, anchor, other, route, limit)
                value = base + -0.
                if lid == anchor or value <= limit:
                    count['progress_shortcut'] += 1
                    return value + other['lane_position']
            length = lanes[anchor]['length']
            behind, parent = reach(graph, anchor, False, limit + length + 1.)
            base = behind.get(lid)
            if base is None or base - length > limit + REACH_EPS:
                if combined is None:
                    count['progress_no_road'] += 1
                return None
            if combined is None:
                combined = tuple(other['route']) + tuple(route)
            if not (SHORTCUT and _on_route(graph, parent, lid, anchor, combined)):
                count['fallback'] += 1
                return progress(graph, anchor, other, route, limit)
            count['progress_shortcut'] += 1
            value = base + -(length - 0.)
            if lid == anchor or value <= limit:
                return -(value + lanes[lid]['length'] - other['lane_position'])
            return None
        signed_progress.prefilter = True
        merge_module._signed_progress = signed_progress
        flow_module._signed_progress = signed_progress

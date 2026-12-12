"""Travel time to goal: seeded goal points, one goal leg after another, and the log the paper's metric is read from.

The user (December 11, 2026): every hivemind car receives randomised goal points that it works towards, changing
lanes as needed; on reaching one it receives the next; the data is logged "according to the document brief" (the
plan "Hivemind intent negotiation: design plan v01", section "Primary metric: delay per goal leg"). This module is
the backend only: goals, routing to them, the per-leg and per-car log. It has no negotiation logic. A behaviour
layer (intent negotiation, chains, ...) plugs in through the accessors of `GoalLegs` and does not need to know how
the log is kept.

Definitions (the plan's):

- **Goal.** A point on a road: a way (SUMO edge) and a distance along it. A car reaches it by driving over it.
- **Leg.** One car's trip from where it received a goal to that goal. Reaching a goal ends the leg and starts the
  next, from where the car is.
- **Goal sequence.** Drawn before the run from (seed, car, leg) with its own random number generator, never the
  scene's: leg k of car i is the same point with hivemind on and off, whatever the cars do. Leg 0 starts from the
  car's start place (the same in both runs: the scene places cars from the seed); leg k > 0 is drawn from goal k-1.
  Goals are not a standard distance: each is drawn uniformly over the circulating road (by length), kept when its
  fastest route from the origin is between `min_m` and `max_m` (2 to 8 km by default; the plan: at least 2 km).
- **Free-flow time.** Fixed when the leg starts: the fastest route from where the car is to the goal, each edge at
  min(speed limit x the car's speed factor, the car's top speed), junction lanes included. A car that misses a split
  and goes round is still measured against it, so the detour counts as delay.
- **Delay** = travel time - free-flow time. **Travel time index** = travel time / free-flow time.
- **Missed split.** A goal car that stands (< 1 m/s) within 100 m of the end of a lane that does not lead on to the
  next way of its route has missed its split. It is not teleported or failed: it is routed on by the way its lane
  does lead to and then by the fastest way back to the same goal. Counted per leg.
- **Lost time, every car.** Each step every car (goal cars and regular cars alike) accrues dt x (1 - v / v_free),
  v_free = min(the lane's allowed speed x the car's speed factor, its top speed). This gives regular cars, which
  have no goals, a delay figure, and the total delay of all cars (the check that hivemind cars did not get faster
  by slowing everyone else) is its sum. Counted from the end of the warm-up.
- **Edges of the run.** Legs that start during the warm-up are logged but not counted. A leg counts only if it
  starts early enough to finish at 3x its free-flow time before the run ends. A counted leg still unfinished at the
  end is kept at its delay so far, as a lower bound (status 'unfinished'). Nothing is dropped: every leg is a row.

Output files (written by `GoalLegs.close`, `samples` while it runs):

- legs.csv     one row per leg (LEG_FIELDS)
- cars.csv     one row per car: time, distance and lost time in the measured window (CAR_FIELDS)
- samples.csv.gz   every `sample_s` seconds, every car: t, car, edge, lane, position, speed, odometer, so any
                   figure here can be recomputed later
- goals.json   the drawn goal sequence of every goal car (for checking the pairing)

Everything is SUMO (kinematic), not physics.
"""
from __future__ import annotations

import csv
import gzip
import heapq
import json
import math
import random
from dataclasses import dataclass, field
from pathlib import Path

SCHEMA = 'goal_legs_v01'
SALT = 'goal-legs-v01'
MIN_GOAL_M = 2000.           # the plan: a goal at least 2 km of driving away
MAX_GOAL_M = 8000.           # ...and at most this far (the loop model has 30 km of circulating road)
EDGE_MARGIN_M = 20.          # a goal lies at least this far from either end of its way
MIN_GOAL_EDGE_M = 60.        # ...on a way at least this long
# A goal leaves the car notice for the lane changes its route needs: from the goal's origin (the last goal) to the
# end of the first way of the route where the route chooses among ways, at least NOTICE_BASE_M plus NOTICE_LANE_M
# for each lane the worst-placed lane there has to cross to a lane that leads on. Depends only on the origin and the
# road, not on the car, so the goal sequence stays the same in every run.
# Set with the route-following layer (its thread, December 11): it asks for a lane change 1,500 m + 500 m a lane
# before the split and still fails 16 to 18% of needed changes in dense traffic, waiting on the 1.5 s gap rule; 250 m
# a lane would build misses into the draw that no driver could avoid.
NOTICE_BASE_M = 1000.
NOTICE_LANE_M = 500.
TAIL_EDGES = 12              # ways appended after the goal, so SUMO never ends the car's route at its goal
LATE_M = 100.                # a missed split: standing within this far of a lane's end...
LATE_MPS = 1.                # ...slower than this, on a lane that does not lead to the route's next way
COUNT_FACTOR = 3.            # a leg counts if it can finish at this many times its free-flow time before the end
WARMUP_S = 120.              # the plan: legs that start in the first 2 minutes are not counted

LEG_FIELDS = ('car', 'kind', 'leg', 'goal_edge', 'goal_pos', 'start_t', 'start_edge', 'start_pos', 'end_t',
              'status', 'counted', 'excluded_by', 'travel_s', 'freeflow_s', 'delay_s', 'tti', 'route_m',
              'distance_m', 'speed_factor', 'max_speed', 'lane_changes', 'missed_splits', 'reroutes', 'teleports',
              'lost_s', 'first_split_notice_m', 'first_split_lanes', 'min_miss_notice_m', 'requests_made', 'requests_received', 'route')
CAR_FIELDS = ('car', 'kind', 'speed_factor', 'max_speed', 'time_s', 'distance_m', 'lost_s', 'freeflow_s',
              'delay_s_per_km', 'lane_changes', 'teleports', 'legs_started', 'legs_arrived')


@dataclass(frozen=True)
class Goal:
    edge: str
    pos: float
    leg: int


# ---------------------------------------------------------------------------------------------------------- roads

class RoadMap:
    """The ways of a SUMO network that cars may use, with their lengths, speed limits and the junction lanes between
    them; fastest and shortest routes over them (Dijkstra on ways)."""

    def __init__(self, net_file, keep=None, transitions=None):
        """`transitions`: if given, the only way-to-way steps a route may take (e.g. those a lane-following driver
        can make on the lanes it is kept to); goals are then drawn only on the ways of the largest set that can all
        reach each other by them (`goal_edges`)."""
        import sumolib
        net = sumolib.net.readNet(str(net_file), withInternal=True)
        edges = [e for e in net.getEdges() if e.getFunction() != 'internal']
        keep = set(keep) if keep is not None else {e.getID() for e in edges}
        self.length, self.speed, self.after, self.lane_to, self.lanes_of = {}, {}, {}, {}, {}
        for e in edges:
            eid = e.getID()
            if eid not in keep:
                continue
            self.length[eid] = e.getLength()
            self.lanes_of[eid] = [l.getID() for l in sorted(e.getLanes(), key=lambda l: l.getIndex())]
            self.speed[eid] = max(l.getSpeed() for l in e.getLanes())
            nxt = {}
            for to, cons in e.getOutgoing().items():
                for c in cons:
                    self.lane_to.setdefault(c.getFromLane().getID(), set()).add(to.getID())
                if to.getID() not in keep:
                    continue
                via = [net.getLane(c.getViaLaneID()) for c in cons if c.getViaLaneID()]
                # junction length and speed: the shortest way through (they differ by centimetres here)
                lane = min(via, key=lambda l: l.getLength()) if via else None
                nxt[to.getID()] = (lane.getLength(), lane.getSpeed()) if lane is not None else (0., 1.)
            self.after[eid] = nxt
        if transitions is not None:
            allowed = set(transitions)
            self.after = {e: {n: v for n, v in nxt.items() if (e, n) in allowed} for e, nxt in self.after.items()}
        self.edges = sorted(self.length)
        self.goal_edges = self._largest_strong_set()

    def _largest_strong_set(self):
        """The largest set of ways that can all reach each other (Kosaraju)."""
        order, seen = [], set()
        for start in self.edges:
            if start in seen:
                continue
            seen.add(start)
            stack = [(start, iter(sorted(self.after.get(start, {}))))]
            while stack:
                node, it = stack[-1]
                nxt = next(it, None)
                if nxt is None:
                    stack.pop()
                    order.append(node)
                elif nxt not in seen:
                    seen.add(nxt)
                    stack.append((nxt, iter(sorted(self.after.get(nxt, {})))))
        back = {e: [] for e in self.edges}
        for e, nxt in self.after.items():
            for n in nxt:
                back[n].append(e)
        best, seen = set(), set()
        for start in reversed(order):
            if start in seen:
                continue
            part, stack = set(), [start]
            seen.add(start)
            while stack:
                node = stack.pop()
                part.add(node)
                for prev in back[node]:
                    if prev not in seen:
                        seen.add(prev)
                        stack.append(prev)
            if len(part) > len(best):
                best = part
        return sorted(best)

    def leads_to(self, lane_id):
        """The ways a lane's own links lead to (kept or not: an exit-only lane leads off the kept road)."""
        return self.lane_to.get(lane_id, set())

    def route(self, start_edge, start_pos, goal_edge, goal_pos, speed_of=None):
        """The fastest (or with `speed_of=None`, the shortest) route from a place to a goal: (ways, metres, seconds).
        `speed_of(limit)` is the car's free speed on a way with that speed limit."""
        speed_of = speed_of or (lambda limit: limit)

        def cost(m, v):
            return m / max(speed_of(v), .1)

        def metres_secs(ways):
            m = s = 0.
            for k, e in enumerate(ways):
                if k:
                    via_m, via_v = self.after[ways[k - 1]][e]
                    m, s = m + via_m, s + cost(via_m, via_v)
                if len(ways) == 1:
                    part = goal_pos - start_pos
                elif k == 0:
                    part = self.length[e] - start_pos
                elif k == len(ways) - 1:
                    part = goal_pos
                else:
                    part = self.length[e]
                m, s = m + part, s + cost(part, self.speed[e])
            return m, s

        if start_edge == goal_edge and goal_pos >= start_pos:
            ways = [start_edge]
            return (ways, *metres_secs(ways))
        # Dijkstra over ways; a way's cost is paid on entering it (the goal way only up to the goal: added below)
        best, back, heap = {start_edge: 0.}, {}, [(0., start_edge, 0)]
        found = None
        while heap:
            c, e, n = heapq.heappop(heap)
            if e == goal_edge and n > 0:
                found = (c, e)
                break
            if c > best.get((e, n > 0), math.inf):
                continue
            for nxt, (via_m, via_v) in self.after.get(e, {}).items():
                key = (nxt, True)
                total = c + cost(via_m, via_v) + (0. if nxt == goal_edge else cost(self.length[nxt], self.speed[nxt]))
                if total < best.get(key, math.inf):
                    best[key] = total
                    back[key] = (e, n > 0)
                    heapq.heappush(heap, (total, nxt, n + 1))
        if found is None:
            raise ValueError(f'No route from {start_edge} to {goal_edge}')
        ways, key = [goal_edge], (goal_edge, True)
        while True:
            prev = back[key]
            ways.append(prev[0])
            if not prev[1]:
                break
            key = prev
        ways.reverse()
        return (ways, *metres_secs(ways))

    def notice(self, ways, start_pos):
        """(metres from the start to the end of the first way of `ways` where the route chooses among ways, the
        most lanes a car on that way has to cross to reach a lane that leads to the route's next way); (inf, 0)
        when the route makes no such choice."""
        metres = -start_pos
        for k, e in enumerate(ways[:-1]):
            metres += self.length[e]
            nxt = ways[k + 1]
            if len(self.after.get(e, {})) > 1:
                lanes = self.lanes_of[e]
                good = [i for i, l in enumerate(lanes) if nxt in self.lane_to.get(l, ())]
                worst = max(min(abs(i - j) for j in good) for i in range(len(lanes))) if good else len(lanes)
                return metres, worst
            metres += self.after[e][nxt][0]
        return math.inf, 0

    def room_ahead(self, edge, pos):
        """From a place, along the only way on, to the end of the first way where a route can choose: (metres,
        the most lanes a car there may have to cross for any of the choices)."""
        metres, seen = -pos, set()
        while edge not in seen:
            seen.add(edge)
            metres += self.length[edge]
            nxt = self.after.get(edge, {})
            if len(nxt) > 1:
                lanes = self.lanes_of[edge]
                worst = 0
                for way in nxt:
                    good = [i for i, l in enumerate(lanes) if way in self.lane_to.get(l, ())]
                    worst = max(worst, max(min(abs(i - j) for j in good) for i in range(len(lanes)))
                                if good else len(lanes))
                return metres, worst
            if not nxt:
                break
            (edge, (via, _)), = nxt.items()
            metres += via
        return math.inf, 0

    def tail(self, edge, rng, count=TAIL_EDGES):
        """`count` ways that follow `edge`, drawn at random (so a route never ends at its goal)."""
        out = []
        for _ in range(count):
            options = sorted(self.after.get(edge, {}))
            if not options:
                break
            edge = rng.choice(options)
            out.append(edge)
        return out


# ---------------------------------------------------------------------------------------------------------- goals

class GoalSequence:
    """One car's goals, drawn from (seed, car, leg) alone: the same in every run of the seed, whatever happens on the
    road. Goal k is drawn from goal k-1 (goal 0 from the car's start place)."""

    def __init__(self, roads, seed, car, start_edge, start_pos, min_m=MIN_GOAL_M, max_m=MAX_GOAL_M, weights=None,
                 notice=(NOTICE_BASE_M, NOTICE_LANE_M)):
        self.roads, self.seed, self.car = roads, seed, car
        self.notice = notice             # (base m, m a lane) or None: no notice rule
        self.min_m, self.max_m = float(min_m), float(max_m)
        self.origin = (start_edge, float(start_pos))
        self.goals = []
        self.rejected_notice = 0
        self.fallbacks = 0               # goals that met no rule in 400 draws (the last reachable draw is used)
        cands = [e for e in roads.goal_edges if roads.length[e] >= MIN_GOAL_EDGE_M]
        w = [roads.length[e] * (1. if weights is None else weights.get(e, 0.)) for e in cands]
        self._cands, self._cum = cands, []
        acc = 0.
        for x in w:
            acc += x
            self._cum.append(acc)

    def _draw(self, k, origin):
        rng = random.Random(f'{SALT}:{self.seed}:{self.car}:{k}')
        import bisect
        last = best = None
        for _ in range(400):
            e = self._cands[bisect.bisect_left(self._cum, rng.random() * self._cum[-1])]
            pos = rng.uniform(EDGE_MARGIN_M, self.roads.length[e] - EDGE_MARGIN_M)
            try:
                ways, metres, _ = self.roads.route(origin[0], origin[1], e, pos)
            except ValueError:
                continue
            last = Goal(e, round(pos, 2), k)
            if not self.min_m <= metres <= self.max_m:
                continue
            if self.notice is not None:
                base, per_lane = self.notice
                room, lanes = self.roads.notice(ways, origin[1])
                # ...and the goal, the origin of the next leg, is not so near a split that no next goal could give
                # notice, whichever way that goal lies
                ahead, ahead_lanes = self.roads.room_ahead(e, pos)
                short = max(base + per_lane * lanes - room, base + per_lane * ahead_lanes - ahead)
                if short > 0.:
                    self.rejected_notice += 1
                    if best is None or short < best[0]:
                        best = (short, last)      # the fallback: the draw in range that falls least short
                    continue
            return last
        if last is None:
            raise ValueError(f'No reachable goal from {origin}')
        self.fallbacks += 1
        return best[1] if best is not None else last                       # a network with nothing in range: the last reachable draw

    def __getitem__(self, k):
        while len(self.goals) <= k:
            j = len(self.goals)
            origin = self.origin if j == 0 else (self.goals[-1].edge, self.goals[-1].pos)
            self.goals.append(self._draw(j, origin))
        return self.goals[k]


# ---------------------------------------------------------------------------------------------------------- legs

def counts(start_t, freeflow_s, end_t, warmup_s=WARMUP_S, factor=COUNT_FACTOR):
    """(counted, reason): a leg counts when it starts after the warm-up and early enough to finish at `factor` times
    its free-flow time before the run ends."""
    if start_t < warmup_s:
        return False, 'warmup'
    if start_t + factor * freeflow_s > end_t:
        return False, 'late_start'
    return True, ''


@dataclass
class Leg:
    car: str
    kind: str
    leg: int
    goal: Goal
    start_t: float
    start_edge: str
    start_pos: float
    route: list
    route_m: float
    freeflow_s: float
    speed_factor: float
    max_speed: float
    start_odo: float
    goal_index: int
    end_t: float = None
    lane_changes: int = 0
    missed_splits: int = 0
    reroutes: int = 0
    route_odo: float = None         # odometer when the car got its current route (leg start or last reroute)
    miss_notice_m: list = field(default_factory=list)   # per missed split: metres driven on the route it missed
    teleports: int = 0
    lost_s: float = 0.
    end_odo: float = None
    left_start: bool = False
    tail: list = field(default_factory=list)
    first_split: tuple = (math.inf, 0)   # RoadMap.notice of the route at the leg's start: (metres, lanes to cross)
    counters: dict = field(default_factory=dict)


@dataclass
class CarBook:
    kind: str
    speed_factor: float
    max_speed: float
    time_s: float = 0.
    distance_m: float = 0.
    lost_s: float = 0.
    lane_changes: int = 0
    teleports: int = 0
    legs_started: int = 0
    legs_arrived: int = 0
    last_lane: str = None
    last_odo: float = None


def read_states(conn, ids=None):
    """States in the form `GoalLegs.tick` reads (the LA sandbox's env.states already has it), straight from TraCI."""
    v = conn.vehicle
    out = {}
    for vid in (v.getIDList() if ids is None else ids):
        out[vid] = dict(lane_id=v.getLaneID(vid), lane_position=v.getLanePosition(vid), speed=v.getSpeed(vid),
                        distance=v.getDistance(vid), allowed_speed=v.getAllowedSpeed(vid))
    return out


class GoalLegs:
    """Goals for `hive` cars and the log of every car. Call `tick(t, states)` after every SUMO step and `close(t)`
    at the end.

    Accessors for a behaviour layer (intent negotiation etc.):
      hive                   the goal cars (hivemind cars)
      goal(car)              its current Goal (edge, pos, leg), or None
      route(car)             the ways of its current leg's route, from the leg's start to the goal
      leg(car)               its current Leg (start time, free-flow time, counters, ...)
      lanes_ahead(car)       SUMO's view of the lanes of its current way: for each lane index, how far it can drive
                             on along its route without a lane change and how many lane changes it needs
      reroute(car, via)      route it on by way `via` and then the fastest way to the same goal (counted)
      count(car, key, n)     add to a counter kept on its current leg (requests_made, requests_received, ...)
      listeners              callables f(event, car, leg) for 'start' and 'end' of every leg
    """

    def __init__(self, conn, roads, hive, seed, out, *, starts, dt=.1, warmup_s=WARMUP_S, min_m=MIN_GOAL_M,
                 max_m=MAX_GOAL_M, sample_s=1., weights=None, sample_cars=None, early=(),
                 lane_router=None, notice=(NOTICE_BASE_M, NOTICE_LANE_M)):
        self.conn, self.roads, self.seed, self.dt = conn, roads, seed, dt
        self.hive = frozenset(hive)
        # cars whose driver takes the way its lane leads to and does not change lane for a route (the sandbox's
        # policy cars): their SUMO route must follow their lane (the environment requires it), so it is set by
        # `lane_router(car, lane_id, plan)` -> ways along the lane's links that keep to `plan` where the lane can;
        # the goal route is the plan, and a car that drives onto a way off its plan has missed a split
        self.early = frozenset(early)
        self.lane_router = lane_router
        self.warmup_s, self.sample_s = float(warmup_s), float(sample_s)
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.sequences = {car: GoalSequence(roads, seed, car, *starts[car], min_m=min_m, max_m=max_m,
                                            weights=weights, notice=notice) for car in sorted(self.hive)}
        self.legs, self.done, self.books = {}, [], {}
        self.listeners = []
        self.sample_cars = None if sample_cars is None else set(sample_cars)
        self._samples = gzip.open(self.out / 'samples.csv.gz', 'wt', newline='', encoding='utf-8')
        self._sw = csv.writer(self._samples)
        self._sw.writerow(('t', 'car', 'edge', 'lane', 'pos', 'speed', 'odometer'))
        self._next_sample = 0.
        self.t, self._last_state = 0., {}
        self.stats = dict(arrivals=0, missed_splits=0, reroute_failures=0, deferred_starts=0)

    # -- accessors ----------------------------------------------------------------------------------------------
    def goal(self, car):
        leg = self.legs.get(car)
        return None if leg is None else leg.goal

    def route(self, car):
        leg = self.legs.get(car)
        return () if leg is None else tuple(leg.route)

    def leg(self, car):
        return self.legs.get(car)

    def lanes_ahead(self, car):
        out = {}
        for lane_id, length, _occ, offset, _cont, _next in self.conn.vehicle.getBestLanes(car):
            out[int(lane_id.rsplit('_', 1)[1])] = dict(lane=lane_id, ahead_m=length, changes=offset)
        return out

    def count(self, car, key, n=1):
        leg = self.legs.get(car)
        if leg is not None:
            leg.counters[key] = leg.counters.get(key, 0) + n

    # -- per car ------------------------------------------------------------------------------------------------
    def _book(self, car):
        b = self.books.get(car)
        if b is None:
            v = self.conn.vehicle
            b = self.books[car] = CarBook('hivemind' if car in self.hive else 'regular', v.getSpeedFactor(car),
                                          v.getMaxSpeed(car))
        return b

    def _set_route(self, car, lane_id, ways, tail):
        if car in self.early and self.lane_router is not None:
            self.conn.vehicle.setRoute(car, self.lane_router(car, lane_id, ways + tail))
        else:
            self.conn.vehicle.setRoute(car, ways + tail)

    def plan_ahead(self, car, edge):
        """The goal route of a car of `early` from `edge` on (its tail included), for its lane router."""
        leg = self.legs.get(car)
        if leg is None or edge not in leg.route:
            return None
        at = leg.route.index(edge)
        return list(leg.route[at:]) + list(leg.tail)

    def _free(self, b, limit):
        return max(min(limit * b.speed_factor, b.max_speed), .1)

    def _start(self, car, t, edge, pos, odo):
        k = 0 if car not in self.legs else self.legs[car].leg + 1
        goal = self.sequences[car][k]
        b = self._book(car)
        try:
            ways, metres, secs = self.roads.route(edge, pos, goal.edge, goal.pos, lambda lim: self._free(b, lim))
        except ValueError:                 # no allowed route from here yet (tried again next step)
            self.stats['start_failures'] = self.stats.get('start_failures', 0) + 1
            return None
        tail = self.roads.tail(goal.edge, random.Random(f'{SALT}:tail:{self.seed}:{car}:{k}'))
        leg = Leg(car, b.kind, k, goal, t, edge, pos, ways, metres, secs, b.speed_factor, b.max_speed, odo,
                  len(ways) - 1)
        leg.tail = tail
        leg.route_odo = odo
        leg.first_split = self.roads.notice(ways, pos)
        self.legs[car] = leg
        self._set_route(car, self._lane_of(car, edge), ways, tail)
        b.legs_started += 1
        for f in self.listeners:
            f('start', car, leg)
        return leg

    def _end(self, leg, t, status):
        leg.end_t = t
        leg.end_odo = self._last_state.get(leg.car, {}).get('distance', leg.start_odo)
        b = self.books[leg.car]
        if status == 'arrived':
            b.legs_arrived += 1
            self.stats['arrivals'] += 1
        self.done.append((leg, status))
        for f in self.listeners:
            f('end', leg.car, leg)

    def _missed(self, leg, car):
        """Count a missed split, with how much road the car had on the route it missed (the notice it had)."""
        odo = self._last_state.get(car, {}).get('distance', leg.route_odo)
        leg.miss_notice_m.append(odo - leg.route_odo)
        leg.route_odo = odo
        leg.missed_splits += 1
        self.stats['missed_splits'] += 1

    def _lane_of(self, car, edge):
        lane = self._last_state.get(car, {}).get('lane_id')
        return lane if lane and lane.rsplit('_', 1)[0] == edge else None

    def _replan(self, car, edge, pos):
        """A car of `early` on a way off its plan: the fastest way from where it is to the same goal."""
        leg, b = self.legs[car], self.books[car]
        ways, _, _ = self.roads.route(edge, pos, leg.goal.edge, leg.goal.pos, lambda lim: self._free(b, lim))
        leg.route, leg.goal_index, leg.left_start = ways, len(ways) - 1, len(ways) == 1
        leg.reroutes += 1
        self._set_route(car, self._lane_of(car, edge), ways, leg.tail)

    def reroute(self, car, via):
        """On by way `via` (a successor of its current way), then the fastest way back to the same goal."""
        leg, st = self.legs[car], self._last_state.get(car)
        b = self.books[car]
        edge = st['lane_id'].rsplit('_', 1)[0]
        ways, _, _ = self.roads.route(via, 0., leg.goal.edge, leg.goal.pos, lambda lim: self._free(b, lim)) \
            if via != leg.goal.edge else ([via], 0., 0.)
        new = [edge] + ways
        leg.route, leg.goal_index = new, len(new) - 1
        self._set_route(car, st['lane_id'], new, leg.tail)
        leg.reroutes += 1

    # -- every step ---------------------------------------------------------------------------------------------
    def tick(self, t, states):
        self.t, self._last_state = t, states
        measured = t > self.warmup_s
        dt = self.dt
        sample = t + 1e-9 >= self._next_sample
        if sample:
            self._next_sample += self.sample_s
        teleported = set(self.conn.simulation.getStartingTeleportIDList())
        v = self.conn.vehicle
        for car, st in states.items():
            b = self._book(car)
            lane = st['lane_id']
            internal = lane.startswith(':')
            lost = dt * max(0., 1. - st['speed'] / self._free(b, st['allowed_speed']))
            changed = (not internal and b.last_lane is not None and not b.last_lane.startswith(':')
                       and lane != b.last_lane and lane.rsplit('_', 1)[0] == b.last_lane.rsplit('_', 1)[0])
            if measured:
                b.time_s += dt
                b.lost_s += lost
                if b.last_odo is not None:
                    b.distance_m += max(0., st['distance'] - b.last_odo)
                b.lane_changes += changed
                b.teleports += car in teleported
            b.last_odo = st['distance']
            if not internal:
                b.last_lane = lane
            if sample and (self.sample_cars is None or car in self.sample_cars):
                edge, _, idx = lane.rpartition('_')
                self._sw.writerow((round(t, 1), car, edge, idx, round(st['lane_position'], 2),
                                   round(st['speed'], 3), round(st['distance'], 2)))
            if car not in self.hive:
                continue
            leg = self.legs.get(car)
            if leg is None or leg.end_t is not None:   # no leg yet, or its next one could not be routed yet
                if internal:
                    self.stats['deferred_starts'] += 1
                    continue
                self._start(car, t, lane.rsplit('_', 1)[0], st['lane_position'], st['distance'])
                continue
            leg.lost_s += lost
            leg.lane_changes += changed
            leg.teleports += car in teleported
            if internal:
                continue
            edge = lane.rsplit('_', 1)[0]
            if edge != leg.route[0]:
                leg.left_start = True
            if edge == leg.goal.edge and st['lane_position'] >= leg.goal.pos \
                    and (leg.left_start or len(leg.route) == 1):
                self._end(leg, t, 'arrived')
                self._start(car, t, edge, st['lane_position'], st['distance'])
                continue
            if car in self.early:
                # its lane took it onto a way off its plan: a missed split, the fastest way back to the same goal
                if edge not in leg.route:
                    try:
                        self._replan(car, edge, st['lane_position'])
                        self._missed(leg, car)
                    except ValueError:
                        self.stats['reroute_failures'] += 1
                continue
            # a missed split: standing at the end of a lane that does not lead to the route's next way
            left = self.roads.length.get(edge, 0.) - st['lane_position']
            if st['speed'] < LATE_MPS and left < LATE_M:
                at = v.getRouteIndex(car)
                route = v.getRoute(car)
                if at + 1 < len(route):
                    leads = self.roads.leads_to(lane)
                    kept = sorted(e for e in leads if e in self.roads.length)
                    if leads and route[at + 1] not in leads and not kept:
                        self.stats['exit_lane'] = self.stats.get('exit_lane', 0) + 1
                    elif kept and route[at + 1] not in leads:
                        via = kept[0]
                        try:
                            self.reroute(car, via)
                            self._missed(leg, car)
                        except ValueError:
                            self.stats['reroute_failures'] += 1

    # -- the end ------------------------------------------------------------------------------------------------
    def close(self, t_end=None, extra=None):
        t_end = self.t if t_end is None else t_end
        for leg in self.legs.values():
            if leg.end_t is None:
                self._end(leg, t_end, 'unfinished')
        self._samples.close()
        rows = []
        for leg, status in self.done:
            counted, why = counts(leg.start_t, leg.freeflow_s, t_end, self.warmup_s)
            travel = leg.end_t - leg.start_t
            rows.append(dict(
                car=leg.car, kind=leg.kind, leg=leg.leg, goal_edge=leg.goal.edge, goal_pos=leg.goal.pos,
                start_t=round(leg.start_t, 2), start_edge=leg.start_edge, start_pos=round(leg.start_pos, 2),
                end_t=round(leg.end_t, 2), status=status, counted=int(counted), excluded_by=why,
                travel_s=round(travel, 2), freeflow_s=round(leg.freeflow_s, 3),
                delay_s=round(travel - leg.freeflow_s, 3), tti=round(travel / max(leg.freeflow_s, 1e-6), 4),
                route_m=round(leg.route_m, 2),
                distance_m=round(leg.end_odo - leg.start_odo, 2),
                speed_factor=round(leg.speed_factor, 4), max_speed=round(leg.max_speed, 3),
                lane_changes=leg.lane_changes, missed_splits=leg.missed_splits, reroutes=leg.reroutes,
                teleports=leg.teleports, lost_s=round(leg.lost_s, 3),
                requests_made=leg.counters.get('requests_made', 0),
                first_split_notice_m=round(leg.first_split[0], 1) if math.isfinite(leg.first_split[0]) else '',
                first_split_lanes=leg.first_split[1],
                min_miss_notice_m=round(min(leg.miss_notice_m), 1) if leg.miss_notice_m else '',
                requests_received=leg.counters.get('requests_received', 0), route=' '.join(leg.route)))
        rows.sort(key=lambda r: (r['car'], r['leg']))
        with open(self.out / 'legs.csv', 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, LEG_FIELDS)
            w.writeheader()
            w.writerows(rows)
        with open(self.out / 'cars.csv', 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, CAR_FIELDS)
            w.writeheader()
            for car in sorted(self.books):
                b = self.books[car]
                w.writerow(dict(car=car, kind=b.kind, speed_factor=round(b.speed_factor, 4),
                                max_speed=round(b.max_speed, 3), time_s=round(b.time_s, 2),
                                distance_m=round(b.distance_m, 2), lost_s=round(b.lost_s, 3),
                                freeflow_s=round(b.time_s - b.lost_s, 3),
                                delay_s_per_km=round(1000. * b.lost_s / b.distance_m, 3) if b.distance_m > 0 else '',
                                lane_changes=b.lane_changes, teleports=b.teleports, legs_started=b.legs_started,
                                legs_arrived=b.legs_arrived))
        (self.out / 'goals.json').write_text(json.dumps(
            {car: [[g.edge, g.pos] for g in s.goals] for car, s in self.sequences.items()}) + '\n', encoding='utf-8')
        summary = dict(schema=SCHEMA, seed=self.seed, t_end=round(t_end, 2), warmup_s=self.warmup_s,
                       hive=len(self.hive), cars=len(self.books), legs=len(rows),
                       counted=sum(r['counted'] for r in rows),
                       arrived_counted=sum(r['counted'] and r['status'] == 'arrived' for r in rows),
                       unfinished_counted=sum(r['counted'] and r['status'] == 'unfinished' for r in rows),
                       goals_rejected_for_notice=sum(q.rejected_notice for q in self.sequences.values()),
                       goal_fallbacks=sum(q.fallbacks for q in self.sequences.values()),
                       **self.stats, **(extra or {}))
        (self.out / 'run.json').write_text(json.dumps(summary, indent=1, default=str) + '\n', encoding='utf-8')
        return summary

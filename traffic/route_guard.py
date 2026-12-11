"""Route-following for the LA sandbox's policy cars: the lanes that lead to a car's goal, and a lane-command layer
that gets the car into them in time (December 11, 2026).

The user, on the learned driver in the LA sandbox: "doesn't the policy have no clue where it actually is and how to
get to the target point? since its just following the lane and it needs the target point to tell it how to get
there?" and "i think we should use the input proper version".

The sandbox's policy cars have no destination: at a split a car goes where its lane leads, and changes lane only for
speed or gaps (traffic/la_sandbox.py, "Routes"). The driver the learned policy imitates (the corridor scene's rule
driver) works the same way, so imitation alone cannot teach route-following. This module adds the missing piece:

- **`RouteLanes`**: for a car's lane and its ways ahead, the lanes that lead on along the route (`viable`), and
  what the car needs (`need`): how many lane changes, which way, and how many metres it has before the last way on
  which it can still make them. Dead-end lanes (exit-only lanes, the ramp stubs that feed them: the lanes outside
  `SandboxGraph.going_on`) are never a target. This is the "allowed lanes" a goal-conditioned policy is given as an
  input, and what the intent-negotiation planner's step 2 asks for.
- **`RouteGuard`**: a layer on any driver's lane command (the action's second value, -1 / 0 / +1). It changes the
  command only when the route needs it: toward the route's lanes once the car is within `start_m(changes)` of its
  deadline, and it cancels a change that would leave the route's lanes within `VETO_M` of a split. The environment
  still checks every change for gaps (1.5 s) and may refuse it, as it does for the driver's own. With the rule driver
  it is the route-aware teacher for retraining the learned policy with route inputs; with the learned policy it is
  the fallback and the baseline.
- **`GoalRoutes`**: fixed routes for the policy cars (the sandbox otherwise re-plans a car's route along its lane),
  and the count of splits passed and missed. A split is a way whose lanes lead on to more than one circulating way.
  A car "misses" a split when it is still outside the route's lanes with less than `miss_m(speed)` of its deadline
  left: it is then sent the way its lane leads, as before, and given a new route from there.

Nothing here changes the environment or the driver; `traffic/la_sandbox.Sandbox` calls these when asked to
(`goals=True`, `route_guard=True`).
"""
from __future__ import annotations

import collections
import math

LOOK_M = 3000.        # how far ahead along the route the lanes are worked out
START_BASE_M = 1500.  # a route lane change is commanded this far before the deadline, plus...
START_PER_M = 500.    # ...this much per lane change still needed
REVEAL_BASE_M = 600.  # the route is shown past a split the car must change lane for from this far before the
REVEAL_PER_M = 400.   # deadline, plus this much per lane change (1,000 m for one change)
VETO_M = 2500.        # within this of a split, a change that leaves the route's lanes is cancelled
DROP_M_S2 = -1.0      # blocked from a route change by the cars beside it, the car eases off at this rate...
DROP_LATE_M_S2 = -2.0 # ...and at this rate within LATE_M of the deadline
LATE_M = 250.
DROP_UNDER_M_S = 4.   # ...down to this much under the speed of the lane beside it (LATE_UNDER_M_S when late),
LATE_UNDER_M_S = 8.
DROP_FLOOR_M_S = 8.   # and never under this speed
BESIDE_M = 10.        # a car behind in the lane beside it and this near is "right beside it"
PULL_M_S2 = 0.8       # with only a slower car behind in the way, it asks for at least this to pull ahead
MISS_MIN_M = 40.      # a split is missed when the car is still outside its lanes this near the deadline...
MISS_S = 2.           # ...or within this many seconds of it at its speed
GOAL_WAYS = 16        # a goal route is drawn this many ways long
FIRST_WAYS = 3        # a new goal route keeps the car's next ways along its lane, then goes where it is drawn


def start_m(changes):
    return START_BASE_M + START_PER_M * changes


def reveal_m(changes):
    return REVEAL_BASE_M + REVEAL_PER_M * changes


def miss_m(speed):
    return max(MISS_MIN_M, MISS_S * speed)


class RouteLanes:
    """The route's lanes on a SandboxGraph (`graph.links`: lane to the lanes it leads to; `graph.edges`: way to its
    lanes; lane 'index' counts from the right). `keep`: the circulating ways."""

    def __init__(self, graph, keep):
        self.graph = graph
        self.on = graph.going_on(keep)
        self._cache = collections.OrderedDict()

    def length(self, way):
        return self.graph.lanes[self.graph.edges[way][0]]['length']

    def horizon(self, ways, ahead_m):
        """The ways of `ways` (the car's own first) up to LOOK_M past `ahead_m` of the first way."""
        out, run = [], -ahead_m
        for way in ways:
            out.append(way)
            run += self.length(way)
            if run > LOOK_M and len(out) >= 2:
                break
        return tuple(out)

    def viable(self, ways):
        """For each way of `ways`: its lanes from which the car can drive on along the rest of `ways` without a lane
        change (dead-end lanes left out). The last way: every lane of it that goes on around the model."""
        found = self._cache.get(ways)
        if found is not None:
            return found
        g = self.graph
        sets = [frozenset()] * len(ways)
        sets[-1] = frozenset(l for l in g.edges[ways[-1]] if l in self.on)
        for i in range(len(ways) - 2, -1, -1):
            nxt = sets[i + 1]
            sets[i] = frozenset(l for l in g.edges[ways[i]] if l in self.on and any(m in nxt for m in g.links[l]))
        if len(self._cache) > 20000:
            self._cache.popitem(last=False)
        self._cache[ways] = sets
        return sets

    def need(self, lane, position, ahead):
        """What a car in `lane` (a normal lane, `position` m along it) needs to keep to `ahead` (its ways, its own
        first): dict(changes, delta (+1 left, -1 right, 0), distance_m (to the end of the last way on which it can
        still change), way (its index in `ahead`), targets (the route's lanes there)). distance_m is to the end of
        the horizon when no change is needed. None when the route cannot be driven from any lane."""
        g = self.graph
        ways = self.horizon(ahead, position)
        sets = self.viable(ways)
        current, distance = lane, g.lanes[lane]['length'] - position
        for i, way in enumerate(ways):
            if current not in sets[i]:
                targets = sets[i]
                if not targets:
                    return None
                index = g.lanes[current]['index']
                best = min(targets, key=lambda t: (abs(g.lanes[t]['index'] - index), g.lanes[t]['index']))
                offset = g.lanes[best]['index'] - index
                return dict(changes=abs(offset), delta=(offset > 0) - (offset < 0), distance_m=distance, way=i,
                            targets=targets)
            if i + 1 == len(ways):
                break
            current = next(m for m in g.links[current] if m in sets[i + 1])
            distance += g.lanes[current]['length']
        return dict(changes=0, delta=0, distance_m=distance, way=len(ways) - 1, targets=sets[-1])

    def is_split(self, way, keep):
        """True when the way's lanes lead on to more than one circulating way."""
        g = self.graph
        leads = {g.lanes[m]['edge'] for l in g.edges[way] for m in g.links.get(l, ()) if g.lanes[m]['edge'] in keep}
        return len(leads) > 1


def _ahead(env, agent, state):
    """The car's ways ahead, its own first, or None (on a junction lane, or its route index is behind)."""
    lane = env.graph.lanes[state['lane_id']]
    if lane['internal']:
        return None
    whole = getattr(env.conn.vehicle, 'whole_route', None)       # the route itself, not the part shown (GoalRoutes)
    route = state['route'] if whole is None else whole(agent)
    at = env.conn.vehicle.getRouteIndex(agent)
    ahead = list(route[at:])
    if not ahead or ahead[0] != lane['edge']:
        return None
    return ahead


class RouteGuard:
    """The lane-command layer. `lane(env, agent, requested)` returns the command to send."""

    def __init__(self, route_lanes, plan=None):
        # plan(env, agent, state) -> the car's ways ahead toward its goal, its own way first, or None. Without it:
        # SUMO's route for the car. A scene that sets SUMO's route along the car's lane (traffic/goal_legs.py)
        # gives the goal's ways here.
        self.lanes, self.plan = route_lanes, plan or _ahead
        self.stats = dict(decisions=0, commanded=0, overridden=0, vetoed=0, needed=0, eased=0, held=0, pulled=0)
        self._need = None
        self.diagnose = False            # count the environment's reasons for refusing a route change (slow)
        self.refusals = collections.Counter()

    def apply(self, env, agent, lane, request, ceiling):
        """(lane command, acceleration request, note for the record). The lane command as `lane` gives it. When the
        route needs a change that the cars beside it block (the environment's mask), the request is changed to find
        a gap: ease off to let the lane beside it draw ahead (a car beside or ahead in the way), hold its speed while
        a faster car right beside it passes, or ask for a little more to match or pull ahead of the car behind. The environment's own
        limits on the request (its ceiling behind the car in front, its rate limit) still apply after this."""
        from traffic.highway_flow_rl_v04_rewards import maneuver_gap_evidence
        self._need = None
        command = self.lane(env, agent, lane)
        need = self._need
        if need is None or not need['changes'] or command != need['delta'] or \
                need['distance_m'] >= start_m(need['changes']):
            return command, request, None
        note = dict(changes=need['changes'], delta=need['delta'], distance_m=round(need['distance_m'], 1))
        state = env.states[agent]
        context = env._context(agent)
        if env._mask(agent, context)[command + 1]:
            return command, request, note
        beside = context['neighbors']['left' if command > 0 else 'right']
        checks = maneuver_gap_evidence(state['speed'], beside).get('checks', {})
        front_bad = not checks.get('front', {}).get('permitted', True)
        rear_bad = not checks.get('rear', {}).get('permitted', True)
        if not front_bad and not rear_bad:
            return command, request, note            # refused for something else (cool-down, runway)
        late = need['distance_m'] < LATE_M * need['changes']
        if front_bad:                # a car beside or ahead in the way: let that lane draw ahead
            flow = state['speed'] + beside['front']['relative_speed_m_s']
            floor = max(DROP_FLOOR_M_S, flow - (LATE_UNDER_M_S if late else DROP_UNDER_M_S))
            if state['speed'] > floor:
                request = min(request, DROP_LATE_M_S2 if late else DROP_M_S2)
                self.stats['eased'] += 1
                note['speed'] = 'ease'
        elif beside['rear']['bumper_gap_m'] < BESIDE_M and beside['rear']['relative_speed_m_s'] > .5:
            request = min(request, 0.)               # a faster car right beside it: it is let past
            self.stats['held'] += 1
            note['speed'] = 'hold'
        else:                        # only the car behind in that lane is in the way: match it, or pull ahead
            request = min(max(request, PULL_M_S2), ceiling)
            self.stats['pulled'] += 1
            note['speed'] = 'pull'
        return command, request, note

    def lane(self, env, agent, requested):
        requested = int(requested)
        self.stats['decisions'] += 1
        state = env.states.get(agent)
        if state is None or agent in env.maneuvers:
            return requested
        ahead = None if env.graph.lanes[state['lane_id']]['internal'] else self.plan(env, agent, state)
        if not ahead or ahead[0] != env.graph.lanes[state['lane_id']]['edge']:
            return requested
        need = self._need = self.lanes.need(state['lane_id'], state['lane_position'], ahead)
        if need is None:
            return requested
        if need['changes'] and need['distance_m'] < start_m(need['changes']):
            self.stats['needed'] += 1
            if requested != need['delta']:
                self.stats['commanded'] += 1
                self.stats['overridden'] += int(requested != 0)
            if self.diagnose:
                causes = env._lane_rejection_causes(agent, env._context(agent), need['delta'])
                self.refusals.update(causes or ['accepted'])
            return need['delta']
        if requested:
            target, known = env.graph.adjacent(state['lane_id'], requested)
            if known and target is not None and not env.graph.lanes[target]['internal']:
                there = self.lanes.need(target, min(state['lane_position'], env.graph.lanes[target]['length']),
                                        ahead)
                if (there is None or there['changes'] > need['changes']) and min(
                        need['distance_m'], (there or need)['distance_m']) < VETO_M:
                    self.stats['vetoed'] += 1
                    return 0
        return requested


def route_of(route_lanes, plan=None):
    """`route_of(env, agent)`: (lane changes to the nearest of the route's lanes, left positive; metres until the car
    must be in one), or None (on a junction lane, or no route). `plan` as RouteGuard's."""
    plan = plan or _ahead

    def read(env, agent):
        state = env.states.get(agent)
        ahead = None if state is None or env.graph.lanes[state['lane_id']]['internal'] else plan(env, agent, state)
        if not ahead or ahead[0] != env.graph.lanes[state['lane_id']]['edge']:
            return None
        need = route_lanes.need(state['lane_id'], state['lane_position'], ahead)
        if need is None:
            return None
        return need['delta'] * need['changes'], need['distance_m']
    return read


class RouteTeacher:
    """A driver with the route layer on its commands, with the driver's own call: decide(env, agent, ceiling) ->
    (acceleration request m/s^2, lane -1/0/+1, record). Everything else is the driver's."""

    def __init__(self, driver, guard):
        self.__dict__.update(driver=driver, guard=guard)

    def __getattr__(self, name):
        return getattr(self.__dict__['driver'], name)

    def __setattr__(self, name, value):
        setattr(self.__dict__['driver'], name, value)

    def decide(self, env, agent, ceiling):
        request, lane, record = self.driver.decide(env, agent, ceiling)
        lane, request, note = self.guard.apply(env, agent, lane, request, ceiling)
        if note is not None and isinstance(record, dict):
            record['route'] = note
        return request, lane, record


class GoalRoutes:
    """Fixed routes for the policy cars, and the splits they pass and miss. `draw(ways, n)` lengthens a route to
    `n` ways (the sandbox's `next_ways`); `along(lane)` is the sandbox's route along a lane (`SandboxGraph.lane_route`)."""

    def __init__(self, route_lanes, keep, draw, along, min_ahead=4, view=False):
        self.lanes, self.keep, self.draw, self.along = route_lanes, set(keep), draw, along
        self.view = bool(view)
        self.min_ahead = min_ahead
        self.entry_edges = set(getattr(route_lanes.graph, 'entry_edges', ()))
        self.assigned, self.last_way, self.missed_way, self.needed = set(), {}, {}, {}
        self._split = {}
        self.stats = dict(splits=0, followed=0, missed=0, changed_and_followed=0, goals=0, unroutable=0)
        self.misses = []

    def split(self, way):
        found = self._split.get(way)
        if found is None:
            found = self._split[way] = self.lanes.is_split(way, self.keep)
        return found

    def _goal(self, start):
        """A route that starts with `start` and that some lane of its first way can drive."""
        for _ in range(8):
            ways = self.draw(list(start), max(GOAL_WAYS, len(start) + 2))
            for _ in range(8):       # a route may not end on a way with a lane that gives way (SandboxGraph)
                if ways[-1] not in self.entry_edges:
                    break
                ways = self.draw(ways, len(ways) + 1)
            if ways[-1] in self.entry_edges:
                continue
            if all(self.lanes.viable(tuple(ways))):      # some lane can drive every way of it
                return ways
        self.stats['unroutable'] += 1
        return None

    def tick(self, env, agent, state, now):
        """Every 0.5 s for each policy car. Returns a new route to set, or None."""
        lane_id = state['lane_id']
        lane = env.graph.lanes[lane_id]
        if lane['internal']:
            return None
        way = lane['edge']
        before = self.last_way.get(agent)
        if before is not None and before != way:
            if self.missed_way.get(agent) == before:
                del self.missed_way[agent]                 # counted when it was missed
            else:
                changed = self.needed.get(agent) == before
                if changed:                                # it had to change lane by the end of that way, and did
                    del self.needed[agent]
                    self.stats['changed_and_followed'] += 1
                if changed or self.split(before):
                    self.stats['splits'] += 1
                    self.stats['followed'] += 1
        self.last_way[agent] = way
        if agent in env.maneuvers:
            return None
        ahead = _ahead(env, agent, state)
        if ahead is None:
            return None
        if agent not in self.assigned:
            self.assigned.add(agent)
            ways, _ = self.along(lane_id, ahead)
            new = self._goal(ways[:FIRST_WAYS])
            if new is not None:
                self.stats['goals'] += 1
                return new
            return None
        need = self.lanes.need(lane_id, state['lane_position'], ahead)
        if need is not None and need['changes'] and need['distance_m'] < start_m(need['changes']):
            self.needed[agent] = ahead[need['way']]        # the split it had to change lane for
        if need is not None and need['changes'] and need['way'] == 0 and \
                need['distance_m'] < miss_m(state['speed']):
            if self.missed_way.get(agent) == way:          # still on the way it missed (in a lane that ends)
                ways, _ = self.along(lane_id, ahead[:1])
                return ways
            self.stats['missed'] += 1
            self.stats['splits'] += 1
            self.missed_way[agent] = way
            self.misses.append(dict(time=round(now, 1), car=agent, way=way, lane=lane_id,
                                    changes=need['changes'], wanted=ahead[1] if len(ahead) > 1 else None))
            ways, _ = self.along(lane_id, ahead[:1])
            return self._goal(ways[:FIRST_WAYS]) or ways
        if len(ahead) <= self.min_ahead:
            new = self._goal(ahead)
            if new is not None:
                self.stats['goals'] += 1
            return new
        return None

    def show(self, env, agent, state):
        """With `view`: show the environment and the driver the car's route only as far as its next decision. They
        call a lane "reachable" when it leads to the last way of the route they are shown, and the driver changes
        lane when its own is not and one beside it is (its "mandatory" change, as on an ending ramp lane). So:
        within `reveal_m` of a split the car must change lane for, the route is shown through the way after the split
        (the car's lane is then not reachable, the route's lanes are); before that, and when no change is needed, it
        is shown up to the split or to LOOK_M (every lane that gets there is reachable)."""
        if not self.view:
            return
        vehicle = env.conn.vehicle
        ahead = _ahead(env, agent, state)
        if ahead is None:
            return
        need = self.lanes.need(state['lane_id'], state['lane_position'], ahead)
        if need is None:
            vehicle.show_route(agent, None)
            return
        if need['changes']:
            count = need['way'] + (2 if need['distance_m'] < reveal_m(need['changes']) else 1)
        else:
            count = len(self.lanes.horizon(ahead, state['lane_position']))
        while count < len(ahead) and ahead[count - 1] in self.entry_edges:
            count += 1
        vehicle.show_route(agent, vehicle.getRouteIndex(agent) + count)

    def rate(self):
        """(missed / splits passed, missed / splits that needed a lane change)"""
        s = self.stats
        needed = s['missed'] + s['changed_and_followed']
        return (s['missed'] / s['splits'] if s['splits'] else None, s['missed'] / needed if needed else None)


def goal_plan(env, agent, state):
    """The plan of a goal car in the travel-time scene (traffic/goal_legs.py sets `env.goal_plan` to
    GoalLegs.plan_ahead): its ways to its goal from the way it is on."""
    read = getattr(env, 'goal_plan', None)
    return None if read is None else read(agent, env.graph.lanes[state['lane_id']]['edge'])


def install(box):
    """Driver hook for experiments/goal_legs_run.py (`--driver policy --driver-hook traffic.route_guard:install`):
    the scene's driver with the route layer, reading each car's goal plan."""
    lanes = RouteLanes(box.env.graph, set(box.manifest['circulating_edges']))
    box.route_guard = RouteGuard(lanes, plan=goal_plan)
    box.driver = RouteTeacher(box.driver, box.route_guard)
    return box.driver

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

INF = 10 ** 6
CHANGE_ROOM_M = 400. # a way after the car's own has room for one lane change per this many metres;
TIGHT = 100          # a change beyond that room counts as this many (taken only when nothing else drives the route)
LOOK_M = 3000.        # how far ahead along the route the lanes are worked out
START_BASE_M = 1500.  # a route lane change is commanded this far before the deadline, plus...
START_PER_M = 500.    # ...this much per lane change still needed
VETO_M = 2500.        # within this of a split, a change that leaves the route's lanes is cancelled
DROP_M_S2 = -1.0      # blocked from a route change by the cars beside it, the car eases off at this rate...
DROP_LATE_M_S2 = -2.0 # ...and at this rate within LATE_M of the deadline
LATE_M = 250.
DROP_UNDER_M_S = 4.   # ...down to this much under the speed of the lane beside it (LATE_UNDER_M_S when late),
LATE_UNDER_M_S = 8.
DROP_FLOOR_M_S = 8.   # and never under this speed
LEVEL_M = 6.          # a policy car in the lane beside it and this near is level with it (see RouteGuard.apply)
BESIDE_M = 10.        # a car behind in the lane beside it and this near is "right beside it"
PULL_M_S2 = 0.8       # with only a slower car behind in the way, it asks for at least this to pull ahead
CLAIM_S = 1.5         # two cars may not ask for the same lane at one step within this much travel of each other
CLAIM_MIN_M = 30.
MISS_MIN_M = 40.      # a split is missed when the car is still outside its lanes this near the deadline...
MISS_S = 2.           # ...or within this many seconds of it at its speed
GOAL_WAYS = 16        # a goal route is drawn this many ways long
FIRST_WAYS = 3        # a new goal route keeps the car's next ways along its lane, then goes where it is drawn


def start_m(changes):
    return START_BASE_M + START_PER_M * changes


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

    def costs(self, ways):
        """(C, E, strict) for `ways`: C[i][lane] is the fewest lane changes from `lane` at the start of way i to the
        end of `ways` (changes on way i included, as many as its length has room for at CHANGE_ROOM_M each);
        E[i][lane] the same from the lane at the end of way i. INF: cannot. A car is never sent into a dead-end lane
        (strict); if no lane of the first way can drive `ways` that way, every lane counts (strict False). A change
        on a way too short for it counts TIGHT, so it is planned only where nothing else drives the route."""
        found = self._cache.get(ways)
        if found is not None:
            return found
        for strict in (True, False):
            C, E = self._costs(ways, (lambda lane: lane in self.on) if strict else (lambda lane: True))
            if min(C[0].values()) < INF:
                break
        if len(self._cache) > 20000:
            self._cache.popitem(last=False)
        found = self._cache[ways] = (C, E, strict)
        return found

    def _costs(self, ways, usable):
        g = self.graph
        index = lambda lane: g.lanes[lane]['index']
        C, E = [None] * len(ways), [None] * len(ways)
        for i in range(len(ways) - 1, -1, -1):
            lanes = g.edges[ways[i]]
            if i + 1 == len(ways):
                leave = {l: 0 if usable(l) else INF for l in lanes}
            else:
                nxt = C[i + 1]
                leave = {l: min((nxt[m] for m in g.links[l] if m in nxt), default=INF) if usable(l) else INF
                         for l in lanes}
            room = int(self.length(ways[i]) // CHANGE_ROOM_M)
            E[i] = leave
            C[i] = {l: min(min(self._moves(abs(index(l) - index(o)), room) + leave[o] for o in lanes), INF)
                    if usable(l) else INF for l in lanes}
        return C, E

    @staticmethod
    def _moves(changes, room):
        return changes + TIGHT * max(0, changes - room)

    def drivable(self, ways):
        """True when some lane of the first way can drive `ways` without entering a dead-end lane."""
        return self.costs(tuple(ways))[2]

    def total(self, lane, position, ahead):
        """The fewest lane changes a car in `lane` needs to drive `ahead` (INF: it cannot)."""
        g = self.graph
        _, E, _ = self.costs(self.horizon(ahead, position))
        index = g.lanes[lane]['index']
        return min(min(abs(index - g.lanes[o]['index']) + cost for o, cost in E[0].items()), INF)

    def need(self, lane, position, ahead):
        """What a car in `lane` (a normal lane, `position` m along it) needs to keep to `ahead` (its ways, its own
        first), None when no lane drives it. dict:
        total     the fewest lane changes over the whole of `ahead` that is looked at (LOOK_M); cost: the same with
                  TIGHT for each change on a way too short for it;
        changes   how many of them come first, and `distance_m` the metres to the end of the way by which they must
                  be made (the car's own way, or a later one that its lane leads to and that has room for them);
        side      their side (+1 left, -1 right, 0 none);
        delta     the change to ask for now: `side` when the lane beside the car on that side lowers `total`
                  (0 when that lane is not there yet);
        way       the index in `ahead` of the way of that deadline; targets: the lane to be in there.
        With no change needed: changes 0 and distance_m to the end of what is looked at."""
        g = self.graph
        index = lambda l: g.lanes[l]['index']
        ways = self.horizon(ahead, position)
        C, E, _ = self.costs(ways)
        total = self.total(lane, position, ahead)
        if total >= INF:
            return None
        current, distance = lane, g.lanes[lane]['length'] - position
        for i, way in enumerate(ways):
            lanes = g.edges[way]
            stay = E[i].get(current, INF)
            if i == 0:           # on the car's own way any change is tried, whatever room is left
                here, best = min(((abs(index(current) - index(o)) + E[i][o], abs(index(current) - index(o)), o)
                                  for o in lanes))[::2]
            else:
                room = int(self.length(way) // CHANGE_ROOM_M)
                here, best = min(((self._moves(abs(index(current) - index(o)), room) + E[i][o],
                                   abs(index(current) - index(o)), o) for o in lanes))[::2]
            if here < stay:
                offset = index(best) - index(current)
                side = (offset > 0) - (offset < 0)
                beside, known = g.adjacent(lane, side)
                now = side if (known and beside is not None and not g.lanes[beside]['internal']
                               and self.total(beside, min(position, g.lanes[beside]['length']), ahead) < total) else 0
                return dict(total=total % TIGHT, cost=total, changes=abs(offset), side=side, delta=now, distance_m=distance, way=i,
                            targets=frozenset([best]))
            if i + 1 == len(ways):
                break
            current = min((m for m in g.links[current] if m in C[i + 1]), key=lambda m: (C[i + 1][m], index(m)))
            distance += g.lanes[current]['length']
        return dict(total=0, cost=0, changes=0, side=0, delta=0, distance_m=distance, way=len(ways) - 1,
                    targets=frozenset([current]))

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
    route = state['route']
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
        self.stats = dict(decisions=0, commanded=0, overridden=0, vetoed=0, needed=0, eased=0, held=0, pulled=0, claimed=0, rerouted=0)
        import random
        self._rng = random.Random('route-guard:follow-plan')
        self._claims_at, self._claims = None, {}
        self._need = None
        self.why = {}                    # per car, what the layer last made of its route (for a trace)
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
        if need is None or not need['changes'] or not need['delta'] or command != need['delta'] or \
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
        level = [n for n in (beside['front'], beside['rear'])
                 if n and n['bumper_gap_m'] < LEVEL_M and n.get('id') in env.agents]
        if level and str(agent) > str(level[0]['id']):
            # a policy car right beside it: if both eased off they would stay level (two cars that each needed the
            # other's lane did, for 4 s and more; integration run, December 11, 2026). By name, one eases and the
            # other asks for a little more.
            request = min(max(request, PULL_M_S2), ceiling)
            self.stats['pulled'] += 1
            note['speed'] = 'pull'
        elif front_bad:              # a car beside or ahead in the way: let that lane draw ahead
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

    def _follow_plan(self, env, agent, state, ahead):
        """Where the car's lane leads both to the plan's next way and to another, and SUMO's route for the car takes
        the other, the route is set along the lane by the plan. The sandbox keeps a route its lane can follow
        (la_sandbox loop_tick), so a route laid along an exit-only lane stayed after the car had moved to the shared
        lane beside it: the car then left by the exit against its plan, braked by SUMO at its full 4.5 m/s^2 for the
        exit's lower limit (integration branch, 50% policy cars, December 11, 2026)."""
        graph = env.graph
        if len(ahead) < 2 or not hasattr(graph, 'lane_route') or not hasattr(env, '_keep'):
            return
        lane = state['lane_id']
        if graph.lanes[lane]['length'] - state['lane_position'] > REROUTE_M:
            return
        route = state['route']
        at = env.conn.vehicle.getRouteIndex(agent)
        following = route[at + 1] if 0 <= at < len(route) - 1 else None
        if following == ahead[1] or not any(graph.lanes[l]['edge'] == ahead[1] for l in graph.links[lane]):
            return
        ways, _ = graph.lane_route(lane, self._rng, env._keep, planned=list(ahead))
        if len(ways) >= 2 and ways[1] == ahead[1]:
            env.conn.vehicle.setRoute(agent, ways)
            self.stats['rerouted'] += 1

    def _claim(self, env, agent, state, delta):
        """True when no car has asked, at this step, for the same lane within CLAIM_S of travel (CLAIM_MIN_M at
        least) of this car's place. The environment checks the cars in the lane a change goes to, not a car two lanes
        over that starts a change into that lane at the same step: two policy cars did so, from both sides, 2 s into
        a run (December 11, 2026), and touched."""
        if self._claims_at != env.time:
            self._claims_at, self._claims = env.time, {}
        lane = env.graph.lanes[state['lane_id']]
        key = (lane['edge'], lane['index'] + delta)
        reach = max(CLAIM_MIN_M, CLAIM_S * state['speed'])
        places = self._claims.setdefault(key, [])
        if any(who != agent and abs(state['lane_position'] - other) < max(reach, far)
               for other, far, who in places):
            return False
        places.append((state['lane_position'], reach, agent))
        return True

    def lane(self, env, agent, requested):
        requested = int(requested)
        self.stats['decisions'] += 1
        state = env.states.get(agent)
        if state is None or agent in env.maneuvers:
            self.why[agent] = 'changing lane'
            return requested
        if env.graph.lanes[state['lane_id']]['internal']:
            self.why[agent] = 'on a junction lane'
            return requested
        ahead = self.plan(env, agent, state)
        if not ahead or ahead[0] != env.graph.lanes[state['lane_id']]['edge']:
            self.why[agent] = 'no plan from this way'
            return requested
        if FOLLOW_PLAN:
            self._follow_plan(env, agent, state, ahead)
        need = self._need = self.lanes.need(state['lane_id'], state['lane_position'], ahead)
        if need is None:
            self.why[agent] = 'no lane drives the plan'
            return requested
        self.why[agent] = (need['changes'], need['side'], round(need['distance_m']), need['way'], need['total'])
        if need['changes'] and need['delta'] and need['distance_m'] < start_m(need['changes']):
            self.stats['needed'] += 1
            if not self._claim(env, agent, state, need['delta']):
                self.stats['claimed'] += 1           # another car asked for that lane there at this step
                self._need = None
                return 0
            if requested != need['delta']:
                self.stats['commanded'] += 1
                self.stats['overridden'] += int(requested != 0)
            if self.diagnose:
                causes = env._lane_rejection_causes(agent, env._context(agent), need['delta'])
                self.refusals.update(causes or ['accepted'])
            return need['delta']
        if requested and need['distance_m'] < VETO_M:
            target, known = env.graph.adjacent(state['lane_id'], requested)
            if known and target is not None and not env.graph.lanes[target]['internal']:
                there = self.lanes.total(target, min(state['lane_position'], env.graph.lanes[target]['length']),
                                         ahead)
                if there > need['cost']:             # it would leave the car with more lane changes to make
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
        return need['side'] * need['changes'], need['distance_m']
    return read


class RouteTeacher:
    """A driver with the route layer on its commands, with the driver's own call: decide(env, agent, ceiling) ->
    (acceleration request m/s^2, lane -1/0/+1, record). Everything else is the driver's."""

    def __init__(self, driver, guard, approach=None):
        self.__dict__.update(driver=driver, guard=guard, approach=approach)

    def __getattr__(self, name):
        return getattr(self.__dict__['driver'], name)

    def __setattr__(self, name, value):
        setattr(self.__dict__['driver'], name, value)

    def decide(self, env, agent, ceiling):
        request, lane, record = self.driver.decide(env, agent, ceiling)
        lane, request, note = self.guard.apply(env, agent, lane, request, ceiling)
        if note is not None and isinstance(record, dict):
            record['route'] = note
        approach = self.__dict__.get('approach')
        if approach is not None:
            request, slowed = approach.apply(env, agent, request, self.driver)
            if slowed is not None and isinstance(record, dict):
                record['approach'] = slowed
        return request, lane, record


class GoalRoutes:
    """Fixed routes for the policy cars, and the splits they pass and miss. `draw(ways, n)` lengthens a route to
    `n` ways (the sandbox's `next_ways`); `along(lane)` is the sandbox's route along a lane (`SandboxGraph.lane_route`)."""

    def __init__(self, route_lanes, keep, draw, along, min_ahead=4):
        self.lanes, self.keep, self.draw, self.along = route_lanes, set(keep), draw, along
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
            if self.lanes.drivable(ways):                # some lane can drive every way of it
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


REROUTE_M = 300.         # within this of its way's end, SUMO's route for the car is checked against its plan
FOLLOW_PLAN = False      # SUMO's route set back to the plan on a shared lane (RouteGuard._follow_plan); off: not settled
SMOOTH_APPROACH = False  # off: not settled (documentation/fuel-matched-v01.md). Slowing in good time for a lower speed limit ahead (traffic/smooth_approach.py)
OPENING_GAP = True    # the softer following bound behind a faster car that moved in close ahead (traffic/opening_gap.py)


def install(box):
    """Driver hook for experiments/goal_legs_run.py (`--driver policy --driver-hook traffic.route_guard:install`):
    the scene's driver with the route layer, reading each car's goal plan."""
    lanes = RouteLanes(box.env.graph, set(box.manifest['circulating_edges']))
    box.route_guard = RouteGuard(lanes, plan=goal_plan)
    approach = None
    if SMOOTH_APPROACH and hasattr(box.env.graph, 'speed_limits'):
        from traffic import smooth_approach
        approach = box.smooth_approach = smooth_approach.SmoothApproach(box.route_guard.plan)
    box.driver = RouteTeacher(box.driver, box.route_guard, approach)
    if OPENING_GAP and hasattr(box.env, '_drive_limited'):
        # Hudson, December 11, 2026: on, strict version (documentation/hard-braking-v01.md)
        from traffic import opening_gap
        opening_gap.install(box)
    return box.driver

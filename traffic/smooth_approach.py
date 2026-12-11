"""Slowing in good time for a lower speed limit ahead (LA sandbox, policy cars).

Measured (documentation/hard-braking-v01.md): a policy car at 26 m/s on a 29.1 m/s way that leaves by a junction
lane (24.6 m/s) onto a 20.1 m/s way asks for little until the last metres; SUMO then holds it to the limit itself
at its full 4.5 m/s^2, about 14 steps a car (junction lanes :n59_0_0, :n14_2_0, :n50_2_0).

The rule: over the lanes on the car's own path within LOOK_M, the steady braking that brings the car to each lower
limit MARGIN_M before that lane begins is (speed^2 - limit^2) / (2 x room). Once the largest of these reaches
START_M_S2 the request is held at or below minus that value (never harder than MAX_M_S2; past that the environment's
own bounds are the ones that act). The request is only ever lowered.
"""
from __future__ import annotations

LOOK_M = 250.
MARGIN_M = 10.
START_M_S2 = 1.
MAX_M_S2 = 3.
SLACK_M_S = .2        # a limit this close to the speed needs nothing


def braking_for(speed, lanes):
    """The steady braking (m/s^2, positive) the lower limits ahead ask for now, or None. lanes: (metres to the
    lane's start, its limit in m/s); a lane the car is already on has a start at or behind it (<= 0)."""
    worst = None
    for start, limit in lanes:
        if limit >= speed - SLACK_M_S:
            continue
        room = max(start - MARGIN_M, 1.)
        need = (speed * speed - limit * limit) / (2. * room)
        if need >= START_M_S2 and (worst is None or need > worst):
            worst = need
    return None if worst is None else min(worst, MAX_M_S2)


class SmoothApproach:
    """`plan(env, agent, state)` gives the car's ways ahead toward its goal, its own first, or None (the route
    layer's plan). SUMO's own route for a policy car in the sandbox often ends on the way it is on and is lengthened
    only as the car reaches the end, so the next way's limit is not on it in time; the plan is."""

    def __init__(self, plan=None):
        self.plan = plan
        self.stats = dict(decisions=0, slowed=0)

    def lanes_ahead(self, env, agent, state, driver=None):
        graph, own = env.graph, state['lane_id']
        limits = graph.speed_limits
        ways = self.plan(env, agent, state) if self.plan is not None else None
        if ways:
            # by the plan: each later way begins where the ways before it end (junction lanes not counted: nearer)
            out, start = [], graph.lanes[own]['length'] - state['lane_position']
            for way in ways[1:]:
                if start > LOOK_M:
                    break
                lanes = graph.edges[way]
                out.append((start, min(limits[lane] for lane in lanes)))
                start += graph.lanes[lanes[0]]['length']
            return out
        cached = getattr(driver, '_distances', None)
        distances = cached(env, agent) if cached is not None else graph.distances(
            own, state['lane_position'], state['route'], limit=LOOK_M)
        return [(start, limits[lane]) for lane, start in distances.items()
                if lane != own and 0. < start <= LOOK_M and lane in limits]

    def apply(self, env, agent, request, driver=None):
        """(request, note): the request lowered for a lower limit ahead; note is None when nothing was done."""
        self.stats['decisions'] += 1
        state = env.states.get(agent)
        if state is None:
            return request, None
        need = braking_for(float(state['speed']), self.lanes_ahead(env, agent, state, driver))
        if need is None or request <= -need:
            return request, None
        self.stats['slowed'] += 1
        return -need, dict(limit_ahead=round(need, 2))

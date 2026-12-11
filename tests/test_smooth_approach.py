"""traffic/smooth_approach.py: slowing in good time for a lower limit ahead (no SUMO)."""
from types import SimpleNamespace

from traffic import smooth_approach as A


def test_nothing_far_from_the_limit_and_steady_braking_once_due():
    assert A.braking_for(26., [(240., 20.1)]) is None                 # 0.59 m/s^2 would do: not yet
    need = A.braking_for(26., [(145., 20.1)])
    assert need is not None and abs(need - 1.0) < .02                 # (26^2 - 20.1^2) / (2 x 135)
    assert A.braking_for(26., [(60., 24.6), (105., 20.1)]) > 1.4      # the further, lower limit can be the one


def test_limits_at_or_above_the_speed_ask_nothing_and_braking_is_capped():
    assert A.braking_for(20., [(50., 20.1), (80., 29.1)]) is None
    assert A.braking_for(26., [(12., 10.)]) == A.MAX_M_S2


class Graph:
    speed_limits = {'a_0': 29.1, 'j_0': 24.6, 'b_0': 20.1, 'c_0': 29.1}

    lanes = {'a_0': dict(length=100.), 'b_0': dict(length=300.), 'c_0': dict(length=50.)}
    edges = {'a': ['a_0'], 'b': ['b_0'], 'c': ['c_0']}

    def distances(self, lane, position, route, limit=None):
        return {'a_0': -position, 'j_0': 100. - position, 'b_0': 145. - position}


def env_at(position, speed):
    return SimpleNamespace(graph=Graph(), states={'agent_0': dict(lane_id='a_0', lane_position=position, speed=speed,
                                                                  route=['a', 'b'])})


def test_request_is_only_lowered():
    layer = A.SmoothApproach()
    request, note = layer.apply(env_at(40., 26.), 'agent_0', .5)                 # 105 m to the 20.1 lane: about 1.43 due
    assert request < -1.4 and note['limit_ahead'] > 1.4
    assert layer.apply(env_at(40., 26.), 'agent_0', -2.5) == (-2.5, None)        # already braking harder: left alone
    assert layer.apply(env_at(0., 20.), 'agent_0', 1.) == (1., None)             # at the limit already
    assert layer.stats == dict(decisions=3, slowed=1)


def test_the_plan_gives_the_next_way_when_sumos_route_ends_on_this_one():
    layer = A.SmoothApproach(plan=lambda env, agent, state: ['a', 'b', 'c'])
    env = env_at(0., 26.)
    env.graph.distances = None                                        # the plan is used, not the route
    assert layer.lanes_ahead(env, 'agent_0', env.states['agent_0']) == [(100., 20.1)]
    request, note = layer.apply(env_at(0., 26.), 'agent_0', 0.)       # 100 m to the 20.1 way: about 1.5 due
    assert -1.6 < request < -1.4 and note

"""traffic/route_guard.py on a small made-up road: way A (3 lanes, 2,000 m) splits into B (A's two right lanes) and
C (A's left lane); B leads on to D. No SUMO."""
from traffic import route_guard as R


class Graph:
    def __init__(self, dead=()):
        self.edges = {'A': ['A_0', 'A_1', 'A_2'], 'B': ['B_0', 'B_1'], 'C': ['C_0'], 'D': ['D_0', 'D_1']}
        length = {'A': 2000., 'B': 500., 'C': 500., 'D': 500.}
        self.lanes = {lane: dict(edge=way, index=int(lane[-1]), length=length[way], internal=False)
                      for way, lanes in self.edges.items() for lane in lanes}
        self.links = {'A_0': ['B_0'], 'A_1': ['B_1'], 'A_2': ['C_0'], 'B_0': ['D_0'], 'B_1': ['D_1'], 'C_0': [],
                      'D_0': [], 'D_1': []}
        self.dead = set(dead)
        self.entry_edges = set()

    def going_on(self, keep):
        return frozenset(lane for lane in self.lanes if lane not in self.dead)

    def adjacent(self, lane, delta):
        way, index = self.lanes[lane]['edge'], self.lanes[lane]['index'] + delta
        return (f'{way}_{index}', True) if 0 <= index < len(self.edges[way]) else (None, True)


class Vehicle:
    def __init__(self, routes):
        self.routes = routes

    def getRouteIndex(self, car):
        return 0


class Conn:
    def __init__(self, routes):
        self.vehicle = Vehicle(routes)


class Env:
    def __init__(self, graph, lane, position, route):
        self.graph, self.maneuvers, self.time = graph, {}, 0.
        self.states = {'car': dict(lane_id=lane, lane_position=position, route=route, speed=25.)}
        self.conn = Conn({'car': route})


def test_a_lane_that_leads_along_the_route_needs_no_change():
    lanes = R.RouteLanes(Graph(), {'A', 'B', 'C', 'D'})
    need = lanes.need('A_1', 100., ['A', 'B', 'D'])
    assert need['changes'] == 0 and need['delta'] == 0


def test_a_lane_that_leads_the_other_way_needs_a_change_before_its_way_ends():
    lanes = R.RouteLanes(Graph(), {'A', 'B', 'C', 'D'})
    need = lanes.need('A_2', 300., ['A', 'B', 'D'])
    assert (need['changes'], need['delta'], need['distance_m'], need['way']) == (1, -1, 1700., 0)
    assert need['targets'] == {'A_1'} and need['total'] == 1 and need['side'] == -1
    need = lanes.need('A_0', 300., ['A', 'C'])
    assert (need['changes'], need['delta']) == (2, 1)


def test_a_dead_end_lane_is_never_one_of_the_routes_lanes():
    lanes = R.RouteLanes(Graph(dead={'B_0'}), {'A', 'B', 'C', 'D'})
    need = lanes.need('A_0', 0., ['A', 'B', 'D'])
    assert (need['changes'], need['delta'], need['way']) == (1, 1, 0) and need['targets'] == {'A_1'}
    assert lanes.need('A_2', 0., ['A', 'B', 'D'])['changes'] == 1


def test_a_split_is_a_way_that_leads_on_to_two():
    lanes = R.RouteLanes(Graph(), {'A', 'B', 'C', 'D'})
    assert lanes.is_split('A', {'A', 'B', 'C', 'D'}) and not lanes.is_split('B', {'A', 'B', 'C', 'D'})


def test_the_guard_commands_the_change_only_once_the_split_is_near():
    graph = Graph()
    guard = R.RouteGuard(R.RouteLanes(graph, {'A', 'B', 'C', 'D'}))
    far = Env(graph, 'A_2', 2000. - R.start_m(1) - 50., ['A', 'B', 'D'])
    near = Env(graph, 'A_2', 2000. - R.start_m(1) + 50., ['A', 'B', 'D'])
    assert guard.lane(far, 'car', 0) == 0
    assert guard.lane(near, 'car', 0) == -1
    assert guard.lane(near, 'car', 1) == -1 and guard.stats['overridden'] == 1


def test_the_guard_cancels_a_change_out_of_the_routes_lanes_near_a_split_and_leaves_others():
    graph = Graph()
    guard = R.RouteGuard(R.RouteLanes(graph, {'A', 'B', 'C', 'D'}))
    env = Env(graph, 'A_1', 1000., ['A', 'B', 'D'])
    assert guard.lane(env, 'car', 1) == 0 and guard.stats['vetoed'] == 1      # A_2 leads to C
    assert guard.lane(env, 'car', -1) == -1                                    # A_0 leads to B as well
    env.maneuvers['car'] = {}
    assert guard.lane(env, 'car', 1) == 1                                      # a change under way is the car's


def test_route_of_gives_the_signed_lane_count_and_the_metres_left():
    graph = Graph()
    read = R.route_of(R.RouteLanes(graph, {'A', 'B', 'C', 'D'}))
    assert read(Env(graph, 'A_0', 500., ['A', 'C']), 'car') == (2, 1500.)
    assert read(Env(graph, 'A_2', 500., ['A', 'B', 'D']), 'car') == (-1, 1500.)
    assert read(Env(graph, 'A_1', 500., ['A', 'B', 'D']), 'car')[0] == 0


def test_a_change_that_has_to_be_made_on_a_later_way_is_found_and_not_given_up():
    """E (2 lanes, 1,000 m) leads lane for lane into F (2 lanes, 1,000 m); only F's left lane leads on to G. A car in
    E's right lane can change on E or on F: one change, due by the end of F, and asked for now."""
    graph = Graph()
    graph.edges.update(E=['E_0', 'E_1'], F=['F_0', 'F_1'], G=['G_0'])
    for way, lanes in (('E', 2), ('F', 2), ('G', 1)):
        for k in range(lanes):
            graph.lanes[f'{way}_{k}'] = dict(edge=way, index=k, length=1000., internal=False)
    graph.links.update(E_0=['F_0'], E_1=['F_1'], F_0=[], F_1=['G_0'], G_0=[])
    lanes = R.RouteLanes(graph, {'E', 'F', 'G'})
    need = lanes.need('E_0', 200., ['E', 'F', 'G'])
    assert (need['total'], need['changes'], need['side'], need['delta'], need['way']) == (1, 1, 1, 1, 1)
    assert need['distance_m'] == 1800.
    assert lanes.need('E_1', 200., ['E', 'F', 'G'])['total'] == 0
    graph.lanes['F_0']['length'] = graph.lanes['F_1']['length'] = 100.       # no room on F: due by the end of E
    lanes = R.RouteLanes(graph, {'E', 'F', 'G'})
    need = lanes.need('E_0', 200., ['E', 'F', 'G'])
    assert (need['changes'], need['way'], need['distance_m']) == (1, 0, 800.)


def test_a_lane_that_begins_on_a_short_way_is_still_a_plan():
    """H (one lane) leads into I's right lane; I is 100 m long and only its left lane leads on to J. The change has
    to be made on I, short as it is."""
    graph = Graph()
    graph.edges.update(H=['H_0'], I=['I_0', 'I_1'], J=['J_0'])
    graph.lanes.update(H_0=dict(edge='H', index=0, length=1000., internal=False),
                       I_0=dict(edge='I', index=0, length=100., internal=False),
                       I_1=dict(edge='I', index=1, length=100., internal=False),
                       J_0=dict(edge='J', index=0, length=1000., internal=False))
    graph.links.update(H_0=['I_0'], I_0=[], I_1=['J_0'], J_0=[])
    lanes = R.RouteLanes(graph, {'H', 'I', 'J'})
    need = lanes.need('H_0', 0., ['H', 'I', 'J'])
    assert need is not None
    assert (need['total'], need['changes'], need['side'], need['delta'], need['way']) == (1, 1, 1, 0, 1)
    assert need['distance_m'] == 1100.


def test_two_cars_do_not_ask_for_the_same_lane_at_the_same_place_in_one_step():
    """A car in A's left lane and one in its right lane, side by side, both need the middle lane (routes to B from the
    left, and a made-up need from the right): the first is given it, the second waits a step."""
    graph = Graph()
    graph.links.update(A_0=[], A_1=['B_1'], A_2=['C_0'])                     # only the middle lane leads to B
    guard = R.RouteGuard(R.RouteLanes(graph, {'A', 'B', 'C', 'D'}))
    env = Env(graph, 'A_2', 1500., ['A', 'B', 'D'])
    env.time = 1.
    env.states['other'] = dict(lane_id='A_0', lane_position=1510., route=['A', 'B', 'D'], speed=25.)
    env.conn.vehicle.routes['other'] = ['A', 'B', 'D']
    assert guard.lane(env, 'car', 0) == -1
    assert guard.lane(env, 'other', 0) == 0 and guard.stats['claimed'] == 1
    env.time = 1.1
    assert guard.lane(env, 'other', 0) == 1


def _shared_lane_env(position, route):
    """A_1 leads both to B (the plan's way) and to C (an exit); SUMO's route for the car is `route`."""
    graph = Graph()
    graph.links['A_1'] = ['B_1', 'C_0']
    graph.lane_route = lambda lane, rng, keep, planned=(): (list(planned), None)
    env = Env(graph, 'A_1', position, route)
    env._keep = {'A', 'B', 'C', 'D'}
    env.conn.vehicle.set = []
    env.conn.vehicle.setRoute = lambda car, ways: env.conn.vehicle.set.append((car, list(ways)))
    return env


def test_a_route_that_leaves_by_the_other_way_of_a_shared_lane_is_set_back_to_the_plan(monkeypatch):
    monkeypatch.setattr(R, 'FOLLOW_PLAN', True)
    guard = R.RouteGuard(R.RouteLanes(Graph(), {'A', 'B', 'C', 'D'}), plan=lambda env, agent, state: ['A', 'B', 'D'])
    env = _shared_lane_env(1800., ['A', 'C'])
    guard.lane(env, 'car', 0)
    assert env.conn.vehicle.set == [('car', ['A', 'B', 'D'])] and guard.stats['rerouted'] == 1


def test_a_route_is_left_alone_far_from_the_split_or_when_it_already_follows_the_plan(monkeypatch):
    monkeypatch.setattr(R, 'FOLLOW_PLAN', True)
    plan = lambda env, agent, state: ['A', 'B', 'D']
    guard = R.RouteGuard(R.RouteLanes(Graph(), {'A', 'B', 'C', 'D'}), plan=plan)
    for env in (_shared_lane_env(1000., ['A', 'C']), _shared_lane_env(1800., ['A', 'B', 'D'])):
        guard.lane(env, 'car', 0)
        assert env.conn.vehicle.set == []
    assert guard.stats['rerouted'] == 0

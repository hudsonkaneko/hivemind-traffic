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
        self.graph, self.maneuvers = graph, {}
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
    assert need['targets'] == {'A_0', 'A_1'}
    need = lanes.need('A_0', 300., ['A', 'C'])
    assert (need['changes'], need['delta']) == (2, 1)


def test_a_dead_end_lane_is_never_one_of_the_routes_lanes():
    lanes = R.RouteLanes(Graph(dead={'B_0'}), {'A', 'B', 'C', 'D'})
    need = lanes.need('A_0', 0., ['A', 'B', 'D'])
    assert (need['changes'], need['delta']) == (1, 1) and need['targets'] == {'A_1'}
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

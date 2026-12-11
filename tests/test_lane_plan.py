"""traffic/lane_plan.py: the lane rule (`assign`) and the settle phase on a small made-up road. No SUMO.

Way A (3 lanes, 6,000 m) splits into B (A's two right lanes) and C (A's left lane); B leads on to D."""
import random

from traffic import lane_plan as L
from traffic import route_guard as R


class Graph:
    def __init__(self, a_m=6000.):
        self.edges = {'A': ['A_0', 'A_1', 'A_2'], 'B': ['B_0', 'B_1'], 'C': ['C_0'], 'D': ['D_0', 'D_1']}
        length = {'A': a_m, 'B': 500., 'C': 500., 'D': 500.}
        self.lanes = {lane: dict(edge=way, index=int(lane[-1]), length=length[way], internal=False)
                      for way, lanes in self.edges.items() for lane in lanes}
        self.links = {'A_0': ['B_0'], 'A_1': ['B_1'], 'A_2': ['C_0'], 'B_0': ['D_0'], 'B_1': ['D_1'], 'C_0': [],
                      'D_0': [], 'D_1': []}
        self.entry_edges = set()

    def going_on(self, keep):
        return frozenset(self.lanes)

    def adjacent(self, lane, delta):
        way, index = self.lanes[lane]['edge'], self.lanes[lane]['index'] + delta
        return (f'{way}_{index}', True) if 0 <= index < len(self.edges[way]) else (None, True)


class Env:
    def __init__(self, lane, position, route, free=(True, True, True)):
        self.graph, self.maneuvers, self.time = Graph(), {}, 0.
        self.states = {'car': dict(lane_id=lane, lane_position=position, route=route, speed=25., x=0., y=0.)}
        self.agents = ['car']
        self.free = list(free)

    def _context(self, agent):
        return {}

    def _mask(self, agent, context):
        return self.free


def car(name, index, pos, deadline=None, changes=0, side=0, way='A'):
    return dict(car=name, way=way, index=index, pos_m=pos, deadline_m=deadline, changes=changes, side=side)


def guard(shared=False):
    keep = {'A', 'B', 'C', 'D'}
    g = Graph()
    return L.LanePlanGuard(R.RouteLanes(g, keep), L.FarLanes(g, keep), plan=lambda env, a, st: ['A', 'B', 'D'],
                           shared=shared)


# the rule --------------------------------------------------------------------------------------------------------
def test_alone_a_car_steps_toward_its_exit_and_a_through_car_stays():
    assert L.assign(car('a', 2, 0., 4000., 1, -1), []) == -1
    assert L.assign(car('a', 1, 0.), []) == 0


def test_the_soonest_exits_take_the_lane_and_the_next_holds_one_lane_short():
    me = car('d', 1, 0., 4500., 1, -1)
    heard = [car('a', 1, 50., 3500., 1, -1), car('b', 1, -40., 3600., 1, -1), car('c', 1, 100., 3700., 1, -1)]
    assert L.assign(me, heard) == 0                 # three sooner exits are given lane 0 already
    assert L.assign(car('d', 1, 0., 3400., 1, -1), heard) == -1      # the soonest of all goes


def test_the_answer_does_not_depend_on_the_order_cars_are_heard_in():
    me = car('m', 1, 0., 4100., 1, -1)
    heard = [car(f'h{i}', 1, 20. * i - 100., 3000. + 300. * i, 1, -1) for i in range(8)]
    first = L.assign(me, heard)
    for seed in range(5):
        random.Random(seed).shuffle(heard)
        assert L.assign(me, heard) == first


def test_cars_on_another_way_or_far_off_do_not_count():
    me = car('d', 1, 0., 4500., 1, -1)
    heard = [car('a', 1, 0., 3000., 1, -1, way='Z'), car('b', 1, 900., 3000., 1, -1),
             car('c', 1, 10., 3000., 1, -1)]
    assert L.assign(me, heard) == -1


def test_a_through_car_vacates_the_lane_a_sooner_exit_behind_it_is_given():
    me = car('t', 0, 100.)                           # no deadline, in lane 0
    assert L.assign(me, [car('e', 1, 0., 2500., 1, -1)]) == 1
    assert L.assign(me, [car('e', 1, 200., 2500., 1, -1)]) == 0      # the exit car is ahead: nothing to vacate
    assert L.assign(me, [car('e', 1, 0., 5000., 1, -1)]) == 0        # its deadline is not soon


# the settle phase -------------------------------------------------------------------------------------------------
def test_far_from_the_split_a_car_moves_toward_it_only_through_a_free_gap_and_without_a_speed_request():
    g = guard()
    env = Env('A_2', 100., ['A', 'B', 'D'], free=(False, True, True))
    assert g.apply(env, 'car', 0, .3, 2.)[:2] == (0, .3)          # first ask: waits for a second decision
    env.time = .5
    assert g.apply(env, 'car', 0, .3, 2.)[:2] == (0, .3)          # the gap is not free: no move, request untouched
    env.free = [True, True, True]
    env.time = 1.
    lane, request, note = g.apply(env, 'car', 0, .3, 2.)
    assert (lane, request, note) == (-1, .3, None)
    assert g.stats['settle_moves'] == 1 and g.stats['settle_refused'] == 1


def test_one_settle_move_per_spacing():
    g = guard()
    env = Env('A_2', 100., ['A', 'B', 'D'])
    for t in (0., .5):
        env.time = t
        last = g.apply(env, 'car', 0, 0., 2.)[0]
    assert last == -1
    env.states['car']['lane_id'] = 'A_2'           # pretend the change did not happen
    for t in (1., 1.5, 2.):
        env.time = t
        assert g.apply(env, 'car', 0, 0., 2.)[0] == 0
    assert g.stats['settle_spaced'] >= 1


def test_a_car_already_in_its_lanes_is_not_moved_and_a_driver_change_away_is_cancelled():
    g = guard()
    env = Env('A_1', 100., ['A', 'B', 'D'])
    for t in (0., .5, 1.):
        env.time = t
        assert g.apply(env, 'car', 0, 0., 2.)[0] == 0
    assert g.apply(env, 'car', 1, 0., 2.)[0] == 0                  # into A_2 would add a change: cancelled
    assert g.stats['far_vetoed'] == 1
    assert g.apply(env, 'car', -1, 0., 2.)[0] == -1                # into A_0 adds none: the driver's own change stands


def test_inside_the_route_layers_window_the_route_layer_decides_as_before():
    env = Env('A_2', 4500., ['A', 'B', 'D'], free=(False, True, True))
    plain = R.RouteGuard(R.RouteLanes(Graph(), {'A', 'B', 'C', 'D'}), plan=lambda e, a, s: ['A', 'B', 'D'])
    g = guard()
    assert g.lane(env, 'car', 0) == plain.lane(env, 'car', 0) == -1
    assert g.stats['settle_moves'] == 0


def test_radio_off_hears_nothing():
    g = guard(shared=True)
    env = Env('A_2', 100., ['A', 'B', 'D'])
    env.hive_radio_off = True
    for t in (0., .5, 1., 1.5):
        env.time = t
        g.apply(env, 'car', 0, 0., 2.)
    assert g.outbox == {} and g.channel.counts.get('sent', 0) == 0


def test_a_settle_move_needs_room_to_spare_beyond_the_environments_rule():
    n = lambda gap, rel: dict(bumper_gap_m=gap, relative_speed_m_s=rel)
    assert L.comfortable(25., dict(front=None, rear=None))
    assert L.comfortable(25., dict(front=n(70., 0.), rear=n(55., 0.)))
    assert not L.comfortable(25., dict(front=n(45., 0.), rear=None))          # 1.8 s to the new leader
    assert not L.comfortable(25., dict(front=n(70., -3.), rear=None))         # a slower leader needs 4 s
    assert not L.comfortable(25., dict(front=None, rear=n(40., 2.)))          # a faster follower 1.5 s back


class TwoSplits(Graph):
    """A (3 lanes, 3,000 m): its two right lanes lead to B, its left lane to X (off the route). B (3 lanes, 3,000 m):
    its left lane leads to D, the others to Y (off the route). Lane A_1 drives A then needs one change on B; lane A_2
    needs one change on A (to stay on the route at the first split)."""

    def __init__(self):
        self.edges = {'A': ['A_0', 'A_1', 'A_2'], 'B': ['B_0', 'B_1', 'B_2'], 'X': ['X_0'], 'Y': ['Y_0'],
                      'D': ['D_0']}
        length = {'A': 3000., 'B': 3000., 'X': 500., 'Y': 500., 'D': 500.}
        self.lanes = {lane: dict(edge=way, index=int(lane[-1]), length=length[way], internal=False)
                      for way, lanes in self.edges.items() for lane in lanes}
        self.links = {'A_0': ['B_0'], 'A_1': ['B_1'], 'A_2': ['X_0'], 'B_0': ['Y_0'], 'B_1': ['Y_0'], 'B_2': ['D_0'],
                      'X_0': [], 'Y_0': [], 'D_0': []}
        self.entry_edges = set()


def test_a_move_toward_a_later_split_that_puts_a_change_before_the_next_split_is_not_made():
    keep = {'A', 'B', 'X', 'Y', 'D'}
    g = L.LanePlanGuard(R.RouteLanes(TwoSplits(), keep), L.FarLanes(TwoSplits(), keep),
                        plan=lambda env, a, st: ['A', 'B', 'D'])
    env = Env('A_1', 100., ['A', 'B', 'D'])
    env.graph = TwoSplits()
    for t in (0., .5, 1., 1.5):
        env.time = t
        assert g.apply(env, 'car', 0, 0., 2.)[0] == 0      # A_2 costs the same in total but a change before split 1
    assert g.stats['settle_moves'] == 0


def test_after_a_settle_move_the_request_rises_gently_and_may_always_fall():
    g = guard()
    env = Env('A_2', 100., ['A', 'B', 'D'])
    for t in (0., .5):
        env.time = t
        lane, request, _ = g.apply(env, 'car', 0, 0., 2.)
    assert lane == -1 and request == 0.
    env.states['car']['lane_id'] = 'A_1'
    env.time = .6
    assert abs(g.apply(env, 'car', 0, 2., 2.)[1] - .3) < 1e-9       # 0 -> at most +0.3 in one step
    env.time = .7
    assert g.apply(env, 'car', 0, -2., 2.)[1] == -2.                # braking is never held back
    env.time = 10.
    assert g.apply(env, 'car', 0, 2., 2.)[1] == 2.                  # after the ease-in, the driver's own

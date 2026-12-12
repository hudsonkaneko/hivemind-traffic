"""Early lane planning on SUMO's driver (traffic/sumo_lanes.py): the pure rules, and the planner against a fake SUMO."""
from pathlib import Path

from traffic import sumo_lanes as L


def test_gap_is_roomy_while_the_move_can_wait_and_tightens_as_slack_runs_out():
    p = L.PLAN
    assert L.gap_s(None) == p['roomy_s']
    assert L.gap_s(500.) == p['roomy_s']
    assert L.gap_s(p['relax_to_s']) == p['tight_s']
    assert L.gap_s(10.) == p['tight_s']
    mid = L.gap_s((p['relax_from_s'] + p['relax_to_s']) / 2.)
    assert p['tight_s'] < mid < p['roomy_s']
    assert L.gap_s(10., vacate=True) == p['roomy_s']       # a make-way move can always wait


def test_roomy_hole_needs_time_gaps_both_sides_and_room_for_closing_speed():
    assert L.roomy(25., None, None, 2.)
    assert L.roomy(25., (60., 25.), (60., 25.), 2.)
    assert not L.roomy(25., (50., 25.), None, 2.)           # 5 + 2 x 25 = 55 m to the new leader
    assert not L.roomy(25., None, (50., 25.), 2.)
    assert L.roomy(25., None, (40., 25.), 1.2)              # the tighter hole of a move that cannot wait
    assert not L.roomy(25., None, (60., 31.), 2.)           # a follower 6 m/s faster needs 5 + 62 + 9 m
    assert not L.roomy(25., (60., 19.), None, 2.)           # and so does a leader 6 m/s slower


def test_make_way_only_to_a_lane_that_costs_the_car_nothing():
    here = dict(changes=0, ahead_m=4000.)
    assert L.vacate_ok(here, dict(changes=0, ahead_m=4000.), 6000.)
    assert not L.vacate_ok(here, dict(changes=-1, ahead_m=4000.), 6000.)
    assert not L.vacate_ok(here, dict(changes=0, ahead_m=1500.), 6000.)
    assert not L.vacate_ok(here, None, 6000.)
    assert L.vacate_ok(dict(changes=0, ahead_m=9000.), dict(changes=0, ahead_m=6500.), 6000.)


def test_hold_rule():
    assert L.held(True, [], False)
    assert L.held(False, [], True)
    assert L.held(False, [1500.], False)                    # the lane beside it would give it a need within hold_m
    assert not L.held(False, [4000.], False)
    assert not L.held(False, [], False)


# ------------------------------------------------------------------------------------------------- fake SUMO
class FakeVehicle:
    def __init__(self):
        self.mode, self.changes, self.neighbours = {}, [], {}

    def getLaneChangeMode(self, car):
        return self.mode.get(car, 1621)

    def setLaneChangeMode(self, car, mode):
        self.mode[car] = mode

    def getNeighbors(self, car, mode):
        return self.neighbours.get((car, mode), [])

    def changeLane(self, car, index, duration):
        self.changes.append((car, index))


class FakeLane:
    def getLength(self, lane):
        return 5000.


class FakeConn:
    def __init__(self):
        self.vehicle, self.lane = FakeVehicle(), FakeLane()


class FakeEnv:
    def __init__(self, states):
        self.conn, self.states, self.time = FakeConn(), states, 0.


class FakeLegs:
    out = None

    def __init__(self, hive, best):
        self.hive, self.best = frozenset(hive), best

    def lanes_ahead(self, car):
        return self.best[car]


def state(lane, pos, speed=25., x=0., y=0.):
    return dict(lane_id=lane, lane_position=pos, speed=speed, x=x, y=y)


def run(plan, env, steps):
    for _ in range(steps):
        plan.tick()
        env.time += L.DT


def need_right(ahead=3000.):
    """Lanes of a way for a car in lane 1 whose route needs lane 0 within `ahead`."""
    return {0: dict(changes=0, ahead_m=8000.), 1: dict(changes=-1, ahead_m=ahead), 2: dict(changes=-2, ahead_m=ahead)}


def test_a_car_moves_toward_its_lane_early_through_a_free_hole_and_is_held_there():
    env = FakeEnv({'a': state('w_1', 100.)})
    plan = L.LanePlanner(env, FakeLegs(['a'], {'a': need_right()}), 1, shared=False)
    v = env.conn.vehicle
    assert v.mode['a'] & L.TRACI_NO_SPEED_ADAPT == L.TRACI_NO_SPEED_ADAPT   # a request never slows the car
    run(plan, env, 12)
    assert v.changes == [('a', 0)]                                          # asked once, after `confirm` decisions
    assert v.mode['a'] & L.SPEED_GAIN_KEEP_RIGHT_BITS == 0                  # held: no drifting out for speed
    assert v.mode['a'] & 0b1111 == 1621 & 0b1111                            # route and cooperative changes stay on
    env.states['a'] = state('w_0', 130.)
    plan.legs.best['a'] = {0: dict(changes=0, ahead_m=8000.), 1: dict(changes=-1, ahead_m=2970.)}
    run(plan, env, 10)
    assert plan.stats['moves'] == 1 and plan.moves[0]['deadline_m'] == 2900


def test_no_request_into_a_tight_hole_and_none_when_the_change_is_sumos_own():
    env = FakeEnv({'a': state('w_1', 100.), 'r': state('w_0', 60.)})
    plan = L.LanePlanner(env, FakeLegs(['a'], {'a': need_right()}), 1, shared=False)
    env.conn.vehicle.neighbours[('a', L.RIGHT)] = [('r', 30.)]              # a follower 30 m behind the hole
    run(plan, env, 30)
    assert env.conn.vehicle.changes == [] and plan.stats['tight'] > 0
    env.conn.vehicle.neighbours.clear()
    plan.legs.best['a'] = need_right(ahead=200.)                            # 200 m at 25 m/s: under late_s of slack
    run(plan, env, 30)
    assert env.conn.vehicle.changes == [] and plan.stats['late'] > 0


def test_needs_beyond_the_look_ahead_are_left_alone():
    env = FakeEnv({'a': state('w_1', 100.)})
    plan = L.LanePlanner(env, FakeLegs(['a'], {'a': need_right(ahead=3000.)}), 1, shared=False,
                         settings=dict(look_m=1000., hold_m=1000.))
    run(plan, env, 30)
    assert env.conn.vehicle.changes == []
    assert env.conn.vehicle.mode['a'] & L.SPEED_GAIN_KEEP_RIGHT_BITS        # and not held


def test_hold_only_never_asks_for_a_lane_change():
    env = FakeEnv({'a': state('w_1', 100.)})
    plan = L.LanePlanner(env, FakeLegs(['a'], {'a': need_right()}), 1, shared=False, settings=dict(move=False))
    run(plan, env, 30)
    assert env.conn.vehicle.changes == []
    assert env.conn.vehicle.mode['a'] & L.SPEED_GAIN_KEEP_RIGHT_BITS == 0


def test_a_through_car_makes_way_for_a_sooner_deadline_behind_it_only_when_it_hears_it():
    through = {0: dict(changes=0, ahead_m=8000.), 1: dict(changes=0, ahead_m=8000.), 2: dict(changes=0, ahead_m=8000.)}

    def scene(shared):
        env = FakeEnv({'a': state('w_1', 100.), 't': state('w_0', 160.)})
        plan = L.LanePlanner(env, FakeLegs(['a', 't'], {'a': need_right(1500.), 't': through}), 1, shared=shared)
        env.conn.vehicle.neighbours[('a', L.RIGHT | L.LEADERS)] = [('t', 20.)]   # `t` is in the way of `a`
        run(plan, env, 40)
        return env.conn.vehicle.changes, plan

    changes, plan = scene(True)
    assert ('t', 1) in changes and ('a', 0) not in changes                  # `t` leaves lane 0; `a` has no hole yet
    assert plan.channel.report()['counts']['delivered:lane_plan'] > 0
    assert plan.intents['a'] == dict(delta=-1, changes=1, ahead_m=1400., slack=plan.intents['a']['slack'])   # from the car
    changes, _ = scene(False)
    assert changes == []


def test_busy_cars_are_skipped_and_untreated_cars_are_never_touched():
    env = FakeEnv({'a': state('w_1', 100.), 'x': state('w_1', 300.)})
    plan = L.LanePlanner(env, FakeLegs(['a'], {'a': need_right(), 'x': need_right()}), 1, shared=False,
                         busy=lambda car: car == 'a')
    run(plan, env, 30)
    assert env.conn.vehicle.changes == [] and 'x' not in env.conn.vehicle.mode


def test_arms_exist():
    from experiments import early_lanes_run as R
    import importlib
    for name, target in R.ARMS.items():
        module, _, cls = target.partition(':')
        if cls and module != 'traffic.sumo_hive':
            assert getattr(importlib.import_module(module), cls) is not None, name
    assert Path(R.__file__).exists()

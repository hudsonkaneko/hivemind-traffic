"""Counting full stops in the view's traffic (experiments/merge_stops.py): the counter, and the arms it accepts."""
import pytest

from experiments import merge_stops as M


def _run(speeds, hive=('h',), place='lane change', warmup_steps=0):
    """`speeds`: {car: [speed each 0.1 s step]}."""
    stops = M.Stops(hive, lambda car, lane: place)
    for k in range(max(len(v) for v in speeds.values())):
        states = {car: dict(speed=v[k], lane_id='e_0') for car, v in speeds.items() if k < len(v)}
        stops.add(k * M.DT, states, count=k >= warmup_steps)
    return stops


def test_a_car_that_was_driving_and_halts_is_one_stop_until_it_drives_again():
    # 10 m/s, halts for 2 s, creeps at 2 m/s, halts again (same stop), drives off, halts once more (second stop)
    h = [10.] * 5 + [0.] * 20 + [2.] * 10 + [0.] * 10 + [10.] * 5 + [0.] * 10
    s = _run({'h': h})
    assert s.stops == {'lane change/hive': 2} and s.under5 == {'hive': 2}
    assert s.stood_s['hive'] == pytest.approx(4.0)           # 20 + 10 + 10 steps under 0.3 m/s
    assert s.edges == {'e': 2}


def test_a_car_that_never_got_going_is_not_a_stop_and_regular_cars_are_counted_apart():
    s = _run({'h': [0.] * 50, 'r': [10.] * 5 + [0.] * 5}, place='zipper')
    assert s.stops == {'zipper/regular': 1} and 'hive' not in s.stood_s
    # standing for longer than the memory, then a crawl: still no stop
    s = _run({'h': [10.] + [3.] * 400 + [0.] * 5})
    assert s.stops == {}


def test_hard_brakes_are_counted_at_their_first_step_and_distance_only_after_the_warm_up():
    speeds = [20., 20., 19.6, 19.2, 18.8, 18.8, 18.3, 18.3]   # -4 m/s^2 for three steps, then -5 for one
    s = _run({'h': speeds})
    assert s.hard == {'hive/3': 2, 'hive/4.5': 1}
    assert s.km['hive'] == pytest.approx(sum(speeds) * M.DT / 1000.)
    s = _run({'h': speeds}, warmup_steps=6)
    assert s.hard == {'hive/3': 1, 'hive/4.5': 1} and s.km['hive'] == pytest.approx((18.3 + 18.3) * M.DT / 1000.)


def test_arms_are_the_sweeps_and_the_table_adds_the_places_up():
    pytest.importorskip('traci')
    assert M.behaviour_of('av-off') == 'none'
    assert M.behaviour_of('av-v8').startswith('traffic.sumo_follow:TightFollow+')
    assert 'traffic.sumo_merge:MergePactAll' in M.behaviour_of('av-v8')
    with pytest.raises(SystemExit):
        M.behaviour_of('none')                               # the all-human arm has no AV type to put layers on
    row = dict(arm='av-v8', seed=1, stops={'lane change/hive': 2, 'zipper/regular': 1}, under_5_mph={'hive': 4},
               stood_s={'hive': 6.2}, hard_brakes={'hive/3': 55}, km={'hive': 7812.3, 'regular': 8071.}, collisions=0,
               teleports=0)
    line = M.table([row]).splitlines()[-1].split()
    assert line[:2] == ['av-v8', '1'] and line[3:7] == ['3', '2', '1', '0']

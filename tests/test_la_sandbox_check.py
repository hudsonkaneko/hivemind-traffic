"""The sandbox's check (experiments/la_sandbox_check.py): the per-car lines, the checks and the pictures, on made-up
arrays. The run itself is SUMO's and is not repeated here."""
from __future__ import annotations

import numpy as np
import pytest

from experiments import la_sandbox_check as C


def test_runs_of_true_are_found_with_their_start_and_length():
    assert C.runs([False, True, True, False, True]) == [(1, 2), (4, 1)]
    assert C.runs([True, True]) == [(0, 2)] and C.runs([False, False]) == [] and C.runs([]) == []


def test_percentiles_leave_out_what_is_missing():
    found = C.percentiles([1., None, 3., float('nan'), 5.])
    assert found['n'] == 3 and found['mean'] == 3. and found['least'] == 1. and found['most'] == 5. and found['p50'] == 3.
    assert C.percentiles([None]) is None


def _made_up():
    """Two cars over 40 s. The SUMO car cruises on a main lane, stands for 5 s, changes lane within its way; the
    policy car leaves a lane that gives way (a merge at 20 m/s), brakes hard twice and is on a junction for 1 s."""
    steps = 400
    names = ['main_0', 'main_1', 'ramp_0', 'next_0']
    tables = dict(names=names, edge=np.array([0, 0, 1, 2]), gives_way=np.array([False, False, True, False]),
                  main=np.array([True, True, False, True]))
    speed = np.zeros((steps, 2), np.float32)
    accel = np.zeros((steps, 2), np.float32)
    lane = np.zeros((steps, 2), np.int16)
    speed[:, 0] = 25.
    speed[100:150, 0] = 0.                       # stands for 5 s on main_0
    lane[200:, 0] = 1                            # then a lane change within the way
    speed[:, 1] = 20.
    lane[:150, 1] = 2
    lane[150:160, 1] = -1                        # the junction
    lane[160:, 1] = 3
    accel[50:53, 1] = -5.
    accel[300:302, 1] = -4.5
    extra = dict(distance={'agent_0': 8000., 'sumo_0': 8750.}, gaps={'sumo_0': [1.5, .4, 2.5]}, contacts={},
                 drivers={'sumo_0': dict(driver_type='native_balanced', speed_draw=1.07)},
                 policy={'agent_0': dict(steps=steps, override=3, safety=1)},
                 lane_at=lambda j, i: names[lane[i, j]])
    return ['sumo_0', 'agent_0'], {'agent_0'}, speed, accel, lane, tables, extra


def test_a_cars_line_counts_its_stands_braking_lane_changes_and_merges():
    ids, ours, speed, accel, lane, tables, extra = _made_up()
    sumo, policy = C.car_rows(ids, ours, speed, accel, lane, tables, extra)
    assert set(C.CAR_FIELDS) >= set(sumo) and set(C.CAR_FIELDS) >= set(policy)
    assert (sumo['who'], sumo['driver_type'], sumo['speed_draw']) == ('sumo', 'native_balanced', 1.07)
    assert sumo['stood_s'] == 5. and sumo['longest_stand_s'] == 5. and sumo['stands'] == 1
    assert sumo['longest_stand_lane'] == 'main_0' and sumo['longest_stand_t'] == 10.
    assert sumo['lane_changes'] == 1 and sumo['merges'] == 0 and sumo['merge_mph'] is None and sumo['ways'] == 1
    assert abs(sumo['mean_mph'] - 25. * 350 / 400 * C.MPH) < .01 and abs(sumo['cruise_mph'] - 25. * C.MPH) < .01
    assert (sumo['gap_samples'], sumo['median_gap_s'], sumo['least_gap_s'], sumo['gaps_under_half_s']) == (3, 1.5, .4, 1)
    assert sumo['hard_brake_events'] == 0 and 'guard_steps' not in sumo
    assert (policy['who'], policy['driver_type']) == ('policy', 'controlled')
    assert policy['merges'] == 1 and policy['lane_changes'] == 0 and policy['ways'] == 2
    assert abs(policy['merge_mph'] - 20. * C.MPH) < .01 and policy['slowest_merge_mph'] == policy['merge_mph']
    assert policy['hard_brake_steps'] == 5 and policy['hard_brake_events'] == 2 and policy['stood_s'] == 0.
    assert policy['guard_steps'] == 3 and policy['safety_guard_steps'] == 1 and policy['jerk_over_10'] == 4
    assert policy['distance_m'] == 8000. and policy['median_gap_s'] is None


def _mark(**changed):
    return dict(dict(cars=2, same_cars=True, added=0, removed=0, contacts=0, teleports=0, standing_over_30s=0), **changed)


def test_the_checks_hold_on_a_clean_run_and_each_fails_on_its_own_fault():
    ids, ours, speed, accel, lane, tables, extra = _made_up()
    rows = C.car_rows(ids, ours, speed, accel, lane, tables, extra)
    clean = C.judge([_mark(), _mark()], rows, decisions=400, steps=400)
    assert set(clean) == set(C.CHECKS) and all(c['holds'] for c in clean.values())
    failing = lambda found: {name for name, c in found.items() if not c['holds']}
    assert failing(C.judge([_mark(), _mark(removed=1)], rows, 400, 400)) == {'same_cars'}
    assert failing(C.judge([_mark(same_cars=False), _mark()], rows, 400, 400)) == {'same_cars'}
    assert failing(C.judge([_mark(), _mark(contacts=2)], rows, 400, 400)) == {'no_contact'}
    assert failing(C.judge([_mark(), _mark(teleports=1)], rows, 400, 400)) == {'no_teleport'}
    assert failing(C.judge([_mark(standing_over_30s=4), _mark()], rows, 400, 400)) == {'none_standing'}
    assert failing(C.judge([_mark(), _mark()], rows, 399, 400)) == {'every_policy_car_decides'}
    crawl = [dict(rows[0], mean_mph=9.), rows[1]]
    assert failing(C.judge([_mark(), _mark()], crawl, 400, 400)) == {'every_car_moves'}
    behind = [rows[0], dict(rows[1], mean_mph=rows[0]['mean_mph'] - 6.)]
    assert failing(C.judge([_mark(), _mark()], behind, 400, 400)) == {'policy_no_slower'}
    # a scene of one kind of car only (the share slider at 0% or 100%) has nothing to compare
    for who in ('policy', 'sumo'):
        one = [row for row in behind if row['who'] == who]
        found = C.judge([_mark(), _mark()], one, 400 if who == 'policy' else 0, 400)
        assert found['policy_no_slower']['holds'] and found['policy_no_slower']['found'] == 'one kind of car only'


def test_the_summary_spreads_each_kind_of_car_and_names_the_worst():
    ids, ours, speed, accel, lane, tables, extra = _made_up()
    rows = C.car_rows(ids, ours, speed, accel, lane, tables, extra)
    spread, worst = C.summarize(rows)
    assert spread['policy']['mean_mph']['n'] == 1 and spread['sumo']['longest_stand_s']['most'] == 5.
    assert spread['sumo']['guard_steps'] is None and spread['policy']['guard_steps']['most'] == 3.
    assert worst['longest_stand_s'][0]['car'] == 'sumo_0' and worst['mean_mph'][0]['car'] == 'agent_0'
    assert [r['car'] for r in worst['guard_steps']] == ['agent_0']


def test_the_pictures_are_drawn_from_the_runs_numbers(tmp_path):
    pytest.importorskip('PIL')
    from PIL import Image
    from experiments import la_sandbox_pictures as P
    ids, ours, speed, accel, lane, tables, extra = _made_up()
    rows = C.car_rows(ids, ours, speed, accel, lane, tables, extra)
    summary = dict(total=2, policy=1, minutes=.67, seed=1, of_real_time=.5)
    shapes = {'main_0': [(0., 0.), (1000., 0.)], 'ramp_0': [(0., -200.), (1000., 0.)]}
    places = [(1., {'sumo_0': (100., 0., 0.), 'agent_0': (500., -100., 20.)})]
    paths = P.maps(tmp_path, places, shapes, ours, size=400)
    P.charts(tmp_path / 'charts.png', rows, summary)
    P.worst(tmp_path / 'worst.png', rows, speed, ids, summary)
    assert [p.name for p in paths] == ['map-01.png']
    image = Image.open(paths[0]).convert('RGB')
    colours = {colour for _, colour in image.getcolors(maxcolors=1 << 20)}
    assert P.STANDING in colours and P.ROAD in colours             # the standing car is marked, the road is drawn
    for name in ('charts.png', 'worst.png'):
        assert Image.open(tmp_path / name).size[0] == 1800

"""The SUMO-base sweep runner and the per-car ledger: unit tests without SUMO, and one short run of the LA model."""
import csv
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments import share_sweep as SW                         # noqa: E402
from experiments import sumo_sweep as SS                          # noqa: E402
from traffic import car_ledger as CL                              # noqa: E402


class FakeConn:
    """Cars with a scripted speed, acceleration and fuel rate per step."""

    def __init__(self, script):
        self.script, self.i, self.hit = script, 0, []
        self.vehicle = SimpleNamespace(
            getIDList=lambda: sorted(self.script), getSpeed=lambda c: self.script[c][self.i][0],
            getAcceleration=lambda c: self.script[c][self.i][1], getFuelConsumption=lambda c: self.script[c][self.i][2])
        self.simulation = SimpleNamespace(getCollidingVehiclesIDList=lambda: self.hit, getCollisions=lambda: [])


def test_ledger_counts_both_thresholds_jerk_fuel_and_the_trip():
    # 10 steps at 20 m/s; one brake at -3.2 (step 3), one at -4.6 (step 6); 1,000 mg/s
    acc = [0., 0., 0., -3.2, 0., 0., -4.6, 0., 0., 0.]
    conn = FakeConn({'a': [(20., x, 1000.) for x in acc], 'b': [(10., 0., 500.)] * 10})
    led = CL.CarLedger(conn, {'a': 'sandbox_0', 'b': 'sandbox_1'}, treated=['a'], measure_from_s=.5)
    for i in range(10):
        conn.i = i
        if i == 6:
            conn.hit = ['a', 'b']
        elif i == 7:
            conn.hit = []
            led.trip_done('a')                     # the trip ended after step 6: steps 0..6 are the trip
        led.tick(round(.1 * (i + 1), 1))
    rows = {r['car']: r for r in led.table()}
    a, b = rows['a'], rows['b']
    assert a['steps'] == 6 and b['steps'] == 6                      # window: t >= 0.5, steps 4..9
    assert a['hard_brakes_3'] == 1 and a['hard_brakes_4_5'] == 1    # -4.6 only (the -3.2 was before the window)
    assert a['jerk_over_10'] == 3 and a['trip_jerk_over_10'] == 3    # window: out of -3.2, into and out of -4.6
    assert a['distance_m'] == pytest.approx(12.) and a['fuel_mg'] == pytest.approx(600.)
    assert a['trip_done'] == 1 and a['trip_s'] == pytest.approx(.7) and a['trip_hard_brakes_3'] == 2
    assert a['trip_fuel_mg'] == pytest.approx(700.) and b['trip_done'] == 0 and b['trip_s'] == pytest.approx(1.)
    assert a['l_per_100km'] == pytest.approx(600. / 1000. / CL.PETROL_G_PER_L / .012 * 100., rel=1e-3)
    s = led.summary()
    assert s['collisions'] == 1 and s['collision_events'][0]['cars'] == ['a', 'b']
    assert s['hivemind']['cars'] == 1 and s['regular']['cars'] == 1 and s['all']['car_steps'] == 12
    assert s['hivemind']['hard_brakes_per_1k'] == s['hivemind']['hard_brakes_4_5_per_1k']   # FleetSafety's name
    assert [r['slot'] for r in led.table()] == ['sandbox_0', 'sandbox_1']


def test_matched_compares_the_same_places_and_only_trips_done_in_both():
    def row(slot, fuel, done, trip_fuel):
        return dict(slot=slot, steps=100, distance_m=1000., fuel_mg=fuel, mean_speed_m_s=10., accel_work_m2_s2=0.,
                    brake_work_m2_s2=0., hard_brakes_3=0, hard_brakes_4_5=0, jerk_over_10=0, peak_decel_m_s2=0.,
                    standing_steps=0, trip_done=done, trip_s=50., trip_m=500., trip_fuel_mg=trip_fuel,
                    trip_hard_brakes_3=0, trip_hard_brakes_4_5=0, trip_jerk_over_10=0)
    base = [row('s_0', 50000., 1, 20000.), row('s_1', 60000., 1, 30000.), row('s_2', 70000., 0, 0.)]
    run = [row('s_0', 40000., 1, 10000.), row('s_1', 60000., 0, 30000.), row('s_2', 70000., 1, 1.)]
    b, r, n = CL.matched(base, run, ['s_0', 's_1', 's_9'])
    assert n == 2 and b['l_per_100km'] > r['l_per_100km'] and b['km'] == r['km'] == 2.
    tb, tr, tn = CL.matched(base, run, trips=True)
    assert tn == 1 and tb['fuel_g'] == 20. and tr['fuel_g'] == 10.     # only s_0 finished in both


def test_ledger_scores_every_leg_and_pairs_the_same_legs(tmp_path):
    conn = FakeConn({'a': [(20., 0., 1000.)] * 4 + [(20., -5., 1000.)] + [(20., 0., 2000.)] * 5})
    led = CL.CarLedger(conn, {'a': 'sandbox_0'}, treated=['a'], measure_from_s=0.)
    led.leg_start('a', 0)                          # before the first reading, as GoalLegs starts leg 0
    for i in range(10):
        conn.i = i
        led.tick(round(.1 * (i + 1), 1))
        if i == 4:                                 # leg 0 ends after step 4, leg 1 starts at once
            led.leg_end('a', 0)
            led.trip_done('a')
            led.leg_start('a', 1)
    led.leg_end('a', 1)
    led.trip_done('a')                             # a second call changes nothing
    assert led.leg_rows[('a', 0)]['fuel_mg'] == pytest.approx(500.) and led.leg_rows[('a', 0)]['hard_brakes_4_5'] == 1
    assert led.leg_rows[('a', 0)]['peak_decel_m_s2'] == -5. and led.leg_rows[('a', 1)]['peak_decel_m_s2'] == 0.
    assert led.leg_rows[('a', 1)]['fuel_mg'] == pytest.approx(1000.) and led.leg_rows[('a', 1)]['hard_brakes_3'] == 0
    assert led.table()[0]['trip_fuel_mg'] == pytest.approx(500.) and led.table()[0]['fuel_mg'] == pytest.approx(1500.)
    log = [dict(car='a', leg=str(k), status='arrived', counted=str(k), excluded_by='', start_t='0', end_t='1',
                travel_s='50', freeflow_s='40', delay_s='10', tti='1.25', route_m='1000', distance_m='1000',
                missed_splits='0', reroutes='0', lane_changes='0', first_split_notice_m='', first_split_lanes='0',
                goal_edge='e', goal_pos='1') for k in (0, 1)]
    rows = led.write_legs(tmp_path, log)
    with open(tmp_path / 'leg_ledger.csv', encoding='utf-8') as f:
        back = list(csv.DictReader(f))
    assert [r['leg'] for r in back] == ['0', '1'] and back[1]['slot'] == 'sandbox_0' and back[1]['treated'] == '1'
    score = CL.leg_score(back)
    assert score['legs'] == 1 and score['travel_s_mean'] == 50. and score['fuel_g'] == 1.     # leg 0 is not counted
    faster = [dict(r, travel_s='45', delay_s='5') for r in back]
    b, r, n = CL.matched_legs(back, faster)
    assert n == 1 and b['travel_s_mean'] == 50. and r['travel_s_mean'] == 45.
    assert CL.matched_legs(back, faster, slots={'sandbox_9'})[2] == 0 and len(rows) == 2


def test_arms_and_cells():
    arms = SS.arm_table(['wave=mod:Wave', 'both=mod:A+mod:B', 'off2=off'], behaviour='x:Y')
    assert arms['hive-off'] is None and arms['hive'] == 'x:Y' and arms['both'] == 'mod:A+mod:B' and arms['off2'] is None
    with pytest.raises(ValueError):
        SS.arm_table(['none=mod:X'])
    c = SS.cells([600, 1000], range(1, 4), (0, 25, 100), ('hive-off', 'hive'))
    assert len(c) == 2 * 3 * (1 + 2 * 2)
    assert sum(1 for x in c if x[2] == 0) == 6 and all(x[3] == 'none' for x in c if x[2] == 0)
    assert SS.cell_dir('t', 600, 2, 80, 'hive').parts[-4:] == ('n0600', 'seed-02', 'p080', 'hive')
    assert SS.ms_per_step(1200, {600: 30.}) == 60. and SS.ms_per_step(600, {600: 30., 1000: 50.}) == 30.
    assert SS.cost(c, 15., 4, {600: 36., 1000: 36.})['cpu_hours'] == pytest.approx(len(c) * 9000 * .036 / 3600., abs=.06)


def test_assignment_is_nested_over_every_place():
    slots = [f'sandbox_{k}' for k in range(600)]
    ranking = SW.nested_treated(slots, 5, len(slots))
    prev = set()
    for share in (0, 10, 25, 50, 80, 100):
        k = SW.treated_count(share, 600)
        got = set(ranking[:k])
        assert len(got) == k == math.floor(share / 100 * 600 + .5) and prev <= got
        prev = got
    assert prev == set(slots)                                         # 100% is every car on the SUMO base


def test_a_layer_sees_only_the_treated_cars():
    made = []

    class Layer:
        def __init__(self, env, legs, seed):
            made.append((sorted(legs.hive), sorted(legs.all_cars), legs.lanes_ahead('a'), seed))

    sys.modules['fake_layer_mod'] = SimpleNamespace(Layer=Layer)
    legs = SimpleNamespace(hive=frozenset('abc'), lanes_ahead=lambda car: {0: car})
    layers = SS.build_layers('fake_layer_mod:Layer+fake_layer_mod:Layer', None, legs, 7, ['a'])
    assert len(layers) == 2 and made[0] == (['a'], ['a', 'b', 'c'], {0: 'a'}, 7)
    assert SS.build_layers(None, None, legs, 7, ['a']) == [] and SS.build_layers('fake_layer_mod:Layer', None, legs, 7, []) == []


def test_settings_changed_counts_cars_and_settings():
    before = {'a': ('t', 1.0, 2.6), 'b': ('t', 1.0, 2.6), 'c': ('t', 1.0, 2.6)}
    after = {'a': ('t', 0.6, 2.6), 'b': ('t', 1.0, 2.6), 'c': ('t', 1.0, 2.0)}
    ch = SS.settings_changed(before, after, {'a'})
    assert ch == dict(hivemind=1, regular=1, settings={'tau': 1, 'accel': 1})


@pytest.mark.timeout(600)
def test_cells_on_the_la_model_pair_and_hive_off_drives_as_share_zero(monkeypatch, request):
    pytest.importorskip('libsumo')
    import os
    import shutil
    # the environment only writes under the project's outputs folder
    tmp_path = SS.ROOT / 'outputs' / f'pytest-sumo-sweep-{os.getpid()}'
    request.addfinalizer(lambda: shutil.rmtree(tmp_path, ignore_errors=True))
    monkeypatch.setattr(SS, 'OUT', tmp_path)
    dirs = {}
    for share, arm in ((0, 'none'), (50, 'hive-off'), (50, 'hive')):
        d = dirs[arm] = SS.cell_dir('t', 120, 1, share, arm)
        s = SS.run_cell(1, share, arm, d, total=120, minutes=3., measure_from_s=20.)
        assert s['arm'] == arm and s['burden']['requests'] == 120 and s['burden']['comparison_valid']
        assert s['treated'] == (60 if share else 0)
    burden = {k: json.loads((d / 'burden.json').read_text()) for k, d in dirs.items()}
    assert len({b['inputs_sha'] for b in burden.values()}) == 1          # same places, starts, goals, ranking
    assert SS.same_driving(dirs['none'], dirs['hive-off'])               # an untouched SUMO car: the A/A arm
    for d in dirs.values():
        row, problems, _flags = SS.cell_checks(d, tmp_path / 't')
        assert not problems and row['ok'] == 1
    off = json.loads((dirs['hive-off'] / 'run.json').read_text())
    # every car drives to goal after goal; no goal given on the road falls short of the notice before a split
    rule = off['goal_rule']
    assert rule['goal_m'] == [2000., 8000.] and rule['notice_m'] == [1000., 500.]
    assert rule['later_goal_fallbacks'] == 0 and rule['driven_legs_short_of_notice'] == 0
    with open(dirs['hive-off'] / 'leg_ledger.csv', encoding='utf-8') as f:
        leg_rows = list(csv.DictReader(f))
    assert len({r['slot'] for r in leg_rows}) == 120 and off['legs_driven'] == len(leg_rows) >= 120
    # the ledger's metres can fall under a metre short of the draw's (1,999.6 m seen on net-03 and net-04)
    assert all(1999. <= float(r['route_m']) <= 8001. for r in leg_rows if int(r['leg']) >= 1)
    assert all(r['fuel_mg'] != '' for r in leg_rows)
    assert off['driver_settings_changed'] == dict(hivemind=0, regular=0, settings={}) and off['layers'] == []
    hive = json.loads((dirs['hive'] / 'run.json').read_text())
    assert hive['layers'] == ['sumo-hive-v01'] and hive['safety']['hivemind']['cars'] == 60
    treated = set(json.loads((dirs['hive'] / 'treated.json').read_text()))
    assert treated == set(json.loads((dirs['hive'] / 'assignment.json').read_text())['ranking'][:60])
    with open(dirs['hive'] / 'car_ledger.csv', encoding='utf-8') as f:
        ledger = list(csv.DictReader(f))
    assert {r['slot'] for r in ledger if r['treated'] == '1'} == treated and len(ledger) == 120
    SS.cmd_collect(SimpleNamespace(tag='t'))
    with open(tmp_path / 't' / 'cells.csv', encoding='utf-8') as f:
        cells = {r['arm']: r for r in csv.DictReader(f)}
    assert float(cells['hive-off']['vs0_D_s_per_request']) == 0. and cells['hive']['vsoff_treated_places'] == '60'


def test_run_builds_the_shared_network_once_before_any_cell_starts(monkeypatch, tmp_path):
    """Cells started side by side on a fresh copy each built the network files and read each other's half-written
    ones: `run` builds them first, in a process started as a cell's is, and only when a cell is left to run."""
    monkeypatch.setattr(SS, 'OUT', tmp_path)
    started = []

    class Cell:
        def __init__(self, cmd, **kw):
            started.append(('cell', cmd, kw['env']))

        def poll(self):
            return 0

        def wait(self):
            return 0

    monkeypatch.setattr(SS.subprocess, 'run', lambda cmd, **kw: started.append(('prepare', cmd, kw['env'])))
    monkeypatch.setattr(SS.subprocess, 'Popen', Cell)
    monkeypatch.setattr(SS, 'cmd_check', lambda a, fail=True: None)
    a = SimpleNamespace(totals=[120], seeds=1, shares=[0, 50], arms=['hive-off', 'hive'], jobs=3, tag='t',
                        minutes=1., legs=SS.LEGS, measure_from=10., goal_km=list(SS.GOAL_KM),
                        goal_notice=[str(x) for x in SS.GOAL_NOTICE_M], drivers=SS.DRIVERS, behaviour=None,
                        arm_spec=[], verbose=False)
    SS.cmd_run(a)
    assert [kind for kind, _, _ in started] == ['prepare', 'cell', 'cell', 'cell']
    assert started[0][1][-1] == 'prepare' and all(env == started[0][2] for _, _, env in started)
    for total, seed, share, arm in SS.cells(a.totals, [1], a.shares, a.arms):
        (SS.cell_dir('t', total, seed, share, arm) / 'run.json').write_text('{}', encoding='utf-8')
    started.clear()
    SS.cmd_run(a)
    assert started == []

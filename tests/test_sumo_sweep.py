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


def test_arms_and_cells():
    arms = SS.arm_table(['wave=mod:Wave', 'both=mod:A+mod:B', 'off2=off'], behaviour='x:Y')
    assert arms['hive-off'] is None and arms['hive'] == 'x:Y' and arms['both'] == 'mod:A+mod:B' and arms['off2'] is None
    with pytest.raises(ValueError):
        SS.arm_table(['none=mod:X'])
    c = SS.cells([600, 1000], range(1, 4), (0, 25, 100), ('hive-off', 'hive'))
    assert len(c) == 2 * 3 * (1 + 2 * 2)
    assert sum(1 for x in c if x[2] == 0) == 6 and all(x[3] == 'none' for x in c if x[2] == 0)
    assert SS.cell_dir('t', 600, 2, 80, 'hive').parts[-4:] == ('n0600', 'seed-02', 'p080', 'hive')
    assert SS.ms_per_step(1200, {600: 30.}) == 60. and SS.ms_per_step(600, {}) is None
    assert SS.cost(c, 15., 4, {})['cpu_hours'] is None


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
        s = SS.run_cell(1, share, arm, d, total=120, minutes=1., measure_from_s=20.)
        assert s['arm'] == arm and s['burden']['requests'] == 120 and s['burden']['comparison_valid']
        assert s['treated'] == (60 if share else 0)
    burden = {k: json.loads((d / 'burden.json').read_text()) for k, d in dirs.items()}
    assert len({b['inputs_sha'] for b in burden.values()}) == 1          # same places, starts, goals, ranking
    assert SS.same_driving(dirs['none'], dirs['hive-off'])               # an untouched SUMO car: the A/A arm
    for d in dirs.values():
        row, problems, _flags = SS.cell_checks(d, tmp_path / 't')
        assert not problems and row['ok'] == 1
    off = json.loads((dirs['hive-off'] / 'run.json').read_text())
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

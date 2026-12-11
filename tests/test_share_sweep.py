"""Share sweep and window burden: the parts that need no SUMO run."""
import math

import pytest
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from experiments import share_sweep as SW                       # noqa: E402
from traffic.window_burden import WindowBurden, paired          # noqa: E402


def test_assignment_is_nested_and_exact():
    eligible = [f'sandbox_{k}' for k in range(200)]
    prev = set()
    for share in (0, 10, 25, 50, 75, 100):
        k = SW.treated_count(share, 200)
        got = SW.nested_treated(eligible, 3, k)
        assert len(got) == k == math.floor(share / 100 * 200 + .5)
        assert prev <= set(got)
        prev = set(got)
    assert SW.nested_treated(eligible, 3, 50) != SW.nested_treated(eligible, 4, 50)
    assert SW.nested_treated(eligible[:10], 3, 50) == SW.nested_treated(eligible[:10], 3, 10)   # capped


def test_cells_share_zero_once_per_seed():
    c = SW.cells(range(1, 3), (0, 25, 100), SW.ARMS)
    assert len(c) == 2 * (1 + 2 * len(SW.ARMS))
    assert sum(1 for x in c if x[1] == 0) == 2


class FakeConn:
    def __init__(self):
        self.on = set()
        self.vehicle = SimpleNamespace(getIDList=lambda: sorted(self.on))
        self.simulation = SimpleNamespace(getStartingTeleportIDList=lambda: [], getEndingTeleportIDList=lambda: [])


def test_window_burden_counts_unfinished_and_never_placed(tmp_path):
    rows = [dict(slot='sandbox_0', vehicle_id='agent_0'), dict(slot='sandbox_1', vehicle_id='sumo_1'),
            dict(slot='sandbox_2', vehicle_id='refused:sandbox_2')]
    conn = FakeConn()
    conn.on = {'agent_0', 'sumo_1'}
    wb = WindowBurden(rows, placed=['agent_0', 'sumo_1'], treated=['agent_0'], legs=2)
    leg = lambda k: SimpleNamespace(leg=k, end_t=1.)
    for t10 in range(1, 101):
        t = t10 / 10
        if t10 == 30:
            wb.on_leg('end', 'agent_0', leg(0))          # first goal: not the trip's end
        if t10 == 41:
            wb.on_leg('end', 'agent_0', leg(1))          # second goal: done, stamped at the next whole second (5 s)
        wb.tick(t, conn)
    s = wb.close(10., tmp_path)
    # agent_0: 5 s; sumo_1: unfinished, 10 s; the refused car: never entered, 10 s
    assert s['J_s'] == 25. and s['B_s'] == 30. and s['requests'] == 3
    assert s['completed'] == 1 and s['waiting'] == 1 and s['active'] == 1
    assert s['J_treated_s'] == 5. and s['J_untreated_s'] == 20.
    base = dict(s, J_s=28.)
    assert s['checks']['states'] == {'finished': 1, 'on_road': 1, 'waiting_to_enter': 1}
    c = paired(base, s)
    assert math.isclose(c['D_s_per_request'], 1.) and math.isclose(c['x'], .1)


def test_ledger_rows_reconcile_and_rescore_at_a_shorter_window(tmp_path):
    import csv
    from traffic.window_burden import burden_at, inputs_hash
    rows = [dict(slot=f'sandbox_{k}', vehicle_id=f'sumo_{k}') for k in range(3)]
    conn = FakeConn()
    conn.on = {'sumo_0', 'sumo_1', 'sumo_2'}
    wb = WindowBurden(rows, placed=conn.on, treated=(), legs=1, inputs=dict(seed=1), labels=dict(arm='none', share=0))
    for t10 in range(1, 201):
        if t10 == 41:
            wb.on_leg('end', 'sumo_0', SimpleNamespace(leg=0, end_t=4.1))
        if t10 == 151:
            wb.on_leg('end', 'sumo_1', SimpleNamespace(leg=0, end_t=15.1))
        wb.tick(t10 / 10, conn)
    s = wb.close(20., tmp_path)
    assert s['checks']['finished'] == 2 and s['checks']['outstanding'] == 1 and s['checks']['J_matches']
    assert s['J_s'] == 5 + 16 + 20 and s['inputs_sha'] == inputs_hash(dict(seed=1))
    with open(tmp_path / 'trips.csv') as f:
        trips = list(csv.DictReader(f))
    assert {r['state'] for r in trips} == {'finished', 'on_road'} and trips[0]['arm'] == 'none'
    assert burden_at(trips, 20.) == s['J_s']
    assert burden_at(trips, 10.) == 5 + 10 + 10          # at 10 s only the first had finished


def test_pairs_with_different_inputs_are_refused():
    import pytest
    base = dict(cohort_sha='a', H_s=10., inputs_sha='x', J_s=10., requests=2, B_s=20.)
    with pytest.raises(ValueError):
        paired(base, dict(base, inputs_sha='y'))


def test_fleet_safety_counts_hard_braking_jerk_and_collisions_by_kind():
    from traffic.sweep_safety import FleetSafety
    accel = {'agent_0': [0., -5., -5.], 'sumo_1': [0., 0., -1.]}
    hits = [[], [], ['agent_0', 'sumo_1']]
    step = {'k': 0}
    conn = SimpleNamespace(
        vehicle=SimpleNamespace(getIDList=lambda: ['agent_0', 'sumo_1'],
                                getAcceleration=lambda car: accel[car][step['k']], getSpeed=lambda car: 10.),
        simulation=SimpleNamespace(getCollidingVehiclesIDList=lambda: hits[step['k']]))
    s = FleetSafety(conn, ['agent_0'])
    for k in range(3):
        step['k'] = k
        s.tick(.1 * k)
    out = s.summary()
    assert out['collisions'] == 1 and out['collision_events'][0]['cars'] == ['agent_0', 'sumo_1']
    assert out['hivemind']['hard_brakes'] == 2 and out['hivemind']['jerk_over_10'] == 1
    assert out['hivemind']['peak_decel_m_s2'] == -5.
    assert out['regular']['hard_brakes'] == 0 and out['regular']['jerk_over_10'] == 0
    assert out['regular']['car_steps'] == 3


def test_plain_arm_is_the_rule_driver_without_layers():
    hive = dict(calls=True, gaps={'x': 1})
    box = SimpleNamespace(driver=SimpleNamespace(hive=hive), env=SimpleNamespace(), agents_all=['agent_0'])
    SW.apply_arm(box, SW.PLAIN)
    assert hive['calls'] is False and hive['gaps'] is None and box.env.hive_radio_off is False
    assert SW.PLAIN not in SW.ARMS          # a reference for the smoke test, not a sweep arm


def test_report_splits_worse_off_by_group_and_gives_a_seed_interval(tmp_path, monkeypatch):
    """The report pairs each cell with its seed's share 0 and splits 'worse off' by treated/untreated and by
    ramp/mainline start; the summary's interval uses the seed as the unit (Student t)."""
    import argparse
    import csv
    import json
    monkeypatch.setattr(SW, 'OUT', tmp_path)
    burden = dict(cohort_sha='c', H_s=60., inputs_sha='i', requests=4, B_s=240., comparison_valid=True,
                  treated_share=.5, completed=4)
    base_b = {'s_0': 10., 's_1': 20., 's_2': 30., 's_3': 40.}
    for seed, shift in ((1, 1.), (2, 3.)):
        cells = {('p000', 'none'): (base_b, []), ('p050', 'hive'): ({'s_0': 10. + shift, 's_1': 20., 's_2': 29., 's_3': 40.}, ['s_0', 's_1'])}
        for (p, arm), (b, treated) in cells.items():
            d = tmp_path / 'tag' / f'seed-{seed:02d}' / p / arm
            d.mkdir(parents=True)
            with open(d / 'trips.csv', 'w', newline='') as f:
                w = csv.DictWriter(f, ['slot', 'b_s'])
                w.writeheader()
                w.writerows(dict(slot=k, b_s=v) for k, v in b.items())
            (d / 'burden.json').write_text(json.dumps(dict(burden, J_s=sum(b.values()),
                                                           J_per_request_s=sum(b.values()) / 4)))
            (d / 'treated.json').write_text(json.dumps(treated))
            (d / 'groups.json').write_text(json.dumps({'s_0': 'ramp', 's_1': 'mainline', 's_2': 'ramp', 's_3': 'mainline'}))
    SW.cmd_report(argparse.Namespace(tag='tag', alt=()))
    rows = list(csv.DictReader(open(tmp_path / 'tag' / 'cells.csv')))
    hive = [r for r in rows if r['arm'] == 'hive']
    assert [float(r['treated_worse_off']) for r in hive] == [.5, .5]        # s_0 worse, s_1 same
    assert [float(r['untreated_worse_off']) for r in hive] == [0., 0.]      # s_2 better, s_3 same
    assert [float(r['ramp_worse_off']) for r in hive] == [.5, .5]
    assert [float(r['mainline_worse_off']) for r in hive] == [0., 0.]
    summary = {r['arm']: r for r in csv.DictReader(open(tmp_path / 'tag' / 'summary.csv'))}
    # D per seed: (100 - 100) / 4 = 0 and (100 - 102) / 4 = -0.5; mean -0.25, sd .3536, t(1) = 12.706
    assert float(summary['hive']['D_ci95_low']) == pytest.approx(-.25 - 12.706 * .35355 / 2 ** .5, abs=.01)
    assert SW.t95(10) == 2.262 and SW.t95(25) == 2.064


def test_fleet_safety_reports_cars_standing_a_minute():
    """`check` missed a deadlock (two policy cars stopped for good, 42 queued behind): standing time is counted."""
    from traffic.sweep_safety import FleetSafety
    speed = {'agent_0': 0., 'sumo_1': 0.}
    conn = SimpleNamespace(
        vehicle=SimpleNamespace(getIDList=lambda: ['agent_0', 'sumo_1'], getAcceleration=lambda car: 0.,
                                getSpeed=lambda car: speed[car]),
        simulation=SimpleNamespace(getCollidingVehiclesIDList=lambda: []))
    s = FleetSafety(conn, ['agent_0'])
    for k in range(700):                       # 70 s
        if k == 300:
            speed['sumo_1'] = 5.               # the SUMO car moves off after 30 s
        s.tick(.1 * k)
    out = s.summary()
    assert out['hivemind']['cars_standing_over_60s'] == 1 and out['hivemind']['longest_stand_s'] >= 69.9
    assert out['regular']['cars_standing_over_60s'] == 0 and 29.9 <= out['regular']['longest_stand_s'] <= 30.1

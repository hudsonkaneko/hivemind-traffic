"""Physics plan v01, decision P-5 ("Split it"): the row 52 trace's settings, the server's per-wheel tick fields and the
offline force balance. No Isaac Sim, no SUMO."""
import inspect
import json

from experiments import physics_v01 as PV
from experiments import physics_v01_c3 as C
from experiments import physics_v01_c3_north as N
from experiments import physics_v01_row52 as T
from experiments import v16_benchmark as B
from scripts import physics_drive_server as server


def test_settings_are_as_approved():
    assert T.ROWS == (52,) and T.PHASE == 'physics-4' and T.PHASE not in (C.PHASE, N.PHASE)
    assert T.CAP_S == 90. and T.DRIVE_ESTIMATE_S <= T.CAP_S and T.CONTROLLER == 'c3'
    assert B.STUDY_RAISE_S == C.EARLIER_RAISES_S + C.RAISE_S          # no raise of its own
    assert T.OUT not in (C.OUT, N.OUT) and T.EVIDENCE not in (C.EVIDENCE, N.EVIDENCE)
    assert 'scripts/physics_drive_server.py' in T.SOURCES and 'experiments/physics_v01_row52.py' in T.SOURCES
    assert "C.drive_rows(resolved, sha, OUT, phase=PHASE" in inspect.getsource(T.run)
    assert 'PV._check_no_isaac()' in inspect.getsource(T.run) and 'PV._committed(SOURCES)' in inspect.getsource(T.run)


def test_the_server_logs_wheel_detail_only_with_the_tick_log():
    source = inspect.getsource(server.Server.advance)
    assert 'velocity=state[\'velocity\'], **self.wheel_detail()' in source
    assert source.index('if self.args.tick_log:') < source.index('self.wheel_detail()')
    rows = server.wheel_rows([dict(a=2.5, b=(1., 2., 3.)), dict(a=None)], dict(spin='a', force='b'))
    assert rows == dict(spin=[2.5, None], force=[[1., 2., 3.], None])


def _write(tmp_path, ticks, row=52):
    spec = dict(mass_kg=1800., wheel_radius_m=.4, wheels=4, wheel_moi_kg_m2=1., braked_wheels=4, driven_wheels=2)
    isaac = tmp_path / f'row{row:02d}' / 'isaac'
    isaac.mkdir(parents=True)
    (isaac / 'physics-report.json').write_text(json.dumps(dict(vehicle=dict(spec=dict(vehicle=spec)))))
    (isaac / 'physics-ticks.json').write_text(json.dumps(dict(ticks=ticks, wheel_paths=['FL', 'FR', 'RL', 'RR'])))


def _ticks(tire_x_total, spin_rr=None):
    """Flat road, 400 N*m of brake on each wheel (4,000 N), the car slowing at 3 m/s^2 from 20 m/s for 2 s."""
    rows = []
    for k in range(241):
        v = 20. - 3. * k / 120.
        spin = [v / .4] * 3 + [v / .4 if spin_rr is None else spin_rr]
        rows.append(dict(time=k / 120., speed=v, velocity=[v, 0., 0.], brake_nm=400., drive_nm=0., hold=False,
                         grade_used=0., wheel_spin_rad_s=spin, tire_long_slip=[-.01] * 4,
                         tire_force_n=[[tire_x_total / 4, 0., 0.]] * 4, tire_long_dir=[[1., 0., 0.]] * 4,
                         suspension_force_n=[[0., 0., 1800. * T.GRAVITY / 4]] * 4))
    return rows


def test_a_drag_carried_by_the_tires_is_the_tires(tmp_path):
    _write(tmp_path, _ticks(-5400.))
    found = T.force_balance(tmp_path, 52)
    one = found['per_second']['0']
    assert one['tires_along_n'] == -5400 and one['tires_longitudinal_n'] == -5400 and one['brake_ask_n'] == 4000
    assert abs(one['unexplained_n']) <= 1 and one['drag_beyond_brake_n'] == round(-3. * (1800 + 4 / .16) + 4000)
    assert found['verdict'] == 'the tires' and found['dragged_seconds'] == ['0', '1', '2'] and found['locked_wheel_ticks'] == 0


def test_a_drag_the_tires_do_not_carry_is_outside_them_and_a_locked_wheel_is_counted(tmp_path):
    _write(tmp_path, _ticks(-4000., spin_rr=0.))
    found = T.force_balance(tmp_path, 52)
    assert found['per_second']['0']['unexplained_n'] == -1400 and found['verdict'] == 'outside the tires'
    assert found['locked_wheel_ticks'] == 240 and found['per_second']['0']['rim_over_speed'][3] == 0.


def test_no_drag_is_not_reproduced_and_a_log_without_wheels_says_so(tmp_path):
    # the brake asks for all of it: 547.5 N*m on 4 wheels / 0.4 m = 5,475 N = (m + wheel inertia) * 3 m/s^2
    _write(tmp_path, [dict(t, brake_nm=547.5) for t in _ticks(-5400.)])
    assert T.force_balance(tmp_path, 52)['verdict'] == 'not reproduced'
    plain = [{k: v for k, v in t.items() if k not in ('tire_force_n',)} for t in _ticks(-5400.)]
    _write(tmp_path / 'x', plain)
    assert T.force_balance(tmp_path / 'x', 52) == dict(wheel_detail=False)


def _graph(maneuvering=False):
    from environments import highway_flow_rl_v14_physical_env as PE
    graph = object.__new__(PE.PhysicalEgoLaneGraph)
    graph.physical, graph.maneuvering = frozenset({'agent_0'}), (lambda agent: maneuvering)
    graph.adjacent = lambda lane, delta: ('sb2_1' if delta > 0 else None, True)
    return graph


def test_body_occupancy_keeps_a_centred_physics_car_in_its_lane_and_leaves_the_rest_to_v05():
    row52 = dict(id='agent_0', lane_id='sb2_0', lateral_position=.086, lane_width=3.66)     # row 52 at 4.8 s
    assert _graph().occupied_lanes(row52) == ['sb2_0']
    assert _graph().occupied_lanes(dict(row52, lateral_position=.95)) == ['sb2_0', 'sb2_1']   # body over the line
    assert _graph(maneuvering=True).occupied_lanes(row52) == ['sb2_0', 'sb2_1']             # a lane change: v05's rule
    assert _graph().occupied_lanes(dict(row52, id='main_14')) == ['sb2_0', 'sb2_1']          # other cars: v05's rule


def test_the_option_is_selectable_and_body_is_the_default_since_p6():
    import pytest
    from environments import highway_flow_rl_v14_physical_env as PE
    assert PE.EGO_OCCUPANCY == ('measured', 'body')
    assert inspect.signature(PE.HighwayFlowRLV14PhysicalEnv.__init__).parameters['ego_occupancy'].default == 'body'
    with pytest.raises(ValueError):
        PE.HighwayFlowRLV14PhysicalEnv(driver=None, ego_occupancy='centred')
    assert inspect.signature(PV.drive).parameters['env_kwargs'].default is None
    assert 'env_kwargs=env_kwargs' in inspect.getsource(C.drive_rows)


def test_the_fix_drive_has_its_own_phase_and_both_fit_the_study_time_left():
    assert T.FIX_PHASE == 'physics-5' and T.FIX_PHASE not in (T.PHASE, C.PHASE, N.PHASE)
    assert T.FIX_ENV == dict(ego_occupancy='body') and T.FIX_OUT not in (T.OUT, N.OUT)
    assert T.CAP_S + T.FIX_CAP_S <= 215.8                                  # study time left before P-5
    assert 'env_kwargs=FIX_ENV' in inspect.getsource(T.run_fix) and 'PV._check_no_isaac()' in inspect.getsource(T.run_fix)


def test_other_lane_limits_counts_decisions_bound_by_another_lane(tmp_path):
    import gzip
    folder = tmp_path / 'row52' / 'episodes' / 'k' / 'first' / 'e'
    folder.mkdir(parents=True)
    steps = [dict(time=4.8, agents=dict(agent_0=dict(flow_context=dict(
                 occupied_lanes=['sb2_0', 'sb2_1'], limiting_occupied_lane='sb2_1', corridors=dict(own=dict(lane_id='sb2_0')))))),
             dict(time=4.9, agents=dict(agent_0=dict(flow_context=dict(
                 occupied_lanes=['sb2_0'], limiting_occupied_lane='sb2_0', corridors=dict(own=dict(lane_id='sb2_0'))))))]
    with gzip.open(folder / 'actions.jsonl.gz', 'wt', encoding='utf-8') as handle:
        handle.write('\n'.join(json.dumps(s) for s in steps) + '\n')
    assert T.other_lane_limits(tmp_path, 52) == dict(decisions=2, two_lane_decisions=1, limited_by_other_lane=[4.8])
    assert T.other_lane_limits(tmp_path, 66) is None

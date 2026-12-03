"""Physics plan v01, decision P-6 ("Default fix, test tires"): the tire drives' settings, the server's tire option, the
offline tire measures, the stop rule's tire part and the reading. No Isaac Sim, no SUMO."""
import inspect
import json

import pytest

from experiments import physics_v01_c3 as C
from experiments import physics_v01_c3_north as N
from experiments import physics_v01_row52 as T
from experiments import physics_v01_tires as P6
from experiments import v16_benchmark as B
from scripts import physics_drive_server as server


def test_settings_are_as_approved():
    assert P6.ROWS == (66, 52, 11) and P6.PHASE == 'physics-6'
    assert P6.PHASE not in (C.PHASE, N.PHASE, T.PHASE, T.FIX_PHASE)
    assert P6.CAP_S == 125. and P6.CAP_S <= 155.2 and P6.CONTROLLER == 'c3'
    assert B.STUDY_RAISE_S == C.EARLIER_RAISES_S + C.RAISE_S          # no raise of its own
    assert P6.TIRE_STIFFNESS == 24525. and P6.PACKAGE_STIFFNESS == 5000.
    assert P6.SERVER_EXTRA == ('--tire-longitudinal-stiffness', '24525') and P6.ENV == dict(ego_occupancy='body')
    assert P6.OUT not in (C.OUT, N.OUT, T.OUT, T.FIX_OUT) and P6.EVIDENCE not in (C.EVIDENCE, N.EVIDENCE, T.EVIDENCE)
    assert P6.BEFORE == {66: N.OUT, 52: T.FIX_OUT, 11: C.OUT}
    assert 'experiments/physics_v01_tires.py' in P6.SOURCES and 'scripts/physics_drive_server.py' in P6.SOURCES
    source = inspect.getsource(P6.run)
    assert 'server_extra=SERVER_EXTRA, check=check' in source and 'env_kwargs=ENV' in source
    assert 'PV._check_no_isaac()' in source and 'PV._committed(SOURCES)' in source
    # the three drives fit by the stop rule: each later drive is budgeted at the larger of 62.5 s and the longest so far
    assert 2 * 23. + P6.DRIVE_ESTIMATE_S <= P6.CAP_S
    assert 'expected_clock_seconds=round(sum(earlier.values()), 1)' in inspect.getsource(P6.resolve)


def test_the_run_expects_each_rows_earlier_drive_time(monkeypatch):
    seconds = {66: 21.7, 52: 22.3, 11: 62.5}
    monkeypatch.setattr(P6.N, '_summaries', lambda folder, rows: {r: dict(seconds=seconds[r]) for r in rows})
    found = P6.before_seconds()
    assert found == {'66': 21.7, '52': 22.3, '11': 62.5} and sum(found.values()) <= P6.CAP_S
    monkeypatch.setattr(P6.N, '_summaries', lambda folder, rows: {})
    with pytest.raises(ValueError):
        P6.before_seconds()


def test_body_occupancy_is_the_physics_default():
    from environments import highway_flow_rl_v14_physical_env as PE
    assert inspect.signature(PE.HighwayFlowRLV14PhysicalEnv.__init__).parameters['ego_occupancy'].default == 'body'


def test_the_drive_loop_passes_server_options_and_runs_the_check():
    params = inspect.signature(C.drive_rows).parameters
    assert params['server_extra'].default == () and params['check'].default is None
    assert "extra=('--controller', CONTROLLER, '--tick-log', *server_extra)" in inspect.getsource(C._remote)
    source = inspect.getsource(C.drive_rows)
    assert '_remote(row, drive_out, server_extra)' in source and 'reason = check(row, drive_out)' in source


class _Attribute:
    def __init__(self, value):
        self.value = value

    def IsValid(self):
        return True

    def Get(self):
        return self.value

    def Set(self, value):
        self.value = value


class _Prim:
    def __init__(self, attributes):
        self.attributes = attributes

    def IsValid(self):
        return True

    def GetAttribute(self, name):
        return self.attributes.get(name)


class _Stage:
    def __init__(self, value=5000.):
        self.prims = {f'/V/Physics/{n}': _Prim({server.TIRE_LONGITUDINAL_STIFFNESS: _Attribute(value)})
                      for n in server.TIRES}

    def GetPrimAtPath(self, path):
        return self.prims.get(path)


def test_the_server_sets_the_tire_stiffness_in_the_stage_and_reads_it_back():
    stage = _Stage()
    assert server.tire_longitudinal_stiffness(stage, '/V/Physics') == dict(
        package=dict(FrontTire=5000., RearTire=5000.), used=dict(FrontTire=5000., RearTire=5000.), override=False)
    found = server.tire_longitudinal_stiffness(stage, '/V/Physics', 24525.)
    assert found == dict(package=dict(FrontTire=5000., RearTire=5000.), used=dict(FrontTire=24525., RearTire=24525.),
                         override=True)
    with pytest.raises(RuntimeError):
        server.tire_longitudinal_stiffness(_Stage(None), '/V/Physics', 24525.)
    source = inspect.getsource(server)
    assert "parser.add_argument('--tire-longitudinal-stiffness', type=float, default=None)" in source
    assert 'tire_longitudinal_stiffness=self.tire_longitudinal' in inspect.getsource(server.Server.build)


def _ticks(stiffness, n=600, chatter=False, speed=20.):
    rows = []
    for k in range(n):
        slip = .02 + (.015 if chatter and k % 2 else 0.)
        rows.append(dict(time=k / 120., velocity=[speed, 0., 0.], hold=False, tire_long_slip=[slip] * 4,
                         tire_force_n=[[stiffness * slip, 0., 0.]] * 4, tire_long_dir=[[1., 0., 0.]] * 4))
    return rows


def _write(folder, row, ticks, used=None):
    isaac = folder / f'row{row:02d}' / 'isaac'
    isaac.mkdir(parents=True)
    (isaac / 'physics-ticks.json').write_text(json.dumps(dict(ticks=ticks, wheel_paths=['FL', 'FR', 'RL', 'RR'])))
    tire = None if used is None else dict(package=dict(FrontTire=5000., RearTire=5000.),
                                          used=dict(FrontTire=used, RearTire=used), override=True)
    (isaac / 'physics-report.json').write_text(json.dumps(dict(scene=dict(tire_longitudinal_stiffness=tire))))


def test_tire_measures_read_the_force_to_slip_ratio_and_chatter(tmp_path):
    _write(tmp_path, 66, _ticks(24525.))
    found = P6.tire_measures(tmp_path, 66, 24525.)
    assert found['moving_ticks'] == 600 and found['ratio_outside'] == [] and found['ratio_wheels'] == 4
    assert found['wheels'][0]['force_over_slip_median'] == 24525 and found['wheels'][0]['chatter_ticks'] == 0
    assert found['chatter'] == [] and found['wheels'][0]['abs_slip_median'] == .02
    _write(tmp_path / 'b', 66, _ticks(24525., chatter=True))
    shaky = P6.tire_measures(tmp_path / 'b', 66, 24525.)
    assert shaky['chatter'] == [0, 1, 2, 3] and shaky['wheels'][0]['chatter_fraction'] > P6.CHATTER_FRACTION
    _write(tmp_path / 'c', 66, _ticks(24525., speed=3.))                  # below 5 m/s: nothing counted
    assert P6.tire_measures(tmp_path / 'c', 66, 24525.)['moving_ticks'] == 0
    assert P6.tire_measures(tmp_path / 'none', 66) is None


def test_the_stop_rule_passes_a_good_drive_and_stops_a_bad_one(tmp_path):
    _write(tmp_path, 66, _ticks(24000.), used=24525.)
    assert P6.check(66, tmp_path / 'row66') is None
    _write(tmp_path / 'soft', 66, _ticks(5000.), used=24525.)               # PhysX did not take it
    assert 'force-to-slip ratio' in P6.check(66, tmp_path / 'soft' / 'row66')
    _write(tmp_path / 'unset', 66, _ticks(24525.), used=None)
    assert 'did not report' in P6.check(66, tmp_path / 'unset' / 'row66')
    _write(tmp_path / 'wrong', 66, _ticks(24525.), used=5000.)
    assert 'did not report' in P6.check(66, tmp_path / 'wrong' / 'row66')
    _write(tmp_path / 'shaky', 66, _ticks(24525., chatter=True), used=24525.)
    assert 'chatter' in P6.check(66, tmp_path / 'shaky' / 'row66')


def _line(window, route, failures=()):
    gates = dict(passed=not failures, failures=list(failures))
    return dict(available=True, window_flags=window, route_flags=route, collisions=0, recorded=gates,
                rebaselined=gates)


def test_the_reading_says_help_hurt_or_no_clear_change():
    before = {66: _line(0, 16, ['per_car_route_comfort_or_control']), 52: _line(0, 15, ['per_car_route_comfort_or_control']),
              11: _line(6, 10, ['stable_merge'])}
    assert P6.verdict(before, {66: _line(0, 5), 52: _line(0, 9), 11: _line(2, 8)})['answer'] == 'stiffer tires help'
    assert P6.verdict(before, {66: _line(0, 20), 52: _line(0, 20), 11: _line(6, 20)})['answer'] == 'stiffer tires hurt'
    new = P6.verdict(before, {66: _line(0, 5), 52: _line(0, 5), 11: _line(0, 5, ['raw_request_jerk'])})
    assert new['answer'] == 'stiffer tires hurt' and new['new_gate_failures'] == {
        '11': dict(recorded=['raw_request_jerk'], rebaselined=['raw_request_jerk'])}
    assert P6.verdict(before, {66: _line(0, 14), 52: _line(0, 15), 11: _line(6, 10)})['answer'] == 'no clear change'
    assert P6.verdict(before, {66: _line(0, 5)})['answer'] == 'incomplete'


def test_the_amended_rest_step_counts_chatter_from_one_second_and_keeps_everything_else():
    assert P6.REST_ROWS == (52, 11) and P6.START_SKIP_S == 1. and P6.REST_OUT not in (P6.OUT, T.FIX_OUT, C.OUT)
    source = inspect.getsource(P6.run_rest)
    assert 'phase=PHASE' in source and 'check=check_rest' in source and 'server_extra=SERVER_EXTRA' in source
    assert 'PV._check_no_isaac()' in source and 'PV._committed(SOURCES)' in source
    assert "(OUT / 'charge.json').exists()" in source                 # only after row 66's run
    assert 'C.budget(PHASE, CAP_S)' in inspect.getsource(P6.resolve_rest)   # what is left of the same cap


def test_chatter_in_the_first_second_stops_only_the_rule_as_first_written(tmp_path):
    early = [dict(t, tire_long_slip=[.02 + (.015 if k % 2 and k < 100 else 0.)] * 4,
                  tire_force_n=[[24525. * (.02 + (.015 if k % 2 and k < 100 else 0.)), 0., 0.]] * 4)
             for k, t in enumerate(_ticks(24525., n=600))]                  # ticks 0-99: 0 to 0.83 s
    _write(tmp_path, 52, early, used=24525.)
    assert 'chatter' in P6.check(52, tmp_path / 'row52') and P6.check_rest(52, tmp_path / 'row52') is None
    found = P6.tire_measures(tmp_path, 52, 24525.)
    assert found['chatter'] == [0, 1, 2, 3] and found['chatter_after_start'] == []
    assert found['wheels'][0]['chatter_after_start_ticks'] == 0 and found['moving_ticks_after_start'] == 480
    _write(tmp_path / 'late', 52, _ticks(24525., chatter=True), used=24525.)  # chatter throughout
    assert 'from 1 s after spawn' in P6.check_rest(52, tmp_path / 'late' / 'row52')

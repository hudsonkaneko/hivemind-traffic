"""Physics plan v01 after decision P-4 ("yes, run C3 on the northbound rows"): the northbound C3 step's settings and
its reading over all 10 rows. No Isaac Sim, no SUMO."""
import inspect

from experiments import physics_v01 as PV
from experiments import physics_v01_c3 as C
from experiments import physics_v01_c3_north as N
from experiments import v16_benchmark as B


def test_settings_are_as_approved():
    assert N.ROWS == (10, 38, 52, 66) and set(N.ROWS) | {24} == set(PV.NORTHBOUND)
    assert N.PHASE == 'physics-3' and N.PHASE != C.PHASE and N.CONTROLLER == 'c3'
    assert N.CAP_S == 250. and N.DRIVE_ESTIMATE_S * len(N.ROWS) <= N.CAP_S
    assert B.STUDY_RAISE_S == C.EARLIER_RAISES_S + C.RAISE_S          # no raise of its own
    assert set(C.ROWS) | set(N.ROWS) == set(PV.ROWS) and len(PV.ROWS) == 10
    assert N.OUT != C.OUT and N.EVIDENCE != C.EVIDENCE and N.EVIDENCE != PV.EVIDENCE
    assert 'experiments/physics_v01_c3_north.py' in N.SOURCES and set(C.SOURCES) <= set(N.SOURCES)


def test_the_drives_go_through_the_c3_loop_with_its_own_phase_and_cap():
    source = inspect.getsource(N.run)
    assert 'C.drive_rows(resolved, sha, OUT, phase=PHASE' in source
    assert 'PV._check_no_isaac()' in source and 'PV._committed(SOURCES)' in source
    assert "extra=('--controller', CONTROLLER, '--tick-log')" in inspect.getsource(C._remote)
    assert 'C.budget(PHASE, CAP_S)' in inspect.getsource(N.resolve)


def drive(row, recorded=True, rebaselined=True, collisions=0, window=6, at_break=0):
    physics = dict(recorded=dict(passed=recorded, failures=[] if recorded else ['stable_merge']),
                   rebaselined=dict(passed=rebaselined, failures=[] if rebaselined else ['stable_merge']),
                   collisions=collisions)
    return dict(row=row, sides=dict(physics=physics),
                flags_at_breaks=dict(window_flags=window, window_flags_at_slope_change=at_break))


SUMO = {r: dict(recorded=True, rebaselined=True) for r in PV.ROWS}


def test_the_reading_counts_all_10_rows_apart_by_direction():
    drives = {r: drive(r) for r in PV.ROWS}
    drives[11] = drive(11, recorded=False, rebaselined=False, window=6, at_break=4)     # road
    drives[52] = drive(52, recorded=False, window=6, at_break=1)                        # driver or controller
    r = PV.reading(SUMO, drives)
    assert r['matches'] == dict(southbound=4, northbound=4)
    assert r['headline'].startswith('physics matches SUMO on 8 of 10 rows')
    assert r['per_row'][11]['cause'] == 'road' and r['per_row'][52]['cause'] == 'driver or controller'
    assert r['physics_only_rows'] == [11, 52] and r['road_rows'] == 1


def test_a_collision_never_matches_and_a_missing_drive_is_not_driven():
    drives = {r: drive(r) for r in PV.ROWS if r != 66}
    drives[38] = drive(38, collisions=1)
    r = PV.reading(SUMO, drives)
    assert r['per_row'][38]['status'] == 'differs' and r['per_row'][66]['status'] == 'not driven'
    assert r['matches']['northbound'] == 3

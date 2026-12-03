"""Physics plan v01, decision P-3 ("Yes, test C3"): the C3 runner's settings, server command and fixed reading.
No Isaac Sim, no SUMO."""
import inspect
from dataclasses import replace

from experiments import physics_v01_c3 as C
from experiments import v16_benchmark as B
from scripts import physics_drive_server as server
from traffic.physical_controller import CONTROLLERS


def test_settings_are_as_approved():
    assert C.ROWS == (11, 25, 39, 53, 67, 24) and C.PHASE == 'physics-2' and C.CONTROLLER == 'c3'
    assert C.CAP_S == 600. and C.RAISE_S == 571.7 and C.DRIVE_ESTIMATE_S * len(C.ROWS) <= C.CAP_S
    assert B.STUDY_RAISE_S == C.EARLIER_RAISES_S + C.RAISE_S
    assert CONTROLLERS['c3'] == replace(CONTROLLERS['c2'], speed_kp=20.)
    assert server.DEFAULT_CONTROLLER == 'c3'      # decision P-4


def test_the_server_is_asked_for_c3_and_the_tick_log():
    assert "extra=('--controller', CONTROLLER, '--tick-log', *server_extra)" in inspect.getsource(C._remote)
    assert "parser.add_argument('--tick-log', action='store_true')" in inspect.getsource(server.main)
    source = inspect.getsource(server.Server.advance)
    assert 'if self.args.tick_log:' in source


def line(row, passes, flags=4, jerk=3., collisions=0, failures=()):
    return dict(row=row, available=True, window_passes=passes, window_flags=flags, peak_abs_jerk=jerk,
                collisions=collisions, recorded=dict(passed=not failures, failures=list(failures)),
                rebaselined=dict(passed=not failures, failures=list(failures)))


C2 = {str(r): line(r, r == 24, flags=6 if r != 24 else 4, failures=('stable_merge',) if r != 24 else ()) for r in C.ROWS}


def test_reading_needs_three_southbound_windows_and_row_24():
    c3 = {str(r): line(r, r in (11, 25, 39, 24)) for r in C.ROWS}
    v = C.verdict(c3, C2)
    assert v['answer'] == 'C3 helps' and v['southbound_windows_passing'] == 3 and v['c2_southbound_windows_passing'] == 0
    c3['24'] = line(24, False)
    assert C.verdict(c3, C2)['answer'] == 'C3 does not help enough'
    c3 = {str(r): line(r, r in (11, 25, 24)) for r in C.ROWS}
    assert C.verdict(c3, C2)['answer'] == 'C3 does not help enough'


def test_reading_refuses_a_new_jerk_failure_or_a_collision():
    c3 = {str(r): line(r, True) for r in C.ROWS}
    assert C.verdict(c3, C2)['answer'] == 'C3 helps'
    c3['39'] = line(39, True, jerk=5.2)
    v = C.verdict(c3, C2)
    assert v['answer'] == 'C3 does not help enough' and v['new_jerk_failures'] == [39]
    c3['39'] = line(39, True, collisions=1)
    assert C.verdict(c3, C2)['collisions'] == [39]


def test_a_missing_drive_leaves_the_reading_incomplete_unless_it_is_already_met():
    c3 = {str(r): line(r, False) for r in (11, 25)}
    assert C.verdict(c3, C2)['answer'] == 'incomplete'

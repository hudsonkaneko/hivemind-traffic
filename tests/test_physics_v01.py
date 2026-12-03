"""Physics plan v01's runner (experiments/physics_v01.py): its rows, caps, raise and the rules fixed before any drive."""
import gzip
import json
from types import SimpleNamespace

import pytest

from experiments import physics_v01 as F


def test_rows_caps_and_raise():
    from experiments import v16_benchmark as B
    assert F.SOUTHBOUND == (11, 25, 39, 53, 67) and F.NORTHBOUND == (10, 24, 38, 52, 66)
    assert len(set(F.ROWS)) == 10 and F.DRIVER == 'rule:expert-v12' and F.PHASE == 'physics-1'
    assert F.CAPS == dict(sumo=35., drives=410., render=145.) and F.PHASE_CAP == 590.
    assert F.RAISE_S == 571. == F.PHASE_CAP - 19.             # the plan: the cap less the 19.0 s left
    assert B.STUDY_RAISE_S == 800. + 300. + 50. + F.RAISE_S + 5.5 + 15. + 571.7
    assert 'Yes, run Steps 0–2' in F.AUTHORIZATION and 'P-2' in F.AUTHORIZATION


def test_controller_was_the_servers_default_and_is_asked_for_by_name():
    import re
    from pathlib import Path
    text = (Path(F.ROOT) / 'scripts/physics_drive_server.py').read_text(encoding='utf-8')
    # C2 was the default when Step 1 ran; since decision P-4 the default is C3, and Step 1 names C2 explicitly
    assert re.search(r"^DEFAULT_CONTROLLER = '(\w+)'", text, re.M).group(1) == 'c3' and F.CONTROLLER == 'c2'
    assert "extra=('--controller', CONTROLLER)" in (Path(F.ROOT) / 'experiments/physics_v01.py').read_text(encoding='utf-8')


def _drive(recorded, rebaselined, flags=0, collisions=0, window=0, at_break=0, jerk=3.):
    def gates(passed):
        return dict(passed=passed, failures=[] if passed else ['stable_merge'])
    return dict(sides=dict(physics=dict(recorded=gates(recorded), rebaselined=gates(rebaselined),
                                        collisions=collisions)),
                metrics=dict(flags=flags, peak_abs_jerk=jerk),
                flags_at_breaks=dict(window_flags=window, window_flags_at_slope_change=at_break))


def test_render_pick_follows_its_rule():
    drives = {11: _drive(False, False, flags=9), 25: _drive(True, False, flags=7), 10: _drive(True, False, flags=7),
              24: dict(failure='link')}
    assert F.render_pick(drives) == 25                     # 2 failed gates each for 25 and 10: southbound first
    drives[10] = _drive(True, True, flags=20)
    assert F.render_pick(drives) == 10                     # fewest failed gates wins over flags
    with pytest.raises(F.StopAndAsk):
        F.render_pick({24: dict(failure='link')})


def test_reading_classifies_rows():
    sumo = {r: dict(recorded=True, rebaselined=True) for r in F.ROWS}
    sumo[38] = dict(recorded=False, rebaselined=False)
    drives = {r: _drive(True, True) for r in F.ROWS}
    drives[11] = _drive(False, False, window=8, at_break=6)           # road
    drives[25] = _drive(False, False, window=8, at_break=3)           # driver or controller
    drives[39] = _drive(False, False, window=0, at_break=0)           # no flags: driver or controller
    drives[38] = _drive(False, False)                                 # fails in both: matches
    drives[52] = _drive(True, True, collisions=1)                     # collision: differs
    out = F.reading(sumo, drives)
    rows = out['per_row']
    assert rows[11]['cause'] == 'road' and rows[25]['cause'] == rows[39]['cause'] == 'driver or controller'
    assert rows[38]['status'] == 'matches' and rows[52]['status'] == 'differs' and 'cause' not in rows[52]
    assert out['matches'] == dict(southbound=2, northbound=4)       # 10, 24, 38 (fails in both) and 66
    assert out['physics_only_rows'] == [11, 25, 39] and out['road_rows'] == 1
    assert out['next_step'].startswith('not the road')
    drives[25] = _drive(False, False, window=4, at_break=2)           # half at breaks counts as road
    assert F.reading(sumo, drives)['next_step'].startswith('road')
    assert F.reading(sumo, {})['per_row'][11]['status'] == 'not driven'


def test_spawn_fix_needs_the_speed_and_the_jerk(tmp_path):
    report = tmp_path / 'physics-report.json'
    report.write_text(json.dumps(dict(spawn=dict(requested=dict(speed=12.2), after_start=dict(speed=12.201)))))
    assert F.spawn_check(report)['within'] is True
    report.write_text(json.dumps(dict(spawn=dict(requested=dict(speed=12.2), after_start=dict(speed=12.187)))))
    assert F.spawn_check(report)['within'] is False
    assert F.spawn_check(tmp_path / 'missing.json') is None
    sumo = {r: dict(recorded=True, rebaselined=True) for r in F.ROWS}
    drives = {r: dict(_drive(True, True), spawn=dict(within=True)) for r in F.ROWS}
    assert F.reading(sumo, drives)['spawn_fix']['confirmed'] is True
    drives[53] = dict(_drive(True, True, jerk=5.28), spawn=dict(within=True))
    assert F.reading(sumo, drives)['spawn_fix']['confirmed'] is False


def test_flags_at_breaks_counts_the_window(tmp_path):
    episode = tmp_path / 'episode'
    (episode / 'episode-0').mkdir(parents=True)
    (episode / 'report.json').write_text(json.dumps(dict(stable_merge=dict(per_agent=dict(
        agent_0=dict(lateral_merge_complete_time_s=10.))))))
    times = [9.0, 10.5, 12.0, 17.9, 19.0]                   # 3 inside [10, 18], 2 outside
    log = tmp_path / 'physics-log.json'
    log.write_text(json.dumps(dict(rows=[dict(time=t, grade_used_range=[0., .01 if t in (10.5, 19.0) else .001])
                                         for t in times])))
    with gzip.open(episode / 'episode-0' / 'actions.jsonl.gz', 'wt', encoding='utf-8') as handle:
        for t in times:
            handle.write(json.dumps(dict(agents=dict(agent_0=dict(native_realization_changed=True, v04_reward_audit=dict(
                quality_sample=dict(time_s=t)))))) + '\n')
    out = F.flags_at_breaks(episode, log)
    assert (out['window_flags'], out['window_flags_at_slope_change']) == (3, 1)
    assert (out['route_flags'], out['route_flags_at_slope_change']) == (5, 2)


def test_a_drive_that_does_not_fit_stops():
    session = SimpleNamespace(elapsed=lambda: 380., allowed_seconds=410., decisions_left=5_000)
    with pytest.raises(F.StopAndAsk):
        F._fits(session, 33.8, 400)
    F._fits(SimpleNamespace(elapsed=lambda: 300., allowed_seconds=410., decisions_left=5_000), 33.8, 400)
    with pytest.raises(F.StopAndAsk):
        F._fits(SimpleNamespace(elapsed=lambda: 0., allowed_seconds=410., decisions_left=100), 33.8, 400)


def test_drive_refuses_other_rows():
    with pytest.raises(ValueError):
        F.drive(0, 'unused', None, run_name='x')

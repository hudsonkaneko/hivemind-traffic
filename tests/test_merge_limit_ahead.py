"""traffic/merge_limit_ahead: an active entry's speed limit is reached by braking distance, not at once."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from traffic import merge_limit_ahead as M      # noqa: E402


def audit(limit=20.1, lane=26.8224, lower=0.):
    bounds = [dict(reason='occupied_lane_limit', ceiling_m_s=lane), dict(reason='merge_target_limit', ceiling_m_s=limit)]
    return dict(eligible=True, target_m_s=min(limit, lane), lower_bound_m_s=lower, bounds=bounds)


def test_far_entry_no_longer_caps_the_car():
    out = M.relax(audit(), dict(entry=dict(distance_to_start_m=4000.)))
    assert out['target_m_s'] == 26.8224


def test_near_entry_still_brings_the_car_to_the_limit():
    assert M.relax(audit(), dict(entry=dict(distance_to_start_m=2.5)))['target_m_s'] == 20.1
    near = M.relax(audit(), dict(entry=dict(distance_to_start_m=50.)))['target_m_s']
    assert near == math.sqrt(20.1 ** 2 + 4 * 47.5) and 20.1 < near < 26.8224


def test_other_cases_unchanged():
    a = audit()
    assert M.relax(dict(a, eligible=False), dict(entry=dict(distance_to_start_m=4000.)))['eligible'] is False
    no_merge = dict(a, bounds=a['bounds'][:1], target_m_s=26.8224)
    assert M.relax(no_merge, dict(entry=dict(distance_to_start_m=10.))) == no_merge
    assert M.relax(a, dict(entry=dict(distance_to_start_m=float('nan')))) == a


def test_install_skips_the_gap_plan_far_from_the_entry(monkeypatch):
    from traffic import highway_flow_rl_v14_rewards as R14
    calls = []
    seen = []
    monkeypatch.setattr(R14, 'safe_speed_target', lambda s, c, p: seen.append(c['entry']) or audit())
    monkeypatch.setattr(R14, 'merge_speed_target', lambda s, c, p: calls.append(1) or ('near', {}, None))
    M.install()
    far = R14.merge_speed_target({}, dict(entry=dict(distance_to_start_m=2000.)), {})
    assert far[0]['target_m_s'] == 26.8224 and far[1]['required'] is False and not calls
    far = R14.merge_speed_target({}, dict(entry=dict(distance_to_start_m=2000., front={'x': 1}, rear={'x': 2})), {})
    assert seen[-1]['front'] is None and seen[-1]['rear'] is None
    assert R14.merge_speed_target({}, dict(entry=dict(distance_to_start_m=100.)), {})[0] == 'near' and calls

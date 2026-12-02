"""Physics plan v01's offline road-profile measurement: the HDM rules it applies and its two measures."""
import numpy as np
import pytest

from experiments import physics_v01_profile as R


def test_index_204_4_minimum_lengths():
    assert R.min_curve_ft(2., 65) == 650.            # the manual's own example: 65 mph needs 650 ft
    assert R.min_curve_ft(12.6, 45) == 450.
    assert R.min_curve_ft(1.5, 65) == 200.           # under 2%: 200 ft
    assert R.min_curve_ft(3., 35) == 200.            # under 40 mph: 200 ft
    assert R.min_curve_ft(.5, 65) == 0.              # 0.5% or less: no curve required
    assert R.min_curve_ft(-4., 65) == 650.           # sign does not matter


def test_stopping_sight_k():
    # Figures 201.4 and 201.5 with Table 201.1 (S < L): crest S^2/1329, sag S^2/(400 + 3.5 S), feet per 1%
    assert R.sight_k_m_per_pct('crest', 65) == pytest.approx(660 ** 2 / 1329 * .3048)
    assert R.sight_k_m_per_pct('sag', 65) == pytest.approx(660 ** 2 / (400 + 3.5 * 660) * .3048)
    assert round(R.sight_k_m_per_pct('crest', 45), 1) == 29.7
    assert round(R.sight_length_m('crest', 10., 65), 0) == round(10 * 99.9, 0)


def test_window_k_reads_a_parabola():
    s = np.arange(0., 400., .5)
    grade = np.clip(4. - (s - 100.) / 25., -4., 4.)   # a crest from +4% to -4% over 200 m: K = 25 m per 1%
    k = R.window_k(s, grade, 15.24)
    assert k['crest_k'] == pytest.approx(25., abs=.1)
    assert k['sag_k'] is None


def test_grade_breaks_finds_a_sag_and_a_crest():
    t = np.arange(0., 20., .1)
    v = np.full_like(t, 10.)
    s = np.cumsum(v * .1)
    grade = np.where(s < 50., 3., np.where(s < 65., 7.5, -5.))   # a sag step, then a crest step 15 m later
    found = R.grade_breaks(s, grade, t, v, ['x'] * len(t))
    assert [b['kind'] for b in found] == ['sag', 'crest']
    assert [b['algebraic_difference_pct'] for b in found] == [4.5, 12.5]
    assert all(b['change_length_m'] == 1. for b in found)


def test_small_steps_are_not_breaks():
    t = np.arange(0., 10., .1)
    v = np.full_like(t, 10.)
    s = np.cumsum(v * .1)
    assert R.grade_breaks(s, np.where(s < 50., 1., 2.5), t, v, ['x'] * len(t)) == []

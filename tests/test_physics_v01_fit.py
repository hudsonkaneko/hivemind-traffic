"""Physics plan v01 Step 2 (experiments/physics_v01_fit.py): the standard's numbers, the chains it fits and the curve
check. The fit itself needs scipy, which the traffic venv lacks; that test is skipped there."""
import numpy as np
import pytest

from experiments import physics_v01_fit as F


def test_the_standard_numbers():
    # HDM Figures 201.4/201.5 with Table 201.1, as K in metres per 1% (the plan's table)
    k = lambda kind, mph: round(1. / (100. * F.k_per_m(kind, mph)), 1)
    assert (k('crest', 65), k('sag', 65), k('crest', 45), k('sag', 45)) == (99.9, 49.0, 29.7, 23.8)
    assert F.STOPPING_SIGHT_FT[65] == 660 and F.STOPPING_SIGHT_FT[25] == 150
    assert F.DESIGN_SPEED_MPH == dict(mainline=65, ramp=45) and F.MAX_GRADE_PCT == dict(mainline=6., ramp=8.)
    assert F.CLEARANCE_CROSSING_M == 6.4 and F.CLEARANCE_FULL_WIDTH_M == 6.2


@pytest.mark.skipif(not all((F.CORRIDORS / name / 'corridor-manifest.json').exists() for name in F.MANIFESTS.values()),
                    reason='the frozen LA corridors are not in this checkout (outputs/ is not in Git)')
def test_the_chains_follow_the_car():
    graph = F.lanes()
    sb = F.branches(graph, 'southbound', 300.)
    assert sb['ramp'] == ['526743920_0', '123561870_0'] and sb['merge_lane'] == '113403573_2'
    assert sb['mainline'][-1] == '113403570_2' and sb['trunk'][:2] == ['113403573_2', '113403566_2']
    nb = F.branches(graph, 'northbound', 300.)
    assert nb['ramp'][-1] == '113403564_0' and nb['merge_lane'] == '11340357201_2'
    assert nb['mainline'][-1] == '11340357200_2'


def test_curves_find_a_short_crest():
    s = np.arange(0., 101., 1.)
    z = np.where(s < 50, .05 * s, 2.5 - .05 * (s - 50))      # +5% to -5% at one break
    items = F.curves(s, z, 65)
    assert len(items) == 1 and items[0]['kind'] == 'crest' and items[0]['change_pct'] == 10.
    assert items[0]['meets'] is False and items[0]['index_204_4_min_m'] == pytest.approx(198.1, abs=.1)


def test_a_flat_road_needs_no_move():
    pytest.importorskip('scipy')
    graph = F.lanes()
    profile = F.Profile(graph, 'southbound', 300.)
    profile.z0 = np.full_like(profile.z0, 10.)               # a flat road meets every rule
    profile.crossings = []
    z, binding = F.fit(profile)
    assert np.allclose(z, 10.) and binding == []

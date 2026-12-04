"""Our cars sharing tracks (traffic/sensor_share.py), the radar range rate (traffic/sensor_radar.py) and the sweep
over processes (traffic/sensor_pool.py)."""
import math

import numpy as np
import pytest

from traffic import sensor_model as S
from traffic import sensor_radar as R
from traffic import sensor_tracker as T
from traffic.sensor_share import share_tracks


def tracks(rows):
    """rows: (ego_index, x, y, coasted_s, confirmed). A tracker output with what share_tracks reads."""
    a = np.array(rows, float)
    n = len(a)
    return dict(ego_index=a[:, 0].astype(int), id=np.arange(n), x=a[:, 1], y=a[:, 2], vx=np.full(n, 20.),
                vy=np.zeros(n), coasted_s=a[:, 3], hits=np.full(n, 5), confirmed=a[:, 4] > 0)


def test_a_car_only_another_of_ours_sees_is_shared_and_marked():
    # our cars 0 at x=0 and 1 at x=100; car 1 tracks a car at x=130 that car 0 does not
    out = share_tracks(tracks([(1, 130., 0., 0., 1)]), [0., 100.], [0., 0.])
    got = out['ego_index'] == 0
    assert got.sum() == 1 and out['shared'][got].all() and out['source_index'][got][0] == 1
    assert out['x'][got][0] == 130.


def test_a_car_both_see_is_kept_once_and_the_receivers_own_track_wins():
    out = share_tracks(tracks([(0, 50., 0., .3, 1), (1, 50.8, .4, 0., 1)]), [0., 100.], [0., 0.])
    mine = out['ego_index'] == 0
    assert mine.sum() == 1 and not out['shared'][mine][0] and out['coasted_s'][mine][0] == .3


def test_among_received_copies_the_freshest_is_kept_and_far_or_unconfirmed_tracks_are_not_sent():
    rows = [(1, 150., 0., .4, 1), (2, 150.5, 0., 0., 1), (1, 160., 0., 0., 0)]   # the last one is not confirmed
    out = share_tracks(tracks(rows), [0., 100., 200., 900.], [0., 0., 0., 0.])
    mine = out['ego_index'] == 0
    assert mine.sum() == 1 and out['source_index'][mine][0] == 2
    assert not (out['ego_index'] == 3).any()                     # car 3 is beyond the 300 m reach of the others


def test_the_radar_rate_is_the_closing_speed_along_the_line_of_sight():
    rate = R.range_rate(0., 0., 20., 0., np.array([30., 0., 200.]), np.array([0., 30., 0.]),
                        np.array([15., 20., 15.]), np.zeros(3), settings=dict(sigma_ms=0.))
    assert rate[0] == pytest.approx(-5.) and rate[1] == pytest.approx(0.) and math.isnan(rate[2])
    noisy = R.range_rate(0., 0., 20., 0., np.full(2000, 30.), np.zeros(2000), np.full(2000, 15.), np.zeros(2000),
                         step=np.arange(2000))
    assert abs(noisy.mean() + 5.) < .02 and noisy.std() == pytest.approx(R.SETTINGS['sigma_ms'], rel=.1)


def test_the_sweep_over_processes_gives_the_one_process_answer():
    from traffic.sensor_pool import SweepPool
    rng = np.random.default_rng(2)
    n = 300
    x, y = rng.uniform(0, 600, n), rng.uniform(-10, 10, n)
    args = (x, y, np.zeros(n), rng.uniform(-.1, .1, n), np.full(n, 4.8), np.full(n, 1.8))
    one = S.scan(*args, sectors=36)
    with SweepPool(2) as pool:
        two = pool.scan(*args, sectors=36)
    for k in ('ego', 'target', 'hits', 'span', 'range_m', 'expected', 'bearing', 'free_range_m', 'sector_egos'):
        assert np.array_equal(one[k], two[k])
    assert one['rays'] == two['rays']

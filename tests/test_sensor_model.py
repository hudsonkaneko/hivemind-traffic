"""The cheap sensor model (traffic/sensor_model.py): geometry, occlusion, decks, range and repeatable draws."""
import math

import numpy as np
import pytest

from traffic import sensor_model as S

L, W = 4.5, 1.8


def cars(*rows):
    """rows: (x, y, z, yaw). Returns the arrays `scan` takes."""
    a = np.array(rows, float)
    n = len(a)
    return a[:, 0], a[:, 1], a[:, 2], a[:, 3], np.full(n, L), np.full(n, W)


def seen(sweep, ego, target):
    m = (sweep['ego'] == ego) & (sweep['target'] == target)
    return {k: v[m][0] for k, v in sweep.items() if isinstance(v, np.ndarray)} if m.any() else None


def test_a_car_ahead_is_seen_at_its_rear_face_with_the_bins_it_subtends():
    sweep = S.scan(*cars((0, 0, 0, 0), (20, 0, 0, 0)), egos=[0])
    hit = seen(sweep, 0, 1)
    assert hit['range_m'] == pytest.approx(20 - L / 2, abs=.02)
    subtended = 2 * math.degrees(math.atan((W / 2) / (20 - L / 2)))
    assert abs(hit['hits'] - subtended / .5) <= 1 and hit['hits'] == hit['span']


def test_a_car_behind_another_shows_only_over_its_top_and_a_tall_vehicle_hides_it():
    clear = seen(S.scan(*cars((0, 0, 0, 0), (40, 0, 0, 0)), egos=[0]), 0, 1)
    behind = seen(S.scan(*cars((0, 0, 0, 0), (20, 0, 0, 0), (40, 0, 0, 0)), egos=[0]), 0, 2)
    # the roof sensor (1.8 m) looks over the 1.5 m car at 20 m: the car at 40 m shows above about 1.16 m only
    assert behind is not None and 0 < behind['expected'] < clear['expected']
    assert behind['span'] == clear['span']
    tall = S.scan(*cars((0, 0, 0, 0), (20, 0, 0, 0), (40, 0, 0, 0)), egos=[0], height=[1.5, 4., 1.5])
    assert seen(tall, 0, 2) is None                       # a truck in front hides it
    walls = S.scan(*cars((0, 0, 0, 0), (20, 0, 0, 0), (40, 2.5, 0, 0)), egos=[0], height=[1.5, 4., 1.5])
    beside = seen(walls, 0, 2)                            # half out from behind the truck
    assert beside is not None and 0 < beside['hits'] < beside['span']


def test_another_deck_and_out_of_range_are_not_seen_and_do_not_hide():
    sweep = S.scan(*cars((0, 0, 0, 0), (20, 0, 6, 0), (40, 0, 0, 0), (200, 0, 0, 0)), egos=[0])
    assert seen(sweep, 0, 1) is None and seen(sweep, 0, 3) is None
    alone = seen(S.scan(*cars((0, 0, 0, 0), (40, 0, 0, 0)), egos=[0]), 0, 1)
    assert seen(sweep, 0, 2)['expected'] == alone['expected']          # the car on the other deck hides nothing


def test_every_car_senses_and_the_view_is_mutual_for_two_cars():
    sweep = S.scan(*cars((0, 0, 0, 0), (0, 30, 0, math.pi / 2)))
    assert seen(sweep, 0, 1) is not None and seen(sweep, 1, 0) is not None
    # car 1 is 30 m to the left of car 0, pointing away: car 0 sees its rear face, car 1 sees car 0's side
    assert seen(sweep, 0, 1)['range_m'] == pytest.approx(30 - L / 2, abs=.02)
    assert seen(sweep, 1, 0)['range_m'] == pytest.approx(30 - W / 2, abs=.02)
    assert seen(sweep, 1, 0)['hits'] > seen(sweep, 0, 1)['hits']


def test_a_car_behind_across_the_wrap_of_the_ring_is_seen():
    hit = seen(S.scan(*cars((0, 0, 0, 0), (-25, 0, 0, 0)), egos=[0]), 0, 1)
    assert hit['range_m'] == pytest.approx(25 - L / 2, abs=.02) and hit['hits'] == hit['span'] >= 8


def test_expected_returns_fall_with_range_and_follow_the_beams():
    expected = [seen(S.scan(*cars((0, 0, 0, 0), (r, 0, 0, 0)), egos=[0]), 0, 1)['expected'] for r in (10, 30, 60, 110)]
    assert expected == sorted(expected, reverse=True) and expected[0] > 20 * expected[-1] > 0
    # at 30 m the rear face (0.2 to 1.5 m high, 27.6 m away) takes the beams between -3.3 and -0.6 degrees: 3 of them
    hit = seen(S.scan(*cars((0, 0, 0, 0), (30, 0, 0, 0)), egos=[0]), 0, 1)
    assert hit['expected'] == 3 * hit['hits']
    # a car up a slope is seen higher: its road is 1 m above the sensing car's
    up = seen(S.scan(*cars((0, 0, 0, 0), (30, 0, 1., 0)), egos=[0]), 0, 1)
    assert up is not None and up['expected'] > 0


def test_sumo_pose_to_box_centre():
    x, y, yaw = S.from_sumo([10.], [20.], [0.], [L])             # heading north, front bumper at (10, 20)
    assert (x[0], y[0]) == pytest.approx((10., 20. - L / 2)) and yaw[0] == pytest.approx(math.pi / 2)
    x, y, yaw = S.from_sumo([10.], [20.], [90.], [L])            # heading east
    assert (x[0], y[0]) == pytest.approx((10. - L / 2, 20.)) and yaw[0] == pytest.approx(0.)


def test_detection_draws_repeat_and_do_not_depend_on_other_cars():
    model = S.Detection(midpoint_returns=20., slope=2., range_sigma_m=.05)
    few = S.scan(*cars((0, 0, 0, 0), (60, 0, 0, 0)), egos=[0])
    more = S.scan(*cars((0, 0, 0, 0), (60, 0, 0, 0), (0, 50, 0, 0)), egos=[0])
    draws = []
    for step in range(200):
        a = S.detect(few, model, seed=3, step=step)
        b = S.detect(more, model, seed=3, step=step)
        assert ((a['target'] == 1).any()) == ((b['target'] == 1).any())
        draws.append(bool((a['target'] == 1).any()))
        if draws[-1]:
            assert a['measured_range_m'][0] == b['measured_range_m'][b['target'] == 1][0]
    p = float(model.probability(few['expected'])[0])
    assert 0.05 < p < 0.95 and abs(np.mean(draws) - p) < 0.12
    assert [bool((S.detect(few, model, seed=3, step=s)['target'] == 1).any()) for s in range(200)] == draws


def test_a_fit_with_a_range_term_needs_the_range_and_detects_fewer_cars_far_away():
    plain, ranged = S.Detection(midpoint_returns=2., slope=2.), S.Detection(midpoint_returns=2., slope=2.,
                                                                             range_slope=-.03)
    assert plain.probability(4.) == pytest.approx(plain.probability(4., 90.))
    with pytest.raises(ValueError):
        ranged.probability(4.)
    near, far = ranged.probability([4., 4.], [10., 90.])
    assert far < near < plain.probability(4.)
    saved = S.Detection(**{k: v for k, v in vars(plain).items() if k not in ('range_slope', 'hold_steps')})
    assert saved.range_slope == 0. and saved.hold_steps == 1     # a v01 fit file loads unchanged


# --- v02 -------------------------------------------------------------------------------------------------------------
def test_v02_output_is_sorted_by_sensing_car_then_seen_car_and_a_subset_of_sensing_cars_gives_the_same_rows():
    rng = np.random.default_rng(4)
    n = 60
    x, y = rng.uniform(0, 200, n), rng.uniform(-8, 8, n)
    args = (x, y, np.zeros(n), rng.uniform(-.2, .2, n), np.full(n, L), np.full(n, W))
    every = S.scan(*args)
    key = every['ego'] * n + every['target']
    assert np.all(np.diff(key) > 0)
    some = S.scan(*args, egos=[40, 3, 17])
    rows = np.isin(every['ego'], [3, 17, 40])
    for k in ('ego', 'target', 'hits', 'span', 'range_m', 'expected', 'bearing'):
        assert np.array_equal(some[k], every[k][rows])


def test_free_range_sectors_end_at_the_nearest_car_in_them_and_are_open_elsewhere():
    sweep = S.scan(*cars((0, 0, 0, 0), (20, 0, 0, 0), (0, 30, 0, 0)), egos=[0], sectors=72)
    free = sweep['free_range_m'][0]
    assert sweep['sector_egos'].tolist() == [0] and free.shape == (72,)
    # the car ahead spans bearing 0: sectors 0 (0 to 5 degrees) and 71 (355 to 360) end at its rear face
    assert free[0] == pytest.approx(20 - L / 2, abs=.05) and free[71] == pytest.approx(20 - L / 2, abs=.05)
    # the car 30 m to the left (bearing 90 degrees) ends sector 18 at its near side
    assert free[18] == pytest.approx(30 - W / 2, abs=.05)
    open_ = np.ones(72, bool)
    open_[[0, 71, 17, 18]] = False
    assert np.all(free[open_] == S.SETTINGS['range_m'])
    with pytest.raises(ValueError):
        S.scan(*cars((0, 0, 0, 0), (20, 0, 0, 0)), sectors=7)


def test_detect_keeps_the_sector_arrays_and_draws_a_bearing_error_only_when_asked():
    sweep = S.scan(*cars((0, 0, 0, 0), (20, 0, 0, 0), (40, 3, 0, 0)), egos=[0], sectors=36)
    plain = S.detect(sweep, S.Detection(midpoint_returns=.1, slope=5.), seed=2, step=3)
    assert np.array_equal(plain['measured_bearing'], plain['bearing'])
    assert plain['free_range_m'].shape == (1, 36)
    noisy = S.detect(sweep, S.Detection(midpoint_returns=.1, slope=5., bearing_sigma_rad=.01), seed=2, step=3)
    assert np.array_equal(noisy['target'], plain['target'])            # the error does not change what is detected
    assert np.array_equal(noisy['measured_range_m'], plain['measured_range_m'])
    assert not np.array_equal(noisy['measured_bearing'], plain['measured_bearing'])
    assert np.all(np.abs(noisy['measured_bearing'] - plain['bearing']) < .06)


def test_slow_draws_keep_how_often_a_car_is_detected_and_make_its_misses_last_longer():
    ego, target = np.repeat(np.arange(300), 20), np.tile(np.arange(1000, 1020), 300)
    held, slow = S.Detection(hold_steps=2), S.Detection(hold_steps=2, slow_weight=.85, slow_steps=10)
    draws = {name: np.array([m.uniform(5, step, ego, target) for step in range(100)]) < .5
             for name, m in (('held', held), ('slow', slow))}
    for d in draws.values():
        assert abs(d.mean() - .5) < .02
    # a miss five steps after a miss: far likelier with the slow part
    later = {name: float((~d[5:][~d[:-5]]).mean()) for name, d in draws.items()}
    assert later['held'] < .55 < .6 < later['slow']               # measured: 0.50 and 0.63
    assert np.array_equal(slow.uniform(5, 17, ego[:9], target[:9]) < .5, draws['slow'][17][:9])   # no hidden state


def test_a_v02_fit_file_loads_without_the_v03_fields():
    fit = S.Detection.load('documentation/evidence/sensor-model-v01/detection-fit-v02.json')
    assert fit.bearing_sigma_rad == 0. and fit.slow_weight == 0. and fit.hold_steps == 2

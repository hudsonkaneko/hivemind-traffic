import math
import pytest
from traffic import wave_smooth as W


def test_off_changes_nothing():
    s = W.Smoother()
    for k in range(100):
        assert s.cap(k * .1, 30., 29., 20.) == (30., None)


def test_meet_speed_reaches_zone_speed_at_comfortable_rate():
    # 600 m to a fixed zone at 10 m/s: easing at 0.5 m/s^2 from v_h over D - d0 ends at 10 m/s
    v = W.meet_speed(30., 10., 600., moving=False)
    assert v == pytest.approx(math.sqrt(100 + 2 * .5 * 570))
    assert W.meet_speed(30., 10., 20., moving=False) == pytest.approx(10.)   # inside the buffer: zone speed


def test_moving_wave_is_met_earlier():
    assert W.meet_speed(30., 10., 600., moving=True) < W.meet_speed(30., 10., 600., moving=False)


def test_cap_only_lowers_and_is_rate_limited():
    s = W.Smoother(dict(mode='horizon'))
    zone = dict(dist_m=100., speed=5., moving=False)
    out = [s.cap(k * .1, 30., 25., 50., zone=zone, horizon_t=k * .1)[0] for k in range(50)]
    assert all(x <= 30. for x in out)
    assert out[0] == pytest.approx(26.)                                 # starts at own speed + 1, not the target
    assert all(a - b <= .5 * .1 + 1e-9 for a, b in zip(out, out[1:]))   # never drops faster than 0.5 m/s per s
    assert out[-1] == pytest.approx(26. - .5 * 4.9, abs=1e-6)


def test_no_zone_no_cap():
    s = W.Smoother(dict(mode='horizon'))
    assert s.cap(0., 30., 20., 50.) == (30., None)
    far = dict(dist_m=3000., speed=20., moving=False)                  # meet speed above own speed + 1
    assert s.cap(.1, 30., 20., 50., zone=far, horizon_t=.1) == (30., None)


def test_stale_horizon_releases_slowly_then_turns_off():
    s = W.Smoother(dict(mode='horizon'))
    zone = dict(dist_m=100., speed=5., moving=False)
    for k in range(40):
        s.cap(k * .1, 30., 25., 50., zone=zone, horizon_t=k * .1)
    low = s.last[1]
    out, why = s.cap(4.1, 30., 25., 50., zone=zone, horizon_t=-10.)
    assert why == 'release' and out == pytest.approx(low + .5 * .2)
    for k in range(2, 200):
        out, why = s.cap(4. + k * .1, 30., 25., 50., zone=zone, horizon_t=-10.)
    assert (out, why) == (30., None) and s.last is None


def test_gap_ceiling_lifts_cap_until_reclosed():
    s = W.Smoother(dict(mode='horizon'))
    zone = dict(dist_m=100., speed=5., moving=False)
    assert s.cap(0., 30., 25., 50., zone=zone, horizon_t=0.)[1] == 'zone'
    assert s.lifted is False
    s.cap(.1, 30., 25., 80., zone=zone, horizon_t=.1)            # 80 m > max(75, 60)
    assert s.lifted is True
    s.cap(.2, 30., 25., 60., zone=zone, horizon_t=.2)            # still over 2 s x 25 = 50 m
    assert s.lifted is True
    s.cap(.3, 30., 25., 45., zone=zone, horizon_t=.3)
    assert s.lifted is False


def test_local_mode_targets_own_mean_plus_catch():
    s = W.Smoother(dict(mode='local'))
    seen = []
    for k in range(600):
        v = 20. + 5. * math.sin(k * .1)
        out, why = s.cap(k * .1, 30., v, 40.)
        if why == 'pi':
            seen.append((v, out))
    assert seen                                         # it acts when the car runs faster than its own mean
    assert any(out < v for v, out in seen)               # and then it holds the car under its speed
    assert max(out for _, out in seen) < 25.            # never asks for more than the mean plus a little


def test_horizon_zone_and_moving_wave():
    h = W.Horizon()
    route = [('e1', 0, 0., 1000., 0.), ('e2', 0, 0., 500., 1000.)]
    for t, front in ((0., 900.), (2., 880.), (4., 860.)):     # slow run's upstream edge moves back 10 m/s
        h.rows.clear()
        for x in range(int(front), 1000, 50):
            h.observe(t, 'e1', 0, x, 6.)
        z = h.zone(t, route, 30.)
    assert z['moving'] and z['speed'] == pytest.approx(6.) and z['dist_m'] == pytest.approx(800.)
    h2 = W.Horizon()
    h2.observe(0., 'e2', 0, 150., 8.)
    assert h2.zone(0., route, 30.)['dist_m'] == pytest.approx(1100.)
    assert h2.zone(20., route, 30.) is None                    # aged out

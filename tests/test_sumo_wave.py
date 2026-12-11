"""Wave smoothing on SUMO's driver (traffic/sumo_wave.py): the parts that need no SUMO."""
import types

import pytest

from traffic import sumo_wave as W


def bins(rows, t=10.):
    b = W.SharedBins()
    for (edge, lane, pos), speed in rows.items():
        b.observe(t, edge, lane, pos, speed)
    return b


def test_wish_never_asks_for_more_than_gentle_braking():
    assert W.wish_for(20., 19.98) == pytest.approx(19.98)
    assert W.wish_for(20., 10.) == pytest.approx(19.9)        # 1 m/s^2 x 0.1 s under the speed, whatever the cap
    assert W.wish_for(20., 25.) == 25.                        # above the speed: SUMO's own driver decides
    assert W.wish_for(.05, 0., floor=0.) == 0.


def test_zone_uses_each_ways_own_limit():
    limit = {'fwy': 29., 'ramp': 13.}.__getitem__
    b = bins({('fwy', 1, 450.): 28., ('ramp', 0, 50.): 11.})   # 11 m/s is slow on the freeway, not on the ramp
    route = [('fwy', 1, 0., 1000., 0.), ('ramp', 0, 0., 300., 1000.)]
    assert b.zone_for(10., route, limit, []) is None
    b = bins({('fwy', 1, 450.): 12.})
    zone = b.zone_for(10., route, limit, [])
    assert zone['dist_m'] == pytest.approx(400.) and zone['speed'] == pytest.approx(12.) and not zone['moving']


def test_zone_ends_at_first_bin_that_is_not_slow_and_ignores_old_rows():
    limit = lambda e: 29.
    b = bins({('fwy', 0, 250.): 10., ('fwy', 0, 350.): 14., ('fwy', 0, 450.): 28., ('fwy', 0, 550.): 5.})
    zone = b.zone_for(10., [('fwy', 0, 0., 1000., 0.)], limit, [])
    assert zone['dist_m'] == pytest.approx(200.) and zone['speed'] == pytest.approx(12.)
    assert b.zone_for(10. + b.s['max_age_s'] + 1., [('fwy', 0, 0., 1000., 0.)], limit, []) is None


def test_moving_wave_is_seen_from_one_cars_history_only():
    limit = lambda e: 29.
    route = [('fwy', 0, 0., 2000., 0.)]
    b, mine, other = W.SharedBins(), [], []
    for k, (t, head) in enumerate(((0., 850.), (5., 750.), (10., 650.))):
        b.rows.clear()
        b.observe(t, 'fwy', 0, head, 8.)
        zone = b.zone_for(t, route, limit, mine)
    assert zone['moving']                                     # the edge came back 200 m in 10 s
    assert not b.zone_for(10., route, limit, other)['moving']   # a car that has looked once cannot tell


class FakeVehicle:
    def __init__(self):
        self.sent, self.tops = [], []

    def setMaxSpeed(self, car, speed):
        self.tops.append((car, speed))

    def setSpeed(self, car, speed):
        self.sent.append((car, speed))

    def getFuelConsumption(self, car):
        return 1000.          # mg/s


def test_meter_counts_by_group_after_the_warm_up():
    m = W.Meter(FakeVehicle(), {'h'}, warmup_s=.2)
    speeds = [20., 20., 19.6, 19.2, 19.2]                     # -4 m/s^2 twice, then 0: one jerk step of 40 m/s^3
    for k, v in enumerate(speeds):
        m.tick(round(.1 * k, 1), {'h': dict(speed=v, distance=2. * k), 'r': dict(speed=10., distance=1. * k)})
    r = m.report()
    assert r['hive']['car_steps'] == 3 and r['hive']['hard_brake_steps'] == 2
    assert r['hive']['jerk_steps'] == 2                       # into the brake (step 2) and out of it (step 4)
    assert r['hive']['hardest_brake_m_s2'] == pytest.approx(-4.)
    assert r['regular']['hard_brake_steps'] == 0 and r['regular']['jerk_steps'] == 0
    assert m.groups['hive']['metres'] == pytest.approx(6.) and m.groups['hive']['fuel_mg'] == pytest.approx(300.)


def test_one_sender_takes_the_lower_wish_and_hands_back_released_cars():
    v = FakeVehicle()
    layer = W._Layer()
    layer.env = types.SimpleNamespace(conn=types.SimpleNamespace(vehicle=v), time=5., start_time=0.)
    layer.wave_steps, layer.wished, layer.coop = 0, {'gone': 12.}, {'a': 18., 'b': 15.}
    layer.planner = types.SimpleNamespace(s=dict(W.SETTINGS, via='speed'), plan=lambda t, step, states, busy: {'a': 19.95, 'b': 19.95,
                                                                                                'c': 5.})
    states = {c: dict(speed=20.) for c in 'abc'}
    layer._send(states)
    sent = dict(v.sent)
    assert sent['a'] == pytest.approx(18.) and sent['b'] == pytest.approx(15.)     # cooperation is lower: it wins
    assert sent['c'] == pytest.approx(19.9)                                         # the cap, braking gently
    assert sent['gone'] == -1                                                       # back to SUMO's own driver


def test_top_speed_slides_fast_when_far_above_the_speed_and_slowly_near_it():
    s = dict(W.SETTINGS, rate_m_s2=.5)
    assert W.top_step(29., 16., 15., s) == pytest.approx(29. - .1 * (.5 + 2. * 13.))     # far above: quick
    assert W.top_step(16.5, 12., 15., s) == pytest.approx(16.5 - .1 * (.5 + 2. * .5))    # near the speed: gentle
    assert W.top_step(15.5, 29., 15., s) == pytest.approx(15.55)                         # a release starts gently
    assert W.top_step(28.99, 29., 15., s) == 29.


def test_cap_as_top_speed_slides_and_is_restored_and_the_goal_log_keeps_the_cars_own_allowed_speed():
    v = FakeVehicle()
    layer = W._Layer()
    layer.env = types.SimpleNamespace(conn=types.SimpleNamespace(vehicle=v), time=5., start_time=0.)
    layer.wave_steps, layer.wished, layer.coop, layer.capped = 0, {}, {'a': 18.}, set()
    layer.top = {'old': 28.98, 'a': 21.}
    layer.planner = types.SimpleNamespace(s=dict(W.SETTINGS, rate_m_s2=.5), own={'old': (33., 1.)},
                                          target=lambda car, st: 29., plan=lambda t, step, states, busy: {'a': 19.95})
    states = {c: dict(speed=20., allowed_speed=19.95) for c in ('a', 'old')}
    layer._send(states)
    tops = dict(v.tops)
    assert tops['a'] == pytest.approx(20.95) and tops['old'] == 33.   # the cap + margin; 'old' gets its own back
    assert dict(v.sent) == {'a': 18.}                                 # the cooperation wish is its own command
    assert states['a']['allowed_speed'] == 29. and layer.capped == {'a'} and 'old' not in layer.top

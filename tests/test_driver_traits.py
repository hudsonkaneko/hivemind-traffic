"""Driver traits (traffic/driver_traits.py): a car's traits depend on the set, the seed and its place only."""
import statistics

import pytest

from traffic import driver_traits as T

SLOTS = [f'sandbox_{k}' for k in range(1400)]


def test_same_slot_same_traits_whatever_else():
    a = T.table('human-v3', 3, SLOTS)
    b = T.table('human-v3', 3, list(reversed(SLOTS[:700])))     # another cohort size and order
    assert all(a[s] == b[s] for s in b)
    assert T.table('human-v3', 4, SLOTS[:50]) != {s: a[s] for s in SLOTS[:50]}


def test_adding_a_trait_keeps_the_other_draws():
    plain, react = T.table('human-v3', 1, SLOTS[:200]), T.table(dict(T.HUMAN_V3R, name=T.HUMAN_V3['name']), 1, SLOTS[:200])
    for s in plain:
        assert {k: v for k, v in react[s].items() if k != 'actionStepLength'} == plain[s]
        assert .3 <= react[s]['actionStepLength'] <= 1.0


def test_ranges_and_population():
    rows = list(T.table('human-v3', 1, SLOTS).values())
    for key, name in (('tau', 'tau'), ('accel', 'accel'), ('decel', 'decel'), ('min_gap', 'minGap')):
        median, _, low, high = T.HUMAN_V3[key]
        values = [r[name] for r in rows]
        assert low <= min(values) and max(values) <= high
        assert abs(statistics.median(values) - median) < .08 * median
    speed = [r['speedFactor'] for r in rows]
    assert .8 <= min(speed) and max(speed) <= 1.2 and abs(statistics.mean(speed) - 1.) < .01
    assert all(abs(r['maxSpeed'] - T.CAP * r['speedFactor']) < .05 for r in rows)
    assert len({r['tau'] for r in rows}) > 300          # drivers do differ


def test_old_set_is_untouched_and_default():
    from traffic import la_sandbox as S
    from experiments import sumo_sweep as W
    assert W.DRIVERS == T.DEFAULT == 'baseline-v3' and T.resolve('v2') is S.DRIVERS and not S.DRIVERS.get('traits')
    assert not T.resolve(T.DEFAULT).get('action_step') and T.resolve(T.DEFAULT)['limits'] == 'network'
    profile = dict(tau=1.1, accel=2.6, decel=4.5, speedFactor=.97)
    assert S.sumo_driver(profile, 1, 'sandbox_5') == S.sumo_driver(profile, 1, 'sandbox_5', S.DRIVERS)
    assert 'carFollowModel' not in S.sumo_driver(profile, 1, 'sandbox_5')
    assert S.sumo_driver(profile, 1, 'sandbox_5', T.HUMAN_V3) == T.draw(T.HUMAN_V3, None, 1, 'sandbox_5')
    for key in ('road_share', 'pass_on_right'):          # the scene's start places must not depend on the set
        assert T.HUMAN_V3[key] == S.DRIVERS[key]
    with pytest.raises(ValueError):
        T.resolve('nope')


def test_av_arms_and_layer():
    from experiments import sumo_sweep as W
    arms = W.arm_table(behaviour='x:Y')
    assert arms['av-off'] == 'traffic.driver_traits:UniformAV' and arms['av-hive'].endswith('+x:Y')
    assert arms['hive-off'] is None

    calls = []

    class Vehicle:
        def __getattr__(self, name):
            return lambda car, *a: calls.append((name, car, *a))

    class Env:
        class conn:
            vehicle = Vehicle()

    class Legs:
        hive = frozenset({'sumo_2', 'sumo_1'})

    layer = T.UniformAV(Env, Legs, 1)
    layer.tick()
    assert layer.counts == dict(av_cars=2)
    assert {c[1] for c in calls} == {'sumo_1', 'sumo_2'}
    assert ('setTau', 'sumo_1', T.AV['tau']) in calls and ('setActionStepLength', 'sumo_2', .1) in calls
    one = [c[0] for c in calls if c[1] == 'sumo_1']
    assert one == [c[0] for c in calls if c[1] == 'sumo_2'] and len(one) == 10      # every AV car alike


def test_random_start_keeps_the_drivers():
    plain, scattered = T.resolve('human-v3'), T.resolve('human-v3+random')
    assert scattered['start'] == T.START_RANDOM and 'start' not in plain
    assert T.table(plain, 2, SLOTS[:100]) == T.table(scattered, 2, SLOTS[:100])
    from traffic import la_sandbox as S
    profile = dict(tau=1.1, accel=2.6, decel=4.5, speedFactor=.97)
    assert S.sumo_driver(profile, 1, 'sandbox_5', T.resolve('v2+random')) == S.sumo_driver(profile, 1, 'sandbox_5')


def test_accel_variants_change_accel_only():
    base = T.table('baseline-v3', 1, SLOTS[:300])
    for median in T.ACCEL_VARIANTS:
        name = f'baseline-v3-a{int(round(10 * median)):02d}'
        rows = T.table(name, 1, SLOTS[:300])
        scale = median / T.HUMAN_V3['accel'][0]
        for slot, row in rows.items():
            assert {k: v for k, v in row.items() if k != 'accel'} == {k: v for k, v in base[slot].items() if k != 'accel'}
            assert abs(row['accel'] - base[slot]['accel'] * scale) < .002      # the same driver, scaled
        d = T.resolve(name)
        assert d['start'] == T.START_RANDOM and d['limits'] == 'network' and d['draws'] == T.HUMAN_V3['name']

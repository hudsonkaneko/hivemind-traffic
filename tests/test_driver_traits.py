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
    assert W.DRIVERS == T.DEFAULT == 'baseline-v4' and T.resolve('v2') is S.DRIVERS and not S.DRIVERS.get('traits')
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
    arms = W.arm_table()                               # release v2: the hivemind arm is close following
    assert arms['av-follow'] == 'traffic.driver_traits:UniformAV+traffic.sumo_follow:CloseFollow'
    assert arms['av-hive'] == arms['av-follow'] + '+traffic.sumo_reroute:RerouteSolo'
    assert arms['av-gap'].endswith('sumo_queue:ShortGapAlways') and arms['av-gap-queue'].endswith(':QueueAnyLeader')
    assert arms['av-hive-v01'].endswith('sumo_hive:SumoHive') and set(W.RELEASE_ARMS) <= set(arms)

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
    one = [c[0] for c in calls if c[1] == 'sumo_1' and c[0] != 'getParameter']
    assert one == [c[0] for c in calls if c[1] == 'sumo_2' and c[0] != 'getParameter'] and len(one) == 10      # every AV car alike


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


def test_perception_and_reaction_add_to_the_baseline_only():
    base = T.table('baseline-v3', 1, SLOTS[:300])
    seen, felt = T.table('baseline-v3p', 1, SLOTS[:300]), T.table('baseline-v3h', 1, SLOTS[:300])
    for slot, row in base.items():
        assert {k: v for k, v in seen[slot].items() if k != 'params'} == row
        assert {k: v for k, v in felt[slot].items() if k not in ('params', 'actionStepLength')} == row
        assert seen[slot]['params'] == felt[slot]['params'] == T.PERCEPTION
        step = felt[slot]['actionStepLength']
        # never above the car's own time gap, never where SUMO 1.27.1's device wraps the interval (0.8 s and up)
        assert .1 <= step <= min(.7, row['tau']) and abs(step * 10 - round(step * 10)) < 1e-9
    assert statistics.median(r['actionStepLength'] for r in felt.values()) in (.5, .6)


def test_demand_file_carries_the_device_and_the_av_loses_it(tmp_path):
    import xml.etree.ElementTree as ET
    from traffic import la_sandbox as S
    rows = [dict(vehicle_id='sumo_1', slot='sandbox_1', controlled=False, driver_profile='native_balanced',
                 edge='a', position=10., lane=0, speed=12., ways=['a', 'b'])]
    S.write_demand(tmp_path / 'r.xml', rows, 1, drivers=T.resolve('baseline-v3h'))
    kind = ET.parse(tmp_path / 'r.xml').getroot().find("vType[@id='native_balanced.sumo_1']")
    assert 'params' not in kind.attrib and kind.get('carFollowModel') == 'IDM'
    assert {p.get('key'): p.get('value') for p in kind.findall('param')} == T.PERCEPTION
    calls = []

    class Vehicle:
        def getParameter(self, car, key):
            return 'true' if key == 'has.driverstate.device' else ''

        def __getattr__(self, name):
            return lambda car, *a: calls.append((name, *a))

    T.apply_av(Vehicle(), 'sumo_1')
    assert [c[1:] for c in calls if c[0] == 'setParameter'][2:] == [(k, v) for k, v in T.PERCEPTION_OFF.items()]


def test_start2_is_the_same_draws_clear_of_lane_ends():
    a, b = T.resolve('baseline-v3'), T.resolve('baseline-v3+start2')
    assert b['start']['draws'] == a['start']['name'] and b['start']['end_clear_m'] == 150.
    assert T.table(a, 3, SLOTS[:50]) == T.table(b, 3, SLOTS[:50])
    assert T.resolve('baseline-v3h+start2')['perception'] == T.PERCEPTION


def test_baseline_v4_is_v3_with_perception_and_the_start_fix():
    d = T.resolve('baseline-v4')
    assert d['perception'] == T.PERCEPTION and d['start'] == T.START_RANDOM_V2 and not d.get('reaction')
    base, new = T.table('baseline-v3', 2, SLOTS[:200]), T.table('baseline-v4', 2, SLOTS[:200])
    assert all({k: v for k, v in new[s].items() if k != 'params'} == base[s] for s in base)


def test_eidm_reflex_sets_keep_the_draws_and_give_the_av_its_type(tmp_path):
    import xml.etree.ElementTree as ET
    from traffic import la_sandbox as S
    d = T.resolve('baseline-v4e10')
    base, new = T.table('baseline-v3', 1, SLOTS[:100]), T.table(d, 1, SLOTS[:100])
    assert all({**base[s], 'carFollowModel': 'EIDM', 'treaction': 1.} == new[s] for s in base)
    rows = [dict(vehicle_id='sumo_1', slot='sandbox_1', controlled=False, driver_profile='native_balanced',
                 edge='a', position=10., lane=0, speed=12., ways=['a', 'b'])]
    S.write_demand(tmp_path / 'r.xml', rows, 1, drivers=d)
    root = ET.parse(tmp_path / 'r.xml').getroot()
    av = root.find("vType[@id='hive_av']")
    assert av.get('carFollowModel') == 'IDM' and float(av.get('tau')) == T.AV['tau'] and av.get('length')
    assert root.find("vType[@id='native_balanced.sumo_1']").get('treaction') == '1.0'

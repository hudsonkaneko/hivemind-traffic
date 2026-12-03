import random

from environments import highway_environment_v05 as V05
from environments import highway_flow_env as FLOW
from environments.highway_stage1_env import acceleration_constraints as base
from experiments import hivemind_relax as R
from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v5 as v5


class Env:
    def __init__(self):
        self.time, self.maneuvers, self.states = 0., {}, {}

    def start(self, car):
        self.maneuvers[car] = dict(started_at=self.time)


def front(gap, relative=0., name='lead'):
    return dict(id=name, bumper_gap_m=gap, relative_speed_m_s=relative)


def test_at_one_and_a_half_seconds_the_replacements_are_the_originals():
    rng = random.Random(3)
    for _ in range(2000):
        v, vl, al, gap = rng.uniform(0, 27), rng.uniform(0, 27), rng.uniform(-3, 2), rng.uniform(0, 90)
        assert R.bound_term(1.5)(v, vl, al, gap) == v3.bound_term(v, vl, al, gap)
        f = front(gap, vl - v)
        assert abs(R.following(v, f, 1.5) - base(dict(speed=v, allowed_speed=30.), f, None)[0]['following']) < 1e-9


def test_the_headway_starts_at_the_entry_gap_and_rises_to_one_and_a_half():
    env = Env(); env.time = 9.9
    rel = R.Relaxation(env)
    assert rel.headway('a', 16., front(60., name='old')) == 1.5             # no maneuver
    env.time = 10.; env.start('a')
    # 16 m/s, 21.7 m to the target lane's leader at the same speed: entry time gap (21.7 - 2.5) / 16 = 1.2 s
    assert abs(rel.headway('a', 16., front(21.7)) - 1.2) < 1e-9
    env.time = 13.
    del env.maneuvers['a']                                                  # the maneuver ends; the ramp goes on
    assert abs(rel.headway('a', 16., front(23.)) - R.ramp(1.2, 3.)) < 1e-9 and 1.2 < R.ramp(1.2, 3.) < 1.5
    env.time = 16.2
    assert rel.headway('a', 16., front(25.)) == 1.5
    assert rel.log['changes'] == 1 and rel.log['entered'] == 1 and rel.log['entry_headways_s'] == [1.2]


def test_the_floor_and_the_two_ends():
    env = Env(); env.start('a')
    rel = R.Relaxation(env)
    assert rel.headway('a', 16., front(10.)) == 1.0                        # entry 0.47 s: floored at 1.0 s
    env.time = 1.
    assert rel.headway('a', 16., front(12., -1.5)) == 1.5 and rel.log['ended_slower'] == 1   # slower: ends
    env.time = 2.
    assert rel.headway('a', 16., front(14.)) == 1.5                        # ...and stays ended
    env.time = 3.1; env.start('a')
    assert rel.headway('a', 16., front(20.)) < 1.5                         # a new maneuver, a new relaxation
    env.time = 3.5
    assert rel.headway('a', 16., front(20., name='other')) == 1.5 and rel.log['ended_leader'] == 1
    assert rel.headway('b', 16., front(20.)) == 1.5                        # never changed lanes
    assert rel.log['changes'] == 2


def test_the_guard_only_loosens_and_its_ceiling_follows():
    env = Env(); env.start('a')
    rel = R.Relaxation(env)
    state, f = dict(id='a', speed=16., allowed_speed=30.), front(21.7)
    bounds, ceiling = base(state, f, None)
    assert ceiling == -4.5                                                  # gw-01's jump, at 1.5 s
    relaxed = R.relaxed_constraints(base, rel)
    bounds2, ceiling2 = relaxed(state, f, None)
    assert ceiling2 > -4.5 and bounds2['following'] > bounds['following'] and set(bounds2) == set(bounds)
    env.time = 50.
    assert relaxed(state, f, None) == (bounds, ceiling)                    # long after the change: the original


def test_wrap_swaps_both_module_copies_inside_the_step_only_and_reports():
    seen = []

    class Fake:
        time, last_change, states = 0., {}, {}

        from contextlib import contextmanager

        @contextmanager
        def _drive_limited(self):
            yield

        def report(self):
            return dict(base=True)

    env = Fake()
    R.wrap(env)
    before = (V05.acceleration_constraints, FLOW.acceleration_constraints)
    with env._drive_limited():
        seen.append(V05.acceleration_constraints is not before[0] and FLOW.acceleration_constraints is not before[1])
        with env._drive_limited():                                          # nested: no second swap
            seen.append(V05.acceleration_constraints is not before[0])
    assert seen == [True, True]
    assert (V05.acceleration_constraints, FLOW.acceleration_constraints) == before
    out = env.report()
    assert out['base'] and out['spacing_relaxation']['changes'] == 0 and out['spacing_relaxation']['settings'] == R.SETTINGS


def test_the_driver_term_is_swapped_for_one_block_only():
    original = v5.bound_term
    with R.driver_bound(1.2):
        assert v5.bound_term is not original
    assert v5.bound_term is original
    with R.driver_bound(1.5):
        assert v5.bound_term is original
    # v12's compose reads the term from that module: with a leader 21.7 m ahead at 16 m/s, a looser term
    _, at15 = v5.compose(16., 0., 16., 2., leaders=[(16., 21.7, 0.)])
    with R.driver_bound(1.2):
        _, at12 = v5.compose(16., 0., 16., 2., leaders=[(16., 21.7, 0.)])
    assert at12['bound'] > at15['bound']


def test_the_driver_is_registered_and_its_step_has_its_own_phase():
    from experiments import hivemind_benchmark as B
    from experiments import hivemind_pool as pool
    assert pool.WATCH_RELAX == R.RELAX and pool.DRIVERS[R.RELAX] == pool.DRIVERS[pool.V05]
    assert B.PHASES['rx'] == 'hivemind-12' and B.ALLOWANCE['hivemind-12'] == dict(decisions=136_000, seconds=75.)
    words = B.AUTHORIZATIONS['hivemind-12']
    assert '"do 1 4 5"' in words and R.RELAX in words and 'No fresh validation row and no held-out row' in words
    assert 'experiments/hivemind_relax.py' in B.SOURCES

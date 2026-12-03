"""Expert v11 (traffic/v16_rule_expert_v11.py): v10 with v3's bound margin while merging, v8's decide with v11's
names, and its registration in the v16 pool and runner. No SUMO run."""
import pytest

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v5 as v5
from traffic import v16_rule_expert_v8 as v8
from traffic import v16_rule_expert_v9 as v9
from traffic import v16_rule_expert_v10 as v10
from traffic import v16_rule_expert_v11 as v11

_PATCHED = ('RULE_DRIVERS', 'ROW_SETS', '_row_set', '_driver', '_worker_main', '_worker_setup',
            '_v16_installed')


@pytest.fixture(autouse=True, scope='module')
def _restore_the_pool_module():
    """experiments/v16_pool patches experiments/v15_pool when imported; put the pool module back afterwards."""
    from experiments import v15_pool as P
    saved = {name: getattr(P, name) for name in _PATCHED if hasattr(P, name)}
    from experiments import v16_pool as V
    V.install()
    yield
    for name in _PATCHED:
        if name in saved:
            setattr(P, name, saved[name])
        elif hasattr(P, name):
            delattr(P, name)


def test_v11_is_v10_without_change_2():
    assert v11.DRIVER == 'rule:expert-v11' and v11.RuleExpert.__mro__[1] is v10.RuleExpert
    assert v11.SETTINGS == dict(v10.SETTINGS, merge_bound_margin_m_s=1.0)
    assert {k: v for k, v in v11.SETTINGS.items() if v9.SETTINGS.get(k) != v} == dict(
        merge_time_gap_s=1.2, merge_bound_margin_m_s=v3.SETTINGS['bound_margin_m_s'])
    assert v10.SETTINGS['merge_bound_margin_m_s'] == 0.5                              # v10 unchanged
    decide = v11.RuleExpert.decide
    assert decide.__code__ is v8.RuleExpert.decide.__code__ and decide.__closure__ is None
    assert decide.__globals__['SETTINGS'] is v11.SETTINGS and decide.__globals__['compose'] is v11.compose


@pytest.mark.parametrize('merge', [False, True])
@pytest.mark.parametrize('leader', [(12., 25., 0.), (8., 18., -1.), (20., 40., 0.5)])
def test_compose_is_v5s_with_v11s_settings_and_v3s_margin(merge, leader):
    args = (13., 0.2, 18., 2.0)
    got = v11.compose(*args, leaders=[leader], merge=merge)
    assert got == v5.compose(*args, leaders=[leader], merge=merge, s=v11.SETTINGS)
    assert v11.SETTINGS['bound_margin_m_s'] == v11.SETTINGS['merge_bound_margin_m_s'] == 1.0


def test_the_pool_and_runner_know_v11():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    assert V.V11 in P.RULE_DRIVERS and type(P._driver(V.V11)) is v11.RuleExpert
    assert 'traffic/v16_rule_expert_v11.py' in B.SOURCES
    assert B._settings(V.V11) == dict(B._settings(V.V10), merge_bound_margin_m_s=1.0)


def test_the_fourth_development_set_the_third_held_out_set_and_the_raised_cap():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    assert V.DEV_D_SEEDS == V.HELD_OUT_2_SEEDS and {V.DEV_D_ROW_SET, V.HELD_OUT_3_ROW_SET} <= set(P.ROW_SETS)
    earlier = {*range(6952001, 6952006), *range(6953001, 6953004), *V.HELD_OUT_SEEDS, *V.DEV_B_SEEDS,
               *V.HELD_OUT_2_SEEDS}
    assert len(set(V.HELD_OUT_3_SEEDS)) == 3 and not set(V.HELD_OUT_3_SEEDS) & earlier
    assert B.PHASES[B.DEV_D] == 'v16-2' and B.PHASES[B.HELD_3] == 'v16-5' and B.HELD_3 in B.HELD_SETS
    assert B.ALLOWANCE[B.DEV] == dict(decisions=2_000_000, seconds=1_100.) and B.ALLOWANCE[B.DEV_D] is B.ALLOWANCE[B.DEV]
    assert B.ALLOWANCE[B.HELD_3]['decisions'] + 82_754 == B.ALLOWANCE[B.HELD_2]['decisions']    # held-out-2's charge
    assert B.ALLOWANCE[B.HELD_3]['seconds'] <= B.ALLOWANCE[B.HELD_2]['seconds'] - 51.844


def test_the_fourth_held_out_set_runs_210_rows_once_in_its_own_phase():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    earlier = {*range(6952001, 6952006), *range(6953001, 6953004), *V.HELD_OUT_SEEDS, *V.DEV_B_SEEDS,
               *V.HELD_OUT_2_SEEDS, *V.HELD_OUT_3_SEEDS}
    assert len(set(V.HELD_OUT_4_SEEDS)) == 15 and not set(V.HELD_OUT_4_SEEDS) & earlier
    assert V.HELD_OUT_4_ROW_SET in P.ROW_SETS and B.HELD_4 in B.HELD_SETS and B.PHASES[B.HELD_4] == 'v16-6'
    assert B.ALLOWANCE[B.HELD_4] == dict(decisions=460_000, seconds=400.)    # inside the study's 413.8 s left
    assert '189 of 210' in B.GOAL['held_out_4'] and 'Run 210 fresh rows' in B.AUTHORIZATION
    rows = V.held_out_4_rows(contract.build_config(B.ROUND_INDEX))
    cases = v15_benchmark.CASES
    assert len(rows) == 210 == cases * 15
    assert all(rows[cases * k + c]['seed'] == s and rows[cases * k + c]['case']['id'] == rows[c]['case']['id']
               for k, s in enumerate(V.HELD_OUT_4_SEEDS) for c in range(cases))
    with pytest.raises(ValueError, match='every held-out row'):
        B.resolve('t', V.V11, B.HELD_4, rows=[0])


def test_the_study_set_and_the_raise():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    earlier = {*range(6952001, 6952006), *range(6953001, 6953004), *V.HELD_OUT_SEEDS, *V.DEV_B_SEEDS,
               *V.HELD_OUT_2_SEEDS, *V.HELD_OUT_3_SEEDS, *V.HELD_OUT_4_SEEDS}
    assert len(set(V.STUDY_SEEDS)) == 30 and not set(V.STUDY_SEEDS) & earlier
    assert V.STUDY_ROW_SET in P.ROW_SETS and B.STUDY not in B.HELD_SETS and B.PHASES[B.STUDY] == 'v16-7'
    assert B.STUDY_RAISE_S == 800. + 300. + 50. + 571. + 5.5 + 15. + 571.7 and B.ALLOWANCE[B.STUDY] == dict(decisions=1_000_000,
                                                                                          seconds=700.)
    # (800 s after held-out-4; 300 s more after held-out-6, tests/test_v16_rule_expert_v12.py; the decision cap from
    # 900,000 to 1,000,000 for expert v13's study check, tests/test_v16_rule_expert_v13.py; 50 s more with plan v17's
    # decision v17-7, tests/test_v17_variant_all.py; 571 s more with physics plan v01's decision P-1,
    # tests/test_physics_v01.py)
    assert 'raise budget to get more data to study' in B.AUTHORIZATION
    rows = V.study_rows(contract.build_config(B.ROUND_INDEX))
    assert len(rows) == 420 and rows[v15_benchmark.CASES * 29]['seed'] == V.STUDY_SEEDS[-1]

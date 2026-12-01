"""Expert v10 (traffic/v16_rule_expert_v10.py): v8's decide with v10's names, the merge spacing, the steady following
gap inside the gate's band, and its registration in the v16 pool and runner. No SUMO run."""
import pytest

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v5 as v5
from traffic import v16_rule_expert_v8 as v8
from traffic import v16_rule_expert_v9 as v9
from traffic import v16_rule_expert_v10 as v10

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


def test_v10_is_v9_with_v8s_decide_code_under_v10s_names():
    assert v10.DRIVER == 'rule:expert-v10' and v10.RuleExpert.__mro__[1] is v9.RuleExpert
    decide = v10.RuleExpert.decide
    assert decide.__code__ is v8.RuleExpert.decide.__code__ and decide.__closure__ is None
    assert decide.__globals__['SETTINGS'] is v10.SETTINGS and decide.__globals__['compose'] is v10.compose
    names = set(decide.__code__.co_names) - {'SETTINGS', 'compose'}
    assert all(decide.__globals__[n] is v8.__dict__[n] for n in names if n in v8.__dict__)
    assert v10.RuleExpert._junction is v9.RuleExpert._junction
    assert v10.SETTINGS == dict(v9.SETTINGS, merge_time_gap_s=1.2, merge_bound_margin_m_s=0.5)
    assert v10.NEW_SETTINGS == v9.NEW_SETTINGS + ('merge_bound_margin_m_s',)
    assert v9.SETTINGS['merge_time_gap_s'] == 1.6 and v9.SETTINGS['bound_margin_m_s'] == 1.0     # unchanged


@pytest.mark.parametrize('merge', [False, True])
@pytest.mark.parametrize('leader', [(12., 25., 0.), (8., 18., -1.), (20., 40., 0.5)])
def test_compose_passes_v10s_settings_and_the_margin_only_while_merging(merge, leader):
    s = dict(v10.SETTINGS, bound_margin_m_s=0.5) if merge else v10.SETTINGS
    args = (13., 0.2, 18., 2.0)
    got = v10.compose(*args, leaders=[leader], merge=merge)
    assert got == v5.compose(*args, leaders=[leader], merge=merge, s=s)
    if merge:
        assert got != v5.compose(*args, leaders=[leader], merge=True)        # v5's settings would differ


@pytest.mark.parametrize('speed', [5., 10., 15., 20., 25.])
def test_the_steady_merge_gap_is_the_bounds_and_inside_the_band(speed):
    s = dict(v10.SETTINGS, bound_margin_m_s=v10.SETTINGS['merge_bound_margin_m_s'])
    gap = 1.5 * speed + 2.5 + 2. * s['bound_margin_m_s']                   # bound speed = vL + margin
    assert gap == pytest.approx(1.5 * speed + 3.5)
    bound, headroom = v3.bound_term(speed, speed, 0., gap, s)
    assert headroom == pytest.approx(0.5) and bound == pytest.approx(0.)
    idm = v3.idm_interaction(speed, speed, gap, time_gap=s['merge_time_gap_s'], min_gap=s['merge_min_gap_m'], s=s)
    assert idm > 0.                                                          # IDM does not bind
    road = (gap - 2.5) / 1.5                                                 # the planner's speed for this gap
    assert road - 2. <= speed <= road + 2. and gap / speed >= 1.5
    old = 1.5 * speed + 2.5 + 2. * v3.SETTINGS['bound_margin_m_s']
    v5_gap = max(old, v5.SETTINGS['merge_min_gap_m'] + v5.SETTINGS['merge_time_gap_s'] * speed)
    assert gap < v5_gap


def test_the_pool_and_runner_know_v10():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    assert V.V10 in P.RULE_DRIVERS and type(P._driver(V.V10)) is v10.RuleExpert
    assert 'traffic/v16_rule_expert_v10.py' in B.SOURCES
    assert B._settings(V.V10) == dict(B._settings(V.V9), merge_time_gap_s=1.2, merge_bound_margin_m_s=0.5)

"""Expert v6 (traffic/v16_rule_expert_v6.py): the copied gap selection against v3's, the yield headway, and its
registration in the v16 pool and runner. No SUMO run."""
import ast
import difflib
import inspect
import json
import textwrap
from pathlib import Path

import pytest

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v5 as v5
from traffic import v16_rule_expert_v6 as v6

ROOT = Path(__file__).resolve().parents[1]
_PATCHED = ('RULE_DRIVERS', 'ROW_SETS', '_row_set', '_driver', '_worker_main', '_worker_setup',
            '_v16_installed')


@pytest.fixture(autouse=True, scope='module')
def _restore_the_pool_module():
    """experiments/v16_pool patches experiments/v15_pool when imported; put the pool module back afterwards."""
    from experiments import v15_pool as P
    saved = {name: getattr(P, name) for name in _PATCHED if hasattr(P, name)}
    from experiments import v16_pool as V
    V.install()                      # patched for these tests even when another module's tests restored it first
    yield
    for name in _PATCHED:
        if name in saved:
            setattr(P, name, saved[name])
        elif hasattr(P, name):
            delattr(P, name)


def _lines(function):
    tree = ast.parse(textwrap.dedent(inspect.getsource(function))).body[0]
    if isinstance(tree.body[0], ast.Expr) and isinstance(tree.body[0].value, ast.Constant):
        tree.body = tree.body[1:]
    return ast.unparse(tree).splitlines()


def _changed(old, new):
    return [line[0] + line[1:].strip() for line in difflib.unified_diff(_lines(old), _lines(new), lineterm='', n=0)
            if line[:1] in '+-' and not line.startswith(('+++', '---'))]


def test_v5_is_unchanged_since_its_development_runs():
    from traffic.highway_flow_contract import file_digest
    for step in ('dev-01', 'dev-b-01'):
        path = ROOT / f'outputs/highway-merge-v16/benchmark/{step}/resolved-config.json'
        if not path.exists():
            pytest.skip('The v16 development outputs are not in this checkout')
        sources = json.loads(path.read_text())['sources']
        for name in ('traffic/v15_rule_expert.py', 'traffic/v16_rule_expert_v5.py'):
            assert file_digest(ROOT / name) == sources[name], (step, name)


def test_v6_is_a_new_driver_with_v5s_settings_plus_the_rear_yield_headway():
    assert v6.DRIVER == 'rule:expert-v6' and v6.RuleExpert.__mro__[1] is v5.RuleExpert
    assert set(v6.SETTINGS) - set(v5.SETTINGS) == set(v6.NEW_SETTINGS) == {'yield_rear_headway_s'}
    assert all(v6.SETTINGS[k] == v for k, v in v5.SETTINGS.items())
    assert v6.SETTINGS['yield_rear_headway_s'] == 0.5 and v3.SETTINGS['yield_headway_s'] == 1.0


def test_the_copied_select_gap_differs_from_v3s_only_in_its_marked_yield_rule():
    assert _changed(v3.select_gap, v6.select_gap) == [
        "+cleared = when + length / max(rear_speed, 1.0) + s['yield_rear_headway_s']",
        "-if when > arrival - s['yield_headway_s']:",
        "-arrival, waited = (when + s['yield_headway_s'], waited + [vid])",
        '+if cleared > arrival:',
        '+arrival, waited = (cleared, waited + [vid])',
        "-arrival, waited = (when + s['yield_headway_s'], waited + [vid])",
        '+arrival, waited = (cleared, waited + [vid])']
    source = inspect.getsource(v6.select_gap)
    code = [row for row in source.splitlines() if 'cleared' in row and row.lstrip().startswith(('cleared =', 'if cleared',
                                                                                                'arrival, waited'))]
    assert len(code) == 4 and all('# v6' in row for row in code)


def test_the_copied_junction_is_v3s_with_v6s_names():
    assert _changed(v3.RuleExpert._junction, v6.RuleExpert._junction) == []
    names = v6.RuleExpert._junction.__globals__
    assert names['select_gap'] is v6.select_gap and names['SETTINGS'] is v6.SETTINGS
    assert v6.RuleExpert.decide is v5.RuleExpert.decide


@pytest.mark.parametrize('ahead_speed', [25., 20., 10., 5.])
def test_the_entry_waits_until_the_rear_of_the_car_ahead_has_cleared(ahead_speed):
    stop, speed, length = 10., 5., 4.8
    go_s = v3.run_up(speed, stop, 20.)[0]                     # about 1.6 s
    for before in (0.1, 0.4, 0.8, 1.2):                       # its front passes this long before we would arrive
        stream = [(ahead_speed * (go_s - before), ahead_speed, 'ahead', None)]
        plan = v6.select_gap(stop, speed, stream, length, 20.)
        cleared = go_s - before + length / ahead_speed + 0.5
        if cleared > go_s:
            assert plan['waited_for'] == ['ahead'] and plan['T'] == pytest.approx(cleared)
        else:
            assert plan['waited_for'] == [] and plan['T'] == pytest.approx(go_s)
        assert plan['T'] - (go_s - before) >= length / ahead_speed + 0.5 - 1e-9 or not plan['waited_for'] and             before >= length / ahead_speed + 0.5


def test_fast_cars_ahead_hold_the_entry_less_and_slow_ones_more_than_v3():
    stop, speed, length = 10., 5., 4.8
    go_s = v3.run_up(speed, stop, 20.)[0]
    for ahead_speed, sooner in ((25., True), (5., False)):
        stream = [(ahead_speed * (go_s - 0.2), ahead_speed, 'ahead', None)]
        old = v3.select_gap(stop, speed, stream, length, 20.)
        new = v6.select_gap(stop, speed, stream, length, 20.)
        assert (new['T'] < old['T']) is sooner and (new['T'] > old['T']) is (not sooner)


def test_the_car_behind_the_gap_is_judged_as_before():
    """A car next behind that SUMO's IDM would brake for harder than entry_safe rejects the gap under both."""
    stop, speed = 10., 5.
    go_s = v3.run_up(speed, stop, 20.)[0]
    stream = [(25. * (go_s + 0.8), 25., 'behind', None)]      # it would reach our point 0.8 s after we cross
    assert v3.select_gap(stop, speed, stream, 5., 20.)['waited_for'] == ['behind']
    assert v6.select_gap(stop, speed, stream, 5., 20.)['waited_for'] == ['behind']


def test_the_pool_and_runner_know_v6():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    assert V.V6 in P.RULE_DRIVERS and isinstance(P._driver(V.V6), v6.RuleExpert)
    assert P.Task(V.DEV_B_ROW_SET, 0, V.V6).driver == V.V6
    from experiments import v16_benchmark as B
    assert B._settings(V.V6) == dict(merge_time_gap_s=1.6, merge_min_gap_m=3.0, free_min_m_s2=-2.8,
                                     yield_rear_headway_s=0.5)
    assert 'traffic/v16_rule_expert_v6.py' in B.SOURCES

"""Expert v7 (traffic/v16_rule_expert_v7.py): the copied gap selection against v3's, the front gap rule, and its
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
from traffic import v16_rule_expert_v7 as v7
from traffic.highway_flow_rl_v03_rewards import required_gap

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


def test_v5_and_v6_are_unchanged_since_their_development_runs():
    from traffic.highway_flow_contract import file_digest
    for step, names in (('dev-01', ('traffic/v15_rule_expert.py', 'traffic/v16_rule_expert_v5.py')),
                        ('dev-b-01', ('traffic/v15_rule_expert.py', 'traffic/v16_rule_expert_v5.py')),
                        ('dev-02', ('traffic/v15_rule_expert.py', 'traffic/v16_rule_expert_v5.py',
                                    'traffic/v16_rule_expert_v6.py'))):
        path = ROOT / f'outputs/highway-merge-v16/benchmark/{step}/resolved-config.json'
        if not path.exists():
            pytest.skip('The v16 development outputs are not in this checkout')
        sources = json.loads(path.read_text())['sources']
        for name in names:
            assert file_digest(ROOT / name) == sources[name], (step, name)


def test_v7_is_a_new_driver_on_v5_with_only_the_planners_car_length_added():
    assert v7.DRIVER == 'rule:expert-v7' and v7.RuleExpert.__mro__[1] is v5.RuleExpert
    assert set(v7.SETTINGS) - set(v5.SETTINGS) == set(v7.NEW_SETTINGS) == {'front_length_m'}
    assert all(v7.SETTINGS[k] == v for k, v in v5.SETTINGS.items())
    assert v7.SETTINGS['front_length_m'] == 4.8 and v7.SETTINGS['yield_headway_s'] == v3.SETTINGS['yield_headway_s'] == 1.


def test_the_copied_earliest_gap_differs_from_v3s_select_gap_only_in_its_marked_front_rule():
    assert _changed(v3.select_gap, v7.earliest_gap) == [
        '-def select_gap(stop, speed, stream, length=5.0, cap=20.0, safe=None, s=SETTINGS):',
        '+def earliest_gap(stop, speed, stream, length=5.0, cap=20.0, safe=None, s=SETTINGS):',
        '+clear_at = front_hold(when, rear_speed, go_speed, s)',
        "-if when > arrival - s['yield_headway_s']:",
        "-arrival, waited = (when + s['yield_headway_s'], waited + [vid])",
        '+if clear_at > arrival:',
        '+arrival, waited = (clear_at, waited + [vid])',
        "-arrival, waited = (when + s['yield_headway_s'], waited + [vid])",
        '+arrival, waited = (clear_at, waited + [vid])']
    code = [row for row in inspect.getsource(v7.earliest_gap).splitlines() if 'clear_at' in row]
    assert len(code) == 4 and all('# v7' in row for row in code)


def test_the_copied_junction_is_v3s_with_v7s_names():
    assert _changed(v3.RuleExpert._junction, v7.RuleExpert._junction) == []
    names = v7.RuleExpert._junction.__globals__
    assert names['select_gap'] is v7.select_gap and names['SETTINGS'] is v7.SETTINGS
    assert v7.RuleExpert.decide is v5.RuleExpert.decide


@pytest.mark.parametrize('ahead_speed', [27., 20., 10., 5.])
@pytest.mark.parametrize('crossing_speed', [2., 3., 10., 15.])
def test_the_front_hold_is_the_required_gap_and_never_longer_than_v3s(ahead_speed, crossing_speed):
    hold = v7.front_hold(10., ahead_speed, crossing_speed)
    to_gap = (4.8 + required_gap(crossing_speed, ahead_speed)) / ahead_speed
    assert hold == pytest.approx(10. + min(1., to_gap))
    assert hold <= 10. + v3.SETTINGS['yield_headway_s'] + 1e-12
    if hold < 11.:                    # earlier than v3: the car ahead's rear is the required gap ahead when we cross
        assert ahead_speed * (hold - 10.) - 4.8 == pytest.approx(required_gap(crossing_speed, ahead_speed))
        assert ahead_speed > crossing_speed


def test_a_slow_crossing_behind_a_fast_car_goes_sooner_than_v3_and_a_fast_one_as_v3():
    stop, cap, length = 2.5, 20., 4.8
    for speed, ahead_speed, sooner in ((1., 26.8, True), (1., 20.8, True), (12., 15.5, False), (1., 8., False)):
        go_s, go_speed = v3.run_up(speed, stop if speed < 5. else 60., cap)
        line = stop if speed < 5. else 60.
        stream = [(ahead_speed * (go_s - 0.2), ahead_speed, 'ahead', None)]      # its front passes 0.2 s before
        old = v3.select_gap(line, speed, stream, length, cap)
        new = v7.select_gap(line, speed, stream, length, cap)
        assert old['waited_for'] == ['ahead'] and old['T'] == pytest.approx(go_s - 0.2 + 1.)
        if sooner:
            assert new['T'] < old['T'] and new['T'] == pytest.approx(v7.front_hold(go_s - 0.2, ahead_speed, go_speed))
        else:
            assert new['T'] == pytest.approx(old['T'])


def test_an_earlier_gap_that_only_the_shorter_wait_opens_is_not_taken():
    """A fast car ahead, then a car behind whose gap is acceptable only with v7's shorter wait: v7 keeps v3's plan."""
    stop, speed, cap, length = 2.5, 1., 20., 4.8
    go_s = v3.run_up(speed, stop, cap)[0]
    ahead = (26.8 * (go_s - 0.2), 26.8, 'ahead', None)
    found = []
    for k in range(400):
        behind_s = go_s + 0.3 + 0.02 * k                # when the car behind would reach our point
        stream = [ahead, (20. * behind_s, 20., 'behind', None)]
        old, new = v3.select_gap(stop, speed, stream, length, cap), v7.earliest_gap(stop, speed, stream, length, cap)
        if new['rear'] == 'behind' and old['rear'] != 'behind':
            found.append(stream)
            assert v7.select_gap(stop, speed, stream, length, cap) == old
    assert found                                        # the case exists in this geometry


def test_the_same_gap_is_entered_sooner():
    stop, speed, cap, length = 2.5, 1., 20., 4.8
    go_s = v3.run_up(speed, stop, cap)[0]
    stream = [(26.8 * (go_s - 0.2), 26.8, 'ahead', None), (20. * (go_s + 12.), 20., 'far', None)]
    old, new = v3.select_gap(stop, speed, stream, length, cap), v7.select_gap(stop, speed, stream, length, cap)
    assert old['rear'] == new['rear'] == 'far' and new['T'] < old['T']
    assert new == v7.earliest_gap(stop, speed, stream, length, cap)


def test_the_car_behind_the_gap_is_judged_as_before():
    """A car next behind that SUMO's IDM would brake for harder than entry_safe rejects the gap under both."""
    stop, speed = 10., 5.
    go_s = v3.run_up(speed, stop, 20.)[0]
    stream = [(25. * (go_s + 0.8), 25., 'behind', None)]      # it would reach our point 0.8 s after we cross
    assert v3.select_gap(stop, speed, stream, 5., 20.)['waited_for'] == ['behind']
    assert v7.select_gap(stop, speed, stream, 5., 20.)['waited_for'] == ['behind']


def test_the_pool_and_runner_know_v7():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    assert V.V7 in P.RULE_DRIVERS and isinstance(P._driver(V.V7), v7.RuleExpert)
    assert P.Task(V.DEV_B_ROW_SET, 0, V.V7).driver == V.V7
    from experiments import v16_benchmark as B
    assert B._settings(V.V7) == dict(merge_time_gap_s=1.6, merge_min_gap_m=3.0, free_min_m_s2=-2.8,
                                     front_length_m=4.8)
    assert 'traffic/v16_rule_expert_v7.py' in B.SOURCES

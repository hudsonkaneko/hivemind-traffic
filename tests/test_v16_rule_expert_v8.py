"""Experts v8 and v9 (traffic/v16_rule_expert_v8.py, traffic/v16_rule_expert_v9.py): v8's copied decide against v5's,
the wait profile, v9's composition of v7 and v8, their registration in the v16 pool and runner, and the third
development set and second held-out set. No SUMO run."""
import ast
import difflib
import inspect
import json
import textwrap
from pathlib import Path

import pytest

from traffic import v16_rule_expert_v5 as v5
from traffic import v16_rule_expert_v7 as v7
from traffic import v16_rule_expert_v8 as v8
from traffic import v16_rule_expert_v9 as v9

ROOT = Path(__file__).resolve().parents[1]
_PATCHED = ('RULE_DRIVERS', 'ROW_SETS', '_row_set', '_driver', '_worker_main', '_v16_installed')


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


def test_v5_is_unchanged_since_its_runs():
    from traffic.highway_flow_contract import file_digest
    for step in ('dev-01', 'dev-b-01', 'held-out'):
        path = ROOT / f'outputs/highway-merge-v16/benchmark/{step}/resolved-config.json'
        if not path.exists():
            pytest.skip('The v16 benchmark outputs are not in this checkout')
        sources = json.loads(path.read_text())['sources']
        for name in ('traffic/v15_rule_expert.py', 'traffic/v16_rule_expert_v5.py'):
            assert file_digest(ROOT / name) == sources[name], (step, name)


def test_v8_is_a_new_driver_on_v5_with_only_its_wait_settings_added():
    assert v8.DRIVER == 'rule:expert-v8' and v8.RuleExpert.__mro__[1] is v5.RuleExpert
    assert set(v8.SETTINGS) - set(v5.SETTINGS) == set(v8.NEW_SETTINGS)
    assert all(v8.SETTINGS[k] == v for k, v in v5.SETTINGS.items())
    assert v8.NEW_SETTINGS == ('wait_run_up_s', 'wait_on_time_m_s2')
    assert v8.SETTINGS['wait_on_time_m_s2'] < 0. < v8.SETTINGS['wait_run_up_s']


def test_the_copied_decide_differs_from_v5s_only_in_its_marked_waiting_branch():
    assert _changed(v5.RuleExpert.decide, v8.RuleExpert.decide) == [
        '+waiting = None',
        "-target = min(target, junction['hold_m_s'])",
        "-extra['stop_line'] = idm_interaction(speed, 0.0, junction['stop_line'] + s['idm_min_gap_m'] - "
        "s['stop_line_margin_m'])",
        "+waiting = wait_profile(speed, junction['stop_line'], junction['arrive_s'], junction['hold_m_s'], s)",
        "+if waiting['phase'] == 'run_up':",
        "+target = speed + waiting['a'] / s['free_gain_per_s']",
        '+else:',
        "+target = min(target, waiting['hold_m_s'])",
        "+extra['stop_line'] = idm_interaction(speed, 0.0, junction['stop_line'] + s['idm_min_gap_m'] - "
        "s['stop_line_margin_m'])",
        "-record = dict(t=round(env.time, 3), agent=agent, v=round(speed, 4), a=round(measured, 4), "
        "target=round(target, 4), source=source, plan=round(plan_target, 4), curve=None if math.isinf(cap) else "
        "round(cap, 3), ceiling=round(ceiling, 4), terms={k: round(v, 4) for k, v in terms.items()}, "
        "request=round(request, 4), lane=lane, reason=reason, mandatory=mandatory, maneuver=in_maneuver, "
        "leaders=named, mask=[int(m) for m in mask], safety=safety, projected=None if projected is None else "
        "dict(id=projected[3], gap=round(projected[4], 2), at_shared=round(projected[0], 2), "
        "speed=round(projected[1], 3)), junction=junction, lane_end_stop=None if stopping is None or "
        "math.isinf(stopping) else round(stopping, 3), dilemma_commit=bool(stopping is not None and stopping > "
        "s['dilemma_m_s2']), pull_away=pull_away, task=env.task, merging=merge)",
        "+record = dict(t=round(env.time, 3), agent=agent, v=round(speed, 4), a=round(measured, 4), "
        "target=round(target, 4), source=source, plan=round(plan_target, 4), curve=None if math.isinf(cap) else "
        "round(cap, 3), ceiling=round(ceiling, 4), terms={k: round(v, 4) for k, v in terms.items()}, "
        "request=round(request, 4), lane=lane, reason=reason, mandatory=mandatory, maneuver=in_maneuver, "
        "leaders=named, mask=[int(m) for m in mask], safety=safety, projected=None if projected is None else "
        "dict(id=projected[3], gap=round(projected[4], 2), at_shared=round(projected[0], 2), "
        "speed=round(projected[1], 3)), junction=junction, lane_end_stop=None if stopping is None or "
        "math.isinf(stopping) else round(stopping, 3), dilemma_commit=bool(stopping is not None and stopping > "
        "s['dilemma_m_s2']), pull_away=pull_away, task=env.task, merging=merge, wait=None if waiting is None else "
        "{k: round(v, 4) if isinstance(v, float) else v for k, v in waiting.items()})"]
    code = inspect.getsource(v8.RuleExpert.decide).splitlines()
    body = code[next(k for k, row in enumerate(code) if row.rstrip().endswith('"""') and k > 1) + 1:]   # after the docstring
    marked = [row for row in body if 'waiting' in row]
    assert len(marked) == 7 and all('# v8' in row for row in marked)


@pytest.mark.parametrize('speed,stop,arrive', [(0.5, 5., 3.), (0.91, 5.66, 2.21), (5.86, 17.26, 2.79), (2., 4., 1.5)])
def test_the_run_up_reaches_the_line_at_the_planned_arrival(speed, stop, arrive):
    plan = v8.wait_profile(speed, stop, arrive, hold=speed)
    a = 2. * (stop - speed * arrive) / arrive ** 2
    assert plan == dict(phase='run_up', hold_m_s=None, a=pytest.approx(a))
    assert speed * arrive + .5 * plan['a'] * arrive ** 2 == pytest.approx(stop)


def test_a_car_ahead_of_schedule_holds_as_v5_does():
    plan = v8.wait_profile(4., 3., 2.5, hold=1.2)              # 2 (3 - 10) / 6.25 = -2.24 < -0.5
    assert plan == dict(phase='hold', hold_m_s=1.2, a=None)


@pytest.mark.parametrize('speed,stop,arrive,hold', [(10., 34., 14., 2.43), (0.91, 8.84, 5.77, 0.908),
                                                    (1.0, 30., 8., 1.0), (6., 40., 5., 6.), (0.5, 0.05, 0.08, 0.5)])
def test_away_from_the_arrival_the_hold_is_v5s(speed, stop, arrive, hold):
    assert v8.wait_profile(speed, stop, arrive, hold) == dict(phase='hold', hold_m_s=hold, a=None)


def test_v9_is_v7s_gap_selection_with_v8s_decide():
    assert v9.DRIVER == 'rule:expert-v9' and v9.RuleExpert.__mro__[1] is v7.RuleExpert
    assert v9.RuleExpert.decide is v8.RuleExpert.decide and v9.RuleExpert._junction is v7.RuleExpert._junction
    assert v9.RuleExpert.decide.__globals__['SETTINGS'] is v8.SETTINGS
    assert v9.RuleExpert._junction.__globals__['select_gap'] is v7.select_gap
    assert v9.NEW_SETTINGS == v7.NEW_SETTINGS + v8.NEW_SETTINGS
    assert v9.SETTINGS == dict(v5.SETTINGS, front_length_m=4.8, wait_run_up_s=3.0, wait_on_time_m_s2=-0.5)
    assert all(v9.SETTINGS[k] == v7.SETTINGS[k] for k in v7.SETTINGS)
    assert all(v9.SETTINGS[k] == v8.SETTINGS[k] for k in v8.SETTINGS)


def test_v7_is_unchanged_since_dev_03():
    from traffic.highway_flow_contract import file_digest
    path = ROOT / 'outputs/highway-merge-v16/benchmark/dev-03/resolved-config.json'
    if not path.exists():
        pytest.skip('The v16 benchmark outputs are not in this checkout')
    sources = json.loads(path.read_text())['sources']
    assert file_digest(ROOT / 'traffic/v16_rule_expert_v7.py') == sources['traffic/v16_rule_expert_v7.py']


# --------------------------------------------------------------------------- the pool and the runner

def test_the_pool_and_runner_know_v8_and_v9():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    for driver, module in ((V.V8, v8), (V.V9, v9)):
        assert driver in P.RULE_DRIVERS and type(P._driver(driver)) is module.RuleExpert
        assert P.Task(V.DEV_C_ROW_SET, 0, driver).driver == driver
        assert f'traffic/v16_rule_expert_{driver[-2:]}.py' in B.SOURCES
    assert B._settings(V.V8) == dict(merge_time_gap_s=1.6, merge_min_gap_m=3.0, free_min_m_s2=-2.8, wait_run_up_s=3.0,
                                     wait_on_time_m_s2=-0.5)
    assert B._settings(V.V9) == dict(B._settings(V.V8), front_length_m=4.8)


def test_the_third_development_set_is_the_spent_held_out_rows():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from traffic import highway_flow_rl_v14_contract as contract
    cfg = contract.build_config(24)
    assert V.DEV_C_SEEDS == V.HELD_OUT_SEEDS
    assert V.dev_c_rows(cfg) == V.held_out_rows(cfg) == P._row_set(cfg, V.DEV_C_ROW_SET)
    assert V.DEV_C_ROW_SET in P.ROW_SETS


def test_the_second_held_out_seeds_are_new_and_its_rows_are_v15s_cases():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark as B
    used = (set(B.DEVELOPMENT_SEEDS) | set(B.HELD_OUT_SEEDS) | set(B.V02_HELD_OUT) | set(B.V14_DIAGNOSIS)
            | set(V.HELD_OUT_SEEDS) | set(V.DEV_B_SEEDS))
    assert len(V.HELD_OUT_2_SEEDS) == 3 and not set(V.HELD_OUT_2_SEEDS) & used
    assert all(s < B.TRAINING_SEEDS_FROM for s in V.HELD_OUT_2_SEEDS)
    cfg = contract.build_config(24)
    rows, dev = V.held_out_2_rows(cfg), B.development_rows(cfg)
    assert len(rows) == 42 and P._row_set(cfg, V.HELD_OUT_2_ROW_SET) == rows
    for k, seed in enumerate(V.HELD_OUT_2_SEEDS):
        for c in range(B.CASES):
            row = rows[B.CASES * k + c]
            assert row['seed'] == seed
            assert {k2: v for k2, v in row.items() if k2 != 'seed'} == {k2: v for k2, v in dev[c].items() if k2 != 'seed'}
    with pytest.raises(ValueError):
        P.Task(V.HELD_OUT_2_ROW_SET, 0, V.V9, mode='collect')


def test_the_runner_phases_and_the_second_held_out_check():
    from experiments import v16_benchmark as B
    assert B.PHASES[B.DEV_C] == 'v16-2' and B.ALLOWANCE[B.DEV_C] == B.ALLOWANCE[B.DEV]
    assert B.PHASES[B.HELD_2] == 'v16-4' and B.PHASES[B.HELD] == 'v16-3'
    assert B.ALLOWANCE[B.HELD_2]['seconds'] <= B.ALLOWANCE[B.HELD]['seconds'] - 54.625   # the unused part of v16-3's cap
    if not (ROOT / B.BASELINE / 'results.jsonl').exists():
        pytest.skip('Phase 2 run 3 outputs are not in this checkout')
    with pytest.raises(ValueError):
        B.resolve('t', B.V.V9, B.HELD_2, [0, 1])
    with pytest.raises(ValueError):
        B.resolve('t', B.V.V5, B.HELD)                       # the first held-out check has run
    config = B.resolve('t', B.V.V9, B.DEV_C, [9, 11])
    assert config['phase'] == 'v16-2' and [r['seed'] for r in config['rows']] == [B.V.DEV_C_SEEDS[0]] * 2
    held = B.resolve('t', B.V.V9, B.HELD_2)
    assert held['phase'] == 'v16-4' and held['requested_rows'] == list(range(42))
    assert 'second attempt' in held['held_out'] and not held['charge']['raise_needed']

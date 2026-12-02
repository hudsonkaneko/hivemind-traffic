"""Expert v5 (traffic/v16_rule_expert_v5.py), the v16 pool extension (experiments/v16_pool.py) and the v16 benchmark
runner (experiments/v16_benchmark.py): the copied code against v3's, the merge spacing against the gate's band and the
headway gate, the free-road floor, the pool registration and the held-out seeds. No SUMO run."""
import ast
import difflib
import inspect
import json
import math
import random
import textwrap
from pathlib import Path
from types import SimpleNamespace

import pytest

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v5 as v5

ROOT = Path(__file__).resolve().parents[1]
S = v5.SETTINGS
_PATCHED = ('RULE_DRIVERS', 'ROW_SETS', '_row_set', '_driver', '_worker_main', '_worker_setup',
            '_v16_installed')


@pytest.fixture(autouse=True, scope='module')
def _restore_the_pool_module():
    """experiments/v16_pool patches experiments/v15_pool when imported; put the pool module back after these tests so
    no other test sees the patch, whatever the order."""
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


# --------------------------------------------------------------------------- v3 unchanged, v5 a new driver

def test_the_files_the_recorded_runs_pin_are_unchanged():
    """Expert v3 keeps the bytes Stage 5's configuration recorded. The pool changed twice since: decision v17-3 added
    the 'eidm-cah' background variant (a6d4d36), and decision v17-10 added 'idm-overtake-right'. Each left the 'idm'
    and 'krauss' paths as they were. Its bytes are pinned to decision v17-10's configuration since
    (tests/test_v15_rule_expert_v4.py)."""
    from traffic.highway_flow_contract import file_digest
    sources = json.loads((ROOT / 'configs/evaluation/v15-stage5-held-out.json').read_text())['sources']
    assert file_digest(ROOT / 'traffic/v15_rule_expert.py') == sources['traffic/v15_rule_expert.py']
    variant = json.loads((ROOT / 'configs/evaluation/slim/v17-overtake-right-all-merges.json').read_text()
                         )['settings']['sources']
    assert file_digest(ROOT / 'experiments/v15_pool.py') == variant['experiments/v15_pool.py']


def test_v5_is_a_new_driver_with_v3s_settings_plus_two_and_one_changed():
    assert v5.DRIVER == 'rule:expert-v5' and v3.DRIVER == 'rule:expert-v3'
    assert set(v5.NEW_SETTINGS) == set(S) - set(v3.SETTINGS)
    assert {k: v for k, v in S.items() if k not in v5.NEW_SETTINGS + v5.CHANGED_SETTINGS} == \
        {k: v for k, v in v3.SETTINGS.items() if k not in v5.CHANGED_SETTINGS}
    assert (S['merge_time_gap_s'], S['merge_min_gap_m'], S['free_min_m_s2']) == (1.6, 3.0, -2.8)
    assert v3.SETTINGS['free_min_m_s2'] == -3.0 and v3.SETTINGS['idm_time_gap_s'] == 1.8


def test_the_copied_decide_differs_from_v3s_only_in_its_marked_lines():
    changed = _changed(v3.RuleExpert.decide, v5.RuleExpert.decide)
    assert [c[:1] for c in changed] == ['-', '-', '+', '+', '+']
    assert changed[0] == ('-request, terms = compose(speed, measured, target, ceiling, leaders=leaders, extra=extra, '
                          'pull_away=pull_away)')
    assert changed[2:4] == ['+merge = merging(env, agent)',
                            '+request, terms = compose(speed, measured, target, ceiling, leaders=leaders, extra=extra, '
                            'pull_away=pull_away, merge=merge)']
    assert changed[4][1:] == changed[1][1:].replace('task=env.task)', 'task=env.task, merging=merge)')
    source = inspect.getsource(v5)
    for line in ('merge = merging(env, agent)', 'merge=merge)', 'merging=merge)'):
        assert all('# v5' in row for row in source.splitlines() if line in row and 'def ' not in row), line


def test_the_copied_compose_differs_from_v3s_only_in_its_marked_lines():
    assert _changed(v3.compose, v5.compose) == [
        '-def compose(speed, measured, target, ceiling, *, leaders=(), extra=None, pull_away=False, s=SETTINGS):',
        '+def compose(speed, measured, target, ceiling, *, leaders=(), extra=None, pull_away=False, merge=False, '
        's=SETTINGS):',
        "-terms['idm'] = min((idm_interaction(speed, vl, gap) for vl, gap, _ in leaders))",
        "+spacing = dict(time_gap=s['merge_time_gap_s'], min_gap=s['merge_min_gap_m']) if merge else "
        "dict(time_gap=s['idm_time_gap_s'], min_gap=s['idm_min_gap_m'])",
        "+terms['idm'] = min((idm_interaction(speed, vl, gap, **spacing, s=s) for vl, gap, _ in leaders))"]


def test_with_v3s_settings_and_no_merge_compose_is_v3s():
    rng = random.Random(5)
    settings = dict(v3.SETTINGS, merge_time_gap_s=1.6, merge_min_gap_m=3.0)
    for _ in range(2000):
        speed, measured, target = rng.uniform(0, 30), rng.uniform(-3, 2), rng.uniform(0, 30)
        ceiling = rng.uniform(-1, 2.5)
        leaders = [(rng.uniform(0, 30), rng.uniform(1, 120), rng.uniform(-3, 2)) for _ in range(rng.randint(0, 2))]
        extra = {'stop_line': rng.uniform(-4, 2)} if rng.random() < .3 else {}
        pull = rng.random() < .1
        assert v5.compose(speed, measured, target, ceiling, leaders=leaders, extra=extra, pull_away=pull,
                          s=settings) == v3.compose(speed, measured, target, ceiling, leaders=leaders, extra=extra,
                                                    pull_away=pull)


# --------------------------------------------------------------------------- change 1: merge following

def _steady_gap(speed, merge):
    """The bumper gap behind a leader at the car's own speed where v5's leader terms stop asking for more (the larger
    of IDM's and the following-bound term's zero), found by bisection."""
    def wanted(gap):
        _, terms = v5.compose(speed, 0., speed + 5., 2., leaders=[(speed, gap, 0.)], merge=merge)
        return min(terms['idm'], terms['bound'])
    low, high = .5, 300.
    for _ in range(80):
        mid = .5 * (low + high)
        low, high = (mid, high) if wanted(mid) < 0 else (low, mid)
    return high


@pytest.mark.parametrize('speed', [5., 8., 11.3, 14., 18., 22., 25.])
def test_merge_spacing_sits_inside_the_gate_band_and_above_the_headway_gate(speed):
    gap = _steady_gap(speed, merge=True)
    assert gap == pytest.approx(max(1.5 * speed + 4.5, 1.6 * speed + 3.0), abs=.05)
    assert gap / speed > 1.5 + 1e-6                               # per-car route gate: headway >= 1.5 s
    lower = (gap - 2.5) / 1.5 - 2.                                 # the band's floor from the leader bound
    assert lower <= speed + 1e-6                                    # a car at the leader's speed matches


def test_v3s_spacing_is_outside_the_band_where_v5s_is_inside():
    """Development row 0: agent_0 at 11.3 m/s behind the auxiliary lane's leader."""
    v3_gap, v5_gap = _steady_gap(11.3, merge=False), _steady_gap(11.3, merge=True)
    assert v3_gap == pytest.approx(4.0 + 1.8 * 11.3, abs=.05)
    assert (v3_gap - 2.5) / 1.5 - 2. > 11.3 >= (v5_gap - 2.5) / 1.5 - 2.


def test_merge_spacing_lets_a_run_up_behind_a_faster_leader_use_more_of_the_ceiling():
    """Held-out row 36 at 3.7 s: 13.46 m/s, 33.9 m behind a leader at 15.05 m/s: v3's IDM term asked 1.0 m/s^2."""
    _, old = v5.compose(13.46, 1.0, 20., 2., leaders=[(15.05, 33.9, 1.)], merge=False)
    _, new = v5.compose(13.46, 1.0, 20., 2., leaders=[(15.05, 33.9, 1.)], merge=True)
    assert old['idm'] == pytest.approx(1.001, abs=.01)
    assert new['idm'] > 1.2                                      # +0.24 m/s^2


class _Tracker:
    def __init__(self, status):
        self.status = status


def test_merging_reads_the_environments_merge_tracker():
    env = SimpleNamespace(merge_trackers={'agent_0': _Tracker('pending'), 'agent_2': _Tracker('succeeded'),
                                          'agent_6': _Tracker('failed')})
    assert v5.merging(env, 'agent_0')
    assert not v5.merging(env, 'agent_2') and not v5.merging(env, 'agent_6') and not v5.merging(env, 'agent_1')
    assert not v5.merging(SimpleNamespace(), 'agent_0')


# --------------------------------------------------------------------------- change 2: the free-road floor

def test_the_free_road_term_never_asks_below_minus_2_8():
    request, terms = v5.compose(20., -2.8, 0., 2.)
    assert terms['free'] == -2.8 and request == pytest.approx(-2.8)
    assert v3.compose(20., -3.0, 0., 2.)[1]['free'] == -3.0
    request, terms = v5.compose(20., -4.0, 0., 2., leaders=[(0., 10., -4.5)])
    assert min(terms.values()) < -2.8                              # a leader term still brakes as hard as needed


# --------------------------------------------------------------------------- the pool extension

def test_the_pool_extension_registers_v5_and_the_v16_held_out_rows():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    assert V.V5 in P.RULE_DRIVERS and V.HELD_OUT_ROW_SET in P.ROW_SETS
    assert P._worker_main is V._worker_main and P._driver is V._driver and P._row_set is V._row_set
    task = P.Task(V.HELD_OUT_ROW_SET, 0, V.V5)
    assert task.mode == 'validate'
    with pytest.raises(ValueError):
        P.Task(V.HELD_OUT_ROW_SET, 0, V.V5, mode='collect')
    with pytest.raises(ValueError):
        P.Task('v15-held-out', 0, V.V5)                            # v15's held-out rows stay reserved
    V.install()
    assert P.RULE_DRIVERS.count(V.V5) == 1


def test_the_v16_held_out_seeds_are_new():
    from experiments import v16_pool as V
    from traffic import v15_benchmark as B
    used = set(B.DEVELOPMENT_SEEDS) | set(B.HELD_OUT_SEEDS) | set(B.V02_HELD_OUT) | set(B.V14_DIAGNOSIS)
    assert len(V.HELD_OUT_SEEDS) == 3 and not set(V.HELD_OUT_SEEDS) & used
    assert all(s < B.TRAINING_SEEDS_FROM for s in V.HELD_OUT_SEEDS)


def test_the_v16_held_out_rows_are_v15s_cases_at_the_new_seeds():
    from experiments import v16_pool as V
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark as B
    cfg = contract.build_config(24)
    rows, dev = V.held_out_rows(cfg), B.development_rows(cfg)
    assert len(rows) == 42
    for k, seed in enumerate(V.HELD_OUT_SEEDS):
        for c in range(B.CASES):
            row = rows[B.CASES * k + c]
            assert row['seed'] == seed and row['case']['id'] == dev[c]['case']['id']
            assert {k2: v for k2, v in row.items() if k2 != 'seed'} == {k2: v for k2, v in dev[c].items() if k2 != 'seed'}


def test_the_second_development_set_is_new_seeds_of_the_same_cases():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark as B
    used = (set(B.DEVELOPMENT_SEEDS) | set(B.HELD_OUT_SEEDS) | set(B.V02_HELD_OUT) | set(B.V14_DIAGNOSIS)
            | set(V.HELD_OUT_SEEDS))
    assert len(V.DEV_B_SEEDS) == 3 and not set(V.DEV_B_SEEDS) & used
    assert all(s < B.TRAINING_SEEDS_FROM for s in V.DEV_B_SEEDS)
    cfg = contract.build_config(24)
    rows, dev = V.dev_b_rows(cfg), B.development_rows(cfg)
    assert len(rows) == 42 and P._row_set(cfg, V.DEV_B_ROW_SET) == rows
    for k, seed in enumerate(V.DEV_B_SEEDS):
        for c in range(B.CASES):
            row = rows[B.CASES * k + c]
            assert row['seed'] == seed
            assert {k2: v for k2, v in row.items() if k2 != 'seed'} == {k2: v for k2, v in dev[c].items() if k2 != 'seed'}
    assert V.DEV_B_ROW_SET in P.ROW_SETS and P.Task(V.DEV_B_ROW_SET, 41, V.V5).row == 41


def test_the_pool_builds_v5():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    assert isinstance(P._driver(V.V5), v5.RuleExpert)
    assert type(P._driver('rule:expert-v3')) is v3.RuleExpert


# --------------------------------------------------------------------------- the runner

def test_the_runner_refuses_a_partial_held_out_check_and_unknown_drivers():
    from experiments import v16_benchmark as B
    if not (ROOT / B.BASELINE / 'results.jsonl').exists():
        pytest.skip('Phase 2 run 3 outputs are not in this checkout')
    with pytest.raises(ValueError):
        B.resolve('t', B.V.V5, B.HELD, [0, 1])
    with pytest.raises(ValueError):
        B.resolve('t', 'rule:expert-v99')


def test_the_runner_resolves_a_development_step_with_parity_and_canary():
    from experiments import v16_benchmark as B
    if not (ROOT / B.BASELINE / 'results.jsonl').exists():
        pytest.skip('Phase 2 run 3 outputs are not in this checkout')
    config = B.resolve('t', B.V.V5, B.DEV, [0, 9, 52])
    tasks = config['batches'][0]['tasks']
    assert [t['row'] for t in tasks] == [0, 9, 52, 52] and tasks[-1]['driver'] == B.EXPERT_V3
    assert config['requested_rows'] == [0, 9, 52] and config['phase'] == 'v16-2'
    assert config['settings'] == dict(merge_time_gap_s=1.6, merge_min_gap_m=3.0, free_min_m_s2=-2.8)
    charge = config['charge']
    assert charge['expected_episodes'] == len(tasks) + 1 and not charge['raise_needed']
    assert charge['reserve_seconds'] <= charge['seconds_left'] <= charge['study_seconds_left']


def test_the_second_development_set_shares_the_development_phase():
    from experiments import v16_benchmark as B
    if not (ROOT / B.BASELINE / 'results.jsonl').exists():
        pytest.skip('Phase 2 run 3 outputs are not in this checkout')
    config = B.resolve('t', B.V.V5, B.DEV_B)
    assert config['phase'] == 'v16-2' and config['allowance'] == B.ALLOWANCE[B.DEV]
    assert config['requested_rows'] == list(range(42)) and len(config['batches'][0]['tasks']) == 43
    assert [r['seed'] for r in config['rows']][::14] == list(B.V.DEV_B_SEEDS)
    assert config['held_out'].startswith('v15 held-out rows: never built')

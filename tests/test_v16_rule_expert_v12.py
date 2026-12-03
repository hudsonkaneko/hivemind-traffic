"""Expert v12 (traffic/v16_rule_expert_v12.py): v11 with an earlier passing lane change and merge spacing while it
runs, on passing tasks only; its registration, the seventh held-out set 'v16-held-out-7' and the study raise to
1,100 s (plan v16's decision v16-8, the user's "just do what you think"; Claude chose option 1). No SUMO run."""
from types import SimpleNamespace

import pytest

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v5 as v5
from traffic import v16_rule_expert_v8 as v8
from traffic import v16_rule_expert_v11 as v11
from traffic import v16_rule_expert_v12 as v12

ANSWER = 'just do what you think'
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


def test_v12_is_v11_with_two_passing_changes():
    assert v12.DRIVER == 'rule:expert-v12' and v12.RuleExpert.__mro__[1] is v11.RuleExpert
    assert {k: v for k, v in v12.SETTINGS.items() if v11.SETTINGS.get(k) != v} == dict(
        early_pass_safe_m_s2=2.5, early_pass_cap_m_s=v3.SETTINGS['free_road_m_s'], pass_margin_m=10.)
    assert v12.NEW_SETTINGS == v11.NEW_SETTINGS + ('early_pass_safe_m_s2', 'early_pass_cap_m_s', 'pass_margin_m')
    assert v12.CHANGED_SETTINGS == v11.CHANGED_SETTINGS and v3.SETTINGS['mobil_safe_m_s2'] == 1.5     # v3 unchanged
    decide = v12.RuleExpert.v11_decide
    assert decide.__code__ is v8.RuleExpert.decide.__code__ and decide.__closure__ is None
    names = decide.__globals__
    assert names['merging'] is v12.merging and names['SETTINGS'] is v11.SETTINGS and names['compose'] is v11.compose
    assert v11.RuleExpert.decide.__globals__['merging'] is v5.merging                                 # v11 unchanged
    assert {k for k in names if names[k] is not v11.RuleExpert.decide.__globals__.get(k)} == {'merging'}


@pytest.mark.parametrize('task', ['cruise', 'following', 'merge', 'passing'])
@pytest.mark.parametrize('tracker', [None, 'pending', 'done'])
@pytest.mark.parametrize('changing', [False, True])
def test_merging_is_v5s_except_during_a_passing_change(task, tracker, changing):
    env = SimpleNamespace(task=task, maneuvers={'agent_0': {}} if changing else {},
                          merge_trackers={} if tracker is None else {'agent_0': SimpleNamespace(status=tracker)})
    expected = v5.merging(env, 'agent_0') or (task == 'passing' and changing)
    assert v12.merging(env, 'agent_0') is expected
    if task != 'passing':
        assert v12.merging(env, 'agent_0') is v5.merging(env, 'agent_0')


def _expert(v11_output):
    expert = v12.RuleExpert(lambda: None)
    expert.v11_decide = lambda env, agent, ceiling: v11_output
    return expert


def _record(lane=0, maneuver=False, mandatory=None, mask=(1, 1, 1)):
    return dict(lane=lane, reason=None, maneuver=maneuver, mandatory=mandatory, mask=list(mask))


@pytest.mark.parametrize('task', ['cruise', 'following', 'merge'])
def test_other_tasks_get_v11s_output_unchanged(task, monkeypatch):
    monkeypatch.setattr(v12, 'early_pass', lambda *a, **k: pytest.fail('change 1 runs on passing tasks only'))
    output = (0.7, 0, _record())
    got = _expert(output).decide(SimpleNamespace(task=task), 'agent_0', 1.8)
    assert got[0] is output[0] and got[1] == 0 and got[2] is output[2] and 'early_pass' not in got[2]


def test_the_early_change_only_when_v11_keeps_the_lane(monkeypatch):
    calls = []

    def early(env, agent, mask, s=v12.SETTINGS):
        calls.append(mask)
        return True, dict(behind_m=50.)
    monkeypatch.setattr(v12, 'early_pass', early)
    env = SimpleNamespace(task='passing')
    request, lane, record = _expert((0.4, 0, _record(mask=(1, 1, 0)))).decide(env, 'agent_0', 1.8)
    assert (request, lane, record['lane'], record['reason']) == (0.4, 1, 1, 'passing_early')
    assert record['early_pass'] == dict(behind_m=50.) and calls == [[1, 1, 0]]
    for kept in (_record(lane=1), _record(lane=-1), _record(maneuver=True), _record(mandatory=1)):
        request, lane, record = _expert((0.4, kept['lane'], kept)).decide(env, 'agent_0', 1.8)
        assert lane == kept['lane'] and record['early_pass'] is None and record['reason'] is None
    assert len(calls) == 1


class _Graph:
    """Two edges, three lanes each, and one internal lane bound to e1's lane 1. Every lane runs 400 m."""

    def __init__(self):
        self.lanes = {f'{e}_{i}': dict(edge=e, index=i, length=400., internal=False) for e in ('e1', 'e2')
                      for i in range(3)}
        self.lanes[':j_0_0'] = dict(edge=':j_0', index=0, length=5., internal=True)
        self.bindings = {':j_0_0': ('e1_1', 'e2_1')}

    def distances(self, lid, position, route):
        edge, index = self.lanes[lid]['edge'], self.lanes[lid]['index']
        found = {lid: -position}
        if edge == 'e1':
            found[f'e2_{index}'] = 400. - position
        return found


def _env(agent_y=-100., leader_y=-200., leader_lane='e1_0', leader_position=200., agent_lane='e1_0', rear=None,
         front=None):
    states = dict(agent_0=dict(id='agent_0', lane_id=agent_lane, y=agent_y, speed=20.),
                  slow_leader=dict(id='slow_leader', lane_id=leader_lane, lane_position=leader_position,
                                   route=['e1', 'e2'], y=leader_y, speed=10.))
    context = dict(lane_exists=dict(left=True, right=False), neighbors=dict(left=dict(front=front, rear=rear)))
    return SimpleNamespace(task='passing', states=states, graph=_Graph(), _context=lambda agent: context)


@pytest.fixture
def _reachable_left(monkeypatch):
    from traffic import highway_flow_context
    monkeypatch.setattr(highway_flow_context, 'flow_context',
                        lambda graph, ego, states: dict(corridors=dict(left=dict(route=dict(reachable=True)))))


def test_early_pass_takes_a_clear_left_lane(_reachable_left):
    go, record = v12.early_pass(_env(), 'agent_0', [1, 1, 1])
    assert go and record['behind_m'] == 110. and record['reachable'] and record['safe']      # 10 m past -200
    assert record['need_s'] == round(110. / (v3.SETTINGS['free_road_m_s'] - 10.), 2)
    assert record['leader_left_s'] == 60.                      # 200 m left on e1 and 400 m on e2, at 10 m/s
    go, record = v12.early_pass(_env(), 'agent_0', [1, 1, 0])
    assert not go and record['mask'] is False and record['safe']


def test_early_pass_uses_v3s_test_at_2_5_m_s2(_reachable_left):
    for gap, safe in ((35., True), (40., True), (30., False)):
        rear = dict(relative_speed_m_s=0., bumper_gap_m=gap)
        response = v3.mobil_safe(20., rear)[1]
        go, record = v12.early_pass(_env(rear=rear), 'agent_0', [1, 1, 1])
        assert go is safe and record['follower_response'] == round(response, 4)
        assert (response >= -2.5) is safe
    assert not v3.lane_change_ok(20., None, dict(relative_speed_m_s=0., bumper_gap_m=40.))[0]     # v3 alone refuses


def test_early_pass_is_off_elsewhere(_reachable_left):
    assert v12.early_pass(_env(agent_lane='e1_1'), 'agent_0', [1, 1, 1]) == (False, None)           # another lane
    assert v12.early_pass(_env(agent_lane=':j_0_0'), 'agent_0', [1, 1, 1]) == (False, None)         # internal
    assert v12.early_pass(_env(agent_y=-210.5), 'agent_0', [1, 1, 1]) == (False, None)              # already past
    assert v12.early_pass(_env(leader_lane=':j_0_0', agent_lane='e1_1'), 'agent_0', [1, 1, 1])[0]   # bound lane 1
    env = _env()
    del env.states['slow_leader']
    assert v12.early_pass(env, 'agent_0', [1, 1, 1]) == (False, None)
    go, record = v12.early_pass(_env(agent_y=900., leader_position=390.), 'agent_0', [1, 1, 1])     # out of reach
    assert not go and record['reachable'] is False and record['need_s'] > record['leader_left_s'] == 41.


def test_the_pool_and_runner_know_v12():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    assert V.V12 in P.RULE_DRIVERS and type(P._driver(V.V12)) is v12.RuleExpert
    assert 'traffic/v16_rule_expert_v12.py' in B.SOURCES
    assert B._settings(V.V12) == dict(B._settings(V.V11), early_pass_safe_m_s2=2.5,
                                      early_pass_cap_m_s=v3.SETTINGS['free_road_m_s'], pass_margin_m=10.)


def test_the_seventh_held_out_set_runs_210_rows_once_graded_as_held_out_6():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    earlier = {*range(6952001, 6952006), *range(6953001, 6953004), *V.HELD_OUT_SEEDS, *V.DEV_B_SEEDS,
               *V.HELD_OUT_2_SEEDS, *V.HELD_OUT_3_SEEDS, *V.HELD_OUT_4_SEEDS, *V.STUDY_SEEDS, *V.HELD_OUT_5_SEEDS,
               *V.HELD_OUT_6_SEEDS}
    assert V.HELD_OUT_7_SEEDS == tuple(range(6962001, 6962016)) and not set(V.HELD_OUT_7_SEEDS) & earlier
    assert V.HELD_OUT_7_ROW_SET in P.ROW_SETS and B.HELD_7 in B.HELD_SETS and B.PHASES[B.HELD_7] == 'v16-10'
    assert B.ALLOWANCE[B.HELD_7] == dict(decisions=460_000, seconds=400.)
    assert '189 of 210' in B.GOAL['held_out_7'] and ANSWER in B.AUTHORIZATION and 'v16-8' in B.AUTHORIZATION
    assert B.ADDED_RULE_SETS == (B.HELD_5, B.HELD_6, B.HELD_7) and B.WIDE_RULE_SETS == (B.HELD_6, B.HELD_7)
    assert B._grading(B.HELD_7) == B._grading(B.HELD_6)
    rows = V.held_out_7_rows(contract.build_config(B.ROUND_INDEX))
    cases = v15_benchmark.CASES
    assert len(rows) == 210 == cases * 15
    assert all(rows[cases * k + c]['seed'] == s and rows[cases * k + c]['case']['id'] == rows[c]['case']['id']
               for k, s in enumerate(V.HELD_OUT_7_SEEDS) for c in range(cases))
    with pytest.raises(ValueError, match='every held-out row'):
        B.resolve('t', V.V12, B.HELD_7, rows=[0])


def test_the_study_raise_after_held_out_6():
    from experiments import v16_benchmark as B
    assert B.STUDY_RAISE_S == 1_100. + 50. + 571. + 5.5 + 15. + 571.7      # 800 s after held-out-4, 300 s more after held-out-6
    # (and 50 s more with plan v17's decision v17-7, tests/test_v17_variant_all.py; 571 s more with physics plan v01's
    # decision P-1, tests/test_physics_v01.py)
    assert 'raise budget to get more data to study' in B.AUTHORIZATION and ANSWER in B.AUTHORIZATION

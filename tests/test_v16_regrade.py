"""Plan v16's added gate rule (experiments/v16_regrade.py) and the fifth held-out set 'v16-held-out-5' that it grades
(the user's approval, "Yes, fix the gate", November 28, 2026). No SUMO run."""
import pytest

from experiments import v16_regrade as G16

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


def _line(speed=1., yield_entry=True, slot='between', rear='ramp_3', source='ramp_0', other=None):
    def entry(speed, yield_entry, slot, rear, source):
        return dict(v04_reward_audit=dict(pre_action=dict(
            ego_state=dict(speed=speed), target=dict(follow_gate=dict(yield_entry=yield_entry)),
            gap_plan=dict(slot=slot, rear_id=rear), context=dict(entry=dict(entry_active=True, source_lane=source)))))
    agents = dict(agent_0=entry(speed, yield_entry, slot, rear, source))
    if other is not None:
        agents[rear] = entry(*other)
    return dict(agents=agents)


def test_the_rule_exempts_only_a_waiting_car_whose_plan_rear_is_queued_behind_it():
    assert G16.RULE == 'queued_rear_ineligible' and G16.WAIT_M_S == 3.
    assert G16.queued_rear(_line(), 'agent_0')                                       # a ramp-flow native behind us
    assert not G16.queued_rear(_line(speed=3.5), 'agent_0')                          # driving, not waiting
    assert not G16.queued_rear(_line(yield_entry=False), 'agent_0')                  # not at a yield entry
    assert not G16.queued_rear(_line(slot='behind_rear'), 'agent_0')                 # no gap between two cars
    assert not G16.queued_rear(_line(rear='main_4'), 'agent_0')                      # a mainline car: still graded
    same = (0., True, 'between', 'ramp_1', 'ramp_0')
    other = (0., True, 'between', 'ramp_1', 'ramp_2')
    assert G16.queued_rear(_line(rear='agent_1', other=same), 'agent_0')             # our own car on our approach
    assert not G16.queued_rear(_line(rear='agent_1', other=other), 'agent_0')        # a controlled car elsewhere
    assert not G16.queued_rear(_line(rear='agent_1'), 'agent_0')                     # not in this decision's record


def test_the_fifth_held_out_set_runs_210_rows_once_with_the_added_rule():
    from experiments import v15_pool as P
    from experiments import v15_regrade as G
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    earlier = {*range(6952001, 6952006), *range(6953001, 6953004), *V.HELD_OUT_SEEDS, *V.DEV_B_SEEDS,
               *V.HELD_OUT_2_SEEDS, *V.HELD_OUT_3_SEEDS, *V.HELD_OUT_4_SEEDS, *V.STUDY_SEEDS}
    assert V.HELD_OUT_5_SEEDS == tuple(range(6960001, 6960016)) and not set(V.HELD_OUT_5_SEEDS) & earlier
    assert V.HELD_OUT_5_ROW_SET in P.ROW_SETS and B.HELD_5 in B.HELD_SETS and B.PHASES[B.HELD_5] == 'v16-8'
    assert B.ALLOWANCE[B.HELD_5] == dict(decisions=460_000, seconds=400.)
    assert '189 of 210' in B.GOAL['held_out_5'] and 'Yes, fix the gate' in B.AUTHORIZATION
    assert B.HELD_5 in B.ADDED_RULE_SETS and B.HELD_5 not in B.WIDE_RULE_SETS
    assert 'experiments/v16_regrade.py' in B.SOURCES
    assert B._grading(B.HELD_5) == dict(rules=[*G.RULES, G16.RULE], wait_m_s=G16.WAIT_M_S)
    assert all(B._grading(s)['rules'] == list(G.RULES) for s in B.PHASES if s not in B.ADDED_RULE_SETS)
    rows = V.held_out_5_rows(contract.build_config(B.ROUND_INDEX))
    cases = v15_benchmark.CASES
    assert len(rows) == 210 == cases * 15
    assert all(rows[cases * k + c]['seed'] == s and rows[cases * k + c]['case']['id'] == rows[c]['case']['id']
               for k, s in enumerate(V.HELD_OUT_5_SEEDS) for c in range(cases))
    with pytest.raises(ValueError, match='every held-out row'):
        B.resolve('t', V.V11, B.HELD_5, rows=[0])


def test_the_report_names_both_scores():
    from experiments import v16_benchmark as B
    text = B._markdown(dict(step='held-out-5', driver='rule:expert-v11', row_set=B.HELD_5, rows=210, rebaselined=190,
                            recorded=150, events={}, failing={},
                            v15_rules_alone=dict(rebaselined=184, gained=[3, 9], lost=[])))
    assert '**190 of 210**' in text and "v15's rules alone: 184 of 210" in text and 'gains [3, 9]' in text

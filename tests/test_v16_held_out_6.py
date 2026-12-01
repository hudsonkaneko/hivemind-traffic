"""Plan v16's decision v16-7, option 1 (the user's answer, "Option 1: widen, run", November 28, 2026): the queued-rear rule at up to
5 m/s, the Adams unreachable-pass waiver (experiments/v16_regrade.py) and the sixth held-out set 'v16-held-out-6' that
they grade. No SUMO run."""
import pytest

from experiments import v16_regrade as G16

ANSWER = 'Option 1: widen, run'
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


def _line(speed):
    pre = dict(ego_state=dict(speed=speed), target=dict(follow_gate=dict(yield_entry=True)),
               gap_plan=dict(slot='between', rear_id='ramp_3'), context=dict(entry=dict(entry_active=True,
                                                                                         source_lane='ramp_0')))
    return dict(agents=dict(agent_0=dict(v04_reward_audit=dict(pre_action=pre))))


def test_the_wider_limit_exempts_a_car_rolling_up_to_5_m_s_and_the_approved_rule_stays_at_3():
    assert G16.WAIT_M_S == 3. and G16.WIDE_WAIT_M_S == 5. and G16.PASS_RULE == 'unreachable_pass_waived'
    assert G16.queued_rear(_line(3.), 'agent_0') and not G16.queued_rear(_line(4.5), 'agent_0')   # held-out-5's rule
    assert G16.queued_rear(_line(4.5), 'agent_0', G16.WIDE_WAIT_M_S)
    assert G16.queued_rear(_line(5.), 'agent_0', G16.WIDE_WAIT_M_S)
    assert not G16.queued_rear(_line(5.5), 'agent_0', G16.WIDE_WAIT_M_S)


def test_the_waiver_drops_only_the_passing_failure_on_an_unreachable_adams_row(monkeypatch):
    from experiments import v16_adams_reach as AR
    seen = []

    def reach(reachable):
        def check(directory, report):
            seen.append(directory)
            return dict(reachable=reachable)
        return check

    failing = dict(passed=False, failures=['passing'], per_car={})
    monkeypatch.setattr(AR, 'episode_reach', reach(False))
    out, check = G16.waive_unreachable_pass(failing, AR.CASE, 'ep', {})
    assert out == dict(passed=True, failures=[], per_car={}, waived=['passing']) and not check['reachable']
    assert failing == dict(passed=False, failures=['passing'], per_car={})                  # not changed in place
    out, _ = G16.waive_unreachable_pass(dict(failing, failures=['stable_merge', 'passing']), AR.CASE, 'ep', {})
    assert not out['passed'] and out['failures'] == ['stable_merge']                        # every other gate stands
    out, check = G16.waive_unreachable_pass(failing, 'v12-val-other-passing', 'ep', {})
    assert out is failing and check is None                                                 # the Adams case only
    passing = dict(passed=True, failures=[], per_car={})
    assert G16.waive_unreachable_pass(passing, AR.CASE, 'ep', {}) == (passing, None)        # nothing to waive
    monkeypatch.setattr(AR, 'episode_reach', reach(True))
    out, check = G16.waive_unreachable_pass(failing, AR.CASE, 'ep', {})
    assert out is failing and check['reachable']                                            # a car could have passed
    assert seen == ['ep', 'ep', 'ep']


def test_the_sixth_held_out_set_runs_210_rows_once_with_option_1():
    from experiments import v15_pool as P
    from experiments import v15_regrade as G
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    earlier = {*range(6952001, 6952006), *range(6953001, 6953004), *V.HELD_OUT_SEEDS, *V.DEV_B_SEEDS,
               *V.HELD_OUT_2_SEEDS, *V.HELD_OUT_3_SEEDS, *V.HELD_OUT_4_SEEDS, *V.STUDY_SEEDS, *V.HELD_OUT_5_SEEDS}
    assert V.HELD_OUT_6_SEEDS == tuple(range(6961001, 6961016)) and not set(V.HELD_OUT_6_SEEDS) & earlier
    assert V.HELD_OUT_6_ROW_SET in P.ROW_SETS and B.HELD_6 in B.HELD_SETS and B.PHASES[B.HELD_6] == 'v16-9'
    assert B.ALLOWANCE[B.HELD_6] == dict(decisions=460_000, seconds=400.)
    assert '189 of 210' in B.GOAL['held_out_6'] and ANSWER in B.AUTHORIZATION and 'v16-7' in B.AUTHORIZATION
    assert B.ADDED_RULE_SETS[:2] == (B.HELD_5, B.HELD_6) and B.WIDE_RULE_SETS[0] == B.HELD_6
    assert 'experiments/v16_adams_reach.py' in B.SOURCES
    assert B._grading(B.HELD_6) == dict(rules=[*G.RULES, G16.RULE, G16.PASS_RULE], wait_m_s=5.)
    assert B._grading(B.HELD_5) == dict(rules=[*G.RULES, G16.RULE], wait_m_s=3.)            # held-out-5 unchanged
    rows = V.held_out_6_rows(contract.build_config(B.ROUND_INDEX))
    cases = v15_benchmark.CASES
    assert len(rows) == 210 == cases * 15
    assert all(rows[cases * k + c]['seed'] == s and rows[cases * k + c]['case']['id'] == rows[c]['case']['id']
               for k, s in enumerate(V.HELD_OUT_6_SEEDS) for c in range(cases))
    with pytest.raises(ValueError, match='every held-out row'):
        B.resolve('t', V.V11, B.HELD_6, rows=[0])


def test_the_report_names_all_three_scores_and_the_waived_rows():
    from experiments import v16_benchmark as B
    text = B._markdown(dict(step='held-out-6', driver='rule:expert-v11', row_set=B.HELD_6, rows=210, rebaselined=191,
                            recorded=150, events={}, failing={},
                            v15_rules_alone=dict(rebaselined=181, gained=[3, 13], lost=[]),
                            approved_rule_alone=dict(rebaselined=186, gained=[13], lost=[]), passing_waived=[13]))
    assert '**191 of 210**' in text and "v15's rules alone: 181 of 210 (option 1 gains [3, 13], loses none)" in text
    assert 'the approved rule alone (3 m/s, no waiver): 186 of 210 (option 1 gains [13], loses none)' in text
    assert 'passing waived on [13].' in text
    held_5 = B._markdown(dict(step='held-out-5', driver='rule:expert-v11', row_set=B.HELD_5, rows=210, rebaselined=184,
                              recorded=150, events={}, failing={},
                              v15_rules_alone=dict(rebaselined=181, gained=[3], lost=[])))
    assert "v15's rules alone: 181 of 210; the rule gains [3]" in held_5 and 'option 1' not in held_5

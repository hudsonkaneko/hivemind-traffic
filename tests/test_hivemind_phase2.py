"""Hive-mind plan v02, Phase 2: the development rows, the comparison with driver v05 and the rule for going on."""
import pytest

from experiments import hivemind_benchmark as B
from experiments import hivemind_phase2 as P2

V05, V06 = 'rule:hivemind-v05', 'rule:hivemind-v06'
QUIET = dict(collisions=0, emergencies=0, controlled_emergencies=0, cut_ins=0, stops=0, free_road_stops=0,
             override_episodes=0)


def test_the_phase_has_its_own_allowance_and_the_users_words():
    assert B.phase_of('d2-01') == 'hivemind-6' and B.ALLOWANCE['hivemind-6']['seconds'] == 1300.
    assert '"Yes, start Phase 2"' in B.AUTHORIZATIONS['hivemind-6'] and 'December 1, 2026' in B.AUTHORIZATIONS['hivemind-6']
    assert 'No held-out row is run' in B.AUTHORIZATIONS['hivemind-6']
    with pytest.raises(ValueError):                      # a held-out row set is refused outside Phase 4's steps
        B.tasks_of([dict(driver=V06, row_set='hivemind-held-out', rows=[0])], {'hivemind-held-out': [{}]}, 'hivemind-6')


def test_the_development_rows_are_ten_fault_free_scenarios_at_twelve_seeds():
    spec = P2.development_rows()
    assert spec.startswith('0-11,20-31,') and spec.endswith(',180-191')
    built = B._built_rows()[P2.TRAIN]
    rows = [built[i] for i in B.rows_of(spec, built)]
    assert len(rows) == 120 and not any(r.get('hivemind') for r in rows)          # no radio-fault row
    scenarios = {r['scenario'] for r in rows}
    assert len(scenarios) == 10 and all(sum(r['scenario'] == s for r in rows) == 12 for s in scenarios)
    assert sorted({r['seed'] for r in rows}) == list(range(7400101, 7400113))
    found = {}
    for r in rows:
        found.setdefault(P2.pattern(dict(case=r['case']['id'], seed=r['seed'])), []).append(r['controlled_count'])
    assert len(found) == 36                              # 12 seeds on each of the three roads
    assert sorted(found[('pasadena', 7400101)]) == [4, 8, 12, 16] and sorted(found[('i110', 7400112)]) == [8, 16]


def test_a_step_on_fewer_seeds_keeps_whole_patterns():
    spec = P2.development_rows(8)
    assert spec.startswith('0-7,20-27,') and spec.endswith(',180-187')
    built = B._built_rows()[P2.TRAIN]
    rows = [built[i] for i in B.rows_of(spec, built)]
    assert len(rows) == 80 and sorted({r['seed'] for r in rows}) == list(range(7400101, 7400109))
    assert len({P2.pattern(dict(case=r['case']['id'], seed=r['seed'])) for r in rows}) == 24
    with pytest.raises(ValueError):
        P2.development_rows(13)
    some = {('d', P2.TRAIN, 7): 1, ('d', P2.TRAIN, 8): 2, ('d', P2.TRAIN, 27): 3, ('d', P2.TRAIN, 191): 4,
            ('d', P2.VAL, 59): 5}
    assert P2.first_seeds(some, 8) == {('d', P2.TRAIN, 7): 1, ('d', P2.TRAIN, 27): 3, ('d', P2.VAL, 59): 5}


def test_the_sign_test_is_exact_and_two_sided():
    assert P2.sign_test(0, 0) == 1. and P2.sign_test(3, 3) == 1.
    assert P2.sign_test(5, 0) == pytest.approx(2 / 32) and P2.sign_test(0, 5) == pytest.approx(2 / 32)
    assert P2.sign_test(8, 1) == pytest.approx(2 * (1 + 9) / 512)
    assert P2.sign_test(11, 0) < .05 < P2.sign_test(5, 0)


def row(passes, seed=1, case='la-nb-pasadena-16of16', share=16, merged=(20., 30.), crawl=(0., 4.), done=(0, 0),
        on_road=(400., 400.), events=None, trips=(16, 16), last=(40., 45., 50.)):
    """A row with a first ramp car (agent_0), a later one (agent_1) and a mainline car (agent_2)."""
    ramp = {f'agent_{i}': dict(later=bool(i), crawl_s=crawl[i], done=done[i], entry_m_s=8. + 4 * i, bonded_s=float(done[i]))
            for i in (0, 1)}
    moved = {f'agent_{i}': dict(merge_completed_t=merged[i] if i < 2 else None, last_t=last[i]) for i in (0, 1, 2)}
    return dict(gates=dict(option_1=passes, recorded=passes), events=dict(QUIET, **(events or {})), movement=moved,
                ramp=ramp, cooperation=dict(order=dict(bonded=sum(done)), hardest_helper_m_s2=-1.5, hardest_behind_m_s2=None),
                on_road_all_s=on_road[0], on_road_ours_s=on_road[1], trips=list(trips), hivemind=None,
                trace_sha=f'{passes}{merged}{on_road}', case=case, seed=seed, share=share, road=P2.road(case))


def rows_of(**drivers):
    return {(driver.replace('_', '-').replace('rule-', 'rule:'), 'hivemind-train', n): r
            for driver, items in drivers.items() for n, r in enumerate(items)}


def test_a_driver_is_set_against_v05_pattern_by_pattern():
    base = [row(True, seed=1), row(False, seed=1, share=8), row(False, seed=2), row(True, seed=3, case='la-i110-16of16')]
    mine = [row(True, seed=1, merged=(20., 24.), crawl=(0., 1.), done=(0, 1), on_road=(395., 395.), last=(40., 39., 51.)),
            row(True, seed=1, share=8, on_road=(398., 200.)), row(True, seed=2, merged=(20., 28.)),
            row(False, seed=3, case='la-i110-16of16')]
    found = P2.compare(rows_of(rule_hivemind_v05=base, rule_hivemind_v06=mine), V06)
    assert found['rows'] == 4 and found['gates'] == dict(rows=4, option_1=3, recorded=3)
    assert found['baseline_gates']['option_1'] == 2 and found['different_traces'] == 4
    # three patterns: Pasadena seed 1 (two rows; v05 passes one of them, v06 both), Pasadena seed 2, I-110 seed 3
    p = found['patterns']
    assert p['patterns'] == 3 and p['passing'] == 2 and p['baseline_passing'] == 1
    assert p['better'] == [['pasadena', 1], ['pasadena', 2]] and p['worse'] == [['i110', 3]] and p['sign_test_p'] == 1.
    # the later ramp cars of the yield ramps (I-110 is not one): 6 s, 0 s and 2 s sooner
    m = found['movement']
    assert m['later_cars'] == 3 and m['compared'] == 3 and m['merge_sooner_s'] == pytest.approx(8 / 3, abs=.01)
    assert m['crawl_s'] == 9. and m['baseline_crawl_s'] == 12. and m['through_a_helpers_gap'] == 1
    assert m['ran_up_on_a_commitment'] == 1 and m['ramp_cars'] == 6 and m['slow_entries'] == 3
    # seconds on the road: 5 s and 2 s less for all 16 vehicles; our cars 5 s less and 200 s less in the second row
    assert found['on_road'] == dict(rows=4, unfinished_rows=0, all_s=-7., ours_s=-205., humans_s=198., worst_row_s=0.)
    assert found['last_decisions'] == dict(ramp_cars_s=-6., other_cars_s=1., all_s=-5.)
    assert found['by_share']['8']['gates']['option_1'] == 1 and found['by_road']['i110']['gates']['option_1'] == 0
    assert found['by_road']['i110']['movement']['later_cars'] == 0
    assert found['rule'] == dict(later_ramp_cars_move_better=True, no_collision=True,
                                 no_more_emergency_braking_or_cut_ins=True, no_fewer_patterns_pass=True,
                                 no_more_seconds_on_the_road=True, passed=True)


def test_each_line_of_the_rule_can_fail():
    base = [row(True), row(True, seed=2)]

    def verdict(*mine):
        return P2.compare(rows_of(rule_hivemind_v05=base, rule_hivemind_v06=list(mine)), V06)['rule']
    good = row(True, merged=(20., 25.), crawl=(0., 2.)), row(True, seed=2)
    assert verdict(*good)['passed'] is True
    later = verdict(row(True, merged=(20., 35.)), good[1])
    assert later['later_ramp_cars_move_better'] is False and later['passed'] is False
    assert verdict(row(True, merged=(20., 25.), crawl=(0., 9.)), good[1])['later_ramp_cars_move_better'] is False
    assert verdict(row(True, merged=(20., 25.), events=dict(collisions=1)), good[1])['no_collision'] is False
    assert verdict(row(True, merged=(20., 25.), events=dict(cut_ins=1)), good[1])['no_more_emergency_braking_or_cut_ins'] is False
    assert verdict(row(False, merged=(20., 25.)), good[1])['no_fewer_patterns_pass'] is False
    assert verdict(row(True, merged=(20., 25.), on_road=(401., 401.)), good[1])['no_more_seconds_on_the_road'] is False
    # a row where a trip was not finished stops counting at the horizon, so it is left out of the seconds on the road
    cut = P2.compare(rows_of(rule_hivemind_v05=base, rule_hivemind_v06=[row(True, merged=(20., 25.), on_road=(900., 900.),
                                                                           trips=(15, 16)), good[1]]), V06)
    assert cut['on_road']['unfinished_rows'] == 1 and cut['on_road']['all_s'] == 0.


def test_the_report_text_names_every_number_once():
    base, mine = [row(True)], [row(True, merged=(20., 25.), done=(0, 1))]
    found = P2.compare(rows_of(rule_hivemind_v05=base, rule_hivemind_v06=mine), V06)
    text = P2._markdown(dict(steps=['d2-02'], drivers={V06: found}, charges={'d2-02': dict(
        status='completed', charged_seconds=500.2, decisions=1_000_000, evaluation_episodes=362, workers=16)}))
    assert '**d2-02 charged:** 500.2 s and 1,000,000 decisions' in text
    assert 'Rows passing: 1 of 1 (v05 1)' in text and 'ran up on a commitment 1' in text
    assert '**The rule for going on to Phase 3:** met' in text and '*16 of 16*' in text and '*pasadena*' in text

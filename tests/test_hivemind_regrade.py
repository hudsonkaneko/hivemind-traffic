"""Hive-mind plan v02, decision H-25: the offline regrade and its four alternative gradings."""
import pytest

from experiments import hivemind_regrade as RG
from experiments import v15_regrade as G


def test_the_alternatives_are_fixed_and_change_no_gate():
    assert RG.VARIANTS == ('restart_at_commit', 'from_commit', 'agreed_request', 'from_stop_line')
    assert RG.STEPS == ('d2-02', 'd2-04', 'd2-05', 'tl-01', 'd3-01', 'tc-01', 'p4-01')
    text = RG.__doc__
    for line in ('nothing simulated', 'It changes no gate', 'none is a result', 'fixed before any was run over the rows',
                 'development rows 4 and 31', 'never the driver\'s own state', 'at least half of the window\'s samples',
                 'not thereby a good merge', 'If one differs\nthe run stops'):
        assert line in text
    with pytest.raises(ValueError, match='Unknown alternative'):
        RG.change([], 'from_the_start')


def record(t, committed=None, **junction):
    return dict(agent='a', t=t, junction=None if committed is None else dict(committed=committed, **junction))


def test_the_final_commit_is_the_start_of_the_last_unbroken_committed_run():
    # waits, commits, goes back to waiting, commits again and crosses (no junction plan after the line)
    records = [record(.1, False), record(.2, True), record(.3, False), record(.4, False), record(.5, True),
               record(.6, True), record(.7), record(.8)]
    assert RG.commit_time(records) == .5
    assert RG.commit_time([record(.1, True), record(.2, True), record(.3)]) == .1          # committed from the start
    assert RG.commit_time([record(.1, False), record(.2, False)]) is None                 # it never committed
    assert RG.commit_time([record(.1, True), record(.2, False)]) is None                  # nor did it cross on one
    assert RG.commit_time([record(.1), record(.2)]) is None and RG.commit_time([]) is None


def test_a_request_counts_while_it_stands_agreed():
    report = dict(hivemind=dict(calls=[dict(asker='a', start_t=1., end_t=4.), dict(asker='a', start_t=6., end_t=None),
                                       dict(asker='b', start_t=0., end_t=9.)]))
    spans = RG.agreed(report)
    assert spans == dict(a=[(1., 4.), (6., None)], b=[(0., 9.)])
    assert [RG.held(spans['a'], t) for t in (.9, 1., 3.9, 4., 5., 6., 60.)] == [False, True, True, False, False, True,
                                                                                True]
    assert RG.agreed(dict()) == {} and RG.agreed(dict(hivemind=None)) == {} and not RG.held((), 1.)


def step(t, speed, road, entry=True, eligible=True, started=False, completed=False, status=None, accel=0.):
    """One decision of a graded car at time `t` (its sample is 0.1 s later), as experiments/v15_regrade reads it."""
    after = round(t + .1, 1)
    return dict(t=after, speed=speed, pre_time=t, pre_speed=speed, pre_acceleration=accel, eligible=eligible,
                target=road, bounds=[], completed=completed, status=status, drive=None,
                sample=dict(time_s=after, speed_match=False, stopped=False, jerk=0., override=False,
                            neighbor_acceleration=None),
                follow=dict(road_target_m_s=road, ceiling_m_s=None, rise_m_s2=1.5, yield_entry=entry, started=started,
                            ended=False, reference_m_s=None, lower_m_s=None, upper_m_s=None))


def car(hold_s=3., line_s=6., done_s=8., stable_s=11., run_up=1.2):
    """A ramp car that holds 10 m/s for its place while the planner says go (20 m/s), commits at `hold_s`, runs up
    at `run_up` to its stop line at `line_s`, completes its merge at `done_s` and is graded at `stable_s`."""
    steps, n = [], int(round(stable_s * 10))
    for i in range(n + 1):
        t = round(i * .1, 1)
        speed = 10. if t <= hold_s else min(20., 10. + run_up * (t - hold_s))
        steps.append(step(t, speed, 20., entry=t < line_s, started=i == 0, completed=abs(t - done_s) < 1e-9,
                          status='qualified' if i == n else 'pending',
                          accel=0. if t <= hold_s or speed >= 20. else run_up))
    return steps


RECORDED = dict(full_approach_stop_seconds=0.)


def test_each_alternative_touches_only_steps_at_the_yield_entry():
    steps = car()
    same, restart = RG.change(steps, RG.TODAY, commit=3., spans=[(1., 5.)])
    assert same is steps and restart == frozenset()
    a, restart_a = RG.change(steps, 'restart_at_commit', commit=3.)
    assert [s['eligible'] for s in a] == [s['eligible'] for s in steps] and restart_a == frozenset({30})
    b, restart_b = RG.change(steps, 'from_commit', commit=3.)
    assert restart_b == frozenset({30})
    assert [i for i, s in enumerate(b) if not s['eligible']] == list(range(30))               # the decisions before 3.0 s
    c, restart_c = RG.change(steps, 'agreed_request', commit=3., spans=[(1., 5.)])
    assert restart_c == frozenset() and [i for i, s in enumerate(c) if not s['eligible']] == list(range(10, 50))
    d, restart_d = RG.change(steps, 'from_stop_line')
    assert restart_d == frozenset() and [i for i, s in enumerate(d) if not s['eligible']] == list(range(60))
    # past the stop line nothing changes, whatever the commit or the request says
    late, restart_late = RG.change(steps, 'from_commit', commit=7.)
    assert restart_late == frozenset() and [i for i, s in enumerate(late) if not s['eligible']] == list(range(60))
    spanning = RG.change(steps, 'agreed_request', spans=[(0., None)])[0]
    assert all(s['eligible'] for s in spanning[60:]) and not any(s['eligible'] for s in spanning[:60])
    assert RG.change(steps, 'from_commit', commit=None)[0] == steps                           # no commit: no change


def test_with_no_restart_the_regrade_is_the_benchmarks_own():
    steps = car()
    assert RG.bands(steps, 0) == G.bands(steps, G.RULES, first=0)
    assert RG.grade(steps, RECORDED) == G.grade(steps, RECORDED, G.RULES)
    # the same arithmetic with a restart that changes nothing: at the car's very first decision
    assert RG.bands(steps, 0, frozenset({0})) == G.bands(steps, G.RULES, first=0)
    mine, theirs = RG.grade(steps, RECORDED, frozenset({0})), G.grade(steps, RECORDED, G.RULES)
    assert {k: v for k, v in mine.items() if k != 'scope'} == {k: v for k, v in theirs.items() if k != 'scope'}


def test_the_holding_car_fails_today_and_passes_once_its_wait_is_not_graded():
    steps = car(stable_s=13.)
    today = RG.grade(steps, RECORDED)
    assert today['qualified'] is False and today['samples'] == 131 and today['counted_samples'] == 131
    # the restart alone puts the reference at the car's speed when it commits, so the run-up matches...
    a_steps, restart = RG.change(steps, 'restart_at_commit', commit=3.)
    band = RG.bands(a_steps, 0, restart)
    assert band[30][0] == pytest.approx(10.) and G.bands(steps, G.RULES, first=0)[30][0] > 12.
    a = RG.grade(a_steps, RECORDED, restart)
    assert a['speed_match_fraction'] > today['speed_match_fraction'] and a['counted_samples'] == 131
    # ...and the wait before it is still held against the car until those samples are left out
    b_steps, restart = RG.change(steps, 'from_commit', commit=3.)
    b = RG.grade(b_steps, RECORDED, restart)
    assert b['qualified'] is True and b['counted_samples'] == 101 and b['speed_match_fraction'] == 1.
    c_steps, restart = RG.change(steps, 'agreed_request', spans=[(.5, 6.)])
    c = RG.grade(c_steps, RECORDED, restart)
    assert c['qualified'] is True and c['counted_samples'] == 76
    d_steps, restart = RG.change(steps, 'from_stop_line')
    d = RG.grade(d_steps, RECORDED, restart)
    assert d['qualified'] is True and d['counted_samples'] == 71


def test_too_few_counted_samples_do_not_qualify():
    steps = car(line_s=8., done_s=8.5, stable_s=11.)       # the line comes late: under half the window is past it
    dropped, restart = RG.change(steps, 'from_stop_line')
    graded = RG.grade(dropped, RECORDED, restart)
    assert graded['counted_samples'] * 2 < graded['samples'] and graded['qualified'] is False


def row(today, alt, share=16, road='pasadena', seed=1, fault=False, merged=30.):
    gradings = {RG.TODAY: dict(passed=today, failures=[], cars={})}
    gradings.update({v: dict(passed=alt, failures=[], cars={}) for v in RG.VARIANTS})
    return dict(gradings, step='d2-02', seed=seed, share=share, road=road, fault=fault, commits={},
                movement=dict(agent_0=dict(merge_completed_t=merged)))


def test_the_tables_count_each_way_and_compare_with_v05_under_the_same_grading():
    v05, v06 = 'rule:hivemind-v05', 'rule:hivemind-v06'
    found = {(v05, 'hivemind-train', 0): row(True, True), (v05, 'hivemind-train', 1): row(True, False, seed=2),
             (v05, 'hivemind-train', 2): row(False, False, share=8, seed=3),
             (v06, 'hivemind-train', 0): row(False, True, merged=22.), (v06, 'hivemind-train', 1): row(True, True, seed=2),
             (v06, 'hivemind-train', 2): row(False, True, share=8, seed=3, merged=30.),
             (v06, 'hivemind-train', 3): row(True, True, fault=True, seed=4)}          # a fault row is left out
    t = RG.tables(found)['hivemind-train']['drivers']
    assert t[v06]['today']['all'] == dict(rows=3, passing=1) and t[v06]['from_commit']['all'] == dict(rows=3, passing=3)
    assert t[v06]['from_commit']['all_ours'] == dict(rows=2, passing=2) and t[v06]['from_commit']['gained'] == [0, 2]
    assert t[v05]['from_commit']['lost'] == [1] and t[v05]['from_commit']['all'] == dict(rows=3, passing=1)
    today, alt = t[v06]['today']['against_v05'], t[v06]['from_commit']['against_v05']
    assert (today['passing'], today['v05_passing'], today['better'], today['worse']) == (1, 2, 0, 1)
    assert (alt['passing'], alt['v05_passing'], alt['better'], alt['worse']) == (3, 1, 2, 0)
    assert t[v05]['today']['against_v05'] is None
    gained = t[v06]['from_commit']['gained_merges']
    assert gained == dict(rows=2, cars=2, sooner_sum_s=8., sooner_s=4.)        # 8 s sooner on row 0, level on row 2
    text = RG._markdown(dict(rows=7, tables=RG.tables(found)))
    assert '| `rule:hivemind-v06` | 3 | 1 | 3 (+2, -0) |' in text and '3 to 1; 2 and 0; p = 0.5' in text
    assert 'today\'s grading reproduced the saved verdict on all 7 rows' in text


def flat_row(today, alt, road='pasadena', seed=1, share=16, fault=False):
    gradings = {RG.TODAY: dict(passed=today)}
    gradings.update({v: dict(passed=alt) for v in RG.VARIANTS})
    return dict(gradings, road=road, seed=seed, share=share, fault=fault)


def test_the_added_cuts_split_by_road_and_set_newly_passing_rows_beside_their_road_time():
    v05, v06, rows = 'rule:hivemind-v05', 'rule:hivemind-v06', 'hivemind-val2'
    flat = {f'{v05}|{rows}|0': flat_row(True, True), f'{v05}|{rows}|1': flat_row(False, True, seed=2),
            f'{v05}|{rows}|2': flat_row(False, False, road='i110', seed=3),
            f'{v06}|{rows}|0': flat_row(False, True), f'{v06}|{rows}|1': flat_row(False, True, seed=2),
            f'{v06}|{rows}|2': flat_row(True, True, road='i110', seed=3),
            f'{v06}|{rows}|3': flat_row(True, True, fault=True, seed=4)}             # a fault row is left out
    found = RG.roads(flat)[rows]
    assert found['ramps'][v05]['today'] == dict(rows=2, passing=1)
    assert found['ramps'][v06]['today'] == dict(rows=2, passing=0, compared=2, on_those=0, v05_on_those=1, better=0,
                                                worse=1, sign_test_p=1.)
    assert found['ramps'][v06]['from_commit'] == dict(rows=2, passing=2, compared=2, on_those=2, v05_on_those=2,
                                                      better=0, worse=0, sign_test_p=1.)
    assert found['i110'][v06]['agreed_request']['on_those'] == 1 and found['i110'][v06]['today']['better'] == 1
    seconds = {f'{v05}|{rows}|0': 400., f'{v06}|{rows}|0': 390., f'{v05}|{rows}|1': 400., f'{v06}|{rows}|1': 412.5,
               f'{v05}|{rows}|2': 300.}                                              # v06's I-110 row has none saved
    timed = RG.road_time(flat, seconds)[rows][v06]
    assert timed['from_commit'] == dict(newly_passing=2, seconds=2.5, slower=1, all_rows=2, all_seconds=2.5)
    assert v05 not in RG.road_time(flat, seconds)[rows]
    text = RG._extras_markdown(dict(roads=RG.roads(flat), road_time=RG.road_time(flat, seconds)))
    assert '| `rule:hivemind-v06` | 2 | 0 to 1 (0 and 1, p = 1.0) | 2 to 2 (0 and 0, p = 1.0) |' in text
    assert '| Fresh rows (Phase 3) | `rule:hivemind-v06` | from_commit | 2 | +2.5 | 1 | +2.5 over 2 |' in text

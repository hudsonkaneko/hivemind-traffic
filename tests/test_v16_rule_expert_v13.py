"""Expert v13 (traffic/v16_rule_expert_v13.py): v12 with a timed slow-down and run-up while it waits at a yield entry
(plan v16, after the user's "Driver fix first"): the approach on the clock, the caps behind the car ahead of the gap
and the car ahead on our own lane, the gap plans without the approach equal to v3's and v7's, the approach between
the steady hold and the crawl and first for the gap of an approach the car is on, its phases and record, the copied
decide and _junction against v8's and v7's, and v13's registration. No SUMO run."""
import ast
import difflib
import inspect
import math
import random
import textwrap

import pytest

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v7 as v7
from traffic import v16_rule_expert_v8 as v8
from traffic import v16_rule_expert_v11 as v11
from traffic import v16_rule_expert_v12 as v12
from traffic import v16_rule_expert_v13 as v13

ANSWER = 'Driver fix first'
_PATCHED = ('RULE_DRIVERS', 'ROW_SETS', '_row_set', '_driver', '_worker_main', '_worker_setup',
            '_v16_installed')
S = v13.SETTINGS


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


def _lines(function):
    tree = ast.parse(textwrap.dedent(inspect.getsource(function))).body[0]
    if isinstance(tree.body[0], ast.Expr) and isinstance(tree.body[0].value, ast.Constant):
        tree.body = tree.body[1:]
    return ast.unparse(tree).splitlines()


def _changed(old, new):
    return [line[0] + line[1:].strip() for line in difflib.unified_diff(_lines(old), _lines(new), lineterm='', n=0)
            if line[:1] in '+-' and not line.startswith(('+++', '---'))]


def _marked(function, count):
    """The changed lines of a copied function, in its source after the docstring, are the ones marked v13."""
    code = inspect.getsource(function).splitlines()
    body = code[next(k for k, row in enumerate(code) if row.rstrip().endswith('"""') and k > 1) + 1:]
    marked = [row for row in body if '# v13' in row]
    assert len(marked) == count
    return marked


def _drive(speed, stop, timed, cap, dt=1e-3):
    """Drive an approach at small time steps, independently of its closed forms: brake at approach_brake_m_s2 to
    its turn speed, crawl for its crawl time, run up at run_up_m_s2 to `cap`. Returns (time, speed) at the line."""
    brake, up = S['approach_brake_m_s2'], S['run_up_m_s2']
    t, x, v = 0., 0., speed
    while v > timed['w'] + 1e-12:
        step = min(dt, (v - timed['w']) / brake)
        x, v, t = x + v * step - .5 * brake * step * step, v - brake * step, t + step
    crawled = 0.
    while crawled < timed['crawl_s'] - 1e-12:
        step = min(dt, timed['crawl_s'] - crawled)
        x, t, crawled = x + v * step, t + step, crawled + step
    while x < stop - 1e-12:
        a = up if v < cap - 1e-12 else 0.
        step = dt if a == 0. else min(dt, (cap - v) / a)
        if x + v * step + .5 * a * step * step >= stop:
            step = (stop - x) / v if a == 0. else (math.sqrt(v * v + 2. * a * (stop - x)) - v) / a
            return t + step, v + a * step
        x, v, t = x + v * step + .5 * a * step * step, v + a * step, t + step
    return t, v


def _cases(n, seed):
    rng = random.Random(seed)
    for _ in range(n):
        speed = rng.choice([0., .3, .5, rng.uniform(0., 20.), rng.uniform(5., 14.)])
        stop, cap = rng.uniform(1., 120.), rng.choice([20., 26.5, rng.uniform(.5, 15.)])   # caps below the speed too
        go = v3.run_up(speed, stop, cap)[0]
        yield speed, stop, cap, go + rng.choice([0., rng.uniform(-3., 0.), rng.uniform(0., 3.), rng.uniform(0., 30.)])


def test_v13_is_v12_with_only_the_approach_brake_added():
    assert v13.DRIVER == 'rule:expert-v13' and v13.RuleExpert.__mro__[1] is v12.RuleExpert
    assert {k: v for k, v in S.items() if v12.SETTINGS.get(k) != v} == dict(approach_brake_m_s2=2.0)
    assert S['approach_brake_m_s2'] == v3.SETTINGS['crawl_brake_m_s2']
    assert v13.NEW_SETTINGS == v12.NEW_SETTINGS + ('approach_brake_m_s2',)
    assert v13.CHANGED_SETTINGS == v12.CHANGED_SETTINGS
    assert v13.RuleExpert.decide is v12.RuleExpert.decide                   # v12's passing change, unchanged
    names = v13.RuleExpert.v11_decide.__globals__
    assert names['compose'] is v11.compose and names['merging'] is v12.merging and names['SETTINGS'] is S
    assert names['wait_profile'] is v8.wait_profile
    assert all(S[k] == v for k, v in v11.SETTINGS.items())                 # v12 ran v8's decide with v11's settings
    assert v12.RuleExpert.v11_decide.__globals__['SETTINGS'] is v11.SETTINGS                     # v12 unchanged


def test_the_approach_crosses_the_line_on_time_at_its_line_speed():
    kinds = set()
    for speed, stop, cap, arrival in _cases(400, 13):
        timed = v13.approach(speed, stop, arrival, cap)
        if timed is None:
            continue
        kinds.add('stopped' if timed['w'] == 0. else 'crawl' if timed['crawl_s'] > 0. else 'turn')
        assert min(speed, S['crawl_m_s']) - 1e-12 <= timed['w'] <= min(speed, cap) + 1e-12
        assert timed['u'] <= cap + 1e-12
        assert timed['brake_s'] == pytest.approx((speed - timed['w']) / S['approach_brake_m_s2'])
        assert timed['brake_s'] + timed['crawl_s'] + timed['run_s'] == pytest.approx(arrival, abs=1e-7)
        t, u = _drive(speed, stop, timed, cap)
        assert t == pytest.approx(arrival, abs=2e-3) and u == pytest.approx(timed['u'], abs=2e-3)
    assert kinds == {'stopped', 'crawl', 'turn'}


def test_under_the_same_cap_the_approach_crosses_at_least_as_fast_as_v3s_crawl_claims():
    compared = 0
    for speed, stop, cap, arrival in _cases(400, 29):
        timed = v13.approach(speed, stop, arrival, cap)
        crawl = v3.entry_options(stop, speed, arrival, cap)[1:]
        if timed is not None and crawl:
            assert timed['u'] >= crawl[0][0] - 1e-9
            compared += 1
    assert compared > 50


def test_a_later_crossing_is_slower():
    speed, stop, cap = 11.6, 90., 26.5
    go = v3.run_up(speed, stop, cap)[0]
    speeds = [v13.approach(speed, stop, go + k * .5, cap)['u'] for k in range(30)]
    assert speeds[0] == pytest.approx(v3.run_up(speed, stop, cap)[1])
    assert all(a >= b - 1e-9 for a, b in zip(speeds, speeds[1:])) and speeds[-1] < speeds[0]


def test_no_approach_when_the_line_is_out_of_reach_or_the_wait_is_too_long():
    go = v3.run_up(10., 50., 26.5)[0]
    assert v13.approach(10., 50., go - .1, 26.5) is None                      # it cannot get there by then
    # from 15 m/s 30 m out, braking at 2.0 reaches the line at sqrt(225 - 120) m/s after 2.37 s
    assert v13.approach(15., 30., 2.3, 26.5) is not None and v13.approach(15., 30., 2.5, 26.5) is None
    # at the crawl, 10 m out: crawling all the way takes 20 s
    assert v13.approach(.5, 10., 19.9, 26.5) is not None and v13.approach(.5, 10., 20.1, 26.5) is None
    # from 15 m/s 50 m out under a 10.5 m/s cap: braking to the cap and holding it crosses at 4.28 s, braking at 2.0
    # all the way crosses at 5.0 s and 5 m/s (v3's run-up, dropping to the cap at once, would take 4.76 s)
    assert v13.approach(15., 50., 4.2, 10.5) is None and v13.approach(15., 50., 5.1, 10.5) is None
    assert v13.approach(15., 50., 4.3, 10.5)['u'] == pytest.approx(10.5)
    assert v13.approach(15., 50., 4.9, 10.5)['u'] < 10.5
    assert v13.approach(15., 50., 13., 4.) is None                            # it can't get down to a 4 m/s cap
    assert v13.approach(.5, 3., 12., .3) is None                              # a cap below the crawl


def test_a_stopped_car_waits_in_place_then_runs_up():
    timed = v13.approach(0., 10., 20., 26.5)
    run_s = math.sqrt(2. * 10. / S['run_up_m_s2'])
    assert timed == dict(u=pytest.approx(math.sqrt(2. * S['run_up_m_s2'] * 10.)), w=0., brake_s=0.,
                         crawl_s=pytest.approx(20. - run_s), run_s=pytest.approx(run_s))


def test_without_the_approach_the_gap_plans_are_v3s_and_v7s(monkeypatch):
    monkeypatch.setattr(v13, 'approach', lambda *args, **kwargs: None)
    rng = random.Random(7)
    for _ in range(1500):
        stop, speed, cap = rng.uniform(1., 110.), rng.uniform(0., 20.), rng.choice([20., 26.5])
        stream = [(rng.uniform(-5., 400.), rng.uniform(5., 30.), f'main_{i}',
                   rng.choice([None, (2., 4.5, 1.75, 2.5), (2.6, 4.5, 1., 2.5)])) for i in range(rng.randint(0, 6))]
        safe = rng.choice([None, 3.])
        for front, theirs in ((False, v3.select_gap(stop, speed, stream, 5., cap, safe, v7.SETTINGS)),
                              (True, v7.earliest_gap(stop, speed, stream, 5., cap, safe, v7.SETTINGS))):
            mine = v13.gap_plan(stop, speed, stream, 5., cap, safe, S, front=front)
            assert mine.pop('approach') is None and mine == theirs
        mine = v13.select_gap(stop, speed, stream, 5., cap, safe)
        assert mine.pop('approach') is None and mine == v7.select_gap(stop, speed, stream, 5., cap, safe)
    _marked(v13.gap_plan, 13)


def test_the_approach_comes_between_the_steady_hold_and_the_crawl():
    stop, speed, cap = 90., 11.6, 26.5
    arrival = v3.run_up(speed, stop, cap)[0] + 3.
    ways = v13.ways_to_wait(stop, speed, arrival, cap)
    theirs = v3.entry_options(stop, speed, arrival, cap)
    timed = dict(v13.approach(speed, stop, arrival, cap), cap=cap)
    assert ways == [theirs[0] + (None,), (timed['u'], None, timed)] + [way + (None,) for way in theirs[1:]]
    assert theirs[0][0] < timed['u']
    ahead = (arrival - 1., 20.)                     # a 20 m/s car ahead of the gap, its front passing 1 s before us
    capped = v13.ways_to_wait(stop, speed, arrival, cap, ahead=ahead)[1][2]
    assert capped == dict(v13.approach(speed, stop, arrival, v13.front_cap(ahead, arrival)),
                          cap=v13.front_cap(ahead, arrival))
    assert capped['u'] < timed['u']
    # from 17.4 m/s, 70.2 m out, crossing in 6.3 s: braking at 2.0 can't get down to v3's steady 11.1 m/s in time
    assert v13.approach(17.42, 70.19, 6.3, cap)['u'] < v3.entry_options(70.19, 17.42, 6.3, cap)[0][0]
    assert all(way[2] is None for way in v13.ways_to_wait(70.19, 17.42, 6.3, cap))


def test_front_cap_is_the_following_bound_less_the_merge_margin():
    for when, ahead_speed, arrival in ((5.6, 20., 6.6), (3.5, 25., 4.5), (0., 12., 2.)):
        u = v13.front_cap((when, ahead_speed), arrival)
        gap = ahead_speed * (arrival - when) - S['front_length_m']
        assert v3.bound_speed(u, ahead_speed, gap) - u == pytest.approx(S['merge_bound_margin_m_s'])
    assert v13.front_cap((0., 2.), 1.) == 0.                                 # a slow car just ahead: no crossing
    assert v13.ways_to_wait(30., 8., 6., 20., ahead=(5., 2.))[1:] == v13.ways_to_wait(30., 8., 6., 20.)[2:]


def test_no_approach_while_the_car_ahead_on_our_lane_has_not_crossed_the_line():
    stop, speed, arrival, cap = 35., 7., 4.5, 20.
    assert v13.lane_cap((20., 0.), stop, arrival) == 0. == v13.lane_cap((34.9, 15.), stop, arrival)
    for gap, ahead_speed in ((35., 3.), (40., 12.), (60., 20.)):              # crossed: the following bound behind it
        u = v13.lane_cap((gap, ahead_speed), stop, arrival)
        ahead = gap + ahead_speed * arrival - stop
        assert v3.bound_speed(u, ahead_speed, ahead) - u == pytest.approx(S['merge_bound_margin_m_s'])
    theirs = v3.entry_options(stop, speed, arrival, cap)
    assert v13.ways_to_wait(stop, speed, arrival, cap, lane_front=(20., 0.)) == [w + (None,) for w in theirs]
    capped = v13.ways_to_wait(stop, speed, arrival, cap, lane_front=(36., 5.))[1][2]    # just past it, slow
    assert capped['u'] == pytest.approx(capped['cap'])
    assert capped['cap'] == pytest.approx(v13.lane_cap((36., 5.), stop, arrival))
    assert capped['cap'] < v13.ways_to_wait(stop, speed, arrival, cap)[1][0] < cap   # it binds


def test_a_gap_v12_passes_up_is_taken_on_the_approach():
    """35 m out at 7 m/s: main_1 passes our point at 3.5 s and main_2 at 9 s, both at 25 m/s. Crossing once main_1
    clears (4.5 s), v3's steady hold and crawl are too slow for main_2, so v12 waits for both; v13's approach (a short
    brake, then the run-up) crosses then fast enough and takes the gap, 5.5 s earlier."""
    stop, speed, cap = 35., 7., 20.
    stream = [(25. * 3.5, 25., 'main_1', None), (25. * 9., 25., 'main_2', None)]
    theirs = v7.select_gap(stop, speed, stream, 5., cap)
    mine = v13.select_gap(stop, speed, stream, 5., cap)
    assert theirs['waited_for'] == ['main_1', 'main_2'] and theirs['rear'] is None
    assert mine['waited_for'] == ['main_1'] and mine['rear'] == 'main_2' and mine['T'] == pytest.approx(4.5)
    timed = mine['approach']
    assert timed['crawl_s'] == 0. and S['crawl_m_s'] < timed['w'] < speed and mine['u'] == timed['u']
    assert timed['cap'] == pytest.approx(v13.front_cap((3.5, 25.), 4.5)) and timed['cap'] < cap
    assert mine['response'] >= -S['entry_safe_m_s2'] and mine['T'] == pytest.approx(theirs['T'] - 5.5)
    behind = 25. * (9. - 4.5) - 5.
    for u, _ in v3.entry_options(stop, speed, 4.5, cap):                     # v12's ways to wait for that gap
        assert v3.background_response(25., u, behind, 25., None) < -S['entry_safe_m_s2'] < mine['response']
    queued = v13.select_gap(stop, speed, stream, 5., cap, lane_front=(20., 0.))   # a car waiting at the line ahead
    assert queued.pop('approach') is None and queued == theirs


def test_the_approach_the_car_is_on_comes_first_for_its_gap():
    """35 m out at 7 m/s, main_1 passing our point at 3.5 s and main_2 at 14 s, both at 25 m/s: v3's steady hold takes
    the gap ahead of main_2, as in v12. While the car is on an approach for that gap, the approach comes first; for
    another gap, or with no approach offered (a car waiting at the line ahead), the order is v3's."""
    stop, speed, cap = 35., 7., 20.
    stream = [(25. * 3.5, 25., 'main_1', None), (25. * 14., 25., 'main_2', None)]
    steady = v13.select_gap(stop, speed, stream, 5., cap)
    assert steady['rear'] == 'main_2' and steady['approach'] is None and steady['hold'] == speed
    mine = v13.select_gap(stop, speed, stream, 5., cap, prefer='main_2')
    assert mine['rear'] == 'main_2' and mine['T'] == steady['T'] and mine['approach'] is not None
    assert mine['u'] == mine['approach']['u'] > steady['u'] and mine['hold'] is None
    assert mine['response'] >= steady['response'] >= -S['entry_safe_m_s2']
    assert v13.select_gap(stop, speed, stream, 5., cap, prefer='main_3') == steady
    assert v13.select_gap(stop, speed, stream, 5., cap, prefer='main_2', lane_front=(20., 0.)) == steady


def test_behind_a_car_ahead_the_approach_crosses_under_the_following_bound():
    """90 m out at 11.6 m/s, main_1 (20 m/s) passing our point at 5.6 s and main_2 at 10 s: both drivers take the gap
    ahead of main_2 at 6.6 s. v12 counts on v3's crawl claim (12.6 m/s, off the clock); v13's approach crosses on the
    clock at front_cap, 1 s behind main_1. Uncapped, the approach would cross at 18.4 m/s, 5.8 m/s over the following
    bound."""
    stop, speed, cap = 90., 11.6, 26.5
    stream = [(20. * 5.6, 20., 'main_1', None), (20. * 10., 20., 'main_2', None)]
    theirs = v7.select_gap(stop, speed, stream, 5., cap)
    mine = v13.select_gap(stop, speed, stream, 5., cap)
    assert theirs['rear'] == mine['rear'] == 'main_2' and theirs['T'] == mine['T'] == pytest.approx(6.6)
    assert theirs['hold'] == S['crawl_m_s'] and theirs['u'] == pytest.approx(12.63, abs=.01)
    gap = 20. * (mine['T'] - 5.6) - S['front_length_m']
    assert mine['u'] == pytest.approx(v13.front_cap((5.6, 20.), mine['T'])) and mine['u'] > theirs['u']
    assert v3.bound_speed(mine['u'], 20., gap) - mine['u'] == pytest.approx(S['merge_bound_margin_m_s'])
    uncapped = v13.approach(speed, stop, mine['T'], cap)['u']
    assert uncapped == pytest.approx(18.37, abs=.01)
    assert uncapped - v3.bound_speed(uncapped, 20., gap) == pytest.approx(5.81, abs=.01)


@pytest.mark.parametrize('brake_s,crawl_s,phase', [
    (1.0, 0., 'brake'), (.6, 0., 'brake'), (.58, 0., 'run_up'), (0., 0., 'run_up'),       # half of 3.5 m/s^2 is 0.583 s
    (.4, 2., 'brake'), (.3, 2., 'crawl'), (0., .3, 'crawl'), (0., .2, 'run_up')])          # 0.333 s and 0.25 s
def test_each_phase_starts_half_a_ramp_early(brake_s, crawl_s, phase):
    assert v13.approach_phase(dict(u=9., w=3., brake_s=brake_s, crawl_s=crawl_s, run_s=4.)) == phase


def _plan(rear='main_2', waited=('main_1',), timed=None):
    return dict(rear=rear, waited_for=list(waited), approach=timed)


def test_the_approach_record():
    timed = dict(u=9.12345, w=3.33333, brake_s=1.5, crawl_s=0., run_s=3.8, cap=18.76543)
    record = v13.approach_record(_plan(timed=timed), {}, False)
    assert record == dict(u=9.123, w=3.333, brake_s=1.5, crawl_s=0., run_s=3.8, cap=18.765, phase='brake')
    started = dict(rear='main_2', approach=dict(record, phase='run_up'))
    assert v13.approach_record(_plan(timed=timed), started, False)['phase'] == 'run_up'     # it holds for its gap
    assert v13.approach_record(_plan(rear='main_3', timed=timed), started, False)['phase'] == 'brake'
    carried = dict(phase='run_up', carried=True, cap=18.765)
    assert v13.approach_record(_plan(), started, False) == carried                          # through a steady plan
    assert v13.approach_record(_plan(waited=()), started, True) == carried
    assert v13.approach_record(_plan(waited=()), dict(rear='main_2', approach=carried), True) == carried
    braking = dict(rear='main_2', approach=record)
    assert v13.approach_record(_plan(waited=()), braking, True) == carried                  # the commit
    assert v13.approach_record(_plan(waited=()), braking, False) is None
    assert v13.approach_record(_plan(waited=()), {}, True) is None                          # v12's commit
    assert v13.approach_record(_plan(rear=None, waited=()), dict(rear=None, approach=record), True) is None
    assert v13.running_up(started) and not v13.running_up(braking) and not v13.running_up({})


def test_the_copied_decide_differs_from_v8s_only_in_its_marked_junction_branches():
    assert _changed(v8.RuleExpert.decide, v13.RuleExpert.v11_decide) == [
        '-def decide(self, env, agent, ceiling):',
        '+def v11_decide(self, env, agent, ceiling):',
        "-junction = self._junction(env, agent, state, flow['entry'], rears, in_maneuver)",
        "+junction = self._junction(env, agent, state, flow['entry'], rears, in_maneuver, own_front)",
        '-target = max(target, min(self._free_road(state), speed))',
        "+timed = junction['approach'] or {}",
        "+run = max(speed, min(speed + s['run_up_m_s2'] / s['free_gain_per_s'], timed['cap'])) if "
        "timed.get('phase') == 'run_up' else speed",
        '+target = max(target, min(self._free_road(state), run))',
        "+elif not junction['committed'] and junction['approach']:",
        "+phase = junction['approach']['phase']",
        "+ask = dict(brake=-s['approach_brake_m_s2'], run_up=s['run_up_m_s2']).get(phase)",
        "+hold = junction['approach']['w'] if phase == 'crawl' else None",
        "+waiting = dict(phase='approach_' + phase, hold_m_s=hold, a=ask)",
        "+if phase == 'run_up':",
        "+target = min(speed + ask / s['free_gain_per_s'], junction['approach']['cap'])",
        '+else:',
        "+target = min(target, hold if phase == 'crawl' else speed + ask / s['free_gain_per_s'])",
        "+extra['stop_line'] = idm_interaction(speed, 0.0, junction['stop_line'] + s['idm_min_gap_m'] - "
        "s['stop_line_margin_m'])"]
    _marked(v13.RuleExpert.v11_decide, 16)


def test_the_copied_junction_differs_from_v7s_only_in_its_marked_lines():
    assert _changed(v7.RuleExpert._junction, v13.RuleExpert._junction) == [
        '-def _junction(self, env, agent, state, entry, rears, in_maneuver):',
        '+def _junction(self, env, agent, state, entry, rears, in_maneuver, own_front=None):',
        "-plan = select_gap(stop, speed, stream, state.get('length', 5.0), self._free_road(state))",
        "+lane_front = None if not own_front or own_front['bumper_gap_m'] > s['idm_range_m'] else "
        "(own_front['bumper_gap_m'], _speed(state, own_front))",
        "+on_approach = previous.get('rear') if previous.get('approach') and (not previous.get('committed')) "
        "else None",
        "+plan = select_gap(stop, speed, stream, state.get('length', 5.0), self._free_road(state), "
        "lane_front=lane_front, prefer=on_approach)",
        '+plan, kept = (keep, True)',                  # difflib pairs v3's own keep lines with the copy's
        "+if not kept and running_up(previous) and (plan['rear'] != previous['rear']):",
        "+keep = select_gap(stop, speed, stream, state.get('length', 5.0), self._free_road(state), "
        "safe=s['entry_abort_m_s2'], lane_front=lane_front, prefer=on_approach)",
        "+if keep['rear'] == previous['rear']:",
        "+decision.update(approach=approach_record(plan, previous, decision['committed'], s))"]
    _marked(v13.RuleExpert._junction, 12)
    assert v13.RuleExpert._junction.__globals__['select_gap'] is v13.select_gap


def test_the_pool_and_runner_know_v13():
    from experiments import v15_pool as P
    from experiments import v16_pool as V
    from experiments import v16_benchmark as B
    assert V.V13 == v13.DRIVER and V.V13 in V.DRIVERS
    assert V.V13 in P.RULE_DRIVERS and type(P._driver(V.V13)) is v13.RuleExpert
    assert 'traffic/v16_rule_expert_v13.py' in B.SOURCES
    assert B._settings(V.V13) == dict(B._settings(V.V12), approach_brake_m_s2=2.0)
    assert ANSWER in B.AUTHORIZATION


def test_the_study_phase_decision_cap_rises_for_v13s_check():
    from experiments import v16_benchmark as B
    assert B.PHASES[B.STUDY] == 'v16-7' and B.STUDY not in B.HELD_SETS
    assert B.ALLOWANCE[B.STUDY] == dict(decisions=1_000_000, seconds=700.)   # decision v16-10: 900,000 + 100,000
    assert B.STUDY_RAISE_S == 800. + 300. + 50. + 571. + 5.5 + 15. + 571.7  # unchanged by v16-10; 50 s more later with decision v17-7,
    # 571 s more with physics plan v01's decision P-1
    assert 'decision v16-10' in B.AUTHORIZATION and "phase v16-7's decision cap" in B.AUTHORIZATION

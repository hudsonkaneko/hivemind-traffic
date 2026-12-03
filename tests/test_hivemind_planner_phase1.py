"""Cooperative planner, phase 1: the offline reading of a watch run's records
(experiments/hivemind_planner_phase1.py). No simulator and no saved run: every record here is made up in tmp_path.

The road is a 60 m ramp `r_0` that meets the right lane of a two-lane road (`a` then `b`) through a 10 m junction
lane, and a lane `c_0` that only `b_0` goes on to. Cars drive at constant speeds, so every time the script should
find is known beforehand: a ramp car at 5 m/s that starts 39.7 m before its stop line at 0.1 s crosses the line at
8.04 s and the merge point at 10.04 s."""
import gzip
import hashlib
import json

import pytest

from experiments import hivemind_check as K
from experiments import hivemind_planner_phase1 as M
from experiments import hivemind_planner_watch as W
from experiments import v15_runner as R
from traffic import hivemind_planner as PL
from traffic import hivemind_predict as P

LANES = {'r_0': 60., ':j_0': 10., 'a_0': 200., 'a_1': 200., 'b_0': 500., 'b_1': 500., 'c_0': 300.}
NET = P.Lanes(LANES, {lane: 30. for lane in LANES},
              {'r_0': [':j_0'], ':j_0': ['b_0'], 'a_0': ['b_0'], 'a_1': ['b_1'], 'b_0': ['c_0']},
              {lane: lane.rsplit('_', 1)[0] for lane in LANES}, {lane: int(lane[-1]) for lane in LANES},
              internal={':j_0'}, minor={('r_0', ':j_0')})
RAMP, MAIN = ('r_0', ':j_0', 'b_0'), ('a_0', 'b_0')
ROUTES = """<routes>
    <vType id="controlled" accel="2" decel="4.5" tau="1.5" minGap="2.5"/>
    <route id="ramp" edges="r b"/><route id="main" edges="a b"/><route id="on" edges="b"/><route id="far" edges="b c"/>
    <vehicle id="agent_0" type="controlled" route="ramp"/><vehicle id="agent_1" type="controlled" route="on"/>
    <vehicle id="h1" type="controlled" route="main"/><vehicle id="h2" type="controlled" route="main"/>
    <vehicle id="h5" type="controlled" route="on"/><vehicle id="h6" type="controlled" route="far"/>
</routes>"""
ADAMS, PASADENA, I110 = 'la-sb-adams-merge-12of16', 'la-nb-pasadena-merge-8of16', 'v05-validation-i110-merge'


@pytest.fixture(autouse=True)
def network(monkeypatch):
    """The made-up lane table stands in for every network file."""
    monkeypatch.setattr(M, 'load_net', lambda path: NET)


class Car:
    """A car at a constant speed along a list of lanes; `change` = (tick, lane) moves it to the lane beside it."""

    def __init__(self, ours, track, start, speed, change=None, gone=None):
        self.ours, self.track, self.start, self.speed, self.change, self.gone = ours, track, start, speed, change, gone

    def metres(self, k):
        return self.start + self.speed * M.DECISION_S * (k - 1)

    def row(self, k):
        if self.gone is not None and k >= self.gone:
            return None
        metres = self.metres(k)
        for lane in self.track:
            if metres < LANES[lane] or lane == self.track[-1]:
                break
            metres -= LANES[lane]
        if self.change is not None and k >= self.change[0]:
            lane = self.change[1]
        return [int(self.ours), lane, metres, self.speed, 4.8, self.metres(k), 0., 0.]


def path_of(track, metres):
    """A recorded path: the lanes from the one the car is on, each start measured from its front."""
    out, start = [], -metres
    for lane in track:
        if start + LANES[lane] > 0.:
            out.append([lane, start, LANES[lane]])
        start += LANES[lane]
    return out


def band(speed, low=-.1, mid=.2, high=.5):
    """A band round a constant speed: 21 values, each side so many m/s off."""
    sides = (('lo', low), ('mid', mid), ('hi', high))
    return {side: [(speed + off) * .5 * i for i in range(21)] for side, off in sides}


def record(cars, ticks, lines=(), **head):
    """The lines of a planner.jsonl: the head, a frame every decision, and `lines` at their own times."""
    first = dict(dict(kind='head', schema=PL.SCHEMA, driver=M.WATCH, parent=M.PARENT, every=5, step_s=.5,
                      horizon_s=10., lane_limits="the network file's", lane_limits_differ=0, sumo_types=len(cars),
                      planner=dict(stop_m_s=.1)), **head)
    out = [first]
    for k in range(1, ticks + 1):
        out.append(dict(kind='frame', t=M.secs(k),
                        cars={name: car.row(k) for name, car in cars.items() if car.row(k) is not None}))
        out += [line for line in lines if line.get('t') is not None and M.tick(line['t']) == k]
    return out + [line for line in lines if line.get('t') is None]


class Run:
    """A run folder in the layout of a code check and of a benchmark step."""

    def __init__(self, folder):
        self.folder, self.results, self.checks = folder, [], []
        folder.mkdir(parents=True, exist_ok=True)

    def row(self, driver, row, lines=None, trace='t', case=ADAMS, seed=7, passed=True, failures=(), share=12,
            seconds=10., expert=None, row_set='hivemind-train', movement=None, attempt='first'):
        key = hashlib.sha256(f'{driver}|{row_set}|{row}|{attempt}'.encode()).hexdigest()
        self.results.append(dict(attempt=attempt, key=key, trace_sha=trace, passed=passed, failures=list(failures),
                                 decisions=100, seconds=seconds, events=dict(collisions=0),
                                 fields=dict(driver=driver, row_set=row_set, row=row, case=case, seed=seed,
                                             background='idm')))
        self.checks.append(dict(driver=driver, row=row, passed_recorded_gates=passed, failures=list(failures),
                                movement=movement or {}))
        episode = self.folder / 'episodes' / key[:16] / attempt / 'episode-7-ab'
        episode.mkdir(parents=True)
        (episode.parent / 'report.json').write_text(json.dumps(dict(controlled_count=share)), encoding='utf-8')
        (episode / 'routes.rou.xml').write_text(ROUTES, encoding='utf-8')
        (episode / 'network.net.xml').write_text('<net/>', encoding='utf-8')
        if lines is not None:
            (episode / M.LOG).write_text(''.join(json.dumps(line) + '\n' for line in lines), encoding='utf-8')
        if expert is not None:
            (episode / M.V05_LOG).write_text(''.join(json.dumps(line) + '\n' for line in expert), encoding='utf-8')
        return episode

    def write(self, check=True):
        (self.folder / 'results.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in self.results),
                                                   encoding='utf-8')
        if check:
            (self.folder / 'check.json').write_text(json.dumps(dict(row_set='hivemind-train', checks=self.checks)),
                                                    encoding='utf-8')
        return self.folder


def yield_scene(passing_from=12, ticks=120):
    """A ramp car of ours at 5 m/s behind `h1` and ahead of `h2`, which enter the lane at 9.0 and 11.0 s. It has
    a plan line every 0.5 s from 0.1 to 7.6 s (16 of them); from tick `passing_from` on the planner has a plan:
    crossing at 10.6 s between h1 and h2, and at the last tick at 11.1 s behind h1 with nobody behind. v05 commits
    at 6.3 s by its own record, which the plan lines first show at 6.6 s. Returns (cars, plan and predict lines,
    v05's record)."""
    ramp = Car(True, RAMP, 20.3, 5.)
    cars = dict(agent_0=ramp, h1=Car(False, MAIN, 111.5, 10.), h2=Car(False, MAIN, 91.5, 10.))
    lines = []
    for i in range(16):
        k = 1 + 5 * i
        t, m = M.secs(k), ramp.metres(k)
        chosen = None
        if i >= passing_from:
            planned = 11.1 if i == 15 else 10.6
            chosen = dict(front='h1', rear=None if i == 15 else 'h2', cross_s=round(planned - t, 3), cross_m_s=5.,
                          shape='steady', lane_change_s=None, line_s=round(8.04 - t + .25, 3))
        lines.append(dict(kind='predict', t=t, seen=['h1', 'h2'], ours=['agent_0'], left_out=[],
                          paths=dict(agent_0=path_of(RAMP, m), h1=path_of(MAIN, cars['h1'].metres(k)),
                                     h2=path_of(MAIN, cars['h2'].metres(k))),
                          band=dict(agent_0=band(5.), h1=band(10.), h2=band(10.))))
        lines.append(dict(kind='plan', t=t, agent='agent_0', task='yield', target_lane='b_0', to_point_m=70. - m,
                          stop_line_m=60. - m, path=path_of(RAMP, m), candidates=10,
                          feasible=0 if chosen is None else 2, chosen=chosen,
                          refused=dict(reach=6, rear_brake=4) if chosen is None else dict(reach=8),
                          v05=dict(committed=k >= 66, arrive_s=round(8.04 - t, 3), go_s=1., waited_for=['h1'],
                                   rear='h2'), limits=dict(graded=True)))
    expert = [dict(t=M.secs(k), agent='agent_0', lane=0, mandatory=None, maneuver=False,
                   junction=None if k > 80 else dict(committed=k >= 63, waited_for=['h1'], rear='h2',
                                                     gap_at_entry=31.5)) for k in range(1, ticks + 1)]
    return cars, lines, expert


def lane_end_scene():
    """A car of ours on `b_0` at 10 m/s that must change to `b_1`, between `h3` (30 m ahead there) and `h4` (25 m
    behind). Plan lines from 0.1 to 3.1 s; a plan at the last three, each for a change starting at 3.6 s. By its
    own record it asks at 3.3 s and is over at 6.4 s; its lane id flips at 4.9 s."""
    mine = Car(True, ('b_0',), 50., 10., change=(49, 'b_1'))
    cars = dict(agent_1=mine, h3=Car(False, ('b_1',), 80., 10.), h4=Car(False, ('b_1',), 25., 10.))
    lines = []
    for i in range(7):
        k = 1 + 5 * i
        t, m = M.secs(k), mine.metres(k)
        chosen = None if i < 4 else dict(front='h3', rear='h4', cross_s=round(3.6 - t, 3), cross_m_s=10.,
                                         shape='steady', lane_change_s=round(3.6 - t, 3))
        lines.append(dict(kind='plan', t=t, agent='agent_1', task='lane_end', target_lane='b_1', to_point_m=500. - m,
                          stop_line_m=None, path=path_of(('b_0',), m) + path_of(('b_1',), m), candidates=20,
                          feasible=0 if chosen is None else 3, chosen=chosen, refused=dict(env_gap_rear=5, reach=15),
                          v05=dict(committed=False, lane_request=0, mask_allows=i == 6, safe=i >= 5),
                          limits=dict(graded=None)))
    expert = [dict(t=M.secs(k), agent='agent_1', junction=None, lane=int(k == 33), mandatory=1,
                   maneuver=34 <= k <= 63) for k in range(1, 91)]
    return cars, lines, expert


def actions(episode, cars):
    """An actions.jsonl.gz as experiments/hivemind_check.py `movement` reads it: {car: (first tick of the lane
    change or None, the tick whose step completed the merge)}."""
    with gzip.open(episode / 'actions.jsonl.gz', 'wt', encoding='utf-8') as handle:
        for k in range(1, 91):
            handle.write(json.dumps(dict(time=M.secs(k) + .1, agents={
                car: dict(maneuver=dict(in_progress=start is not None and start <= k < done),
                          merge_completed=k == done,
                          v04_reward_audit=dict(pre_action=dict(ego_state=dict(speed=10.))))
                for car, (start, done) in cars.items()})) + '\n')


# --------------------------------------------------------------------------- the names, and reading a run

def test_the_names_are_the_watch_drivers_own():
    assert (M.WATCH, M.PARENT, M.LOG, M.MAX_ERRORS) == (W.DRIVER, W.PARENT, W.LOG, W.MAX_ERRORS)
    assert M.DECISION_S == PL.DT and W.EVERY * M.DECISION_S == .5
    assert M.tick(16.6) == 166 and M.secs(166) == 16.6
    assert M.spread([3., 1., 2., None]) == dict(n=3, median=2., min=1., max=3.)
    assert M.spread([]) == dict(n=0, median=None, min=None, max=None)


def test_the_run_is_found_in_the_folder_or_one_folder_down(tmp_path):
    Run(tmp_path / 'benchmark' / 'w1-01').write()
    assert M.find_run(tmp_path / 'benchmark' / 'w1-01').name == 'w1-01'
    assert M.find_run(tmp_path / 'benchmark').name == 'w1-01'
    with pytest.raises(SystemExit):
        M.find_run(tmp_path)


def test_rows_the_build_may_not_read_stop_it_before_any_episode_is_read(tmp_path):
    for i, row_set in enumerate(('hivemind-held-out', 'hivemind-val2', 'hivemind-confirm-i110', 'v15-development')):
        run = Run(tmp_path / f'run-{i}')
        run.row(M.WATCH, 1, row_set=row_set)
        with pytest.raises(SystemExit, match='nothing was read'):
            M.analyse(run.write(), traces=None)
    held = Run(tmp_path / 'p4-01')
    held.row(M.WATCH, 1)
    with pytest.raises(SystemExit, match='held-out'):
        M.analyse(held.write(), traces=None)
    other = Run(tmp_path / 'fine')                       # another driver's row of another set is left alone
    other.row('rule:expert-v12', 28, row_set='v15-development')
    assert M.analyse(other.write(), traces=None)['run']['rows'] == 0


# --------------------------------------------------------------------------- 1. the same driving as v05

def test_a_row_is_compared_with_v05_in_the_same_folder_and_a_different_trace_is_caught(tmp_path, capsys):
    run = Run(tmp_path / 'check')
    run.row(M.PARENT, 1, trace='aa')
    run.row(M.WATCH, 1, trace='aa')
    run.row(M.PARENT, 2, trace='bb')
    run.row(M.WATCH, 2, trace='cc')                      # the watch driver drove this row differently
    out = tmp_path / 'out' / 'report.json'
    assert M.main([str(run.write()), '--out', str(out), '--traces', str(tmp_path / 'none.json')]) == 1
    report = json.loads(out.read_text(encoding='utf-8'))         # written before the exit code says so
    assert report['traces']['mismatched'] == [['hivemind-train', 2]] and report['traces']['same'] == 1
    assert report['traces']['against_the_same_folder'] == 2 and report['traces']['not_compared'] == []
    assert [r['trace']['same'] for r in report['rows']] == [True, False]
    printed = capsys.readouterr().out
    assert "MISMATCHED [['hivemind-train', 2]]" in printed and 'TRACES DIFFER' in printed


def test_without_v05_in_the_folder_the_saved_traces_are_used(tmp_path):
    saved = {f'{M.PARENT}|hivemind-train|1': dict(trace_sha='aa', case=ADAMS, seed=7),
             f'{M.PARENT}|hivemind-train|2': dict(trace_sha='bb', case=ADAMS, seed=7),
             f'{M.PARENT}|hivemind-train|4': dict(trace_sha='dd', case=ADAMS, seed=8)}
    R.write_results(tmp_path / 'evidence', 'rows', saved)
    traces = tmp_path / 'evidence' / 'rows.summary.json'
    run = Run(tmp_path / 'step')
    run.row(M.WATCH, 1, trace='aa')
    report = M.analyse(run.write(check=False), traces=traces)
    assert report['traces']['against_saved'] == 1 and report['traces']['same'] == 1 and M.exit_code(report) == 0
    assert report['run']['layout'] == 'benchmark step' and report['rows'][0]['gates_from'] == 'results.jsonl'
    run.row(M.WATCH, 2, trace='xx')                      # differs from the saved trace
    run.row(M.WATCH, 3, trace='cc')                      # no saved trace of this row
    run.row(M.WATCH, 4, trace='dd')                      # the saved row is another seed: not the same row
    report = M.analyse(run.write(check=False), traces=traces)
    assert report['traces']['mismatched'] == [['hivemind-train', 2]] and M.exit_code(report) == 1
    assert report['traces']['not_compared'] == [['hivemind-train', 3], ['hivemind-train', 4]]
    assert report['rows'][3]['trace']['saved_row_is_another_case_or_seed'] is True
    only = Run(tmp_path / 'alone')
    only.row(M.WATCH, 3, trace='cc')
    assert M.exit_code(M.analyse(only.write(check=False), traces=traces)) == 2


def test_v05_in_the_folder_is_the_judge_and_a_drift_from_the_saved_trace_is_listed_apart(tmp_path):
    R.write_results(tmp_path / 'evidence', 'rows', {f'{M.PARENT}|hivemind-train|1': dict(trace_sha='old', case=ADAMS,
                                                                                         seed=7)})
    run = Run(tmp_path / 'check')
    run.row(M.PARENT, 1, trace='new')
    run.row(M.WATCH, 1, trace='new')
    report = M.analyse(run.write(), traces=tmp_path / 'evidence' / 'rows.summary.json')
    assert report['traces']['mismatched'] == [] and M.exit_code(report) == 0
    assert report['traces']['v05_in_the_same_folder_differs_from_saved'] == [['hivemind-train', 1]]


# --------------------------------------------------------------------------- 2. health, and 5. the row

def test_health_counts_lines_errors_and_cars_left_out_and_a_missing_record_is_named(tmp_path):
    cars, lines, _ = yield_scene()
    lines[0]['left_out'] = ['ghost']
    lines += [dict(kind='error', t=1.1, where='plan agent_0', error='ValueError: no'),
              dict(kind='msg', t=1.1, **{'from': 'agent_0'}, to='agent_1', what='ask')]
    run = Run(tmp_path / 'check')
    episode = run.row(M.WATCH, 1, record(cars, 120, lines, lane_limits="the environment's", lane_limits_differ=51),
                      seconds=11.5, failures=['rolling_merge_quality'], passed=False, share=12)
    with open(episode / M.LOG, 'a', encoding='utf-8') as handle:
        handle.write('{"kind": "frame", "t": 12.1, "ca')            # a line cut short
    run.row(M.PARENT, 1, seconds=10.)
    run.row(M.WATCH, 2)                                              # no planner record at all
    report = M.analyse(run.write(), traces=None)
    row, health = report['rows'][0], report['rows'][0]['record']
    assert health['kinds'] == dict(error=1, frame=120, head=1, msg=1, plan=16, predict=16)
    assert health['bytes'] == (episode / M.LOG).stat().st_size
    assert health['sha256'] == hashlib.sha256((episode / M.LOG).read_bytes()).hexdigest()
    assert health['bad_lines'] == 1 and health['errors'] == 1 and health['errors_may_be_more'] is False
    assert health['first_errors'] == [dict(t=1.1, where='plan agent_0', error='ValueError: no')]
    assert health['left_out'] == dict(entries=1, cars=['ghost'], first=[[.1, 'ghost']])
    assert (health['lane_limits'], health['lane_limits_differ'], health['sumo_types']) == ("the environment's", 51, 3)
    assert health['frames'] == dict(first_t=.1, last_t=12., missing_between=0)
    assert health['plan_ticks_without_a_predict_line'] == 0 and health['tasks'] == 1
    assert health['overhead']['more_s'] == 1.5 and health['overhead']['ratio'] == 1.15
    assert health['overhead']['bytes_per_decision'] == round(health['bytes'] / 100, 1)
    # 5. the row beside it: the case, the seed, our share (the episode's report.json) and the recorded gates
    assert (row['case'], row['road'], row['seed'], row['share'], row['share_from']) == (ADAMS, 'adams', 7, 12,
                                                                                         'report.json')
    assert row['passed_recorded_gates'] is False and row['failures'] == ['rolling_merge_quality']
    assert row['gates_from'] == 'check.json'
    assert report['health']['records_missing'] == [['hivemind-train', 2]] and report['rows'][1]['record'] is None
    assert report['health']['errors'] == 1 and report['health']['left_out'] == 1 and report['health']['records'] == 1
    assert report['health']['kinds']['plan'] == 16 and report['health']['bytes'] == health['bytes']


def test_twenty_error_lines_may_stand_for_more():
    data = dict(head={}, frames={}, predict=[], plan=[], errors=[dict(t=.1)] * M.MAX_ERRORS, kinds={}, bad_lines=0,
                lines=M.MAX_ERRORS)
    found = M.health(data, 10, 'x', [], dict(seconds=1., decisions=0), None)
    assert found['errors'] == 20 and found['errors_may_be_more'] is True and len(found['first_errors']) == M.FIRST
    assert found['overhead']['v05_seconds_same_folder'] is None and found['overhead']['more_s'] is None


# --------------------------------------------------------------------------- 3. predictions

def predict_scene():
    """`h1` keeps its path; `h5` changes lane at 2.1 s, so from the first line its 3, 5 and 10 s leave its path.
    Two predict lines, at 0.1 and 4.1 s; the frames end at 12.0 s. Every `mid` runs 0.2 m/s fast; h1's band holds
    what it drove and h5's (one line wide) does not."""
    cars = dict(agent_0=Car(True, RAMP, 20.3, 5.), h1=Car(False, MAIN, 111.5, 10.),
                h5=Car(False, ('b_0',), 100., 10., change=(21, 'b_1')))
    lines = []
    for k in (1, 41):
        own = ('b_0',) if k == 1 else ('b_1',)
        lines.append(dict(kind='predict', t=M.secs(k), seen=['h1', 'h5'], ours=['agent_0'], left_out=[],
                          paths=dict(agent_0=path_of(RAMP, cars['agent_0'].metres(k)),
                                     h1=path_of(MAIN, cars['h1'].metres(k)), h5=path_of(own, cars['h5'].metres(k))),
                          band=dict(agent_0=band(5., 0., 0., 0.), h1=band(10.), h5=band(10., .2, .2, .2))))
    return cars, lines


def test_predictions_are_measured_against_what_the_cars_then_drove(tmp_path):
    cars, lines = predict_scene()
    run = Run(tmp_path / 'check')
    run.row(M.WATCH, 1, record(cars, 120, lines), case=PASADENA)
    found = M.analyse(run.write(), traces=None)['predictions']
    assert found['measured'] == {'human: along its path': 11, 'human: no frame that late': 2,
                                 'human: odometer (left its path)': 3, 'ours: along its path': 7,
                                 'ours: no frame that late': 1}
    human = found['errors']['human']
    assert set(human) == {'all', 'pasadena'} and human['all'] == human['pasadena']
    for horizon, n in (('1', 4), ('3', 4), ('5', 4), ('10', 2)):
        cell = human['pasadena']['all'][horizon]
        off = round(.2 * float(horizon), 3)              # every mid is 0.2 m/s fast
        assert (cell['n'], cell['median'], cell['p90'], cell['max'], cell['bias']) == (n, off, off, off, off)
        assert cell['inside'] == n // 2 and cell['inside_share'] == .5       # h1 inside its band, h5 not
    assert human['pasadena']['through']['3']['n'] == 4 and human['pasadena']['ramp_or_ending']['3']['n'] == 0
    ours = found['errors']['ours']['pasadena']
    ramp = ours['ramp_or_ending']['3']                   # a band one line wide: inside by the record's rounding only
    assert (ramp['n'], ramp['median'], ramp['max'], ramp['bias'], ramp['inside'], ramp['inside_share']) == (
        2, 0., 0., 0., 2, 1.)
    assert ours['through']['3']['n'] == 0 and found['path_against_odometer']['largest_m'] == 0.
    assert found['path_against_odometer']['n'] == 18


def test_without_a_network_a_car_that_left_its_path_is_not_measured(tmp_path, monkeypatch):
    monkeypatch.setattr(M, 'load_net', lambda path: None)
    cars, lines = predict_scene()
    run = Run(tmp_path / 'check')
    run.row(M.WATCH, 1, record(cars, 120, lines), case=PASADENA)
    found = M.analyse(run.write(), traces=None)['predictions']
    assert found['measured']['human: left its path, no network'] == 3
    assert found['errors']['human']['all']['all']['3']['n'] == 3
    assert found['errors']['human']['all']['unknown']['3']['n'] == 3         # and nowhere to say where it is


def test_driven_metres_along_a_path_cross_a_junction_exactly_and_the_tolerance_is_the_records_rounding():
    car = Car(False, RAMP, 55., 5.)
    frames = {k: dict(x=car.row(k)) for k in range(1, 61)}
    driven = M.Driven(frames, NET)
    metres, how, apart = driven.metres('x', path_of(RAMP, 55.), 1, 51)       # 5 s on: through the junction lane
    assert (round(metres, 9), how, round(apart, 9)) == (25., 'along its path', 0.)
    assert driven.metres('x', path_of(RAMP, 55.), 1, 99) == (None, 'no frame that late', None)
    assert driven.metres('x', [['b_1', -55., 500.]], 1, 51)[1] == 'odometer (left its path)'
    assert M.Driven(frames, None).metres('x', [['b_1', -55., 500.]], 1, 51) == (None, 'left its path, no network', None)
    assert M.TOLERANCE_M == pytest.approx(3 * .005)
    assert M.place_of(NET, dict(x=['r', 'b']), 'x', car.row(1)) == 'ramp_or_ending'
    assert M.place_of(NET, dict(x=['b', 'c']), 'x', [0, 'b_1', 10., 5.]) == 'ramp_or_ending'     # a lane that ends
    assert M.place_of(NET, dict(x=['b', 'c']), 'x', [0, 'b_0', 10., 5.]) == 'through'
    assert M.place_of(NET, {}, 'x', car.row(1)) == 'unknown'
    assert M.place_of(None, dict(x=['r']), 'x', car.row(1)) == 'unknown'


# --------------------------------------------------------------------------- 4. the plan against what v05 did

def test_a_task_is_a_run_of_plan_lines_of_one_car_and_one_kind_with_no_tick_missing():
    def line(t, agent='agent_0', task='yield'):
        return dict(t=t, agent=agent, task=task)
    plans = [line(.1), line(.6), line(1.1, task='lane_end'), line(1.6, task='lane_end'), line(2.6, task='lane_end'),
             line(.6, 'agent_1'), line(.1, 'agent_1')]
    runs = M.tasks_of(plans, .5)
    assert [(r[0]['agent'], r[0]['task'], [x['t'] for x in r]) for r in runs] == [
        ('agent_0', 'yield', [.1, .6]), ('agent_0', 'lane_end', [1.1, 1.6]), ('agent_0', 'lane_end', [2.6]),
        ('agent_1', 'yield', [.1, .6])]


def test_when_a_front_passes_a_point_is_read_straight_between_two_frames():
    car = Car(True, RAMP, 20.3, 5.)
    frames = {k: dict(agent_0=car.row(k)) for k in range(1, 121)}
    assert M.passing_time(frames, 'agent_0', path_of(RAMP, 20.3), 1, 49.7) == (pytest.approx(10.04), 10.1)
    assert M.passing_time(frames, 'agent_0', path_of(RAMP, 20.3), 1, 0.) == (.1, .1)             # already there
    assert M.passing_time(frames, 'agent_0', path_of(RAMP, 20.3), 1, 80.) == (None, None)        # not in the frames
    assert M.passing_time(frames, 'ghost', path_of(RAMP, 20.3), 1, 10.) == (None, None)
    assert M.slow({1: dict(a=[1, 'r_0', 0., 6.]), 2: dict(a=[1, 'r_0', 0., 4.]), 3: dict(a=[1, 'r_0', 0., .05])},
                  'a', 1, 3, .1) == dict(below_5_s=.2, stopped_s=.1, lowest_m_s=.05)


def yield_run(tmp_path, expert=True, **scene):
    cars, lines, own = yield_scene(**scene)
    run = Run(tmp_path / 'check')
    run.row(M.WATCH, 1, record(cars, scene.get('ticks', 120), lines), expert=own if expert else None,
            movement=dict(agent_0=dict(lane_change_t=None, merge_completed_t=10.)))
    return M.analyse(run.write(), traces=None)


def test_a_yield_task_what_v05_did_and_the_planners_ticks_against_it(tmp_path):
    report = yield_run(tmp_path)
    (task,) = report['tasks']
    v05, planner = task['v05'], task['planner']
    assert (task['agent'], task['task'], task['began_t'], task['ended_t'], task['ticks']) == ('agent_0', 'yield', .1,
                                                                                              7.6, 16)
    assert (task['row'], task['road'], task['share'], task['graded'], task['target_lanes']) == (1, 'adams', 12, True,
                                                                                                ['b_0'])
    # v05: the frames give the line and the merge point, its own record the commit, the frames the gap it took
    assert v05['happened'] and v05['line_t'] == pytest.approx(8.04, abs=2e-3)
    assert v05['cross_t'] == pytest.approx(10.04, abs=2e-3) and v05['first_frame_past_the_point_t'] == 10.1
    assert (v05['commit_t'], v05['commit_from'], v05['held_before_commit_s']) == (6.3, 'expert.jsonl, every decision',
                                                                                  6.2)
    assert v05['committed_plan_ticks'] == 3 and v05['below_5_s'] == 0. and v05['lowest_m_s'] == 5.
    assert (v05['gap']['front'], v05['gap']['rear']) == ('h1', 'h2')
    assert v05['gap_in_its_record'] == dict(front='h1', rear='h2', gap_at_entry_m=31.5,
                                            note=v05['gap_in_its_record']['note'])
    assert v05['agrees_with_movement'] is True           # the first frame past the point is 0.1 s after its decision
    # the planner: 4 of 16 ticks, the first at 6.1 s; planned 10.6 s three times and 11.1 s once
    assert (planner['passing_ticks'], planner['passing_share'], planner['first_passing_t']) == (4, .25, 6.1)
    assert planner['first_passing_after_s'] == 6. and planner['candidates'] == 160 and planner['feasible'] == 8
    near = pytest.approx(.56, abs=2e-3)
    assert planner['planned_minus_actual_s'] == dict(n=4, median=near, min=near, max=pytest.approx(1.06, abs=2e-3))
    assert [p[:2] for p in planner['passing']] == [[6.1, 10.6], [6.6, 10.6], [7.1, 10.6], [7.6, 11.1]]
    assert planner['same_gap_ticks'] == 3 and planner['same_front_ticks'] == 4
    last = planner['last_tick_before_commit']            # v05 commits at 6.3 s: the tick before is 6.1 s
    assert (last['t'], last['passing'], last['same_gap']) == (6.1, True, True)
    assert last['planned_minus_actual_s'] == pytest.approx(.56, abs=2e-3) and planner['at_commit_tick'] is None
    assert planner['refused'] == dict(reach=12 * 6 + 4 * 8, rear_brake=48)
    assert planner['refused_top'] == [['reach', 104], ['rear_brake', 48]]
    assert planner['line_minus_v05_arrive_s'] == dict(n=4, median=.25, min=.25, max=.25)
    assert planner['planned_line_minus_actual_s']['median'] == pytest.approx(.25, abs=2e-3)
    assert planner['v05_arrive_minus_actual_s']['n'] == 16
    assert abs(planner['v05_arrive_minus_actual_s']['median']) < 2e-3


def test_without_v05s_own_record_the_commit_is_only_known_to_the_plan_tick(tmp_path):
    (task,) = yield_run(tmp_path, expert=False)['tasks']
    assert (task['v05']['commit_t'], task['v05']['commit_from']) == (6.6, 'plan lines, every plan tick')
    assert task['planner']['last_tick_before_commit']['t'] == 6.1
    assert task['planner']['at_commit_tick']['t'] == 6.6 and task['planner']['at_commit_tick']['passing'] is True
    assert task['v05']['gap_in_its_record']['gap_at_entry_m'] is None        # the plan line does not carry it


def test_a_task_with_no_passing_plan_and_a_car_that_never_crosses(tmp_path):
    never = yield_run(tmp_path / 'a', passing_from=99)['tasks'][0]['planner']
    assert (never['passing_ticks'], never['passing_share'], never['first_passing_t']) == (0, 0., None)
    assert never['planned_minus_actual_s'] == dict(n=0, median=None, min=None, max=None) and never['passing'] == []
    assert never['last_tick_before_commit']['passing'] is False
    assert never['last_tick_before_commit']['planned_minus_actual_s'] is None
    assert never['line_minus_v05_arrive_s']['n'] == 0 and never['same_gap_ticks'] == 0
    report = yield_run(tmp_path / 'b', expert=False, ticks=79)               # the frames end before its stop line
    (task,) = report['tasks']
    assert task['v05']['happened'] is False and task['v05']['cross_t'] is None and task['v05']['line_t'] is None
    assert task['v05']['gap'] is None and task['v05']['agrees_with_movement'] is None
    assert task['planner']['passing_ticks'] == 4 and task['planner']['planned_minus_actual_s']['n'] == 0
    assert task['planner']['same_gap_ticks'] is None
    assert report['task_summary']['all']['v05_merged_or_changed'] == 0


def test_a_lane_end_task_starts_with_the_decision_that_asks_and_the_lane_id_flips_part_way(tmp_path):
    cars, lines, own = lane_end_scene()
    run = Run(tmp_path / 'check')
    run.row(M.WATCH, 1, record(cars, 90, lines), case=I110, share=8, expert=own,
            movement=dict(agent_1=dict(lane_change_t=3.3, merge_completed_t=6.3)))
    report = M.analyse(run.write(), traces=None)
    (task,) = report['tasks']
    v05, planner = task['v05'], task['planner']
    assert (task['task'], task['road'], task['share'], task['began_t'], task['ended_t'], task['ticks']) == (
        'lane_end', 'i110', 8, .1, 3.1, 7)
    assert (v05['change_start_t'], v05['change_end_t'], v05['lane_becomes_target_t']) == (3.3, 6.4, 4.9)
    assert v05['commit_t'] == 3.3 and v05['request_in_its_record'] is True and v05['happened'] is True
    assert (v05['asked_plan_ticks'], v05['mask_allows_plan_ticks'], v05['safe_plan_ticks']) == (0, 1, 2)
    assert (v05['gap']['front'], v05['gap']['rear']) == ('h3', 'h4') and v05['agrees_with_movement'] is True
    assert (planner['passing_ticks'], planner['first_passing_t'], planner['passing_share']) == (3, 2.1, round(3 / 7, 4))
    assert planner['planned_minus_actual_s'] == dict(n=3, median=.3, min=.3, max=.3)     # planned 3.6 s, started 3.3 s
    assert planner['last_tick_before_commit']['t'] == 3.1 and planner['same_gap_ticks'] == 3
    assert planner['refused'] == dict(env_gap_rear=35, reach=105) and 'line_minus_v05_arrive_s' not in planner
    summary = report['task_summary']
    assert set(summary['by_road_and_share']) == {'i110|8'} and summary['by_share']['8']['tasks'] == 1
    assert summary['all']['by_kind'] == dict(lane_end=1) and summary['all']['passing_share'] == round(3 / 7, 4)
    assert summary['all']['last_tick_before_commit'] == dict(tasks=1, passing=1, planned_minus_actual_s=dict(
        n=1, median=.3, min=.3, max=.3))


def test_without_v05s_own_record_a_lane_change_has_no_start(tmp_path):
    cars, lines, _ = lane_end_scene()
    run = Run(tmp_path / 'check')
    run.row(M.WATCH, 1, record(cars, 90, lines), case=I110)
    (task,) = M.analyse(run.write(), traces=None)['tasks']
    assert task['v05']['change_start_t'] is None and task['v05']['lane_becomes_target_t'] == 4.9
    assert task['planner']['passing_ticks'] == 3 and task['planner']['planned_minus_actual_s']['n'] == 0


def test_a_benchmark_step_has_no_check_json_and_the_movement_is_read_from_its_actions(tmp_path):
    cars, lines, own = lane_end_scene()
    run = Run(tmp_path / 'benchmark' / 'w1-01')
    episode = run.row(M.WATCH, 1, record(cars, 90, lines), case=I110, expert=own)
    actions(episode, dict(agent_1=(33, 63)))
    assert K.movement(episode.parent)['agent_1']['lane_change_t'] == 3.3
    run.write(check=False)
    (task,) = M.analyse(tmp_path / 'benchmark', traces=None)['tasks']
    assert task['v05']['movement'] == dict(lane_change_t=3.3, merge_completed_t=6.3)
    assert task['v05']['agrees_with_movement'] is True


def test_tasks_of_two_rows_are_summed_by_road_and_share(tmp_path):
    run = Run(tmp_path / 'check')
    cars, lines, own = yield_scene()
    run.row(M.WATCH, 1, record(cars, 120, lines), expert=own, share=12)
    cars, lines, own = yield_scene(passing_from=99)
    run.row(M.WATCH, 2, record(cars, 120, lines), expert=own, share=4)
    cars, lines, own = lane_end_scene()
    run.row(M.WATCH, 3, record(cars, 90, lines), case=I110, share=4, expert=own)
    report = M.analyse(run.write(), traces=None)
    summary = report['task_summary']
    assert set(summary['by_road']) == {'adams', 'i110'} and set(summary['by_share']) == {'4', '12'}
    assert set(summary['by_road_and_share']) == {'adams|12', 'adams|4', 'i110|4'}
    adams = summary['by_road']['adams']
    assert (adams['tasks'], adams['ticks'], adams['passing_ticks'], adams['tasks_with_a_passing_plan']) == (2, 32, 4, 1)
    assert adams['passing_share'] == .125 and adams['refused'] == dict(reach=104 + 96, rear_brake=48 + 64)
    assert summary['all']['planned_minus_actual_s']['n'] == 7
    assert summary['all']['by_kind'] == {'lane_end': 1, 'yield': 2}
    assert summary['by_share']['4']['last_tick_before_commit']['tasks'] == 2
    assert summary['by_share']['4']['last_tick_before_commit']['passing'] == 1
    assert report['health']['tasks'] == 3 and report['health']['plan_ticks_per_task'] == dict(n=3, median=16, min=7,
                                                                                              max=16)
    printed = M.table(report)
    assert 'row 1 adams 12 ours agent_0 yield 0.1-7.6 s' in printed and 'i110|4: 1 tasks' in printed


# --------------------------------------------------------------------------- the file

def test_the_file_is_the_same_bytes_twice_and_lists_what_was_read_with_its_hash(tmp_path):
    cars, lines, own = yield_scene()
    run = Run(tmp_path / 'check')
    episode = run.row(M.WATCH, 1, record(cars, 120, lines), expert=own)
    run.row(M.PARENT, 1)
    folder = run.write()
    a, b = tmp_path / 'a.json', tmp_path / 'b.json'
    assert M.main([str(folder), '--out', str(a), '--traces', str(tmp_path / 'none.json')]) == 0
    assert M.main([str(folder), '--out', str(b), '--traces', str(tmp_path / 'none.json')]) == 0
    assert a.read_bytes() == b.read_bytes()
    text = a.read_text(encoding='utf-8')
    report = json.loads(text)
    assert text == json.dumps(report, indent=1, sort_keys=True) + '\n' and report['schema'] == M.SCHEMA
    files = {f['file']: f['sha256'] for f in report['files']}
    inside = episode.relative_to(folder).as_posix()
    assert files['results.jsonl'] == hashlib.sha256((folder / 'results.jsonl').read_bytes()).hexdigest()
    assert files[f'{inside}/{M.LOG}'] == hashlib.sha256((episode / M.LOG).read_bytes()).hexdigest()
    assert {'check.json', f'{inside}/{M.V05_LOG}', f'{inside}/routes.rou.xml'} <= set(files)
    assert M.rounded(dict(a=[1.23456789, float('nan')], b=(2, 'x'))) == dict(a=[1.2346, None], b=[2, 'x'])

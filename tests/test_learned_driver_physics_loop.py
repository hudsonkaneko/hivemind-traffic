"""The loop physics runner's own parts (experiments/learned_driver_physics_loop.py) that need no Isaac Sim: what it
refuses before anything starts, which of two cars leads, the nearest point of a lane's shape, the stop rule's look
ahead on a made-up table, the command the physics fleet would start, what it writes into the scene check's files,
the pictures' requests and captions, and the placement of a shadow where a car's route crosses itself. Isaac Sim is
never started. One test starts SUMO alone, in a process of its own, for a few placements of one car (skipped where
SUMO or the loop network is absent); the others need no simulator.

    python -m pytest tests/test_learned_driver_physics_loop.py -q
"""
import argparse
import gzip
import json
import subprocess
import sys
import types

import pytest

from experiments import learned_driver_physics_loop as L


@pytest.mark.parametrize('options, said', [
    (['--physics', '25'], 'the physics server has 24 slots'),
    (['--physics', '0'], '--physics: 1 to 24'),
    (['--physics-cars', 'agent_1,agent_1'], '--physics-cars'),
    (['--physics-cars', 'agent_1,agent_80'], "not ['agent_80']"),
    (['--physics-cars', 'sumo_4'], "not ['sumo_4']"),
    (['--physics', '3', '--physics-cars', 'agent_1,agent_2'], '--physics 3 with 2 names'),
    (['--workers', '4'], '--occupancy body needs --workers 0'),
    (['--network', 'no/such/net.npz'], 'is not a file'),
    (['--physics-cars', 'agent_5,agent_05'], "not ['agent_05']"),            # one car, two spellings
    (['--seconds', '30'], '--warm-up 30'),                                   # the default warm-up is the whole run
    (['--warm-up', '-5'], '--warm-up -5'),
    (['--controller', 'c3', '--at-crossings', 'leave'], '--at-crossings leave is for code checks'),
    (['--still', '5:first:agent_70'], 'is not one of the cars through the fleet'),
    (['--controller', 'c3', '--physics', '2'], 'names its code check'),      # 180 s of PhysX with no code check
])
def test_refused_before_anything_starts(options, said, capsys, monkeypatch):
    started = []
    monkeypatch.setattr(L.R, 'low_priority', lambda: started.append('run'))      # the first thing a run does
    with pytest.raises(SystemExit) as stop:
        L.main(['--seed', '1', '--name', 'physics-loop/never-made', '--controller', 'ideal'] + options)
    assert stop.value.code == 2 and said in capsys.readouterr().err
    assert not started and not (L.R.OUT / 'physics-loop/never-made').exists()


def test_the_run_folder_is_under_physics_loop(capsys):
    with pytest.raises(SystemExit):
        L.main(['--seed', '1', '--name', 'elsewhere/run', '--controller', 'ideal'])
    assert 'physics-loop/' in capsys.readouterr().err
    with pytest.raises(SystemExit):                      # starts right, ends outside
        L.main(['--seed', '1', '--name', 'physics-loop/../../rv-never', '--controller', 'ideal'])
    assert 'is not a folder inside' in capsys.readouterr().err
    with pytest.raises(SystemExit):
        L.main(['--seed', '1', '--name', 'physics-loop/', '--controller', 'ideal'])
    assert 'is not a folder inside' in capsys.readouterr().err


def _refused(call, capsys):
    with pytest.raises(SystemExit) as stop:
        call(argparse.ArgumentParser())
    assert stop.value.code == 2
    return capsys.readouterr().err


def test_cars_are_chosen_from_a_plain_sumo_run_only(tmp_path, capsys):
    args = argparse.Namespace(seed=875, total=2000, ours=80)
    (tmp_path / 'traces.npz').write_bytes(b'')
    summary = dict(kind=L.SUMO_KIND, seed=875, total=2000, policy=80)
    (tmp_path / 'summary.json').write_text(json.dumps(summary), encoding='utf-8')
    assert L.saved_sumo_run(args, argparse.ArgumentParser(), str(tmp_path), '--choose-from') == tmp_path
    # a run of this file rewrites its summary's kind: neither a code check nor a PhysX run is a SUMO run
    (tmp_path / 'summary.json').write_text(json.dumps(dict(summary, kind='CODE CHECK, not physics')), encoding='utf-8')
    assert 'not a plain SUMO loop run' in _refused(
        lambda parser: L.saved_sumo_run(args, parser, str(tmp_path), '--choose-from'), capsys)
    (tmp_path / 'summary.json').write_text(json.dumps(dict(summary, seed=876)), encoding='utf-8')
    assert 'is seed 876' in _refused(lambda parser: L.saved_sumo_run(args, parser, str(tmp_path), '--beside'), capsys)


def _run_args(**changes):
    args = argparse.Namespace(controller='c3', seconds=180., seed=875, total=2000, ours=80, road='smooth',
                              occupancy='body', at_crossings='own-lane', bias_start='carry', network=None,
                              code_check=None, without_code_check=False)
    vars(args).update(changes)
    return args


def test_a_long_physx_run_names_its_code_check(tmp_path, capsys):
    names = ['agent_0', 'agent_3']
    assert L.code_check(_run_args(controller='ideal'), None, names) is None
    assert L.code_check(_run_args(seconds=30.), None, names)['run'] is None            # a short run: none needed
    assert 'names its code check' in _refused(lambda parser: L.code_check(_run_args(), parser, names), capsys)
    assert L.code_check(_run_args(without_code_check=True), None, names)['waived'] is True
    found = dict(controller='ideal', seed=875, total=2000, ours=80, physics_cars=names, road='smooth',
                 occupancy='body', at_crossings='own-lane', bias_start='carry', network=None, steps=1800,
                 failure=None, stopped=None, checks_hold=True, kind='CODE CHECK, not physics', simulated_s=180.,
                 route=dict(way_twice_ahead_car_steps=0, index_off_car_steps=0, index_jumps_count=0),
                 odometer=dict(jumps_count=0), crossing_exposures=dict(count=3), shadow_path=dict(over_1_mm=0))
    write = lambda **changes: (tmp_path / 'result.json').write_text(json.dumps(dict(found, **changes)),
                                                                    encoding='utf-8')
    args = _run_args(code_check=str(tmp_path))
    write()
    covered = L.code_check(args, None, names)
    assert covered['checks_hold'] is True and covered['crossing_exposures'] == 3 and covered['odometer_jumps'] == 0
    for changes, said in ((dict(steps=300), 'it drove 30 s, this run is 180 s'),
                          (dict(physics_cars=['agent_0', 'agent_7']), 'physics_cars is'),
                          (dict(network='nets/d10-wide.npz'), 'the network is d10-wide.npz there and None here'),
                          (dict(stopped='bad place ahead'), 'did not run to its end'),
                          (dict(controller='c3'), 'it is not a code check')):
        write(**changes)
        assert said in _refused(lambda parser: L.code_check(args, parser, names), capsys)


def test_the_kind_never_says_physx_for_a_run_that_drove_nothing():
    names = ['agent_0', 'agent_3']
    c3, ideal = _run_args(), _run_args(controller='ideal', ideal_offset=.03)
    assert L.kind_of(c3, names, 300, True) == 'PhysX for 2 policy cars, SUMO for every other car'
    for started, said in ((False, 'Isaac Sim was not started'), (True, 'Isaac Sim was started')):
        kind = L.kind_of(c3, names, 0, started)
        assert kind.startswith('NO STEP DRIVEN, nothing here is physics') and kind.endswith(said)
    assert L.kind_of(ideal, names, 300, False).startswith('CODE CHECK, not physics')
    assert L.kind_of(ideal, names, 0, False).startswith('NO STEP DRIVEN. CODE CHECK, not physics')


def test_names_sort_by_number():
    assert sorted(['agent_10', 'agent_9', 'agent_2'], key=L.natural) == ['agent_2', 'agent_9', 'agent_10']


def test_nearest_point_of_a_shape():
    shape = [(0., 0.), (10., 0.), (10., 10.)]
    assert L.nearest_on(shape, 4., 3.) == (3., 4., 0.)
    assert L.nearest_on(shape, 12., 5.) == (2., 10., 5.)
    assert L.nearest_on(shape, -3., -4.) == (5., 0., 0.)                 # before the first point: the end counts


def test_which_car_leads():
    # x, y is the front bumper; angle is clockwise from north
    north = lambda y, x=0.: (x, y, 0.)
    assert L.leader_of('a', north(20.), 'b', north(5.)) == ('a', 'b')
    assert L.leader_of('a', north(5.), 'b', north(20.)) == ('b', 'a')
    assert L.leader_of('a', north(20.), 'b', north(5., 3.2)) is None      # the next lane
    assert L.leader_of('a', north(20.), 'b', (0., 5., 180.)) is None      # coming the other way
    assert L.leader_of('a', (20., 0., 90.), 'b', (5., 0.4, 90.)) == ('a', 'b')    # both heading east


class _Lane:
    def __init__(self, length):
        self.length = length

    def getLength(self):
        return self.length


class _Lanes:
    """Three lanes in a row, as traffic.physical_drive.LaneNetwork gives them."""
    order, lengths = ['w1_0', ':n1_0_0', 'w2_0'], {'w1_0': 100., ':n1_0_0': 8., 'w2_0': 50.}

    def lane(self, name):
        return _Lane(self.lengths[name])

    def lanes_ahead(self, lane, route, minimum_m):
        out, total = [], 0.
        for name in self.order[self.order.index(lane):]:
            out.append(name)
            total += self.lengths[name]
            if total >= minimum_m:
                break
        return out


def _watch(margin=15., rows=None, **more):
    row = dict(lane='w2_0', s0=4., s1=20., reason='barrier', part='at', fault_lane='w2_0', fault_s0=10., fault_s1=14.,
               margin_only=False, roads=['model', 'smooth'])
    rows = [row] if rows is None else rows
    table = dict(avoid_detail=rows, avoid=[[r['lane'], r['s0'], r['s1'], r['reason']] for r in rows])
    args = argparse.Namespace(road='smooth', stop_margin=margin, stop_at_bad_place=True, warm_up=10.)
    return L.Watch(args, ['agent_0'], table, **more)


def test_the_stop_rule_looks_along_the_cars_own_lanes():
    watch, lanes, route = _watch(), _Lanes(), ['w1', 'w2']
    assert watch.place_ahead(lanes, 'w1_0', 70., route) == (None, None)                 # 42 m before the stretch
    here, ahead = watch.place_ahead(lanes, 'w1_0', 90., route)                           # 10 + 8 + 4 = 22 m: not yet
    assert (here, ahead) == (None, None)
    here, ahead = watch.place_ahead(lanes, 'w1_0', 98., route)                           # 2 + 8 + 4 = 14 m
    assert here is None and ahead == dict(lane='w2_0', s=4., reason='barrier', ahead_m=14.)
    here, ahead = watch.place_ahead(lanes, ':n1_0_0', 3., route)
    assert here is None and ahead['lane'] == 'w2_0' and ahead['ahead_m'] == 9.
    here, ahead = watch.place_ahead(lanes, 'w2_0', 12., route)                           # in it
    assert here == 'barrier'
    assert watch.place_ahead(lanes, 'w2_0', 30., route) == (None, None)                 # past it
    assert _watch(60.).place_ahead(lanes, 'w1_0', 70., route)[1]['ahead_m'] == 42.


def test_a_margin_on_another_way_out_does_not_stop_the_car():
    # the last 10 m of w1_0 are the margin of a fault that lies beyond ANOTHER junction lane (:n9_0_0); this car
    # leaves by :n1_0_0. The lane is longer than the look ahead, so the path has to be built one lane further
    # for the car's way out to be known
    row = dict(lane='w1_0', s0=90., s1=100., reason='barrier', part='before', next_lane=':n9_0_0', fault_lane='w9_0',
               fault_s0=6., fault_s1=9., margin_only=False, roads=['model', 'smooth'])
    watch, lanes = _watch(rows=[row]), _Lanes()
    for s in (70., 80., 84., 95.):
        assert watch.place_ahead(lanes, 'w1_0', s, ['w1', 'w2']) == (None, None)
    row = dict(row, next_lane=':n1_0_0')                 # the same margin on this car's own way out
    watch = _watch(rows=[row])
    assert watch.place_ahead(lanes, 'w1_0', 70., ['w1', 'w2']) == (None, None)           # 20 m before it
    here, ahead = watch.place_ahead(lanes, 'w1_0', 80., ['w1', 'w2'])
    assert here is None and ahead == dict(lane='w1_0', s=90., reason='barrier', ahead_m=10.)
    assert watch.place_ahead(lanes, 'w1_0', 95., ['w1', 'w2'])[0] == 'barrier'


class _Heights:
    """Every way 10 m high, except where a test says there is none."""

    def __init__(self, none_at=()):
        self.none_at = set(none_at)

    def z(self, x, y, ways):
        return None if tuple(ways) in self.none_at else 10.


def test_a_chassis_off_its_road_is_listed_and_ends_the_run():
    watch = _watch(heights=_Heights())
    env = types.SimpleNamespace(_ways=lambda lane: ['w1'])
    row = lambda z: dict(chassis=[0., 0., z], pitch_rad=0.)
    assert watch._height(env, 'agent_0', 1., 'w1_0', 5., row(11.)) is None       # no rest height yet: not measured
    assert watch.chassis_height()['measured'] is False
    watch.rest = 1.
    assert watch._height(env, 'agent_0', 1., 'w1_0', 5., row(11.03)) is None     # resting on its road
    assert watch._height(env, 'agent_0', 2., 'w1_0', 8., row(11.6)) is None      # 0.6 m: listed, the run goes on
    stop = watch._height(env, 'agent_0', 3., 'w1_0', 9., row(4.))                # on the road 7 m below
    assert stop['chassis_off_its_road_m'] == -7. and stop['car'] == 'agent_0'
    found = watch.chassis_height()
    assert found['checked_car_steps'] == 3 and found['over_list_car_steps'] == 2 and found['largest_m'] == 7.
    assert [r['t'] for r in found['first_over']] == [2., 3.] and found['measured'] is True
    lost = _watch(heights=_Heights(none_at=[('w1',)]))
    lost.rest = 1.
    assert lost._height(env, 'agent_0', 1., 'w1_0', 5., row(4.)) is None         # no own height there: counted
    assert lost.chassis_height()['no_own_height_car_steps'] == 1


def test_the_flag_share_after_the_warm_up():
    watch = _watch()
    watch.counts_at_warm_up = dict(decisions=2400, flags=30, overrides=31, stalls=2, shadow_over_tolerance=0)
    after = watch.after_warm_up(dict(decisions=7200, flags=42, overrides=45, stalls=2, shadow_over_tolerance=0))
    assert (after['decisions'], after['flags'], after['stalls']) == (4800, 12, 0)
    assert after['flag_share'] == 0.0025 and after['stalled_share'] == 0. and after['after_s'] == 10.


# ---- the scene check's files ---------------------------------------------------------------------------------------
def _checks_marks(steps, in_step_s=.13):
    """marks as experiments/la_sandbox_check.check writes them: a mark's clocks are divided by the number of steps
    of the last minute (len(step_s[-600:])), also in a last mark that is shorter than a minute."""
    marks, done = [], 0
    while done < steps:
        new = min(600, steps - done)
        done += new
        marks.append(dict(minute=round(done / 600., 2), sumo_ms=round(in_step_s * new / min(600, done) * 1000., 1)))
    return marks


@pytest.mark.parametrize('steps', [300, 900, 1800])
def test_the_scene_checks_files_are_put_right(tmp_path, steps):
    summary = dict(kind=L.SUMO_KIND, driver='rule:hivemind-v20-ramp', marks=_checks_marks(steps))
    (tmp_path / 'summary.json').write_text(json.dumps(summary), encoding='utf-8')
    (tmp_path / 'marks.jsonl').write_text(''.join(json.dumps(m) + '\n' for m in summary['marks']), encoding='utf-8')
    watch = types.SimpleNamespace(physics_s=[.1] * steps)
    who = dict(drives='the network', drove=dict(network='nets/d10-wide.npz', network_decisions=5))
    for _ in range(2):                                   # safe to call twice
        new = L.rewrite_summary(tmp_path, 'PhysX for 24 policy cars, SUMO for every other car', watch, who)
    assert new['kind'].startswith('PhysX for 24') and new['kind_as_written_by_la_sandbox_check'] == L.SUMO_KIND
    assert new['drives'] == 'the network' and new['drove']['network'] == 'nets/d10-wide.npz'
    assert new['driver'] == 'rule:hivemind-v20-ramp'
    for mark in new['marks']:                            # 130 ms in SUMO's step, 100 of them physics, in every mark
        assert (mark['physics_ms'], mark['sumo_alone_ms']) == (100., 30.)
    last = new['marks'][-1]
    if steps == 900:                                     # the check wrote half of it for the last half minute
        assert last['sumo_ms'] == 65. and last['sumo_ms_of_its_steps'] == 130.
        assert last['partial_minute'] == dict(steps=300, clocks_divided_by=600)
    else:
        assert last['sumo_ms'] == 130. and 'partial_minute' not in last
    lines = [json.loads(line) for line in (tmp_path / 'marks.jsonl').read_text(encoding='utf-8').splitlines()]
    assert lines == new['marks'] and all(line['kind'].startswith('PhysX for 24') for line in lines)
    assert json.loads((tmp_path / 'summary.json').read_text(encoding='utf-8')) == new


def test_the_servers_own_counts_are_read_after_the_close(tmp_path):
    assert L.server_readout(tmp_path, None)['available'] is False
    folder = tmp_path / 'scene' / 'physics' / 'isaac'
    folder.mkdir(parents=True)
    scene = dict(surface_lookup='own level', surface_lanes=341, surface_lookup_check=dict(lanes=341),
                 surface_off_level=dict(limit_m=1., car_ticks=7, worst_m=6.9), surface_lookups=dict(level=9, stock=1),
                 rest_height_m=1.)
    (folder / 'fleet-report.json').write_text(json.dumps(dict(scene=scene)), encoding='utf-8')
    events = [dict(kind='spawn', agent='agent_0', time=0., height_hint=14.15, road_height=14.2),
              dict(kind='park', agent='agent_0'), dict(kind='spawn', agent='agent_3', time=0.)]
    (folder / 'fleet-events.json').write_text(json.dumps(dict(events=events)), encoding='utf-8')
    found = L.server_readout(tmp_path, types.SimpleNamespace(server_info=dict(python='3.11')))
    assert found['surface_off_level']['car_ticks'] == 7 and found['surface_lanes'] == 341
    assert found['spawns'] == 2 and found['spawns_without_a_height_hint'] == 1
    assert found['spawn_largest_hint_to_road_m'] == 0.05 and found['python'] == '3.11'
    assert found['reads'] == dict(level_lookup_in_use=True, no_lookup_left_a_cars_level=False,
                                  every_spawn_had_a_height_hint=False)
    # the fleet's own description is the server's answer at start-up: the two running counts are taken out of it
    fleet = types.SimpleNamespace(describe=lambda: dict(kind='isaac_physx_fleet', server=dict(scene=dict(
        surface_off_level=dict(car_ticks=0, worst_m=0.), surface_lookups=dict(level=0), surface_lanes=341))))
    start = L.fleet_at_start(fleet)['server']['scene']
    assert start['surface_lanes'] == 341 and 'see server_report' in start['surface_off_level']
    assert 'see server_report' in start['surface_lookups']


def test_the_same_cars_figures_in_a_saved_sumo_run(tmp_path):
    np = pytest.importorskip('numpy')
    ids = ['agent_0', 'agent_1', 'sumo_0']
    speed = np.full((60, 3), 10., np.float32)
    speed[:, 1] = 20.
    accel = np.zeros((60, 3), np.float32)
    accel[30:33, 0] = accel[40:42, 0] = -5.              # two hard-braking events of agent_0 after 2 s
    accel[5:8, 1] = -5.                                  # one of agent_1 inside the warm-up
    np.savez_compressed(tmp_path / 'traces.npz', speed=speed, accel=accel, ids=np.array(ids))
    log = tmp_path / 'scene' / 'scene-001'
    log.mkdir(parents=True)
    flag = sorted(L.P.NOT_GUARD)[0]
    rows = [dict(t=1.5, car='agent_0', override=True, override_causes=['comfort_rate_limit']),      # warm-up
            dict(t=2.5, car='agent_0', override=True, override_causes=[flag]),
            dict(t=3.0, car='agent_0', override=True, override_causes=['comfort_rate_limit']),
            dict(t=3.5, car='agent_1', override=False, override_causes=[]),
            dict(t=4.0, car='agent_1', override=True, override_causes=[flag]),
            dict(t=5.5, car='agent_1', override=True, override_causes=['comfort_rate_limit'])]      # after the span
    with gzip.open(log / 'policy-cars.jsonl.gz', 'wt', encoding='utf-8') as f:
        f.writelines(json.dumps(row) + '\n' for row in rows)
    found = L.sumo_figures(tmp_path, ['agent_0'], 2., 50)
    assert found['steps_compared'] == 30 and found['span_s'] == [2., 5.] and found['kind'] == L.SUMO_KIND
    assert found['physx']['cars'] == 1 and found['physx']['hard_brake_events'] == 2
    assert found['physx']['guard'] == 2 and found['physx']['guard_not_flags'] == 1
    assert found['kinematic_policy']['guard'] == 1 and found['kinematic_policy']['guard_not_flags'] == 0
    assert found['kinematic_policy']['hard_brake_events'] == 0
    assert found['all_policy']['policy_mean_mph'] == round(15. * L.R.MPH, 2)
    assert found['all_policy']['guard_steps_a_car'] == 1.5 and found['all_policy']['guard_steps_not_flags_a_car'] == .5


# ---- pictures ------------------------------------------------------------------------------------------------------
def _still_args(**given):
    args = argparse.Namespace(still=None, still_seq=None, still_fixed=None)
    vars(args).update(given)
    return args


def test_the_stills_asked_for(capsys):
    names = ['agent_3', 'agent_5']
    views = L.still_views(_still_args(still=['5:first', '7.5:close:agent_5:10:4'],
                                      still_seq=['20:20.2:0.1:follow:agent_5'],
                                      still_fixed=['12:12:1:bridge:1:2:30:4:5:6']), None, names, 300)
    assert views[50] == dict(agent='agent_3', name='first')                   # the first car through the fleet
    assert views[75] == dict(agent='agent_5', name='close', behind=10., height=4.)
    assert [views[k]['name'] for k in (200, 201, 202)] == ['follow-0020.0', 'follow-0020.1', 'follow-0020.2']
    assert views[120] == dict(name='bridge-0012.0', eye=[1., 2., 30.], target=[4., 5., 6.], camera='fixed')
    assert len(views) == 6
    for given, said in ((dict(still=['40:late']), 'outside the run'),
                        (dict(still=['5:a:agent_7']), 'not one of the cars through the fleet'),
                        (dict(still=['5:a', '5:b']), 'two stills at 5 s'),
                        (dict(still=['5:a', '6:a']), 'used twice'),
                        (dict(still=['5:a b']), 'used twice or is not letters'),
                        (dict(still_fixed=['1:2:1:x:1:2:3']), '--still-fixed: START'),
                        (dict(still=['soon:a']), '--still T:NAME')):
        assert said in _refused(lambda parser: L.still_views(_still_args(**given), parser, names, 300), capsys)


class _Fleet:
    def __init__(self, cars):
        self.cars, self.asked, self.still, self.still_drawn = cars, None, None, None

    def active(self):
        return sorted(self.cars)

    def request_still(self, still, background=()):
        self.asked = (dict(still), list(background))


def test_a_still_is_asked_with_the_cars_near_the_camera_only():
    states = {f'sumo_{k}': dict(x=float(k), y=0., angle=90., lane_id='w1_0') for k in range(400)}   # 0 to 399 m
    states['sumo_2']['lane_id'] = 'w9_0'                                     # no height on its own way
    states['agent_0'] = dict(x=0., y=0., angle=90., lane_id='w1_0')          # the PhysX car the camera follows
    states['agent_1'] = dict(x=6., y=3., angle=90., lane_id='w1_0', length=5., width=2.)     # a kinematic policy car
    env = types.SimpleNamespace(states=states, _ways=lambda lane: [lane.rsplit('_', 1)[0]])
    stills = L.Stills({3: dict(name='first', agent='agent_0'), 4: dict(name='gone', agent='agent_9')},
                      _Heights(none_at=[('w9',)]))
    scene = types.SimpleNamespace(fleet=_Fleet({'agent_0'}), controller='c3')
    stills.before_step(scene, env, 2)                    # no still at this step
    assert scene.fleet.asked is None and not stills.shots
    stills.before_step(scene, env, 3)
    view, boxes = scene.fleet.asked
    assert view == dict(name='first', agent='agent_0')
    assert len(boxes) == L.STILL_BOXES == 160 and 'agent_0' not in {b['id'] for b in boxes}
    length, width = L.P.SUMO_BODY_M
    assert boxes[0] == dict(id='sumo_0', x=0., y=0., z=10., angle=90., length=length, width=width)
    assert max(b['x'] for b in boxes) == 159. and 'sumo_2' not in {b['id'] for b in boxes}       # the nearest 160
    assert next(b for b in boxes if b['id'] == 'agent_1')['length'] == 5.
    shot = stills.shots[0]
    assert shot['boxes'] == dict(within_m=L.STILL_NEAR_M, cars_within=252, sent=160, without_own_height=1,
                                 policy_cars_among_them=1)
    scene.fleet.still, scene.fleet.still_drawn = 'frames/first.png', dict(sent=160, drawn=160)
    stills.after_step(scene)
    assert shot['file'] == 'frames/first.png' and shot['drawn'] == dict(sent=160, drawn=160)
    scene.fleet.asked = None
    stills.before_step(scene, env, 4)                    # the camera's car is not driven: nothing is asked
    assert scene.fleet.asked is None and 'not driven' in stills.shots[1]['skipped']


def test_a_code_check_gets_no_picture_and_says_so():
    env = types.SimpleNamespace(states={'agent_0': dict(x=0., y=0., angle=0., lane_id='w1_0')},
                                _ways=lambda lane: ['w1'])
    stills = L.Stills({0: dict(name='first', agent='agent_0')}, _Heights())
    scene = types.SimpleNamespace(fleet=_Fleet({'agent_0'}), controller='ideal')
    stills.before_step(scene, env, 0)
    stills.after_step(scene)
    assert stills.shots[0]['file'] is None and 'code check' in stills.shots[0]['note']


def test_every_picture_gets_a_copy_that_says_what_it_shows(tmp_path):
    image = pytest.importorskip('PIL.Image')
    source = tmp_path / 'server' / 'first.png'
    source.parent.mkdir()
    image.new('RGB', (640, 360), (90, 120, 150)).save(source)
    shots = [dict(name='first', t=5., file=str(source), drawn=dict(drawn=84), boxes=dict(cars_within=85)),
             dict(name='none', t=6., file=None)]
    lines = ['LA loop, seed 875; the network decides', 'PhysX for 24 policy cars.']
    assert L.label_stills(tmp_path, shots, lines) == ''
    copy = image.open(shots[0]['labelled'])
    assert copy.size[0] == 640 and copy.size[1] > 360 and (tmp_path / 'stills' / 'first.png').is_file()
    assert copy.getpixel((5, 5)) == (90, 120, 150)                           # the picture itself is untouched
    assert 'PhysX for 24 policy cars.' in shots[0]['caption'][1] and '84 of the 85 other cars' in shots[0]['caption'][1]
    assert 'labelled' not in shots[1]


# ---- the scene's own classes ---------------------------------------------------------------------------------------
def _classes(at_crossings='own-lane', watch=None, heights=None):
    args = argparse.Namespace(controller='c3', road='model', at_crossings=at_crossings, ideal_offset=.03, workers=0,
                              occupancy='body', network=None, seed=1, no_samples=True, warm_up=30., start_timeout=900.)
    box = dict(physics=['agent_0', 'agent_3'], heights=heights, watch=watch)
    L.scene_class(args, box)
    return box['classes']


class _TwoLevels:
    """The car's own way at 7.15 m, the later way of its route that passes over it at 14.15 m."""

    def z(self, x, y, ways):
        return 14.15 if list(ways) == ['later'] else 7.15


def _crossing(at_crossings):
    """A car on own_0 (along x) under later_1 (along y at x = 50), a lane of a later way of its route, 3.66 m wide."""
    watch = types.SimpleNamespace(route=dict(placements=0), exposures=[], crossing_stop=None)
    classes = _classes(at_crossings, watch, _TwoLevels())
    shapes = {'own_0': ([(0., 0.), (100., 0.)], 0., 0., 100., 0.),
              'later_1': ([(50., -40.), (50., 40.)], 50., -40., 50., 40.)}
    env = types.SimpleNamespace(states={'agent_0': {}}, time=55.7, _shape=shapes.__getitem__,
                                _crossing_lanes=lambda agent, state: (['own_0'], ['later_1']),
                                _half_width=lambda lane: 1.83, _ways=lambda lane: [lane.rsplit('_', 1)[0]])
    return watch, classes, env, lambda x, y: classes['env'].own_road(env, 'agent_0', x, y)


def test_a_shadow_near_a_later_way_of_its_route_is_placed_by_its_own_lane():
    watch, classes, env, own_road = _crossing('own-lane')
    assert own_road(47.6, .03) is None                   # 2.4 m from the later way's lane: SUMO keeps the car
    assert own_road(47.8, .03) == 'own_0'                # 2.2 m: within half its width and the margin
    assert own_road(50., .03) == 'own_0'                 # on the car's own centre, under the other lane
    assert classes['env'].own_road(env, 'agent_9', 50., 0.) is None          # not on the road
    assert watch.route['placements'] == 3 and len(watch.exposures) == 2 and watch.crossing_stop is None
    assert watch.exposures[0] == dict(
        t=55.7, car='agent_0', lane='own_0', own_m=.03, other_lane='later_1', other_m=2.2,
        other_lane_half_width_m=1.83, placed='own lane named, keepRoute 2', levels_apart_m=7., another_level=True)
    # the placement SUMO is then asked for: the same point, the car's own lane named, keepRoute 2
    sent = []
    domain = types.SimpleNamespace(moveToXY=lambda *a, **k: sent.append((a, k)))
    shadow = classes['shadow'](types.SimpleNamespace(
        physical_agents={'agent_0'}, physical_released=False,
        own_road=lambda vid, x, y: 'w885114638_1' if x > 47.7 else None), domain)
    shadow.moveToXY('agent_0', '', -1, 47.6, .03, angle=90., keepRoute=3, matchThreshold=100.)
    shadow.moveToXY('agent_0', '', -1, 50., .03, angle=90., keepRoute=3, matchThreshold=100.)
    shadow.moveToXY('sumo_4', '', -1, 50., .03, angle=90., keepRoute=3, matchThreshold=100.)
    assert sent == [(('agent_0', '', -1, 47.6, .03), dict(angle=90., keepRoute=3, matchThreshold=100.)),
                    (('agent_0', 'w885114638', 1, 50., .03), dict(angle=90., keepRoute=2, matchThreshold=100.)),
                    (('sumo_4', '', -1, 50., .03), dict(angle=90., keepRoute=3, matchThreshold=100.))]


def test_the_other_ways_of_handling_a_crossing():
    watch, _, _, own_road = _crossing('stop')
    assert own_road(50., 0.) == 'own_0' and own_road(50.5, 0.) == 'own_0'    # placed safely, and the run ends
    assert watch.crossing_stop is watch.exposures[0] and len(watch.exposures) == 2
    watch, _, _, own_road = _crossing('leave')
    assert own_road(50., 0.) is None and watch.crossing_stop is None         # SUMO's mapping, listed
    assert watch.exposures[0]['placed'] == 'as SUMO maps it'


PLACEMENTS = r"""
import json, math, sys
import libsumo as S
S.start(['sumo', '-n', sys.argv[1], '--step-length', '.1', '--no-step-log', 'true', '--no-warnings', 'true',
         '--time-to-teleport', '-1'])
S.route.add('r', ['w885114638', 'w386112880', 'w1021935648', 'w148356685'])
found = {}
for how in ('route', 'own_lane'):
    car = 'car_' + how
    S.vehicle.add(car, 'r', departPos='12', departSpeed='0', departLane='0')
    S.vehicle.setSpeedMode(car, 0)
    S.vehicle.setLaneChangeMode(car, 0)
    S.simulationStep()
    rows, last = [], S.vehicle.getDistance(car)
    for k in range(12):                                  # along the centre of its own lane, 2.5 m a step
        x, y = S.simulation.convert2D('w885114638', 14. + 2.5 * k, 0)
        S.vehicle.setSpeed(car, 25.)
        if how == 'route':
            S.vehicle.moveToXY(car, '', -1, x, y, angle=S.vehicle.getAngle(car), keepRoute=3, matchThreshold=100.)
        else:
            S.vehicle.moveToXY(car, 'w885114638', 0, x, y, angle=S.vehicle.getAngle(car), keepRoute=int(sys.argv[2]),
                               matchThreshold=100.)
        S.simulationStep()
        px, py = S.vehicle.getPosition(car)
        odometer = S.vehicle.getDistance(car)
        rows.append(dict(lane=S.vehicle.getLaneID(car), off=math.hypot(px - x, py - y), moved=odometer - last,
                         index=S.vehicle.getRouteIndex(car)))
        last = odometer
    found[how] = rows
    S.vehicle.remove(car)
    S.simulationStep()
S.close()
print(json.dumps(found))
"""


def test_sumo_puts_a_car_on_a_later_way_of_its_route_unless_its_own_lane_is_named():
    """SUMO alone, in a process of its own: the measurement the own-lane placement rests on. A car driven along the
    centre of its own lane w885114638_0, under w148356685 of its own route: placed with the route bit (as every
    shadow is) SUMO puts it on the later way; placed by its own lane's name with OWN_LANE_KEEP_ROUTE it stays."""
    pytest.importorskip('libsumo')
    from traffic import loop_physics_road as RD
    network = L.ROOT / RD.NETWORK
    if not network.is_file():
        pytest.skip('the loop network is not built here')
    done = subprocess.run([sys.executable, '-c', PLACEMENTS, str(network), str(L.OWN_LANE_KEEP_ROUTE)],
                          capture_output=True, text=True, timeout=300)
    assert done.returncode == 0, done.stderr[-2000:]
    found = json.loads(done.stdout.strip().splitlines()[-1])
    by_route, by_name = found['route'], found['own_lane']
    assert any(row['lane'].startswith('w148356685') for row in by_route)     # on the way 7 m above
    assert max(abs(row['moved']) for row in by_route) > 100.                 # and the odometer steps with it
    assert all(row['lane'] == 'w885114638_0' and row['index'] == 0 for row in by_name)
    assert max(row['off'] for row in by_name) < 1e-3 and all(0. <= row['moved'] < 5. for row in by_name)


class _Never:
    """A server process that was started and never connected."""
    pid, waited = 4, []

    def __init__(self):
        self.alive = True

    def poll(self):
        return None if self.alive else 1

    def wait(self, timeout=None):
        self.waited.append(timeout)
        self.alive = False
        return 1

    def kill(self):
        self.alive = False


def test_a_server_that_never_connected_is_ended_at_once(tmp_path, monkeypatch):
    from traffic import loop_physics_road as RD
    network = L.ROOT / RD.NETWORK
    if not network.is_file():
        pytest.skip('the loop network is not built here')
    fleet = _classes()['fleet'](tmp_path / 'physics', network=network, manifest=tmp_path / 'm.json',
                                road_model=tmp_path / 'road.usda', slots=2, controller='c3', startup_timeout_s=5.)
    assert fleet.startup_timeout_s == 5. and fleet.never_connected is False
    killed = []
    monkeypatch.setattr(L.subprocess, 'run', lambda command, **more: killed.append(command))
    fleet.process, fleet.sock = _Never(), None
    fleet.close()
    assert fleet.never_connected is True
    if L.os.name == 'nt':                                # the whole tree: python.bat runs Kit under cmd
        assert killed[0][:3] == ['taskkill', '/F', '/T'] and killed[0][-1] == '4'
    assert _Never.waited[0] == 60.                       # not the 600 s a connected server gets to write its report


def test_the_fleet_starts_the_loop_server_on_the_chosen_road(tmp_path):
    from traffic import loop_physics_road as RD
    import traffic.live_physics as LP
    network = L.ROOT / RD.NETWORK
    if not network.is_file():
        pytest.skip('the loop network is not built here')
    box = dict(classes=_classes())
    model, manifest = tmp_path / 'road.usda', tmp_path / 'manifest.json'
    fleet = box['classes']['fleet'](tmp_path / 'physics', network=network, manifest=manifest, road_model=model,
                                    slots=2, controller='c3')
    command = fleet.server_command
    assert fleet.process is None                                          # made, not started
    assert str(L.ROOT / L.LOOP_SERVER) in command and str(LP.ROOT / LP.SERVER) not in command
    assert command[command.index('--road-model') + 1] == str(model)
    assert command[command.index('--surface-manifest') + 1] == str(manifest)
    assert command[command.index('--slots') + 1] == '2'
    assert [c.__name__ for c in box['classes']['env'].__mro__[:5]] == [
        'LoopPhysicsEnv', '_LazyFleetEnv', 'LivePhysicsEnv', 'HighwayFlowRLV14PhysicalEnv', 'SandboxEnv']

"""Merge drive (traffic/merge_drive.py, experiments/merge_drive.py, experiments/merge_drive_fit.py).

Staged merges at the Adams on-ramp that a person drives with two pedals. These tests cover what runs without SUMO:
the scenes and where their cars are placed, the pedals, a drive's summary from its record, and the fit of a few
numbers from a session's drives. The last test drives one scene with the driver alone; it needs the LA corridors
(under outputs/, not in Git) and libsumo, and is skipped without them.
"""
import json
import math
from pathlib import Path

import pytest

from traffic import merge_drive as M
from traffic.highway_v05_demand import LENGTH, MAIN_ROUTE, MIN_GAP, PROFILES, RAMP_ROUTE
from traffic.live_profiles import LIVE_PROFILES

ROOT = Path(__file__).resolve().parents[1]


class _Graph:
    """The Adams corridor's shape, small: a ramp and a three-lane road joining through junction lanes."""

    def __init__(self):
        self.lanes, self.successors = {}, {}

        def lane(lid, edge, index, length, internal=False):
            self.lanes[lid] = dict(edge=edge, index=index, length=length, internal=internal)
            self.successors.setdefault(lid, set())
        lane('mlk_on_0', RAMP_ROUTE[0], 0, 192.8)
        lane(':n1_0_0', ':n1_0', 0, 43.3, True)
        for i in range(3):
            lane(f'sb1_{i}', MAIN_ROUTE[0], i, 412.2)
            lane(f':n1_1_{i}', ':n1_1', i, 43.3, True)
            lane(f'sb2_{i}', MAIN_ROUTE[1], i, 400.)
            self.successors[f'sb1_{i}'] = {f':n1_1_{i}'}
            self.successors[f':n1_1_{i}'] = {f'sb2_{i}'}
        self.successors['mlk_on_0'] = {':n1_0_0'}
        self.successors[':n1_0_0'] = {'sb2_0'}


def _geometry():
    graph = _Graph()
    limits = {lid: 20.1 if lid == 'mlk_on_0' else 26.82 for lid in graph.lanes}
    return M.geometry(graph, limits)


# scenes ---------------------------------------------------------------------------------------------------------
def test_a_scene_is_checked_and_named():
    s = M.scene('ramp', 'medium', 1.4, .25, 'live', 2)
    assert M.scene_id(s) == 'ramp-live-medium-gap14-off25-s2'
    for bad in (dict(role='left'), dict(speed='crawl'), dict(gap_s=.2), dict(offset=1.), dict(background='x'),
                dict(seed=-1), dict(gap_s=True)):
        with pytest.raises(ValueError):
            M.scene(**bad)


def test_the_scene_lists_cover_the_grid_and_never_repeat_a_scene_back_to_back():
    starter = M.scenes('starter')
    assert len(starter) == 2 * len(M.GAPS['live']) * 2 * 2 == 32
    keys = [(s['speed'], s['gap_s'], s['offset']) for s in starter]
    assert all(a != b for a, b in zip(keys, keys[1:]))
    assert all(keys.count(k) == 2 for k in keys)                       # each scene twice: the repeat a fit compares
    assert M.scenes('starter') == starter                              # a fixed order
    grid = M.scenes('grid', background='benchmark')
    assert len(grid) == len(M.SPEEDS) * len(M.GAPS['benchmark']) * len(M.OFFSETS) == 36
    assert len({M.scene_id(s) for s in grid}) == 36
    assert {s['gap_s'] for s in M.scenes('starter', gaps=(1.2, 1.6))} == {1.2, 1.6}
    with pytest.raises(ValueError):
        M.scenes('everything')


def test_a_lane_never_starts_closer_than_its_sumo_drivers_follow():
    for background, profiles in (('live', LIVE_PROFILES), ('benchmark', PROFILES)):
        for gap in M.GAPS[background]:
            assert min(p['tau'] for p in profiles.values()) <= gap
            for k in range(6):
                assert profiles[M.profile_for(gap, profiles, k)]['tau'] <= gap
    assert M.profile_for(.6, LIVE_PROFILES) == 'native_attentive'      # none fits: the closest follower


def test_a_fast_lane_starts_no_faster_than_its_slowest_sumo_driver_may():
    geo = _geometry()
    for background, profiles in (('live', LIVE_PROFILES), ('benchmark', PROFILES)):
        top = geo['main_limit_m_s'] * min(p['speedFactor'] for p in profiles.values())
        for speed, share in M.SPEEDS.items():
            s = M.scene('ramp', speed, 2., 0., background=background)
            assert M.stream_speed(geo, s) == pytest.approx(min(share * geo['main_limit_m_s'], top - .05))
            assert M.stream_speed(geo, s) < top


def test_a_scene_is_driven_by_the_live_scenes_driver_for_its_merge_node():
    assert M.live_driver('live') == M.ZIPPER_DRIVER == 'rule:hivemind-v18-ramp'
    assert M.live_driver('benchmark') == M.DRIVER == 'rule:hivemind-v09-ramp'
    assert {b['node'] for b in M.BACKGROUNDS.values()} == {'zipper', 'priority'}


# geometry and layout --------------------------------------------------------------------------------------------
def test_geometry_measures_both_arms_from_the_merge_point():
    geo = _geometry()
    assert geo['ramp_lane'] == 'mlk_on_0' and geo['main_lanes'] == ['sb1_0', 'sb1_1', 'sb1_2']
    assert geo['ramp_junction'] == ':n1_0_0' and geo['main_junction'] == ':n1_1_0'
    offsets = geo['s_offset']
    assert offsets['mlk_on_0'] == -192.8 and offsets['sb1_0'] == -412.2
    assert offsets[':n1_0_0'] == offsets[':n1_1_0'] == 0.
    assert offsets['sb2_0'] == 43.3
    assert 'sb1_1' not in offsets                                      # the path is the right lane's


@pytest.mark.parametrize('speed', sorted(M.SPEEDS))
@pytest.mark.parametrize('offset', M.OFFSETS)
def test_the_cars_reach_the_merge_point_at_the_scenes_offset(speed, offset):
    geo = _geometry()
    s = M.scene('ramp', speed, 1.4, offset)
    rows = {r['vehicle_id']: r for r in M.layout(geo, s)}
    stream = M.stream_speed(geo, s)
    start, distance, _ = M.nominal(geo, stream)
    ramp = rows[M.DRIVEN]
    assert ramp['lane_id'] == 'mlk_on_0' and ramp['controlled'] and ramp['route'] == 'ramp'
    assert ramp['position'] == pytest.approx(geo['ramp_length_m'] - distance) and ramp['speed'] == pytest.approx(start)
    pitch = LENGTH + MIN_GAP + s['gap_s'] * stream
    lane = sorted((r for r in rows.values() if 'stream' in r), key=lambda r: r['stream'])
    assert [r['stream'] for r in lane] == list(range(lane[0]['stream'], lane[-1]['stream'] + 1))
    for r in lane:
        arrival = (geo['main_length_m'] - r['position']) / stream
        assert arrival == pytest.approx(M.LEAD_S + (r['stream'] + offset) * pitch / stream)
        assert r['lane_id'] == 'sb1_0' and not r['controlled'] and r['max_speed'] == pytest.approx(stream)
        assert LENGTH + MIN_GAP <= r['position'] <= geo['main_length_m'] - 5.
    for ahead, behind in zip(lane, lane[1:]):
        assert ahead['position'] - behind['position'] - LENGTH == pytest.approx(MIN_GAP + s['gap_s'] * stream)
    assert lane[0]['stream'] < 0 < lane[-1]['stream']                  # cars ahead of and behind the meeting car
    assert len(rows) == len(M.layout(geo, s))                          # ids are unique
    others = [r for r in rows.values() if r['lane_id'] in ('sb1_1', 'sb1_2')]
    assert others and all(not r['controlled'] for r in others)


def test_the_right_lane_role_puts_the_driven_car_at_the_meeting_place():
    geo = _geometry()
    rows = {r['vehicle_id']: r for r in M.layout(geo, M.scene('main', 'medium', 2., .25))}
    assert rows[M.DRIVEN]['lane_id'] == 'sb1_0' and rows[M.DRIVEN]['stream'] == 0 and rows[M.DRIVEN]['controlled']
    assert rows[M.PARTNER]['lane_id'] == 'mlk_on_0' and rows[M.PARTNER]['controlled']
    assert 'stream_0' not in rows and 'stream_1' in rows and 'stream_m1' in rows
    assert sum(r['controlled'] for r in rows.values()) == 2


def test_the_seed_moves_only_the_other_lanes():
    geo = _geometry()
    a, b = (M.layout(geo, M.scene('ramp', 'medium', 2., .5, seed=seed)) for seed in (1, 2))
    right = lambda rows: [(r['vehicle_id'], r['position']) for r in rows if r['lane_id'] in ('sb1_0', 'mlk_on_0')]
    assert right(a) == right(b)
    assert [r['position'] for r in a if r['lane_id'] == 'sb1_1'] != [r['position'] for r in b if r['lane_id'] == 'sb1_1']


# pedals ---------------------------------------------------------------------------------------------------------
def test_the_pedals_ask_for_the_environments_range():
    assert M.pedal_target({}) == 0. and M.pedal_target(None) == 0.
    assert M.pedal_target(dict(up=True)) == 2.
    assert M.pedal_target(dict(down=True)) == -2.5
    assert M.pedal_target(dict(up=True, down=True)) == -2.5            # the brake wins
    assert M.pedal_target(dict(up=True, hard=True)) == -4.5
    assert M.pedal_target(dict(analog=.5)) == pytest.approx(1.) and M.pedal_target(dict(analog=-1.)) == -4.5
    assert M.pedal_target(dict(analog=.01, up=True)) == 2.             # a resting controller does not mask the keys
    assert not M.pressed({}) and not M.pressed(dict(analog=.01))
    assert M.pressed(dict(down=True)) and M.pressed(dict(analog=-.4))


def test_a_pedal_moves_the_request_at_the_comfort_rate_and_a_hard_brake_at_once():
    assert M.pedal_request(2., 0.) == pytest.approx(.4)
    assert M.pedal_request(2., 1.9) == pytest.approx(2.)
    assert M.pedal_request(-2.5, 0.) == pytest.approx(-.4)
    assert M.pedal_request(-4.5, 1.5) == -4.5
    assert M.pedal_request(2., 1., room=.3) == pytest.approx(.6)       # the limit is near: ease off, at the rate
    assert M.pedal_request(2., .2, room=0.) == pytest.approx(0.)
    assert M.pedal_request(0., .1, room=-3.) == pytest.approx(-.3)     # over the limit: back under it, at the rate


def test_a_held_pedal_reaches_the_limit_without_a_jolt():
    limit, speed, accel, jerks = 20.1, 15., 0., []
    for _ in range(200):
        request = M.pedal_request(2., accel, M.speed_room(speed, limit))
        jerks.append(abs(request - accel) / M.STEP_S)
        accel = request
        speed += accel * M.STEP_S
    assert speed == pytest.approx(limit, abs=.05)
    assert max(jerks) <= M.PEDAL['jerk_m_s3'] + 1e-6
    assert M.speed_room(21., 20.) == pytest.approx(-10.)


def test_the_request_maps_onto_the_environments_action():
    sumo = pytest.importorskip('environments.sumo_mappo_env')
    for value in (-4.5, -2.5, 0., .4, 2.):
        assert sumo.action_to_acceleration(M.to_action(value)) == pytest.approx(value)
    assert M.to_action(5.) == 1. and M.to_action(-9.) == -1.


# a drive's summary ----------------------------------------------------------------------------------------------
def _record(merge_speed=18., brake_after=False, guard=True):
    """A made-up ramp drive: the driven car comes down the ramp at `merge_speed` and goes in between two right-lane
    cars running at 20 m/s, 40 m apart, front bumpers; optionally it then brakes hard to 4 m/s."""
    geo = _geometry()
    offsets = geo['s_offset']

    def place(s):
        for lane in ('sb2_0', ':n1_1_0', 'sb1_0'):
            if s >= offsets[lane]:
                return lane, s - offsets[lane]
        raise AssertionError(s)

    def ramp_place(s):
        if s < 0:
            return 'mlk_on_0', s + 192.8
        return (':n1_0_0', s) if s < 43.3 else ('sb2_0', s - 43.3)
    steps, me, speed, accel = [], -150., merge_speed, 0.
    for k in range(200):
        t = round(.1 * (k + 1), 2)
        accel = -4.5 if brake_after and me > 20. and speed > 4. else 0.
        speed += accel * .1
        me += speed * .1
        cars = []
        for name, lead in (('stream_m1', 0.), ('stream_0', -40.), ('stream_1', -80.)):
            s = -150. + lead + 20. * t
            lane, position = place(s)
            cars.append([name, lane, position, 20., 0., 0., 0., 0.])
        lane, position = ramp_place(me)
        cars.append([M.DRIVEN, lane, position, speed, accel, 0., 0., 0.])
        held = k in (5, 6)
        steps.append(dict(t=t, source='human', keys=dict(up=True), target=2., request=accel, policy_request=0.,
                          policy_lane=0, requested=accel + (.5 if held else 0.), applied=accel, realized=accel,
                          ceiling=2., guard_ceiling=None if guard else 1.,
                          bounds=dict(speed_ceiling=5., following=-1. if held else None, lane_end=None),
                          override=held, causes=['following'] if held else [], observation=[], cars=cars))
    return dict(schema=M.SCHEMA, scene=M.scene('ramp', 'medium', 2., .5), geometry=geo, stream_m_s=20., guard=guard,
                cars=[dict(vehicle_id='stream_m1', stream=-1), dict(vehicle_id='stream_0', stream=0),
                      dict(vehicle_id='stream_1', stream=1), dict(vehicle_id=M.DRIVEN)],
                steps=steps, end='merged', collisions=0,
                environment_checks={M.DRIVEN: dict(stable_merge=True, failure_reasons=[],
                                                   quality=dict(qualified=False, speed_match_fraction=.5))})


def test_a_summary_says_how_the_car_merged():
    out = M.summarize(_record())
    assert out['merged'] and not out['collision'] and out['human_steps'] == 200
    # 150 m to the merge point at 18 m/s: 8.4 s, 0.6 s sooner than the nominal 9 s
    assert out['time_to_merge_point_s'] == pytest.approx(8.4, abs=.11)
    assert out['time_lost_s'] == pytest.approx(out['time_to_merge_point_s'] - M.LEAD_S)
    assert out['lowest_speed_m_s'] == 18. and out['lowest_speed_share'] == .9
    assert out['speed_at_merge_point_share'] == .9
    assert out['hard_brake_steps'] == 0 and out['stopped_s'] == 0.
    assert out['car_ahead'] == 'stream_m1' and out['car_behind'] == 'stream_0' and out['place_taken'] == 0
    # the two cars are 40 m apart, front to front: the gaps on either side of a 4.8 m car add up to 30.4 m
    assert out['gap_ahead_m'] + out['gap_behind_m'] == pytest.approx(40. - 2 * LENGTH, abs=.05)
    assert out['gap_behind_s'] == pytest.approx(out['gap_behind_m'] / 20., abs=.01)
    assert out['guard_held_steps'] == 2 and out['guard_held_by'] == {'following': 2}
    assert out['guard_would_hold_steps'] == 0
    assert out['environment'] == dict(stable_merge=True, failure_reasons=[], quality_merge=False,
                                      speed_match_fraction=.5)


def test_a_summary_counts_hard_braking_and_what_the_guard_would_have_done():
    out = M.summarize(_record(brake_after=True, guard=False))
    assert out['hard_brake_steps'] > 20 and out['strongest_brake_m_s2'] == -4.5
    assert out['lowest_speed_m_s'] < 4.5 and out['lowest_speed_share'] < .25
    assert out['peak_jerk_m_s3'] == pytest.approx(45.)
    assert out['guard_held_by'] == {'speed_ceiling': 2}                # guard off: the following bound is not in force
    assert out['guard_would_hold_steps'] == 0                           # the made-up guard ceiling is above the requests
    empty = M.summarize(dict(_record(), steps=[]))
    assert empty['steps'] == 0 and 'merged' not in empty


# the session's lists and the fit ---------------------------------------------------------------------------------
def _drive(gap, took, who='person', seed=1, lowest=.9, lost=.2, offset=.5, **more):
    summary = dict(merged=took is not None, collision=False, human_steps=100 if who == 'person' else 0,
                   car_behind='stream_0' if took else None, gap_behind_s=1.1 if took else None,
                   gap_ahead_s=.9 if took else None, lowest_speed_share=lowest, time_lost_s=lost,
                   time_to_merge_point_s=9. + lost, hard_brake_steps=0, stopped_s=0., guard_held_steps=0,
                   strongest_brake_m_s2=-1., strongest_acceleration_m_s2=2., closest_following_s=1.,
                   speed_at_merge_point_share=.95, car_behind_strongest_brake_m_s2=-.5, place_taken=0 if took else None,
                   other_cars_hard_brake_steps=0, environment=dict(stable_merge=False, quality_merge=None))
    summary.update(more)
    return dict(scene=M.scene('ramp', 'medium', gap, offset, seed=seed), scene_id='x', guard=True,
                mode='drive' if who == 'person' else 'policy', driver='rule:test', end='merged', summary=summary,
                who=who if who == 'person' else 'rule:test')


def test_the_next_scene_is_the_first_not_yet_driven_in_this_mode():
    from experiments import merge_drive as E
    scenes = M.scenes('starter')
    done = [dict(scene_id=M.scene_id(scenes[0]), mode='drive', guard=True, end='merged'),
            dict(scene_id=M.scene_id(scenes[1]), mode='drive', guard=True, end='aborted'),
            dict(scene_id=M.scene_id(scenes[1]), mode='policy', guard=True, end='merged')]
    assert E.next_scene(scenes, done, 'drive', True) == (1, scenes[1])
    assert E.next_scene(scenes, done, 'policy', True) == (0, scenes[0])
    assert E.next_scene(scenes, done, 'drive', False) == (0, scenes[0])
    everything = [dict(scene_id=M.scene_id(s), mode='drive', guard=True, end='merged') for s in scenes]
    assert E.next_scene(scenes, everything, 'drive', True) == (None, None)


def test_the_critical_gap_is_found_from_taken_and_refused_gaps():
    from experiments import merge_drive_fit as F
    clean = [_drive(1., False), _drive(1.4, False), _drive(2., True), _drive(3., True)]
    assert F.critical_gap(clean)['critical_gap_s'] == pytest.approx(1.7)
    every = F.critical_gap([_drive(1., True), _drive(2., True)])
    assert every['critical_gap_s'] is None and every['smallest_taken_s'] == 1. and 'above the critical gap' in every['note']
    mixed = ([_drive(1., False)] * 3 + [_drive(1., True)] + [_drive(1.4, False), _drive(1.4, True)] * 2
             + [_drive(2., True)] * 3 + [_drive(2., False)] + [_drive(3., True)] * 4)
    fitted = F.critical_gap(mixed)
    assert fitted['note'] == 'logistic fit' and 1.1 < fitted['critical_gap_s'] < 1.9
    crash = _drive(1., True, collision=True)
    assert F.took_a_gap(crash) is None and F.took_a_gap(_drive(1., None)) is False


def test_the_fit_gives_numbers_with_intervals_repeats_and_a_side_by_side():
    from experiments import merge_drive_fit as F
    value, low, high, n = F.interval([1., 2., 3., 4., 5., 6., 7.])
    assert value == 4. and low <= 4. <= high and n == 7
    assert F.interval([1., 2.]) == (1.5, None, None, 2) and F.interval([None]) == (None, None, None, 0)
    drives = []
    for gap in (1., 1.4, 2., 3.):
        for seed, lost in ((1, .2), (2, .4)):
            drives.append(_drive(gap, gap > 1.2, seed=seed, lost=lost, lowest=.9))
            drives.append(_drive(gap, True, who='driver', seed=seed, lost=1.2, lowest=.5, hard_brake_steps=10))
    result = F.fit(drives)
    assert result['who'] == ['person', 'rule:test']
    assert sorted(result['numbers']) == ['person | ramp', 'rule:test | ramp']
    person = result['numbers']['person | ramp']
    assert person['drives'] == 8 and person['merged'] == 8 and person['gap']['critical_gap_s'] == pytest.approx(1.2)
    assert person['lowest_speed_share'][0] == .9 and person['lowest_speed_share'][3] == 8
    again = result['repeatability']['person']
    assert again['scenes_repeated'] == 4 and again['pairs'] == 4
    assert again['time_to_merge_point_s_apart'][0] == pytest.approx(.2)
    side = result['paired']['rule:test']
    assert side['scenes'] == 4
    assert side['first_minus_second']['time_lost_s'][0] == pytest.approx(.3 - 1.2)
    assert side['first_minus_second']['lowest_speed_share'][0] == pytest.approx(.4)
    assert side['slowed'] == dict(first=0, second=4, of=4)
    slow = result['slowdowns']['rule:test']
    assert slow == dict(drives=8, slowed=8, slowed_with_guard_holding=0, slowed_own_request=8,
                        others_hard_brake_steps=0)
    main = [dict(_drive(2., True, ramp_car_went='ahead'), scene=M.scene('main', 'medium', 2., .5))]
    as_main = F.numbers(main, 'person', 'main')
    assert as_main['drives'] == 1 and as_main['ramp_car_went'] == dict(ahead=1, behind=0, of=1) and 'gap' not in as_main
    assert 'as the right-lane car' in F.report(F.fit(main))
    text = F.report(result)
    assert 'critical gap 1.2 s' in text and 'person minus rule:test, on 4 shared scenes' in text
    json.dumps(result)


# one scene in SUMO ------------------------------------------------------------------------------------------------
def test_the_driver_alone_drives_a_staged_scene_to_a_saved_record(tmp_path_factory):
    pytest.importorskip('libsumo')
    pytest.importorskip('traffic.live_loop')
    from traffic import la_live
    if not (ROOT / la_live.BENCHMARK_CORRIDORS / la_live.CORRIDOR / 'corridor-manifest.json').is_file():
        pytest.skip('the LA corridors are not in this checkout')
    import shutil
    if shutil.which('netconvert') is None and not (ROOT / la_live.ZIPPER_CORRIDORS / la_live.CORRIDOR).is_dir():
        pytest.skip('the zipper copy of the corridor needs netconvert')
    out = ROOT / 'outputs' / 'tests' / 'merge-drive'
    shutil.rmtree(out, ignore_errors=True)
    session = M.DriveSession(out)
    try:
        s = M.scene('ramp', 'medium', 3., 0.)
        first = session.start(s, mode='policy')
        assert first['scene_id'] == 'ramp-live-medium-gap30-off00-s1' and first['lanes']
        assert session.driver_choice is None and session.driver_name == M.ZIPPER_DRIVER
        assert all(entry.get('zipper') for entry in session.env.graph.yield_entries.values())
        assert session.env.graph.yield_entries
        cars = {car[0]: car for car in first['frame']['cars']}
        assert M.DRIVEN in cars and cars[M.DRIVEN][5] == 1 and len(cars) == len(session.env.population_manifest)
        assert session.env.free_cars == frozenset()
        for _ in range(int(M.LIMIT_S / M.STEP_S) + 5):
            frame = session.step()
            if frame['done']:
                break
        done = frame['done']
        assert done['end'] == 'merged' and done['summary']['merged'] and not done['summary']['collision']
        assert done['summary']['human_steps'] == 0
        record = M.read(out / done['file'])
        assert record['summary'] == done['summary'] and len(record['steps']) == done['summary']['steps']
        assert len(record['steps'][0]['observation']) > 100 and record['steps'][0]['source'] == 'policy'
        assert math.isfinite(record['steps'][0]['policy_request'])
        # the same scene with a pedal held from the first step and the guard off: the person's request is what the
        # environment is asked, and what the guard would have allowed is recorded
        session.start(s, mode='drive', guard=False)
        assert session.env.free_cars == frozenset({M.DRIVEN})
        for _ in range(20):
            session.step(dict(up=True))
        steps = session.record['steps']
        assert all(step['source'] == 'human' for step in steps)
        assert steps[-1]['requested'] == pytest.approx(steps[-1]['request'], abs=1e-3)
        assert all(step['guard_ceiling'] is not None for step in steps)
    finally:
        session.close()
        shutil.rmtree(out, ignore_errors=True)


def test_speed_floor_limits_braking_and_lifts_a_slow_car():
    """The what-if floor: braking only as far as the floor, a car under it is asked to speed up, and a request
    above the floor's own is left alone."""
    floor = 12.
    assert M.floor_request(-4.5, 20., floor) == -4.5                  # far above the floor: the driver's brake stands
    assert M.floor_request(-4.5, 12.5, floor) == pytest.approx(-1.)   # close above it: only what reaches the floor
    assert M.floor_request(-4.5, 12., floor) == 0.                    # on it: no braking
    assert M.floor_request(-4.5, 8., floor) == M.PEDAL['accelerate_m_s2']   # under it: speed up, at the pedal's rate
    assert M.floor_request(1.5, 12., floor) == 1.5                    # never lowers a request
    record = dict(_record(), floor_m_s=floor)
    for step in record['steps'][:3]:
        step.update(floor_request=0., policy_request=-2.)
    assert M.summarize(record)['floor_steps'] == 3


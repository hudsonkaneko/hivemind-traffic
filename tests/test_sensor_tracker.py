"""The tracker with memory (traffic/sensor_tracker.py): association by position, speed, memory and its limits."""
import numpy as np
import pytest

from traffic import sensor_model as S
from traffic import sensor_tracker as T

DT = .1


def drive(tracker, steps, cars, ego_speed=20., seen=lambda step, car: True, start=0):
    """One sensing car (id 7) at the origin's lane moving along +x; `cars` are (x0, y0, vx) of the cars around it.
    Returns the tracker's output after each step."""
    out = []
    for step in range(start, start + steps):
        t = step * DT
        keep = [i for i in range(len(cars)) if seen(step, i)]
        out.append(tracker.update(t, ids=[7], vx=[ego_speed], vy=[0.], det_ego=np.zeros(len(keep), int),
                                  det_x=[cars[i][0] + cars[i][2] * t for i in keep],
                                  det_y=[cars[i][1] for i in keep], det_tag=keep))
    return out


def test_a_car_seen_every_step_is_reported_on_its_second_detection_and_its_speed_is_learned():
    out = drive(T.FleetTracker(), 30, [(30., 0., 25.)])
    assert not out[0]['confirmed'].any() and out[1]['confirmed'].all()
    last = out[-1]
    assert len(last['id']) == 1 and last['coasted_s'][0] == 0.
    assert last['x'][0] == pytest.approx(30. + 25. * 2.9, abs=.05)
    assert last['vx'][0] == pytest.approx(25., abs=.1) and abs(last['vy'][0]) < .01
    assert len({int(o['id'][0]) for o in out}) == 1


def test_a_car_that_stops_being_detected_is_carried_on_its_speed_and_then_dropped():
    tracker = T.FleetTracker(dict(memory_s=1.))
    out = drive(tracker, 45, [(30., 0., 25.)], seen=lambda step, car: step < 30)
    held = [len(o['id']) for o in out]
    assert held[:40] == [1] * 40 and held[40:] == [0] * 5      # 1.0 s of memory after the last detection at 2.9 s
    coasting = out[39]
    assert coasting['coasted_s'][0] == pytest.approx(1., abs=1e-6)
    assert coasting['x'][0] == pytest.approx(30. + 25. * 3.9, abs=.3)   # still where the car is


def test_with_no_memory_a_missed_scan_drops_the_track():
    out = drive(T.FleetTracker(dict(memory_s=0.)), 12, [(30., 0., 25.)], seen=lambda step, car: step != 6)
    assert [len(o['id']) for o in out] == [1] * 6 + [0] + [1] * 5
    assert out[7]['id'][0] != out[5]['id'][0] and not out[7]['confirmed'][0]


def test_a_car_seen_again_within_the_memory_keeps_its_track():
    out = drive(T.FleetTracker(dict(memory_s=2.)), 40, [(30., 0., 25.)], seen=lambda step, car: not 15 <= step < 30)
    assert len({int(o['id'][0]) for o in out}) == 1 and all(len(o['id']) == 1 for o in out)
    assert out[29]['coasted_s'][0] == pytest.approx(1.5, abs=1e-6) and out[30]['coasted_s'][0] == 0.


def test_cars_side_by_side_keep_their_own_tracks_through_missed_scans():
    cars = [(30., 0., 25.), (31., 3.5, 26.), (29., -3.5, 24.)]
    rng = np.random.default_rng(3)
    miss = rng.random((60, 3)) < .3
    out = drive(T.FleetTracker(dict(memory_s=2.)), 60, cars, seen=lambda step, car: step < 3 or not miss[step, car])
    last = out[-1]
    assert len(last['id']) == 3
    by_tag = {int(tag): int(i) for tag, i in zip(out[5]['tag'], out[5]['id'])}
    assert {int(tag): int(i) for tag, i in zip(last['tag'], last['id'])} == by_tag   # no track changed cars
    for tag, x, y in zip(last['tag'], last['x'], last['y']):
        assert x == pytest.approx(cars[tag][0] + cars[tag][2] * 5.9, abs=.5) and y == pytest.approx(cars[tag][1], abs=.2)


def test_each_sensing_car_has_its_own_tracks_and_a_car_that_leaves_takes_its_tracks_with_it():
    tracker = T.FleetTracker()
    for step in range(5):
        # the same point is detected by both sensing cars; their order in `ids` changes from step to step
        ids = [11, 4] if step % 2 else [4, 11]
        tracks = tracker.update(step * DT, ids=ids, vx=[20., 20.], vy=[0., 0.], det_ego=[0, 1],
                                det_x=[50. + 2. * step] * 2, det_y=[0., 0.])
    assert sorted(tracks['ego']) == [4, 11] and len(set(tracks['id'])) == 2 and tracks['hits'].tolist() == [5, 5]
    assert [ids[i] for i in tracks['ego_index']] == tracks['ego'].tolist()
    tracks = tracker.update(.5, ids=[11], vx=[20.], vy=[0.], det_ego=[], det_x=[], det_y=[])
    assert tracks['ego'].tolist() == [11] and tracks['coasted_s'][0] == pytest.approx(.1)


def test_a_detection_far_from_every_track_starts_a_new_one_instead_of_pulling_a_track_over():
    tracker = T.FleetTracker()
    drive(tracker, 10, [(30., 0., 20.)], ego_speed=20.)
    tracks = tracker.update(1., ids=[7], vx=[20.], vy=[0.], det_ego=[0], det_x=[30. + 20. + 9.], det_y=[0.])
    assert len(tracks['id']) == 2 and sorted(tracks['hits']) == [1, 10]
    assert sorted(tracks['coasted_s']) == pytest.approx([0., .1])


def test_an_oncoming_car_is_tracked_once_its_speed_is_learned():
    # closing at 55 m/s: 5.5 m a step against a first guess of the sensing car's own speed
    out = drive(T.FleetTracker(), 12, [(200., 6., -30.)], ego_speed=25.)
    assert len({int(i) for o in out for i in o['id']}) == 1
    assert out[-1]['vx'][0] == pytest.approx(-30., abs=1.5)


def test_the_models_detection_draw_can_be_held_for_several_steps_without_changing_how_often_a_car_is_detected():
    ego, target = np.repeat(np.arange(200), 50), np.tile(np.arange(1000, 1050), 200)
    free, held = S.Detection(), S.Detection(hold_steps=4)
    draws = {name: np.array([m.uniform(5, step, ego, target) for step in range(40)]) for name, m in
             (('free', free), ('held', held))}
    for d in draws.values():
        assert abs((d < .3).mean() - .3) < .01                      # the share detected at p = 0.3 is the same
    same = {name: float((d[1:] == d[:-1]).mean()) for name, d in draws.items()}
    assert same['free'] == 0. and same['held'] == pytest.approx(.75, abs=.01)
    assert np.array_equal(held.uniform(5, 17, ego[:9], target[:9]), draws['held'][17][:9])   # no hidden state


def test_time_must_increase_and_ids_must_be_unique():
    tracker = T.FleetTracker()
    tracker.update(0., ids=[1], vx=[0.], vy=[0.], det_ego=[], det_x=[], det_y=[])
    with pytest.raises(ValueError):
        tracker.update(0., ids=[1], vx=[0.], vy=[0.], det_ego=[], det_x=[], det_y=[])
    with pytest.raises(ValueError):
        tracker.update(1., ids=[1, 1], vx=[0., 0.], vy=[0., 0.], det_ego=[], det_x=[], det_y=[])


def test_a_car_hidden_by_a_truck_in_the_sensor_model_is_still_known_to_the_tracker():
    # sensing car 0 follows car 1 at 40 m; a truck (4 m high) sits between them from 1.0 s to 2.0 s
    L, W = 4.5, 1.8
    model = S.Detection(midpoint_returns=3., slope=20., fitted=False, source='test')
    tracker = T.FleetTracker(dict(memory_s=1.5))
    seen_car, known_car = [], []
    for step in range(35):
        t = step * DT
        truck_there = 10 <= step < 20
        x = np.array([20. * t, 40. + 20. * t, (20. if truck_there else -500.) + 20. * t])
        y, z, yaw = np.zeros(3), np.zeros(3), np.zeros(3)
        sweep = S.scan(x, y, z, yaw, np.full(3, L), np.full(3, W), egos=[0], height=[1.5, 1.5, 4.])
        det = S.detect(sweep, model, seed=1, step=step)
        px, py = T.points(det, x, y)
        tracks = tracker.update(t, ids=[0], vx=[20.], vy=[0.], det_ego=np.zeros(len(px), int), det_x=px, det_y=py,
                                det_tag=det['target'])
        seen_car.append(1 in det['target'])
        on_car = np.abs(tracks['x'][tracks['confirmed']] - (x[1] - L / 2)) < 1.
        known_car.append(bool(on_car.any()))
    assert all(seen_car[:10]) and not any(seen_car[10:20]) and all(seen_car[20:])
    assert all(known_car[1:])                                  # known throughout, hidden or not


# --- v02 -------------------------------------------------------------------------------------------------------------
def braking_run(tracker, rate_sigma=None, steps=40, decel=4., noise=.1, seed=0):
    """A car 30 m ahead of the sensing car (id 7, 20 m/s along +x) that brakes from 25 m/s at `decel` from 1 s on.
    Detections carry `noise` metres of error; with `rate_sigma`, a radar range rate too. Returns the outputs and
    the car's true speeds."""
    rng = np.random.default_rng(seed)
    x, v, out, truth = 30., 25., [], []
    for step in range(steps):
        t = step * DT
        if step:
            a = -decel if t > 1. else 0.
            x, v = x + v * DT + a * DT * DT / 2, max(0., v + a * DT)
        ego_x = 20. * t
        px, py = x + rng.normal(0, noise), rng.normal(0, noise)
        extra = {}
        if isinstance(tracker, T.FleetTrackerV2):
            extra = dict(ego_x=[ego_x], ego_y=[0.])
            if rate_sigma is not None:
                extra['det_range_rate'] = [v - 20. + rng.normal(0, rate_sigma)]
        out.append(tracker.update(t, ids=[7], vx=[20.], vy=[0.], det_ego=[0], det_x=[px], det_y=[py], **extra))
        truth.append(v)
    return out, np.array(truth)


def test_v2_learns_a_steady_speed_and_reports_on_the_second_detection():
    out = drive(T.FleetTrackerV2(), 30, [(30., 0., 25.)])
    assert not out[0]['confirmed'].any() and out[1]['confirmed'].all()
    assert out[-1]['vx'][0] == pytest.approx(25., abs=.2) and abs(out[-1]['ax'][0]) < .3
    assert len({int(o['id'][0]) for o in out}) == 1


def test_v2_follows_a_braking_car_with_less_lag_than_v1_and_a_radar_rate_cuts_it_further():
    errors = {}
    for name, tracker, rate in (('v1', T.FleetTracker(), None), ('v2', T.FleetTrackerV2(), None),
                                ('v2 radar', T.FleetTrackerV2(), .1)):
        out, truth = braking_run(tracker, rate)
        speed = np.array([o['vx'][0] for o in out])
        errors[name] = float(np.abs(speed - truth)[15:35].mean())       # while braking
    assert errors['v2 radar'] < errors['v2'] < errors['v1']
    assert errors['v1'] > 1. and errors['v2 radar'] < .5


def test_v2_track_on_memory_grows_less_sure_and_does_not_reverse_after_a_stop():
    tracker = T.FleetTrackerV2(dict(memory_s=2.))
    out, truth = braking_run(tracker, steps=45, decel=8.)            # stops at about 4.1 s
    sigma = [float(o['speed_sigma_ms'][0]) for o in out]
    assert sigma[30] < sigma[5]                                       # detections make it surer
    # now the car is hidden: the track coasts, its uncertainty grows, and it does not run backwards
    held, along = [], []
    for k in range(10):
        held.append(tracker.update((45 + k) * DT, ids=[7], vx=[20.], vy=[0.], det_ego=[], det_x=[], det_y=[],
                                   ego_x=[20. * (45 + k) * DT], ego_y=[0.]))
        a = tracker.tracks
        along.append(float(a['vx'][0] * a['hx'][0] + a['vy'][0] * a['hy'][0]))   # speed along its direction
    grow = [float(h['speed_sigma_ms'][0]) for h in held]
    assert all(b > a for a, b in zip(grow, grow[1:]))
    assert min(along) >= -1e-9 and abs(held[-1]['x'][0] - held[0]['x'][0]) < .2


def test_v2_keeps_tracks_of_cars_side_by_side_and_drops_them_after_the_memory():
    cars = [(30., 0., 25.), (31., 3.5, 26.), (29., -3.5, 24.)]
    out = drive(T.FleetTrackerV2(dict(memory_s=1.)), 45, cars, seen=lambda step, car: step < 30)
    by_tag = {int(tag): int(i) for tag, i in zip(out[5]['tag'], out[5]['id'])}
    assert {int(tag): int(i) for tag, i in zip(out[29]['tag'], out[29]['id'])} == by_tag
    assert len(out[39]['id']) == 3 and len(out[41]['id']) == 0


def test_candidate_search_finds_every_pair_within_the_cell_and_matching_is_nearest_first():
    rng = np.random.default_rng(5)
    tx, ty, tk = rng.uniform(0, 300, 2000), rng.uniform(0, 300, 2000), rng.integers(0, 10, 2000)
    dx, dy, dk = rng.uniform(0, 300, 1500), rng.uniform(0, 300, 1500), rng.integers(0, 10, 1500)
    a, b = T._candidates(dk, dx, dy, tk, tx, ty, 7.)
    d = np.hypot(dx[:, None] - tx[None], dy[:, None] - ty[None])
    want = set(zip(*np.nonzero((d <= 7.) & (dk[:, None] == tk[None]))))
    assert want <= set(zip(a.tolist(), b.tolist()))
    # greedy nearest-first matching, checked against a plain loop
    keep = np.hypot(dx[a] - tx[b], dy[a] - ty[b]) <= 7.
    a, b = a[keep], b[keep]
    md, mt = T._match(a, b, np.hypot(dx[a] - tx[b], dy[a] - ty[b]), len(dx), len(tx))
    used_d, used_t, pairs = set(), set(), set()
    for i in np.argsort(np.hypot(dx[a] - tx[b], dy[a] - ty[b]), kind='stable'):
        if a[i] not in used_d and b[i] not in used_t:
            used_d.add(a[i]); used_t.add(b[i]); pairs.add((int(a[i]), int(b[i])))
    assert set(zip(md.tolist(), mt.tolist())) == pairs

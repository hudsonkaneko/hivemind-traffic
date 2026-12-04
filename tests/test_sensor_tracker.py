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

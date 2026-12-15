"""Brake lights in the live Isaac view (scripts/live_isaac_viewer.py BrakeState / BrakeLights): view only."""
import pytest

from scripts import live_isaac_viewer as V


def frame(t, **speeds):
    return dict(t=t, cars=[[vid, 0., 0., 0., 90., v, 1] for vid, v in speeds.items()])


def test_lit_while_slowing_or_standing_and_brighter_when_braking_hard():
    s = V.BrakeState()
    assert s.update(frame(0., cruise=25., slow=25., hard=25., stand=0.)) == {'stand': 1}
    lit = s.update(frame(.1, cruise=25., slow=24.85, hard=24.2, stand=0.))     # -1.5 and -8 m/s2
    assert lit['hard'] == 2 and 'slow' not in lit                                # one step of -1.5: smoothed, not yet
    lit = s.update(frame(.2, cruise=25., slow=24.7, hard=23.7, stand=0.))
    assert 'cruise' not in lit and lit['slow'] == 1 and lit['hard'] == 2 and lit['stand'] == 1
    for i in range(3, 30):                                                       # all cruise from here
        lit = s.update(frame(i / 10, cruise=25., slow=24.7, hard=23.7, stand=0.))
    assert lit == {'stand': 1}                                                    # lights go out after the hold


def test_sumo_on_off_braking_every_step_shows_as_one_steady_normal_brake():
    s, v, seen = V.BrakeState(), 15., []
    for i in range(30):                                       # -4 then +0.7 m/s2 every other 0.1 s step (v6 sawtooth)
        v += -.4 if i % 2 else .07
        seen.append(s.update(frame(i / 10, car=v)).get('car', 0))
    assert seen[3:] == [1] * len(seen[3:])                   # steady, no flicker, no pulse to the hard look


def test_lamps_sit_flush_with_each_models_tail():
    x, y, z = V.lamp_place((4.16, 1.7, 1.45), inset=V.BRAKE_HUMAN_INSET_M)
    assert x == pytest.approx(-4.17 + V.BRAKE_HUMAN_INSET_M) and .45 < y < .55 and .8 <= z <= 1.35
    assert V.lamp_place(V.BRAKE_POLICY_CAR)[0] < -4.95


def test_a_repeated_frame_changes_nothing_and_cars_that_left_are_forgotten():
    s = V.BrakeState()
    s.update(frame(0., a=10.))
    lit = s.update(frame(.1, a=9.))
    assert s.update(frame(.1, a=20.)) is lit
    s.update(frame(.2, b=5.))
    assert 'a' not in s.hard_until and 'a' not in s.v


def test_brake_lights_on_a_stage():
    pytest.importorskip('pxr')
    from pxr import Usd
    stage = Usd.Stage.CreateInMemory()
    lights = V.BrakeLights(stage, capacity=8)
    cars = {'a': (100., 0., 5., 0., 1), 'b': (80., 0., 5., 0., 0)}
    assert lights.draw(cars, frame(0., a=20., b=20.)) == 0
    assert lights.draw(cars, frame(.1, a=19., b=20.)) == 1
    inst = lights.instancer
    pos, protos = inst.GetPositionsAttr().Get(), inst.GetProtoIndicesAttr().Get()
    assert tuple(pos[0]) == (100., 0., 5.) and protos[0] == 1 and pos[1][2] == -500.
    lamp = stage.GetPrimAtPath('/World/Traffic/BrakeLights/Prototypes/Hard_00/L')
    assert lamp.GetAttribute('primvars:doNotCastShadows').Get() is True


def test_each_fleet_prototype_maps_to_its_cars_size():
    from types import SimpleNamespace
    humans = [dict(size=(4.16, 1.7, 1.45)), dict(size=(5.1, 1.9, 1.7))]
    k = len(V.KINDS)
    fleet = SimpleNamespace(humans=humans, human_base=2 * k, human_far=2 * k + 2)
    sizes, of = V.lamp_models(fleet, full=True)
    assert of[:k] == [0] * k and of[k:2 * k] == [1] * k                       # hivemind full car, then block copies
    assert [sizes[m] for m in of[2 * k:]] == [h['size'] for h in humans] * 2   # each human model and its far copy
    sizes, of = V.lamp_models(SimpleNamespace(humans=[], human_base=k, human_far=k), full=False)
    assert sizes[of[0]] == V.BRAKE_BLOCK_CAR


def test_a_lit_car_keeps_its_lamp_slot_and_slots_free_when_lamps_go_out():
    pytest.importorskip('pxr')
    from pxr import Usd
    stage = Usd.Stage.CreateInMemory()
    lights = V.BrakeLights(stage, capacity=4)
    cars = {'a': (0., 0., 0., 0., 1), 'b': (10., 0., 0., 0., 1)}
    lights.draw(cars, frame(0., a=0., b=0.))                    # both standing: lit
    slots = dict(lights.slot_of)
    lights.draw(cars, frame(.1, a=0., b=0.))
    assert lights.slot_of == slots
    cars['b'] = (30., 0., 0., 0., 1)
    for i in range(2, 12):
        lights.draw(cars, frame(i / 10, a=0., b=20.))           # b drives off: its lamps go out after the hold
    assert list(lights.slot_of) == ['a'] and lights._pos[slots['b'], 2] == -500.

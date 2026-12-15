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
    inst = lights.instancer
    protos_before = list(inst.GetProtoIndicesAttr().Get())
    assert lights.draw(cars, frame(.1, a=19., b=20.)) == 1
    pos = inst.GetPositionsAttr().Get()
    sa, sb = lights.slot_of['a'], lights.slot_of['b']
    assert tuple(pos[2 * sa + 1]) == (100., 0., 5.)                          # a: hard look in place
    assert pos[2 * sa][0] > 100. and pos[2 * sa][2] < 5.                     # its normal look tucked inside
    assert pos[2 * sb][0] > 80. and pos[2 * sb + 1][0] > 80.                 # b unlit: both tucked, still following
    assert list(inst.GetProtoIndicesAttr().Get()) == protos_before           # lighting changed no prototype
    q = inst.GetOrientationsAttr().Get()[2 * sa]
    assert q.GetReal() == pytest.approx(1.)
    lamp = stage.GetPrimAtPath('/World/Traffic/BrakeLights/Prototypes/Hard_00/L')
    assert lamp.GetAttribute('primvars:doNotCastShadows').Get() is True


def test_lamps_follow_the_fleets_slots_and_leave_with_the_car():
    pytest.importorskip('pxr')
    from pxr import Usd
    stage = Usd.Stage.CreateInMemory()
    lights = V.BrakeLights(stage, capacity=4)
    cars = {'a': (0., 0., 0., 0., 1), 'b': (10., 0., 0., 0., 1)}
    lights.draw(cars, frame(0., a=0., b=0.), slot_of={'a': 3, 'b': 1})
    pos = lights.instancer.GetPositionsAttr().Get()
    assert tuple(pos[6]) == (0., 0., 0.) and tuple(pos[2]) == (10., 0., 0.)   # standing: normal look lit
    lights.draw({'a': cars['a']}, frame(.1, a=0.), slot_of={'a': 3})
    pos = lights.instancer.GetPositionsAttr().Get()
    assert pos[2][2] == -500. and pos[3][2] == -500.                         # b left the road

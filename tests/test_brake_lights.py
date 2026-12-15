"""Brake lights in the live Isaac view (scripts/live_isaac_viewer.py BrakeState / BrakeLights): view only."""
import pytest

from scripts import live_isaac_viewer as V


def frame(t, **speeds):
    return dict(t=t, cars=[[vid, 0., 0., 0., 90., v, 1] for vid, v in speeds.items()])


def test_lit_while_slowing_or_standing_and_brighter_when_braking_hard():
    s = V.BrakeState()
    assert s.update(frame(0., cruise=25., slow=25., hard=25., stand=0.)) == {'stand': 1}
    lit = s.update(frame(.1, cruise=25., slow=24.85, hard=24.5, stand=0.))     # -1.5 and -5 m/s2
    assert lit['hard'] == 2 and 'slow' not in lit                                # one step of -1.5: smoothed, not yet
    lit = s.update(frame(.2, cruise=25., slow=24.7, hard=24.5, stand=0.))
    assert 'cruise' not in lit and lit['slow'] == 1 and lit['hard'] == 2 and lit['stand'] == 1
    for i in range(3, 20):                                                       # all cruise from here
        lit = s.update(frame(i / 10, cruise=25., slow=24.7, hard=24.5, stand=0.))
    assert lit == {'stand': 1}                                                    # lights go out after the hold


def test_sumo_on_off_braking_every_step_shows_as_one_steady_brake():
    s, v, seen = V.BrakeState(), 15., []
    for i in range(30):                                       # -4 then +0.7 m/s2 every other 0.1 s step (v6 sawtooth)
        v += -.4 if i % 2 else .07
        seen.append(s.update(frame(i / 10, car=v)).get('car', 0))
    assert seen[3:] == [2] * len(seen[3:])                   # steady, bright: no flicker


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
    assert lights.draw(cars, frame(.1, a=19.5, b=20.)) == 1
    inst = lights.instancer
    pos, protos = inst.GetPositionsAttr().Get(), inst.GetProtoIndicesAttr().Get()
    assert tuple(pos[0]) == (100., 0., 5.) and protos[0] == 1 and pos[1][2] == -500.
    lamp = stage.GetPrimAtPath('/World/Traffic/BrakeLights/Prototypes/Hard/L')
    assert lamp.GetAttribute('primvars:doNotCastShadows').Get() is True

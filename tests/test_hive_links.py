"""The links between hivemind cars for the live view (traffic/hive_links.py, the beads in scripts/live_isaac_viewer.py).
View only: the scene test runs the same scene with the links read and not read, and every car must move the same."""
from pathlib import Path
from types import SimpleNamespace

import pytest

from scripts import live_isaac_viewer as V
from traffic import hive_links as H
from traffic import live_sumo_hive as L

ROOT = Path(__file__).resolve().parents[1]
LANEGRAPH = ROOT / 'highway_usd/la_10_110/lanegraph.json'


class Vehicle:
    """SUMO's vehicle calls the link view reads; any other call (a command) fails the test."""

    def __init__(self, leaders, accel=None):
        self.leaders, self.accel = leaders, accel or {}

    def getLeader(self, car, look):
        return self.leaders.get(car)

    def getAcceleration(self, car):
        return self.accel.get(car, 0.)


def scene(leaders, accel=None, cars='abcdef', t=0.):
    states = {c: dict(lane_id=f'w{1 + (c > "c")}_0', lane_position=10. * i, speed=20. - i) for i, c in enumerate(cars)}
    return SimpleNamespace(conn=SimpleNamespace(vehicle=Vehicle(leaders, accel)), states=states, time=t)


def follow_layer(now, own=1.5):
    return SimpleNamespace(own=dict.fromkeys(now, own), now=dict(now), s=dict(tau_s=.8, look_m=80.))


def test_short_gap_pairs_are_links_from_leader_to_follower():
    env = scene({'b': ('a', 12.), 'c': ('b', 30.), 'd': ('x', 9.), 'e': ('d', 9.), 'f': ('e', 60.)})
    # b holds the short gap, c is on its way to it, d is behind a regular car x, e keeps its own gap
    # f has the short time gap but drives 4 s behind e: allowed, not tight
    view = H.LinkView(env, 'abcdef', follow_layer({'b': .8, 'c': 1.2, 'd': .9, 'e': 1.5, 'f': .8}))
    assert view.refresh() == [['a', 'b', H.FOLLOW], ['b', 'c', H.CLOSING], ['e', 'f', H.CLOSING]]
    assert view.counts == dict(follow=1, closing=2, braking=0, report=0, linked_cars=5)


def test_links_are_read_every_half_second_and_a_braking_leader_lights_its_link():
    env = scene({'b': ('a', 12.)}, accel={'a': -4.})
    view = H.LinkView(env, 'ab', follow_layer({'b': .8}), settings=dict(settle_s=0.))
    assert view.refresh() == [['a', 'b', H.BRAKING]]
    env.conn.vehicle.accel['a'] = 0.
    env.time = .3
    assert view.refresh() == [['a', 'b', H.BRAKING]]                    # not read again yet
    env.time = .5
    assert view.refresh() == [['a', 'b', H.BRAKING]]                    # held for a second
    env.time = 1.5
    assert view.refresh() == [['a', 'b', H.FOLLOW]]


def test_a_car_catching_up_with_a_line_is_a_closing_link_and_stacks_are_read_through():
    env = scene({'b': ('a', 12.)})
    chain = SimpleNamespace(catch={'c': ['b', 0., 60., 0.], 'b': ['a', 0., 12., 0.]})
    stack = L.Stack([follow_layer({'b': .8}), chain])
    view = H.LinkView(env, 'abc', stack)
    assert view.refresh() == [['a', 'b', H.FOLLOW], ['b', 'c', H.CLOSING]]      # b's follow link is kept


def test_a_route_changed_on_shared_speeds_links_the_slowest_car_on_the_slow_way():
    env = scene({})
    leg = SimpleNamespace(route=['w1', 'w2', 'w9'], counters={})
    other = SimpleNamespace(route=['w1', 'w2'], counters={})
    legs = SimpleNamespace(legs={'a': leg, 'b': other})
    sharing = SimpleNamespace(live={'w2': 3., 'w5': 29.}, roads=SimpleNamespace(speed={'w2': 29., 'w5': 29.}), act=True)
    view = H.LinkView(env, 'abcdef', sharing, legs)
    assert view.refresh() == []
    other.route = ['w1', 'w7']                 # a new route after a missed split: the layer did not count it
    leg.route, leg.counters['route_changes'] = ['w1', 'w5', 'w9'], 1
    env.time = .5
    assert view.refresh() == [['f', 'a', H.REPORT]]            # f: the slowest hivemind car on w2, the way left
    env.time = 7.
    assert view.refresh() == []                                # shown for six seconds


def test_beads_run_from_sender_to_receiver_on_an_arc():
    import numpy as np
    cars = {'a': (100., 0., 5., 0., 1), 'b': (80., 0., 5., 0., 1), 'far': (900., 0., 5., 0., 1)}
    links = [['a', 'b', 1], ['a', 'gone', 1], ['a', 'far', 1], ['a', 'far', 4], ['a', 'b', 9]]
    pos, radius, kinds = V.link_beads(cars, links, now=0.)
    assert pos.shape == (2, V.LINK_BEADS, 3) and list(kinds) == [0, 3]      # a-far is stale as a pair, kept as a report
    x, z = pos[0, :, 0], pos[0, :, 2]
    assert x[0] == pytest.approx(100. - V.LINK_BACK_M) and np.all(np.diff(x) < 0)          # from a towards b
    assert z[0] == pytest.approx(5. + V.LINK_ROOF_M) and z.max() > z[0] + .5               # over the roofs, arched
    later, _, _ = V.link_beads(cars, links, now=.2)
    assert np.all(later[0, :, 0] < x) and later[0, -1, 0] > 80. - V.LINK_BACK_M            # moved on, not past b
    assert radius[0, 0] <= .25 and radius[1, 0] > 4 * radius[0, 0]         # thin up close; a long report: bigger beads
    _, from_above, _ = V.link_beads(cars, links, now=0., eye=(90., 0., 800.))
    assert from_above[0, 0] > 4 * radius[0, 0]                                            # still seen from far above
    loose, small, _ = V.link_beads(cars, [['a', 'b', 2]], now=0.)
    assert small[0, 0] < radius[0, 0] and loose[0, :, 2].min() > 5.
    far_pair = {'a': (100., 0., 5., 0., 1), 'b': (30., 0., 5., 0., 1)}
    assert V.link_beads(far_pair, [['a', 'b', 1]], now=0.)[1][0, 0] == pytest.approx(V.LINK_PAIR_M)     # thin at 70 m too
    assert V.link_beads(cars, [], 0.)[0].shape == (0, V.LINK_BEADS, 3)
    beside = (90., 3., 8.)                                   # a camera 3 m beside the a-b link: that link is left out
    assert list(V.link_beads(cars, links, 0., eye=beside)[2]) == [3]
    assert len(V.link_lines(cars, links, eye=beside)[0]) == 1 and len(V.link_lines(cars, links)[0]) == 2
    long_pair = {'a': (100., 0., 5., 0., 1), 'b': (30., 0., 5., 0., 1)}
    assert V.link_lines(long_pair, [['a', 'b', 2]])[0][0, :, 2].max() < 5. + V.LINK_ROOF_M + 1.7        # a low bow


def test_beads_on_a_stage():
    pxr = pytest.importorskip('pxr')
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.CreateInMemory()
    beads = V.LinkBeads(stage, capacity=4)
    cars = {'a': (100., 0., 5., 0., 1), 'b': (80., 0., 5., 0., 1), 'c': (60., 0., 5., 0., 1)}
    assert beads.draw(cars, [['a', 'b', 1], ['b', 'c', 3]], now=0.) == 2
    inst = UsdGeom.PointInstancer(stage.GetPrimAtPath('/World/Traffic/Links'))
    n = V.LINK_BEADS
    sizes = len(V.LINK_RADII)
    assert len(inst.GetPrototypesRel().GetTargets()) == len(V.LINK_KINDS) * sizes
    protos = list(inst.GetProtoIndicesAttr().Get())[:2 * n]
    assert [p // sizes for p in protos] == [0] * n + [2] * n                # the kind; the size is the prototype's
    assert protos[0] % sizes <= protos[n] % sizes < sizes - 1                 # braking beads are bigger
    assert not inst.GetScalesAttr().IsAuthored()                            # Isaac did not draw per-frame scales
    assert beads.sizes[0] <= .16
    z = [p[2] for p in inst.GetPositionsAttr().Get()]
    assert min(z[:2 * n]) > 5. and max(z[2 * n:]) == -500.
    assert beads.draw(cars, [['a', 'b', 1]], now=1.) == 1                 # the link that ended goes under the road
    z = [p[2] for p in inst.GetPositionsAttr().Get()]
    assert min(z[:n]) > 5. and max(z[n:]) == -500.
    assert beads.draw(cars, [], now=2.) == 0
    assert max(p[2] for p in inst.GetPositionsAttr().Get()) == -500.


def test_lines_on_a_stage():
    pytest.importorskip('pxr')
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.CreateInMemory()
    lines = V.LinkLines(stage)
    cars = {'a': (100., 0., 5., 0., 1), 'b': (80., 0., 5., 0., 1), 'c': (60., 0., 5., 0., 1)}
    assert lines.draw(cars, [['a', 'b', 1], ['b', 'c', 2], ['a', 'c', 2]], ) == 3
    n = V.LINK_LINE_POINTS
    follow = UsdGeom.BasisCurves(stage.GetPrimAtPath('/World/Traffic/LinkLines/Follow'))
    closing = UsdGeom.BasisCurves(stage.GetPrimAtPath('/World/Traffic/LinkLines/Closing'))
    pts = follow.GetPointsAttr().Get()
    assert len(pts) == n * V.LINK_LINES[0][1] == sum(follow.GetCurveVertexCountsAttr().Get())      # fixed topology
    assert pts[0][0] == pytest.approx(100. - V.LINK_BACK_M) and pts[n - 1][0] == pytest.approx(80. - V.LINK_BACK_M)
    assert pts[n // 2][2] > pts[0][2] > 5. and pts[n][2] == -500.                  # arched; the next line unused
    z = [p[2] for p in closing.GetPointsAttr().Get()]
    assert min(z[:2 * n]) > 5. and max(z[2 * n:]) == -500.
    assert lines.draw(cars, [['a', 'b', 1]]) == 1                                  # the violet lines go under the road
    lines.draw(cars, [['a', 'b', 1]], eye=(90., 0., 500.))                         # from far above: wider lines
    assert lines.wide == 8. and follow.GetWidthsAttr().Get()[0] == pytest.approx(8 * V.LINK_LINES[0][0])
    assert max(p[2] for p in closing.GetPointsAttr().Get()) == -500.


def _run(out, links, steps):
    live = L.LiveSumoHive(out, total=150, share=80., seed=1, links=links)
    try:
        track, seen = [], 0
        for _ in range(steps):
            live.step()
            frame = live.frame()
            track.append([(c[0], c[1], c[2], c[4], c[5]) for c in frame['cars']])
            seen = max(seen, len(frame['links']))
            hive = live.hive
            assert all(a in hive and b in hive for a, b, _ in frame['links'])
        v = live.env.conn.vehicle
        taus = {car: v.getTau(car) for car in sorted(live.env.states)}
        return track, taus, seen
    finally:
        live.close()


@pytest.mark.skipif(not LANEGRAPH.exists(), reason='the LA model is not in this checkout')
def test_reading_the_links_moves_no_car():
    pytest.importorskip('libsumo')
    out = ROOT / 'outputs/live-loop/tests/hive-links'
    on, taus_on, seen = _run(out / 'on', True, 600)
    off, taus_off, none = _run(out / 'off', False, 600)
    assert seen > 0 and none == 0                    # close-following pairs were found, and drawn only when on
    assert on == off                                 # every car, every step: the same place, heading and speed
    assert taus_on == taus_off

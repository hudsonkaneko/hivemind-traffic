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

    def __init__(self, leaders):
        self.leaders = leaders

    def getLeader(self, car, look):
        return self.leaders.get(car)


def scene(leaders, cars='abcdef', t=0.):
    states = {c: dict(lane_id=f'w{1 + (c > "c")}_0', lane_position=10. * i, speed=20. - i) for i, c in enumerate(cars)}
    return SimpleNamespace(conn=SimpleNamespace(vehicle=Vehicle(leaders)), states=states, time=t)


def follow_layer(now, own=1.5):
    return SimpleNamespace(own=dict.fromkeys(now, own), now=dict(now), s=dict(tau_s=.8, look_m=80.))


def test_short_gap_pairs_are_links_from_leader_to_follower():
    env = scene({'b': ('a', 12.), 'c': ('b', 30.), 'd': ('x', 9.), 'e': ('d', 9.), 'f': ('e', 60.)})
    # b holds the short gap, c is on its way to it, d is behind a regular car x, e keeps its own gap
    # f has the short time gap but drives 4 s behind e: allowed, not tight
    view = H.LinkView(env, 'abcdef', follow_layer({'b': .8, 'c': 1.2, 'd': .9, 'e': 1.5, 'f': .8}))
    assert view.refresh() == [['a', 'b', H.FOLLOW], ['b', 'c', H.CLOSING], ['e', 'f', H.CLOSING]]
    assert view.counts == dict(follow=1, closing=2, braking=0, report=0, accelerating=0, linked_cars=5, link_braked=0)


def _drive(env, view, speeds, until, dt=.1):
    """Step the fake scene to `until`: speeds(car, t) -> m/s. Returns [(t, {(from, to): kind})] per step."""
    seen = []
    while env.time < until - 1e-9:
        env.time = round(env.time + dt, 3)
        for car, st in env.states.items():
            st['speed'] = speeds(car, env.time)
        seen.append((env.time, {(a, b): k for a, b, k in view.refresh()}))
    return seen


def test_braking_and_accelerating_move_down_a_line_at_the_cars_own_timing():
    # a line a <- b <- c <- d, all tight. a brakes at 3 m/s2 from 2.0 s for 2 s; each car behind starts 0.7 s after
    # the one ahead (what its own driver does); all pull away at 2 m/s2 from 6.0 s, again 0.7 s apart.
    order = 'abcd'
    env = scene({'b': ('a', 10.), 'c': ('b', 10.), 'd': ('c', 10.)}, cars=order)

    def speeds(car, t):
        lag = .7 * order.index(car)
        braked = 3. * min(max(t - 2. - lag, 0.), 2.)
        return 25. - braked + 2. * min(max(t - 6. - lag, 0.), 2.)

    view = H.LinkView(env, order, follow_layer({'b': .8, 'c': .8, 'd': .8}), settings=dict(settle_s=0.))
    seen = _drive(env, view, speeds, 10.)
    links = [('a', 'b'), ('b', 'c'), ('c', 'd')]

    def first(link, kind):
        return next(t for t, kinds in seen if kinds.get(link) == kind)

    red = [first(link, H.BRAKING) for link in links]
    green = [first(link, H.SPEEDING_UP) for link in links]
    # each link turns with ITS leader, 0.7 s after the link ahead, a few tenths after that car's speed began to change
    assert red[1] - red[0] == pytest.approx(.7, abs=.11) and red[2] - red[1] == pytest.approx(.7, abs=.11)
    assert 2. < red[0] <= 2.5 and 6. < green[0] <= 6.6
    assert green[1] - green[0] == pytest.approx(.7, abs=.11) and green[2] - green[1] == pytest.approx(.7, abs=.11)
    assert all(set(kinds.values()) == {H.FOLLOW} for t, kinds in seen if t < 2.)           # steady: cyan
    assert set(seen[-1][1].values()) == {H.FOLLOW}                                         # and cyan again after


def test_small_speed_changes_do_not_flicker_and_loose_pairs_need_hard_braking():
    import math
    env = scene({'b': ('a', 10.), 'c': ('b', 70.)}, cars='abc')
    view = H.LinkView(env, 'abc', follow_layer({'b': .8, 'c': .8}), settings=dict(settle_s=0.))
    # a wanders by +-0.5 m/s2; b (leader of the loose pair b <- c) brakes at 2 m/s2: under the 2.5 for a loose pair
    seen = _drive(env, view, lambda car, t: 25. + (.5 / 2.) * math.sin(2. * t) if car == 'a' else 25. - 2. * t
                  if car == 'b' else 20., 5.)
    assert all(kinds == {('a', 'b'): H.FOLLOW, ('b', 'c'): H.CLOSING} for _, kinds in seen)
    # one short dip: the state lasts its hold, it does not blink for a single step
    env2 = scene({'b': ('a', 10.)}, cars='ab')
    view2 = H.LinkView(env2, 'ab', follow_layer({'b': .8}), settings=dict(settle_s=0.))
    seen = _drive(env2, view2, lambda car, t: 25. - 4. * min(max(t - 1., 0.), .3), 4.)
    red = [t for t, kinds in seen if kinds[('a', 'b')] == H.BRAKING]
    assert red and red[-1] - red[0] >= .5 and len(red) == round((red[-1] - red[0]) / .1) + 1      # one unbroken spell
    view3 = H.LinkView(scene({'b': ('a', 10.)}, cars='ab'), 'ab', follow_layer({'b': .8}))     # scene start: quiet
    assert all(k == {('a', 'b'): H.FOLLOW} for _, k in _drive(view3.env, view3, lambda c, t: 25. - 3. * t, 3.))


def test_a_car_the_link_is_braking_turns_its_link_red_in_that_step():
    env = scene({'b': ('a', 12.), 'c': ('b', 12.)}, cars='abc', t=100.)
    brake = SimpleNamespace(held={}, s=dict(act_brake=.8), act=True)
    view = H.LinkView(env, 'abc', SimpleNamespace(layers=[follow_layer({'b': .8, 'c': .8}), brake]))
    assert [k for _, _, k in view.refresh()] == [H.FOLLOW, H.FOLLOW]
    brake.held['c'] = 31                                     # between two pair readings: the colour is read every step
    env.time += .1
    assert view.refresh() == [['a', 'b', H.FOLLOW], ['b', 'c', H.BRAKING]]
    assert view.counts['link_braked'] == 1
    brake.held.clear()
    env.time += .1
    assert view.refresh()[1][2] == H.BRAKING                 # held red: no red/violet flicker on on/off braking
    env.time += .5
    assert [k for _, _, k in view.refresh()] == [H.FOLLOW, H.FOLLOW]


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
    assert from_above[0, 0] > 1.5 * radius[0, 0] and from_above[0, 0] <= V.LINK_PAIR_FAR_M  # seen, never a cloud                                            # still seen from far above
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
    assert lines.wide == V.LINK_WIDE_MAX and follow.GetWidthsAttr().Get()[0] == pytest.approx(V.LINK_WIDE_MAX * V.LINK_LINES[0][0])
    assert follow.GetWidthsAttr().Get()[n] == pytest.approx(V.LINK_LINES[0][0])            # an unused line: base width
    assert len(follow.GetWidthsAttr().Get()) == len(pts) and follow.GetWidthsInterpolation() == 'vertex'
    assert follow.GetPrim().GetAttribute('primvars:doNotCastShadows').Get() is True     # light casts no shadow
    near = V.line_widening(V.link_lines(cars, [['a', 'b', 1]])[0], eye=(90., 30., 10.))
    assert near[0] < 1.                                                                     # each line its own width; thin up close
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


def test_ribbon_style_runs_straight_roof_to_roof_so_a_line_joins_up():
    import numpy as np
    cars = {'a': (100., 0., 5., 0., 1), 'b': (90., 0., 5., 0., 1), 'c': (80., 0., 5., 0., 1)}
    pos, kinds = V.link_lines(cars, [['a', 'b', 1], ['b', 'c', 3]], flat=True)
    assert np.allclose(pos[:, :, 2], 5. + V.LINK_RIBBON_M)                 # no bow: every point at ribbon height
    assert np.allclose(pos[0, -1], pos[1, 0])                               # a's link ends where b's begins
    arc, _ = V.link_lines(cars, [['a', 'b', 1]])
    assert arc[0, V.LINK_LINE_POINTS // 2, 2] > arc[0, 0, 2]                # the default style still bows


def test_ribbon_on_a_stage():
    pytest.importorskip('pxr')
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.CreateInMemory()
    lines = V.LinkLines(stage, flat=True)
    cars = {'a': (100., 0., 5., 0., 1), 'b': (90., 0., 5., 0., 1)}
    assert lines.draw(cars, [['a', 'b', 1]], eye=(95., 30., 10.)) == 1
    follow = UsdGeom.BasisCurves(stage.GetPrimAtPath('/World/Traffic/LinkLines/Follow'))
    assert follow.GetWidthsAttr().Get()[0] < V.LINK_LINES[0][0]             # thinner than the arcs' lines


def test_ribbon_leaves_out_links_across_lanes():
    cars = {'a': (100., 0., 5., 0., 1), 'b': (90., 0., 5., 0., 1), 'c': (88., 3.6, 5., 0., 1)}
    pos, kinds = V.link_lines(cars, [['a', 'b', 1], ['a', 'c', 2], ['a', 'c', 4]], flat=True)
    assert list(kinds) == [0, 3]                                # the side link drops; the report keeps its arc
    assert len(V.link_lines(cars, [['a', 'c', 2]])[1]) == 1     # the arc style still draws it


def test_nodes_style_keeps_cross_lane_links_flat_node_to_node():
    import numpy as np
    cars = {'a': (100., 0., 5., 0., 1), 'b': (90., 0., 5., 0., 1), 'c': (88., 3.6, 5., 0., 1)}
    pos, kinds = V.link_lines(cars, [['a', 'b', 1], ['a', 'c', 2]], flat=True, cross=True)
    assert list(kinds) == [0, 1] and np.allclose(pos[:, :, 2], 5. + V.LINK_RIBBON_M)
    nodes = V.node_points(cars)
    assert np.allclose(pos[1, 0], nodes['a']) and np.allclose(pos[1, -1], nodes['c'])   # segments end on the nodes


def test_roof_nodes_on_linked_cars_only():
    pytest.importorskip('pxr')
    from pxr import Usd
    stage = Usd.Stage.CreateInMemory()
    nodes = V.RoofNodes(stage, capacity=4)
    cars = {'a': (100., 0., 5., 0., 1), 'b': (90., 0., 5., 0., 1), 'h': (80., 0., 5., 0., 0)}
    assert nodes.draw(cars, [['a', 'b', 1], ['a', 'h', 4]], slot_of={'a': 0, 'b': 1, 'h': 2}) == 2
    pos = nodes.instancer.GetPositionsAttr().Get()
    assert pos[0][2] == pytest.approx(5. + V.LINK_RIBBON_M) and pos[2][2] < 5. + 1.   # a report adds no node
    assert pos[3][2] == -500.


def test_nodes_style_drops_segments_too_long_to_read_and_their_lone_nodes():
    cars = {'a': (100., 0., 5., 0., 1), 'far': (20., 7., 5., 0., 1)}
    assert len(V.link_lines(cars, [['a', 'far', 2]], flat=True, cross=True)[1]) == 0
    pytest.importorskip('pxr')
    from pxr import Usd
    stage = Usd.Stage.CreateInMemory()
    nodes = V.RoofNodes(stage, capacity=2)
    assert nodes.draw(cars, [['a', 'far', 2]], slot_of={'a': 0, 'far': 1}) == 0


def test_lone_dot_over_each_hivemind_car_until_one_of_its_links_is_drawn():
    cars = {'a': (100., 0., 5., 0., 1), 'b': (90., 0., 5., 0., 1), 'alone': (40., 0., 5., 0., 1),
            'reported': (20., 0., 5., 0., 1), 'far': (-60., 7., 5., 0., 1), 'sumo': (0., 0., 5., 0., 0)}
    links = [['a', 'b', 1], ['reported', 'a', 4], ['far', 'alone', 2]]     # a report and a 100 m link draw nothing
    dots = V.lone_dots(cars, V.linked_cars(cars, links))
    assert set(dots) == {'alone', 'reported', 'far'}                       # never a SUMO car, never a linked one
    x, y, z = dots['alone']
    assert (x, y) == pytest.approx((40. - V.LINK_BACK_M, 0.))
    assert z - V.DOT_RADIUS_M == pytest.approx(5. + V.MARK_ROOF_M + V.DOT_GAP_M)     # hovering clear of the roof
    assert set(V.lone_dots(cars, V.linked_cars(cars, links + [['alone', 'reported', 1]]))) == {'far'}


def test_lone_dots_fade_out_when_linked_and_back_in_when_alone():
    pytest.importorskip('pxr')
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.CreateInMemory()
    dots = V.LoneDots(stage, capacity=4)
    cars = {'a': (100., 0., 5., 0., 1), 'b': (90., 0., 5., 0., 1), 'sumo': (80., 0., 5., 0., 0)}
    slots = {'a': 0, 'b': 1, 'sumo': 2}
    roof, body = 5. + V.MARK_ROOF_M + V.DOT_GAP_M + V.DOT_RADIUS_M, 5. + V.DOT_TUCK_Z

    def seen(slot):
        return (dots.instancer.GetPositionsAttr().Get()[slot][2], dots.instancer.GetScalesAttr().Get()[slot][0])

    assert dots.draw(cars, set(), slots, 0.) == 2                      # the first frame shows them whole
    assert seen(0) == pytest.approx((roof, 1.)) and seen(2) == pytest.approx((body, 1.))
    assert dots.instancer.GetPositionsAttr().Get()[3][2] == -500.
    linked = V.linked_cars(cars, [['a', 'b', 1]])
    assert dots.draw(cars, linked, slots, V.DOT_FADE_S / 2) == 0        # linked: half way out, still over the roof
    assert seen(0) == pytest.approx((roof, .5))
    dots.draw(cars, linked, slots, V.DOT_FADE_S)
    assert seen(0)[0] == pytest.approx(body)                          # gone into the body
    dots.draw(cars, set(), slots, V.DOT_FADE_S * 1.25)                 # alone again: growing back
    assert seen(0) == pytest.approx((roof, .25))
    dots.draw({'c': cars['a']}, set(), {'c': 0}, V.DOT_FADE_S * 1.5)   # another car in the slot starts from nothing
    assert seen(0) == pytest.approx((roof, .25))
    dots.set_on(False)
    assert dots.draw(cars, set(), slots, 9.) == 0
    assert UsdGeom.Imageable(dots.instancer).ComputeVisibility() == UsdGeom.Tokens.invisible


def test_lone_dots_button_reaches_the_viewer():
    toggled = []
    viewer = SimpleNamespace(args=SimpleNamespace(total=600, ours=300), toggle_dots=lambda: toggled.append(1))
    V.RemotePanel(viewer).handle(dict(cmd='dots'))
    assert toggled == [1]
    text = (Path(__file__).resolve().parents[1] / 'scripts/live_window.py').read_text(encoding='utf-8')
    assert "dict(cmd='dots')" in text

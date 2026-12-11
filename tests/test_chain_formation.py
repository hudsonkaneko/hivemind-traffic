"""The chain-formation rule baseline's pure parts (traffic/chain_formation.py): no SUMO."""
from traffic import chain_formation as cf

EDGE_M = {'a': 500., 'b': 300., 'c': 1000., 'd': 2000., 'x': 800.}


def test_along_route_same_way_and_downstream():
    assert cf.along_route_m(['a', 'b'], EDGE_M, 'a', 100., 'a', 250.) == 150.
    # 400 m left on a, then 50 m into b
    assert cf.along_route_m(['a', 'b', 'c'], EDGE_M, 'a', 100., 'b', 50.) == 450.
    assert cf.along_route_m(['a', 'b', 'c'], EDGE_M, 'a', 100., 'c', 10.) == 710.
    # not on my route, or beyond the horizon
    assert cf.along_route_m(['a', 'b'], EDGE_M, 'a', 100., 'x', 10.) is None
    assert cf.along_route_m(['a', 'b', 'c', 'd'], EDGE_M, 'a', 0., 'd', 10., horizon_m=600.) is None


def test_shared_route():
    # their way b is on my route; we share b, c, d from their position 100 m into b
    assert cf.shared_route_m(['a', 'b', 'c', 'd'], ['b', 'c', 'd'], EDGE_M, 100.) == 3200.
    # we part after c
    assert cf.shared_route_m(['a', 'b', 'c', 'd'], ['b', 'c', 'x'], EDGE_M, 100.) == 1200.
    assert cf.shared_route_m(['a', 'b'], ['x', 'c'], EDGE_M, 0.) == 0.


def test_catch_time():
    s = cf.SETTINGS
    # already within the handoff gap: no catch needed
    assert cf.catch_time_s(30., 25., 27., s) == 0.
    # 200 m behind a 25 m/s peer at 27.2 m/s: (200 - 2.5 - 5 - 50) / 2.2
    t = cf.catch_time_s(200., 25., 27.2, s)
    assert abs(t - (200. - 57.5) / 2.2) < 1e-9
    # too little closing speed
    assert cf.catch_time_s(200., 25., 25.3, s) is None


def test_join_check_rules():
    s = cf.SETTINGS
    flow = 25.
    ok, t, why = cf.join_check(200., 0, 24., flow, 10000., s)
    assert ok and why == 'ok' and t > 0
    assert cf.join_check(350., 0, 24., flow, 10000., s)[2] == 'range'
    assert cf.join_check(200., 2, 24., flow, 10000., s)[2] == 'lanes'
    assert cf.join_check(200., -1, 24., flow, 10000., s)[0]
    # the peer drives faster than flow + 5 mph: not reachable without chasing
    assert cf.join_check(200., 0, flow + 2.5, flow, 10000., s)[2] == 'too_fast'
    # closing slowly: over two minutes
    assert cf.join_check(290., 0, flow + 1.6, flow, 10000., s)[2] == 'too_slow'
    # routes part too soon after the catch
    assert cf.join_check(200., 0, 24., flow, 1500., s)[2] == 'route'


def test_gap_table_follower_holds_short_gap_and_brakes_with_leader():
    ctl = cf.GapTableFollower()
    v = 25.
    gap = 2.5 + .6 * v
    # at the table's gap, same speed, leader steady: hardly any command
    a = ctl.accel('f', v, 0., 0., v, 0., gap, 1, False)
    assert abs(a) < .3
    # leader announces hard braking: the follower brakes too, within the car's limit
    a = ctl.accel('f', v, 0., 0., v, -4.5, gap, 1, False)
    assert -4.5 <= a < -.3
    # a regular car close behind: the follower opens toward 1.5 s (brakes gently), never accelerates
    a = ctl.accel('f', v, 0., 0., v, 0., gap, 1, True)
    assert a < 0.

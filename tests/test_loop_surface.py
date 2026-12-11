"""Road heights on the car's own deck for the loop physics test (traffic/loop_surface.py).

Run: python -m pytest tests/test_loop_surface.py -q

The tests on made-up lanes (two stacked roads) always run. The tests on the LA model need its lane graphs and the
loop network under outputs/ (not in a clean checkout) and are skipped without them. No Isaac Sim, no SUMO.
"""
from __future__ import annotations

import json
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from scripts.live_physics_server import BatchSurface
from traffic.loop_surface import LEVEL_M, NEAR_M, LevelSurface, WayHeights

ROOT = Path(__file__).resolve().parents[1]
AS_BUILT = ROOT / 'highway_usd/la_10_110/lanegraph.json'
ROUNDED = ROOT / 'highway_usd/la_10_110_smooth/lanegraph.json'
LOOP = ROOT / 'outputs/live-loop/la-sandbox-net-01'
ADAMS = ROOT / 'highway_usd/la_10_110_smooth/corridors/la-110-sb-adams-onramp/corridor-manifest.json'
OFFSETS_M = (0., .3, -.3, 1., -1.)

needs_loop = pytest.mark.skipif(
    not all(p.exists() for p in (AS_BUILT, ROUNDED, LOOP / 'corridor-manifest.json', LOOP / 'network.net.xml',
                                 LOOP / 'manifest.json')),
    reason='the LA lane graphs or the loop network (outputs/live-loop/la-sandbox-net-01) are not in this checkout')


# --- made-up lanes: always run ---------------------------------------------------------------------------------------
def _stacked():
    """A two-lane road along x at heights 0 and 0.1, and a one-lane road crossing over it along y at height 7."""
    low = [(float(x), 0., 0.) for x in range(0, 101, 10)]
    beside = [(float(x), 3.5, .1) for x in range(0, 101, 10)]
    high = [(50., float(y), 7.) for y in range(-50, 51, 10)]
    return dict(low=dict(points=low), beside=dict(points=beside), high=dict(points=high))


def _road_only():
    return {k: v for k, v in _stacked().items() if k != 'high'}


def _lanegraph(tmp_path):
    lanes = [dict(id='1_0', way=1, pts=[[x, 0., 0.] for x in range(0, 101, 10)]),
             dict(id='1_1', way=1, pts=[[x, 3.5, .1] for x in range(0, 101, 10)]),
             dict(id='2_0', way=2, pts=[[50., y, 7.] for y in range(-50, 51, 10)]),
             dict(id='3_0', way=3, pts=[[0., 0., 0.]])]                 # one point: not a lane, left out
    path = tmp_path / 'lanegraph.json'
    path.write_text(json.dumps(dict(lanes=lanes)), encoding='utf-8')
    return path


def test_the_hint_picks_the_deck_where_two_roads_are_stacked():
    stock = BatchSurface(_stacked())
    level = LevelSurface(stock)
    xs, ys = [50.3, 49., 50.3], [.2, 1.5, 3.3]                  # on the lower road, under the crossing
    mixed = stock.heights(xs, ys)
    assert ((mixed > .5) & (mixed < 6.5)).all()                 # the stock lookup blends the two decks here
    lower = level.heights(xs, ys, hints=[0., .05, .1])
    assert np.array_equal(lower, BatchSurface(_road_only()).heights(xs, ys))    # the stock answer without the bridge
    assert (lower >= 0.).all() and (lower <= .1).all()
    upper = level.heights(xs, ys, hints=[7., 7.2, 6.6])
    assert upper == pytest.approx([7., 7., 7.], abs=1e-12)      # one lane on that level: its own height
    assert level.height(50.3, .2, hint=6.9) == pytest.approx(7., abs=1e-12)
    assert level.height(50.3, .2, hint=-.2) == lower[0]


def test_without_hints_the_answer_is_the_stock_one_and_is_counted():
    stock = BatchSurface(_stacked())
    level = LevelSurface(stock)
    xs, ys = [50.3, 20., 90.], [.2, 1., 3.]
    assert np.array_equal(level.heights(xs, ys), stock.heights(xs, ys))
    assert np.array_equal(level.heights(xs, ys, limit=None), stock.heights(xs, ys, limit=None))
    assert level.height(20., 1.) == stock.heights([20.], [1.])[0]
    assert level.counts == dict(level=0, stock=3, off_level=0) and level.lanes is stock.lanes and level.hint is None
    with pytest.raises(ValueError, match='from the model road'):
        level.heights([20.], [30.])                             # the stock's own limit, unchanged


def test_a_missing_hint_raises_and_never_becomes_a_stock_lookup():
    level = LevelSurface(BatchSurface(_stacked()))
    with pytest.raises(ValueError, match=r'point 1 \(50\.3, 0\.2\): the height hint is None'):
        level.heights([20., 50.3], [1., .2], hints=[0., None])
    with pytest.raises(ValueError, match='not a height'):
        level.heights([20.], [1.], hints=np.array([np.nan]))
    with pytest.raises(ValueError, match='1 height hints for 2 points'):
        level.heights([20., 30.], [1., 1.], hints=[0.])
    with pytest.raises(ValueError, match='spawn of agent_7 on w1_0: the height hint is None'):
        with level.hinted(None, 'spawn of agent_7 on w1_0'):
            raise AssertionError('the block must not run')
    with pytest.raises(ValueError, match="the height hint is '7'"):
        with level.hinted('7', 'spawn of agent_7'):
            pass
    assert level.counts == dict(level=0, stock=0, off_level=0) and level.hint is None


def test_a_hinted_block_levels_the_calls_that_bring_no_hint():
    stock = BatchSurface(_stacked())
    level = LevelSurface(stock)
    with level.hinted(7., 'spawn of agent_3') as same:
        assert same is level and level.hint == 7.
        assert level.heights([50.3, 49.], [.2, 1.5]) == pytest.approx([7., 7.], abs=1e-12)
        assert level.heights([50.3], [.2], hints=[0.])[0] < .1  # hints given with the call come first
        with pytest.raises(RuntimeError, match='spawn of agent_3'):
            with level.hinted(0., 'spawn of agent_4'):
                pass
    assert level.hint is None and level.counts == dict(level=2, stock=0, off_level=0)
    assert np.array_equal(level.heights([50.3], [.2]), stock.heights([50.3], [.2]))
    with pytest.raises(ZeroDivisionError):
        with level.hinted(0., 'spawn of agent_5'):
            1 / 0
    assert level.hint is None                                   # closed even when the block fails


def test_a_point_with_no_lane_on_its_level_is_counted_and_one_off_the_road_raises():
    level = LevelSurface(BatchSurface(_stacked()))
    # under the bridge and off the lower road: the only lane near is the bridge's, 7 m above the hint
    assert level.heights([50., 20.], [30., 1.], hints=[0., 0.])[0] == pytest.approx(7., abs=1e-12)
    assert level.counts == dict(level=1, stock=0, off_level=1)
    with level.hinted(3.4, 'spawn of agent_7'):                 # between the decks: the nearer in plan and height
        assert level.heights([50.3], [.2])[0] < .1
    assert level.counts == dict(level=2, stock=0, off_level=2)
    with pytest.raises(ValueError, match=r'\(500\.0, 500\.0\) has no model lane within 5 m in plan'):
        level.heights([20., 500.], [1., 500.], hints=[0., 0.])
    with pytest.raises(ValueError, match=r'\(50\.0, -4\.5\) is 4\.50 m from the model road on its level'):
        level.heights([50.], [-4.5], hints=[0.])                # the bridge is right above; its own road 4.5 m away
    with pytest.raises(ValueError, match=r'spawn of agent_7: \(50\.0, -4\.5\) is 4\.50 m from the model road'):
        with level.hinted(0., 'spawn of agent_7'):
            level.heights([50.], [-4.5])
    assert level.heights([50.], [-4.5], limit=None, hints=[0.])[0] == pytest.approx(0., abs=.05)
    with pytest.raises(ValueError, match='at most 5 m'):
        level.heights([50.], [0.], limit=6., hints=[0.])
    assert len(level.heights([], [], hints=[])) == 0
    assert level.counts['off_level'] == 2 and level.hint is None


def test_with_one_road_and_true_hints_the_answer_is_the_stock_one_bit_for_bit():
    stock = BatchSurface(_road_only())
    level = LevelSurface(stock)
    rng = np.random.default_rng(5)
    xs, ys = rng.uniform(0., 100., 400), rng.uniform(-1.4, 4.9, 400)       # both lanes within NEAR_M everywhere
    expected = stock.heights(xs, ys)
    assert np.array_equal(level.heights(xs, ys, hints=expected), expected)
    assert np.array_equal(level.heights(xs, ys, hints=list(expected + .3)), expected)   # a hint a little off


def test_way_heights_on_made_up_ways(tmp_path):
    ways = WayHeights(_lanegraph(tmp_path))
    assert set(ways.ways) == {1, 2}
    assert ways.z(50.2, .1, [1]) == 0. and ways.z(50.2, 3., ['w1']) == pytest.approx(.1)
    assert ways.z(50.2, .1, 2) == 7. and ways.z(50.2, .1, ['w2', 1]) == 0.      # the nearest of the named ways
    assert ways.z(50.2, .1, ['2', 1]) == 0. and ways.z(30., 1., 'w2') is None   # 20 m from way 2: no height
    assert ways.z(30., 7.6, [1]) is None and ways.z(30., 7.4, [1]) == pytest.approx(.1)
    dist, z = ways.nearest(np.array([10., 50.]), np.array([1., 20.]), [1, 2])
    assert dist == pytest.approx([1., 0.]) and z == pytest.approx([0., 7.])
    assert ways.need(50.2, .1, [1], 'spawn of agent_3 on w1_0') == 0.
    with pytest.raises(ValueError, match=r'spawn of agent_3 on w2_0: \(30\.0, 1\.0\) is 20\.00 m from the '
                                         r'centrelines of way \[2\] in lanegraph\.json'):
        ways.need(30., 1., ['w2'], 'spawn of agent_3 on w2_0')
    for bad in ([4], ['w2_0'], [':n134_0_1'], [None], [], [3], [True], None):
        with pytest.raises(ValueError):
            ways.z(50., 0., bad)


# --- the LA model and the loop network: skipped without them ---------------------------------------------------------
def _along(points, step=1.):
    """Points every `step` metres of plan length along a polyline, and the unit normal to the left at each."""
    p = np.asarray(points, float)
    seg = np.hypot(*np.diff(p[:, :2], axis=0).T)
    s = np.concatenate([[0.], np.cumsum(seg)])
    at = np.arange(0., s[-1], step)
    i = np.clip(np.searchsorted(s, at, side='right') - 1, 0, len(seg) - 1)
    xyz = p[i] + ((at - s[i]) / seg[i])[:, None] * (p[i + 1] - p[i])
    t = (p[i + 1] - p[i])[:, :2] / seg[i][:, None]
    return xyz, np.stack([-t[:, 1], t[:, 0]], 1)


def _two_nearest(stock, xs, ys):
    """The stock lookup's own arithmetic up to its two nearest lanes: their distances and heights."""
    x, y = np.asarray(xs, float)[:, None], np.asarray(ys, float)[:, None]
    dists, zs = [], []
    for a, d in stock.lanes:
        n = np.maximum(d[:, 0] ** 2 + d[:, 1] ** 2, 1e-12)
        u = np.clip(((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) / n, 0., 1.)
        dist2 = (x - a[:, 0] - u * d[:, 0]) ** 2 + (y - a[:, 1] - u * d[:, 1]) ** 2
        i = np.argmin(dist2, axis=1)
        rows = np.arange(len(i))
        dists.append(np.sqrt(dist2[rows, i]))
        zs.append(a[i, 2] + u[rows, i] * d[i, 2])
    dists, zs = np.stack(dists, axis=1), np.stack(zs, axis=1)
    order = np.argsort(dists, axis=1, kind='stable')[:, :2]
    rows = np.arange(len(order))[:, None]
    return dists[rows, order], zs[rows, order]


def _loop_surface(graph_path):
    """The whole-loop surface the server would load: read_model_surface for the road as built; for the rounded
    road the same ways from its lane graph (its whole-loop manifest is written by the runner, not kept here)."""
    from scripts.render_i110_merge_replay import read_model_surface
    surface, _ = read_model_surface(LOOP / 'corridor-manifest.json', LOOP / 'network.net.xml')
    if graph_path != AS_BUILT:
        wanted = set(json.loads((LOOP / 'corridor-manifest.json').read_text(encoding='utf-8'))['lane_graph_ways']
                     ['upstream'])
        graph = json.loads(graph_path.read_text(encoding='utf-8'))
        rounded = {lane['id']: dict(points=[tuple(map(float, p)) for p in lane['pts']])
                   for lane in graph['lanes'] if lane['way'] in wanted}
        assert set(rounded) == set(surface)
        surface = rounded
    return surface


def _circulating():
    return set(json.loads((LOOP / 'manifest.json').read_text(encoding='utf-8'))['circulating_edges'])


def _network_lanes():
    """The loop network's lanes a car circulates on: (name, shape, lane-graph ways) for every lane of a
    circulating way and for every junction lane between two of them (its ways: the two it joins)."""
    root = ET.parse(LOOP / 'network.net.xml').getroot()
    keep = _circulating()
    joins = {c.get('via'): (c.get('from'), c.get('to')) for c in root.findall('connection') if c.get('via')}
    lanes = []
    for edge in root.findall('edge'):
        for lane in edge.findall('lane'):
            if edge.get('function') == 'internal':
                ways = joins.get(lane.get('id'), ())
                if len(ways) != 2 or not set(ways) <= keep:
                    continue
            elif edge.get('id') in keep:
                ways = (edge.get('id'),)
            else:
                continue
            shape = np.array([[float(v) for v in q.split(',')] for q in lane.get('shape').split()])
            if np.hypot(*np.diff(shape[:, :2], axis=0).T).sum() >= 1.:
                lanes.append((lane.get('id'), shape, ways))
    return lanes


def _sweep(level, x, y, hints):
    """`level.heights` in batches (a batch holds every lane segment near every point at once)."""
    return np.concatenate([level.heights(x[k:k + 4000], y[k:k + 4000], hints=hints[k:k + 4000])
                           for k in range(0, len(x), 4000)])


@pytest.mark.skipif(not ADAMS.exists() or not (ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01/'
                                               'la-110-sb-adams-onramp/network.net.xml').exists(),
                    reason='the Adams corridor network is not in this checkout')
def test_adams_corridor_answers_match_the_stock_where_its_two_lanes_are_near_and_level():
    from scripts.render_i110_merge_replay import read_model_surface
    manifest = json.loads(ADAMS.read_text(encoding='utf-8'))
    surface, _ = read_model_surface(ADAMS, ROOT / manifest['network'])
    assert len(surface) == 26
    stock = BatchSurface(surface)
    level = LevelSurface(stock)
    xs, ys = [], []
    for lane in surface.values():
        xyz, left = _along(lane['points'])
        for off in (0., .7, -.7):
            xs.append(xyz[:, 0] + off * left[:, 0])
            ys.append(xyz[:, 1] + off * left[:, 1])
    xs, ys = np.concatenate(xs), np.concatenate(ys)
    expected = stock.heights(xs, ys)
    found = level.heights(xs, ys, hints=expected)
    d2, z2 = _two_nearest(stock, xs, ys)
    same = (d2[:, 1] <= NEAR_M) & (np.abs(z2[:, 1] - z2[:, 0]) <= LEVEL_M)
    assert same.mean() > .95
    assert np.abs(found - expected)[same].max() <= 1e-9         # measured December 10, 2026: exactly 0
    # elsewhere the stock blends in a lane over 5 m away or on another level, which this lookup leaves out
    assert np.abs(found - expected).max() < 5e-3                # measured: 2.8 mm at 0.7 m off a lane centre


@needs_loop
@pytest.mark.parametrize('graph_path', [AS_BUILT, ROUNDED], ids=['as-built', 'rounded'])
def test_on_the_models_own_circulating_lanes_no_sample_is_on_another_level(graph_path):
    surface = _loop_surface(graph_path)
    assert len(surface) == 341
    level, ways = LevelSurface(BatchSurface(surface)), WayHeights(graph_path)
    keep = {int(edge[1:]) for edge in _circulating()}
    graph = json.loads(graph_path.read_text(encoding='utf-8'))
    xyz, left, hint = [], [], []
    for lane in graph['lanes']:
        if lane['way'] in keep:
            p, n = _along(lane['pts'])
            dist, z = ways.nearest(p[:, 0], p[:, 1], [lane['way']])
            assert dist.max() < 1e-6 and np.abs(z - p[:, 2]).max() < 1e-6    # the way's height is the lane's own
            xyz.append(p), left.append(n), hint.append(z)
    xyz, left, hint = np.vstack(xyz), np.vstack(left), np.concatenate(hint)
    assert len(xyz) > 100_000
    for off in OFFSETS_M:
        z = _sweep(level, xyz[:, 0] + off * left[:, 0], xyz[:, 1] + off * left[:, 1], hint)
        error = np.abs(z - xyz[:, 2])
        assert not (error > .5).any(), (off, int((error > .5).sum()), float(error.max()))
        assert error.max() < (1e-3 if off == 0. else .1)        # measured: 0.4 mm, 0.012 m at 0.3 m, 0.041 m at 1 m
    assert level.counts['off_level'] == 0 and level.counts['stock'] == 0
    # the fault this replaces: the stock lookup on a fiftieth of the same samples, 1 m off centre
    k = np.arange(0, len(xyz), 50)
    stock = level.stock.heights(xyz[k, 0] + left[k, 0], xyz[k, 1] + left[k, 1], limit=None)
    assert (np.abs(stock - xyz[k, 2]) > .5).sum() > 0


@needs_loop
@pytest.mark.parametrize('graph_path', [AS_BUILT, ROUNDED], ids=['as-built', 'rounded'])
def test_on_the_loop_networks_lanes_no_sample_is_on_another_level(graph_path):
    """Where cars drive: SUMO's lanes of the loop network (a mean centreline with parallel lanes, up to metres off
    the model's lanes) and its junction lanes, hinted from the lane graph's height on the lane's own ways."""
    level, ways = LevelSurface(BatchSurface(_loop_surface(graph_path))), WayHeights(graph_path)
    xyz, left, hint, dist, lane_of = [], [], [], [], []
    for name, shape, names in _network_lanes():
        p, n = _along(shape)
        d, z = ways.nearest(p[:, 0], p[:, 1], names)
        xyz.append(p), left.append(n), hint.append(z), dist.append(d), lane_of.extend([name] * len(p))
    xyz, left, hint, dist = np.vstack(xyz), np.vstack(left), np.concatenate(hint), np.concatenate(dist)
    lane_of = np.array(lane_of)
    assert len(xyz) > 100_000
    # a few samples lie over 4 m from their own way's centrelines: no hint there, and `need` says so
    far = dist > 4.
    assert far.sum() <= 5 and set(lane_of[far]) <= {'w148356702_0', 'w148356702_1'}
    for k in np.flatnonzero(far):
        assert ways.z(xyz[k, 0], xyz[k, 1], ['w148356702']) is None
        with pytest.raises(ValueError, match=f'spawn on {lane_of[k]}'):
            ways.need(xyz[k, 0], xyz[k, 1], ['w148356702'], f'spawn on {lane_of[k]}')
    xyz, left, hint = xyz[~far], left[~far], hint[~far]
    for off in OFFSETS_M:
        z = _sweep(level, xyz[:, 0] + off * left[:, 0], xyz[:, 1] + off * left[:, 1], hint)      # none raises
        error = np.abs(z - hint)
        assert not (error > .5).any(), (off, int((error > .5).sum()), float(error.max()))
        assert error.max() < .15                                # measured: at most 0.068 m
    assert level.counts['off_level'] == 0 and level.counts['stock'] == 0


@needs_loop
def test_one_call_for_24_cars_is_quick():
    """The server asks for 48 heights (two axle points of 24 cars) on each of 12 ticks a decision."""
    level, ways = LevelSurface(BatchSurface(_loop_surface(AS_BUILT))), WayHeights(AS_BUILT)
    lanes = [lane for lane in _network_lanes() if lane[0][0] == 'w' and len(_along(lane[1])[0]) > 20]
    rng = np.random.default_rng(3)
    xs, ys, hints = [], [], []
    for k in rng.choice(len(lanes), 24, replace=False):
        name, shape, names = lanes[k]
        p, n = _along(shape)
        i = int(rng.integers(2, len(p) - 2))
        z = ways.need(p[i, 0], p[i, 1], names, name)
        for ahead in (1.4, -1.4):                               # along the lane: its left normal turned right
            xs.append(p[i, 0] + ahead * n[i, 1]), ys.append(p[i, 1] - ahead * n[i, 0]), hints.append(z)
    taken = []
    for _ in range(50):
        start = time.perf_counter()
        level.heights(xs, ys, hints=hints)
        taken.append(time.perf_counter() - start)
    assert min(taken) < .003, min(taken)                        # measured: 0.12 ms (stock: 16 to 19 ms)

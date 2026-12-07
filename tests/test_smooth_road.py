"""The rounded LA road for the live physics scene (traffic/smooth_road.py, scripts/build_la_smooth_road.py)."""
import json

import numpy as np
import pytest

from traffic import smooth_road as S

BUILT = S.SMOOTH_DIR / 'build-manifest.json'


def _graph():
    """Two ways of two lanes each, 5 m vertices, a 6% hump starting at the second way's first vertex (J)."""
    def lane(way, k, xs, zs, pred=(), succ=()):
        return dict(id=f'{way}_{k}', way=way, pts=[[x, 3.5 * k, z] for x, z in zip(xs, zs)], pred=list(pred),
                    succ=list(succ))
    x1, x2 = np.arange(-50., 55., 5.), np.arange(50., 155., 5.)
    z1 = np.zeros(len(x1))
    z2 = np.array([0., .3, .6, .6, .6, .35, .1] + [-.15] * 14)
    lanes = []
    for k in range(2):
        lanes.append(lane(1, k, x1, z1, succ=[f'2_{k}']))
        lanes.append(lane(2, k, x2, z2, pred=[f'1_{k}']))
    return dict(lanes=lanes)


def test_profiles_steps_and_nodes():
    g = _graph()
    p, refs = S.chain(g, (1, 2), 1)
    assert len(p) == 41 and refs[20] == (1, 20) and refs[21] == (2, 1)
    s = S.arc(p) - 100.
    steps = S.vertex_steps(s, p[:, 2], S.BREAK_PCT)
    assert [round(b['s']) for b in steps] == [0, 10, 20, 35] and round(steps[0]['step_pct'], 2) == 6.
    assert S.largest_step(s, p[:, 2]) == pytest.approx(6.)
    ns, nz, is_vertex = S.nodes(s, p[:, 2], -30., 70.)
    assert np.diff(ns).max() <= S.NODE_M + 1e-9
    assert set(np.round(s[(s > -30) & (s < 70)], 6)) == set(np.round(ns[is_vertex], 6))
    assert np.allclose(np.interp(ns, s, p[:, 2]), nz)


def test_curvature_limits_round_only_the_breaks():
    s = np.arange(0., 11.)
    z = np.where(s < 5, 0., (s - 5) * .05)            # one 5% break at s = 5
    limits, coef = S.curvature_limits(s, z, 4., [5.])
    bound = 1. / 400.
    assert limits[4] == pytest.approx(bound)          # the triple 4-5-6 (centred on the break) is rounded
    assert limits[0] == pytest.approx(bound) and limits[-1] == pytest.approx(bound)
    own = coef[4] @ z[4:7]
    assert own == pytest.approx(.05)                  # its own bend: 5% over 1 m
    limits_none, _ = S.curvature_limits(s, z, 4., [])
    assert limits_none[4] == pytest.approx(.05)       # not a break: kept as built, never sharpened


def test_clearance_bounds():
    z0 = np.array([7., 7., 7.])
    lower, upper = S.clearance_bounds(z0, [[0.], [.8], [6.8, 13.6]])
    assert lower[0] == pytest.approx(6.4 - 1e-4)       # 7 m above a street: may come down to 6.4 m above it
    assert lower[1] == pytest.approx(.8 + 6.2 - 1e-4)  # 6.2 m now: may not come closer
    assert np.isinf(upper[0]) and upper[2] == pytest.approx(13.6 - 6.4 + 1e-4)
    assert np.isinf(lower[2])                          # 0.2 m apart: side by side, not above or below


def test_smoothed_graph_moves_every_lane_of_a_way_and_mesh_points_follow():
    g = _graph()
    changes = {(2, i): .01 * i for i in range(1, 11)}
    changes[(1, 20)] = .5
    dz = S.way_vertex_dz(g, changes)
    assert dz[2][0] == .5                                    # the shared vertex follows the earlier way
    new = S.smoothed_graph(g, dz)
    lanes = S.lanes_by_id(new)
    for k in range(2):
        z = [p[2] for p in lanes[f'2_{k}']['pts']]
        z0 = [p[2] for p in S.lanes_by_id(g)[f'2_{k}']['pts']]
        assert np.allclose(np.subtract(z, z0), dz[2])
    assert g['lanes'][1]['pts'][3][2] == .6                  # the input is not changed
    line = np.array([[50., 3.5], [55., 3.5], [60., 3.5]])
    assert np.allclose(S.point_dz([[50., 0.], [52.5, 7.], [70., 3.5]], line, np.array([0., .2, .4])), [0., .1, .4])


def test_smoothed_manifest_names_the_new_lane_graph():
    m = dict(lanegraph='highway_usd/la_10_110/lanegraph.json', lanegraph_sha256='a', network_sha256='n')
    out = S.smoothed_manifest(m, 'highway_usd/la_10_110_smooth/lanegraph.json', 'b')
    assert out['lanegraph_sha256'] == 'b' and out['network_sha256'] == 'n'
    assert out['smoothed_from'] == dict(lanegraph='highway_usd/la_10_110/lanegraph.json', lanegraph_sha256='a')
    assert m['lanegraph_sha256'] == 'a'


def test_solve_rounds_a_hump_and_holds_ends_and_clearance():
    pytest.importorskip('scipy')
    g = _graph()
    p, _ = S.chain(g, (1, 2), 1)
    s, z = S.arc(p) - 100., p[:, 2]
    ns, nz0, is_vertex = S.nodes(s, z, -95., 95.)
    held = (ns <= -90.) | (ns >= 90.)
    lower = np.full(len(ns), -np.inf)
    top = (ns >= 10.) & (ns <= 20.)
    lower[top] = nz0[top] - .02                             # something under the hump's top: it may drop 2 cm only
    breaks = [b['s'] for b in S.vertex_steps(s, z, S.BREAK_PCT)]
    nz = S.solve(ns, nz0, 4., breaks, lower=lower, held=held, grade_cap=.09, vertex=is_vertex)
    assert np.allclose(nz[held], nz0[held])
    assert np.all(nz[top] >= lower[top] - 1e-6)
    zv = np.interp(s, ns, nz)                               # read at the vertices only
    inside = (s > -95) & (s < 95)
    assert S.largest_step(s[inside], zv[inside]) < S.largest_step(s[inside], z[inside]) / 2
    assert np.abs(np.diff(nz) / np.diff(ns)).max() <= .09 + 1e-6


def _built():
    if not BUILT.is_file():
        pytest.skip('highway_usd/la_10_110_smooth is not built')
    return json.loads(BUILT.read_text(encoding='utf-8'))


def _built_with_corridors():
    """The build record, where the corridors it names are in this checkout. Their manifests are under outputs/, which
    is not in Git: a clean clone has the built road but not the corridors (CI failed here on every push since a1f212e)."""
    record = _built()
    for cid in record['corridors']:
        if not (S.CORRIDOR_FOLDERS[cid] / cid / 'corridor-manifest.json').is_file():
            pytest.skip(f'the corridor {cid} (outputs/, not in Git) is not in this checkout')
    return record


def test_the_built_road_matches_its_record_and_the_original_is_unchanged():
    record = _built()
    root = S.ROOT
    for rel, digest in record['inputs'].items():
        if (root / rel).is_file():
            assert S.sha256(root / rel) == digest, f'{rel} changed since the build'
    for rel, digest in record['outputs'].items():
        assert S.sha256(S.SMOOTH_DIR / rel) == digest, rel
    assert set(record['corridors']) == set(S.CORRIDOR_FOLDERS)
    for cid, r in record['corridors'].items():
        lo, hi = r['window_m']
        kept = {b['s'] for b in r['breaks_not_rounded']}
        for row in r['corridor_vertex_steps']:        # a step of 2% or more is only a break that could not be rounded
            if abs(row['rounded_step_pct']) >= 2.:     # or one in the held ends of the window
                assert row['s'] in kept or row['s'] <= lo + 5. or row['s'] >= hi - 5., (cid, row)
        ramp_kept = set(r['ramp'].get('ramp_breaks_kept', []))
        for row in r['ramp_vertex_steps']:
            if abs(row['rounded_step_pct']) >= 2.:
                assert row['s'] in ramp_kept or abs(row['model_step_pct']) >= abs(row['rounded_step_pct']), (cid, row)
        assert r['clearance']['worst_margin_m'] >= -1e-3 and r['clearance']['deck_edge_points'] > 0, cid
        if 'off_main_last_40_m' in r['ramp']:          # where the ramp's car crosses onto the main road: no step
            assert r['ramp']['off_main_last_40_m']['rounded'] < .005, cid
    assert record['clearance_all_corridors']['worst_margin_m'] >= -1e-3
    for name, deck in record['deck_check'].items():
        assert deck['deck_found'] == deck['samples'] and deck['largest_difference_m'] < .005, name


def test_the_built_lane_graph_moves_only_the_recorded_ways_heights():
    record = _built_with_corridors()
    old = json.loads((S.MODEL_DIR / 'lanegraph.json').read_text(encoding='utf-8'))
    new = json.loads(S.SMOOTH_LANEGRAPH.read_text(encoding='utf-8'))
    ways_moved = {}
    for cid, r in record['corridors'].items():
        assert set(int(w) for w in r['ways_moved']) <= set(S.corridor(cid).ways), cid
        ways_moved.update(r['ways_moved'])
    moved = {int(w) for w in ways_moved}
    old_lanes, new_lanes = S.lanes_by_id(old), S.lanes_by_id(new)
    assert set(old_lanes) == set(new_lanes)
    for lane_id, lane in old_lanes.items():
        a, b = np.asarray(lane['pts']), np.asarray(new_lanes[lane_id]['pts'])
        assert np.array_equal(a[:, :2], b[:, :2])
        if lane['way'] not in moved:
            assert np.array_equal(a[:, 2], b[:, 2]), lane_id
        else:
            limit = ways_moved[str(lane['way'])]
            d = b[:, 2] - a[:, 2]
            assert d.max() <= limit['largest_raise_m'] + .06 and d.min() >= limit['largest_lowering_m'] - .06


def test_the_corridor_manifest_copies_name_the_rounded_lane_graph():
    record = _built_with_corridors()
    for cid in record['corridors']:
        manifest = json.loads((S.SMOOTH_CORRIDORS / cid / 'corridor-manifest.json').read_text(encoding='utf-8'))
        assert manifest['lanegraph'] == S.SMOOTH_LANEGRAPH.relative_to(S.ROOT).as_posix()
        assert manifest['lanegraph_sha256'] == S.sha256(S.SMOOTH_LANEGRAPH) == record['outputs']['lanegraph.json']
        assert manifest['smoothed_from']['lanegraph_sha256'] == S.sha256(S.MODEL_DIR / 'lanegraph.json')
        assert manifest['network'] == json.loads(S.corridor(cid).manifest.read_text(encoding='utf-8'))['network']
    text = S.SMOOTH_MODEL.read_text(encoding='utf-8')
    assert 'defaultPrim = "World"' in text and '../la_10_110/la_10_110_flat.usdc' in text and 'road_overrides.usda' in text


def test_the_physics_road_option_defaults_to_the_model():
    pytest.importorskip('libsumo')
    from traffic import live_physics, physics_link
    network = S.ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp/network.net.xml'
    model, manifest = live_physics.road_files(None, network, network.parent / 'corridor-manifest.json')
    assert model == S.ROOT / physics_link.ROAD_MODEL and manifest == network.parent / 'corridor-manifest.json'
    assert live_physics.road_files('model', network, 'm.json') == (S.ROOT / physics_link.ROAD_MODEL, S.ROOT.__class__('m.json'))
    if BUILT.is_file():
        for cid in S.CORRIDOR_FOLDERS:
            model, manifest = live_physics.road_files('smooth', S.CORRIDOR_FOLDERS[cid] / cid / 'network.net.xml', None)
            assert model == S.SMOOTH_MODEL
            assert manifest == S.SMOOTH_CORRIDORS / cid / 'corridor-manifest.json'
        assert live_physics.road_folder('smooth') == S.SMOOTH_DIR and live_physics.road_folder('model') is None
    with pytest.raises(FileNotFoundError):
        live_physics.road_files(S.ROOT / 'outputs/no-such-road', network, None)


def test_merge_overlap_puts_the_joining_deck_into_the_main_deck_plane():
    # main deck: level rows across a straight line heading +y at a 5% grade; the joining deck 2 cm low, off to one side
    line = np.array([[0., 0.], [0., 100.]])
    main = np.array([[x, y, .05 * y] for y in np.arange(0., 101., 5.) for x in (-2., 2.)])
    pts = np.array([[1., 40., .05 * 40 - .02], [-5., 60., .05 * 60 - .02], [3., 70., .05 * 70 + .01]])
    dz = S.merge_overlap_dz(pts, main, line, np.ones(3))
    assert np.allclose(pts[:, 2] + dz, .05 * pts[:, 1])
    assert np.allclose(S.merge_overlap_dz(pts, main, line, np.array([0., .5, 1.])), [0., .01, -.01])
    assert np.allclose(S.nearest_dz([[0., 41.], [-4., 59.]], pts[:, :2], dz), dz[:2])


def test_the_built_road_has_no_step_where_the_ramp_deck_overlaps_the_main_deck():
    record = _built()
    overlap = record['corridors']['la-110-sb-adams-onramp'].get('merge_overlap')
    assert overlap is not None and overlap['moved'] > 0
    assert overlap['lower_m'] > -.03 and overlap['raise_m'] < .06


def test_corridor_specs_come_from_the_manifests():
    assert S.corridor_from_manifest(S.ADAMS.manifest, S.ADAMS.merge_overlap, True) == S.ADAMS if \
        S.ADAMS.manifest.is_file() else True
    for cid, folder in S.CORRIDOR_FOLDERS.items():
        path = folder / cid / 'corridor-manifest.json'
        if not path.is_file():
            continue
        c = S.corridor(cid)
        ways = json.loads(path.read_text(encoding='utf-8'))['lane_graph_ways']
        assert c.id == cid and list(c.upstream) == ways['upstream'] and list(c.downstream) == ways['downstream']
        assert [f'{w}_0' for w in c.ramp] == ways['ramp_lanes']
        assert c.ramp_follows_main == (cid == 'la-110-sb-adams-onramp')


def test_a_profile_and_ramp_for_any_corridor():
    g = _graph()
    c = S.Corridor('t', (1,), (2,), (1,), S.ROOT / 'none.json')
    prof = S.corridor_profile(g, c)
    assert prof['s'][prof['junction']] == 0. and prof['refs'][prof['junction']] == (1, 20)
    ramp = S.ramp_profile(g, c)
    assert ramp['s'][-1] == 0. and ramp['s'][0] == pytest.approx(-100.)


def test_solve_follows_a_target_where_it_is_weighted():
    pytest.importorskip('scipy')
    s = np.arange(0., 101., 1.)
    z0 = np.zeros(len(s))
    target = np.where(s >= 60., .5, 0.)              # a ramp to be put .5 m up from 60 m on
    weight = np.where(s >= 60., 100., 1.)
    held = s <= 5.
    z = S.solve(s, z0, 4., [], held=held, target=target, weight=weight)
    assert np.allclose(z[s >= 62.], .5, atol=1e-6) and np.abs(z[s >= 60.] - .5).max() < .01  # eased in at its start
    assert np.allclose(z[held], 0.)
    assert np.abs(np.diff(z, 2)).max() <= 1. / 400. + 1e-6   # within the curvature limit everywhere
    assert np.allclose(S.solve(s, z0, 4., [], held=held), 0.)  # no target: nothing moves


def test_touching_runs_bridge_short_gaps():
    import importlib.util
    spec = importlib.util.spec_from_file_location('build_smooth', S.ROOT / 'scripts/build_la_smooth_road.py')
    b = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(b)
    s = np.array([-200., -190., -180., -150., -100., -90., -80., -70., -50., 0.])
    t = np.array([False, True, True, False, True, True, False, True, False, True])
    assert b.touch_runs(s, t) == [[-190., -180.], [-100., -70.], [0., 0.]]


def test_draw_surface_follows_the_road_the_physics_scene_loads(tmp_path):
    pytest.importorskip('libsumo')
    from traffic import la_live
    g = _graph()
    for lane in g['lanes']:
        for q in lane['pts']:
            q[2] += 2.
    path = tmp_path / 'lanegraph.json'
    path.write_text(json.dumps(g), encoding='utf-8')
    saved = list(la_live._SURFACE)
    try:
        la_live.use_road_surface(path)
        cars = la_live.on_model_road([['a', 20. + 2.3, 0., 2.1, 90.]])
        assert cars[0][3] == pytest.approx(2.)
    finally:
        la_live._SURFACE[:] = saved

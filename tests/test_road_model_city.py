"""The live 3D view's city road model (highway_usd/la_10_110_city, --road-model city) keeps the standard model's
lanes, origin and units, so SUMO's cars drive on the roads it draws. View only: no simulation uses it."""
import json
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
STANDARD = ROOT / 'highway_usd/la_10_110'
CITY = ROOT / 'highway_usd/la_10_110_city'


def root_info(path):
    text = (path / 'la_10_110.usda').read_text(encoding='utf-8')
    fields = ('metersPerUnit', 'upAxis', 'defaultPrim', 'originLatitude', 'originLongitude', 'levelHeight',
              'minClearance', 'lanes', 'spawnPoints', 'despawnPoints', 'simLoops', 'circulatingLanes')
    return {f: re.search(rf'\b{f} = ("?[^"\s]+"?)', text).group(1) for f in fields}


def test_units_origin_and_counts_match():
    assert root_info(CITY) == root_info(STANDARD)


def test_lane_graph_and_signs_are_the_same_files():
    for name in ('layers/lanegraph.usda', 'signs.usda'):
        assert (CITY / name).read_bytes() == (STANDARD / name).read_bytes(), name


def test_lane_graph_json_same_numbers():
    a = json.loads((STANDARD / 'lanegraph.json').read_text(encoding='utf-8-sig'))
    b = json.loads((CITY / 'lanegraph.json').read_text(encoding='utf-8-sig'))
    worst = []

    def walk(x, y):
        if isinstance(x, dict):
            assert x.keys() == y.keys()
            for k in x:
                walk(x[k], y[k])
        elif isinstance(x, list):
            assert len(x) == len(y)
            for p, q in zip(x, y):
                walk(p, q)
        elif isinstance(x, float) or isinstance(y, float):
            worst.append(abs(x - y))
        else:
            assert x == y
    walk(a, b)
    assert max(worst) < 1e-6


def test_every_layer_the_root_names_is_there():
    text = (CITY / 'la_10_110.usda').read_text(encoding='utf-8')
    layers = re.findall(r'@\./([^@]+)@', text)
    assert 'layers/context.usda' in layers and 'layers/roads.usda' in layers
    for name in layers:
        assert (CITY / name).is_file(), name


def test_road_decks_have_the_same_geometry():
    pxr = pytest.importorskip('pxr')
    from pxr import Usd, UsdGeom
    old = Usd.Stage.Open(str(STANDARD / 'layers/roads.usda'))
    new = Usd.Stage.Open(str(CITY / 'layers/roads.usda'))
    decks = 0
    for prim in old.TraverseAll():
        if prim.GetName() not in ('Deck', 'PaintWhite', 'PaintYellow') or not prim.IsA(UsdGeom.Mesh):
            continue
        a, b = UsdGeom.Mesh(prim), UsdGeom.Mesh(new.GetPrimAtPath(prim.GetPath()))
        assert list(a.GetPointsAttr().Get()) == list(b.GetPointsAttr().Get()), prim.GetPath()
        assert list(a.GetFaceVertexIndicesAttr().Get()) == list(b.GetFaceVertexIndicesAttr().Get()), prim.GetPath()
        decks += 1
    assert decks == 153 + 2 * 149
    del pxr


def test_viewer_names_both_models():
    from scripts import live_isaac_viewer as V
    assert V.ROAD_MODELS['standard'] == V.LA_MODEL == STANDARD / 'la_10_110.usda'
    assert V.ROAD_MODELS['city'] == CITY / 'la_10_110.usda'
    assert all(p.is_file() for p in V.ROAD_MODELS.values())

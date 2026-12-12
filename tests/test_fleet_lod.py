"""The live fleet's level of detail by distance (scripts/live_isaac_viewer.Fleet, points mode), with OpenUSD's
Python (usd-core or Isaac's): the nearest cars use the role prototypes as they are, the rest their block-car copies."""
import pytest

pytest.importorskip('pxr')
from pxr import Usd, UsdGeom  # noqa: E402

from scripts import live_isaac_viewer as V  # noqa: E402


@pytest.fixture
def vehicles(tmp_path):
    stage = Usd.Stage.CreateNew(str(tmp_path / 'vehicles.usda'))
    for kind, _ in V.KINDS:
        root = UsdGeom.Xform.Define(stage, f'/Vehicles/{kind}').GetPrim()
        detail = root.GetVariantSets().AddVariantSet('detail')
        for option in ('proxy', 'full'):
            detail.AddVariant(option)
            detail.SetVariantSelection(option)
            with detail.GetVariantEditContext():
                UsdGeom.Cube.Define(stage, f'/Vehicles/{kind}/{option.title()}')
        detail.SetVariantSelection('full')
    stage.GetRootLayer().Save()
    return str(tmp_path / 'vehicles.usda')


def test_nearest_cars_full_the_rest_block_cars(vehicles):
    stage = Usd.Stage.CreateInMemory()
    fleet = V.Fleet(stage, 'points', 10, vehicles, near_cars=2)
    far = stage.GetPrimAtPath('/World/Traffic/Fleet/Prototypes/PolicyFar')
    assert far.GetVariantSets().GetVariantSelection('detail') == 'proxy'
    assert stage.GetPrimAtPath('/World/Traffic/Fleet/Prototypes/PolicyFar/Proxy').IsValid()
    assert stage.GetPrimAtPath('/World/Traffic/Fleet/Prototypes/Policy/Full').IsValid()
    fleet.eye = (0., 0., 50.)
    cars = {f'c{k}': (10. * k, 0., 0., 0., k % 4) for k in range(5)}       # c0 and c1 nearest
    fleet.draw(cars)
    idx = list(fleet.instancer.GetProtoIndicesAttr().Get())
    slot = fleet.slot_of
    n = len(V.KINDS)
    assert [idx[slot[f'c{k}']] for k in range(5)] == [0, 1, 2 + n, 3 + n, 0 + n]
    fleet.eye = (40., 0., 50.)                                              # the camera moves: c3, c4 nearest
    fleet.draw(cars)
    idx = list(fleet.instancer.GetProtoIndicesAttr().Get())
    assert [idx[slot[f'c{k}']] for k in range(5)] == [0 + n, 1 + n, 2 + n, 3, 0]


def test_without_lod_every_car_uses_its_role_prototype(vehicles):
    stage = Usd.Stage.CreateInMemory()
    fleet = V.Fleet(stage, 'points', 4, vehicles)
    fleet.eye = (0., 0., 0.)
    fleet.draw({'a': (0., 0., 0., 0., 3), 'b': (900., 0., 0., 0., 1)})
    assert sorted(fleet.instancer.GetProtoIndicesAttr().Get())[-2:] == [1, 3]
    assert len(fleet.instancer.GetPrototypesRel().GetTargets()) == len(V.KINDS)

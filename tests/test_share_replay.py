"""The share replay's USD layers (scripts/build_share_replay.py), from synthetic frames: no SUMO, no Isaac Sim.
Needs OpenUSD's Python (usd-core in the traffic venv, or Isaac's Python)."""
import gzip
import json
import math

import pytest

pxr = pytest.importorskip('pxr')
from pxr import Usd, UsdGeom  # noqa: E402

from scripts import build_share_replay as B  # noqa: E402


def write_run(folder, share, frames):
    name = f'share-{share:03d}'
    with gzip.open(folder / f'{name}.frames.jsonl.gz', 'wt', encoding='utf-8') as f:
        for frame in frames:
            f.write(json.dumps(frame) + '\n')
    (folder / f'{name}.json').write_text(json.dumps(dict(share=share, seed=1, total=3, hive=share // 50,
                                                         collisions=0)), encoding='utf-8')


def frames_for(share, steps=10):
    """Three cars driving east at 10 m/s; car c leaves the road at step 6; car b asks for a gap from step 4."""
    out = []
    for k in range(steps):
        t = round(.2 * k, 2)
        cars = [['a', 2. * k, 0., 0., 90., 10., 1 if share else 0, 0],
                ['b', 2. * k, 3.5, 0., 90., 10., (2 if k >= 4 else 1) if share >= 50 else 0, 0]]
        if k < 6:
            cars.append(['c', 2. * k, 7., 0., 0., 10., 0, 0])            # heading north
        out.append(dict(t=t, cars=cars, present=len(cars)))
    return out


@pytest.fixture
def replay(tmp_path):
    runs = tmp_path / 'runs'
    runs.mkdir()
    for share in (0, 50, 100):
        write_run(runs, share, frames_for(share))
    path, info = B.build(runs, tmp_path / 'usd')
    return Usd.Stage.Open(str(path)), info


def fleet(stage):
    return UsdGeom.PointInstancer(stage.GetPrimAtPath('/World/Traffic/Replay/Fleet'))


def test_variant_set_holds_one_variant_per_recorded_share(replay):
    stage, info = replay
    prim = stage.GetPrimAtPath('/World/Traffic/Replay')
    vs = prim.GetVariantSets().GetVariantSet(B.VARIANT_SET)
    assert vs.GetVariantNames() == ['share_000', 'share_050', 'share_100']
    assert vs.GetVariantSelection() == 'share_100'                     # the highest share by default
    assert stage.GetTimeCodesPerSecond() == B.TCPS
    assert (stage.GetStartTimeCode(), stage.GetEndTimeCode()) == (0., 18.)
    assert prim.GetCustomDataByKey('share_replay')['runs']['share_050']['hive'] == 1


def test_switching_the_variant_changes_the_roles_drawn(replay):
    stage, _ = replay
    vs = stage.GetPrimAtPath('/World/Traffic/Replay').GetVariantSets().GetVariantSet(B.VARIANT_SET)
    at = Usd.TimeCode(10)                                               # 1.0 s: step 5
    roles = {}
    for name in ('share_000', 'share_050', 'share_100'):
        vs.SetVariantSelection(name)
        roles[name] = list(fleet(stage).GetProtoIndicesAttr().Get(at))
    # slots are the sorted car ids: a, b, c
    assert roles == {'share_000': [0, 0, 0], 'share_050': [1, 2, 0], 'share_100': [1, 2, 0]}
    vs.SetVariantSelection('share_050')
    assert list(fleet(stage).GetProtoIndicesAttr().Get(Usd.TimeCode(4))) == [1, 1, 0]   # b asks from step 4


def test_positions_interpolate_between_samples_and_a_car_off_the_road_is_hidden(replay):
    stage, _ = replay
    f = fleet(stage)
    p = f.GetPositionsAttr().Get(Usd.TimeCode(3))                       # halfway between steps at t 0.2 and 0.4
    assert p[0][0] == pytest.approx(3.)
    assert list(f.GetInvisibleIdsAttr().Get(Usd.TimeCode(10))) == []
    assert list(f.GetInvisibleIdsAttr().Get(Usd.TimeCode(12))) == [2]   # c is gone from step 6 (t 1.2)
    assert f.GetPrototypesRel().GetTargets()[0].name == 'Sumo'
    assert stage.GetPrimAtPath('/World/Traffic/Replay/Fleet/Prototypes/Policy/Beacon').IsValid()


def test_orientation_matches_the_live_viewers_yaw(replay):
    stage, _ = replay
    q = fleet(stage).GetOrientationsAttr().Get(Usd.TimeCode(0))
    east, north = q[0], q[2]                                            # SUMO 90 deg = east = yaw 0
    assert east.GetReal() == pytest.approx(1., abs=1e-3)
    assert north.GetReal() == pytest.approx(math.cos(math.pi / 4), abs=1e-3)
    assert north.GetImaginary()[2] == pytest.approx(math.sin(math.pi / 4), abs=1e-3)

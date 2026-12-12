"""Build the share replay: recorded runs (experiments/record_share_runs.py) as the variants of one OpenUSD variant set.

Hudson, December 11, 2026 ("yes add that to the build"). Live, which cars are hivemind is the simulation's choice and
the share slider asks the traffic server to change it. For the demo or the paper, runs recorded at 0%, 50%, 80% and
100% share are switched instead: one prim, /World/Traffic/Replay, carries the variant set `share`, and each variant
references one run's layer. Switching the variant recomposes one prim, once; nothing is simulated, so a 2,000-car
run plays as smoothly as a 600-car one.

Layers written into --out (pure OpenUSD, no Isaac Sim: runs with usd-core in the traffic venv or Isaac's Python):

    share-replay.usda      the stage to open: /World, /World/Traffic/Replay with the variant set `share`
                           (variants share_000, share_050, ...), timeCodesPerSecond 10 (a time code is 0.1 s of
                           simulated time), start and end time of the shortest run, each run's numbers in customData
    share-P.usdc           one run: /Run/Fleet, a UsdGeom.PointInstancer with one prototype per role (Sumo, Policy,
                           Asking, Helping, the live viewer's KINDS) and time samples of positions, orientations,
                           proto indices and invisible ids. Prototypes reference the vehicles layer.
    replay-vehicles.usda   block cars in the role colours (unless --vehicles names another layer with prims
                           /Vehicles/{Sumo,Policy,Asking,Helping}, such as the live viewer's layers/vehicles.usda,
                           whose `detail` variant set gives the full car)

Per car: one instance slot for the whole run (a car keeps its slot, so USD's interpolation between samples never
blends two cars). A car not on the road in a frame is hidden (invisibleIds) and keeps its last pose. Between samples
USD interpolates positions linearly and orientations by slerp; proto indices and invisible ids hold.

    python scripts/build_share_replay.py --runs outputs/share-replay/la-2000 --out outputs/share-replay/la-2000/usd
Then open share-replay.usda (scripts/live_isaac_viewer.py --replay ..., or any USD viewer) and pick a variant.
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

TCPS = 10.                      # time codes per second: one time code is one 0.1 s SUMO step
HIDDEN_Z = -500.                # where a slot waits before its car first appears (also hidden)
# the live viewer's prototypes, in the order of a frame's role number (scripts/live_isaac_viewer.KINDS)
KINDS = (('Sumo', (.55, .6, .66)), ('Policy', (1., .42, .05)), ('Asking', (.95, .12, .15)), ('Helping', (.15, .85, .4)))
VARIANT_SET = 'share'


def variant_name(share):
    return f'share_{round(share):03d}'


def read_frames(path):
    with gzip.open(path, 'rt', encoding='utf-8') as f:
        for line in f:
            if line.strip():
                yield json.loads(line)


def yaw_quat(angle_deg):
    """SUMO's heading (degrees clockwise from north) as the viewer's yaw quaternion about +z: (real, i, j, k)."""
    yaw = math.radians(90. - angle_deg)
    return math.cos(yaw / 2.), 0., 0., math.sin(yaw / 2.)


def role_index(role):
    role = int(role)
    return role if 0 <= role < len(KINDS) else 1


def write_vehicles(path):
    """Block cars, nose at x = 0 (as the viewer's proxy), coloured by role; a glowing roof plate on hivemind cars."""
    from pxr import Gf, Usd, UsdGeom
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(stage, '/Vehicles')

    def cube(p, centre, size, color):
        c = UsdGeom.Cube.Define(stage, p)
        c.CreateSizeAttr(1.)
        api = UsdGeom.XformCommonAPI(c)
        api.SetTranslate(Gf.Vec3d(*centre))
        api.SetScale(Gf.Vec3f(*size))
        c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        return c
    for kind, color in KINDS:
        UsdGeom.Xform.Define(stage, f'/Vehicles/{kind}')
        cube(f'/Vehicles/{kind}/Body', (-2.3, 0., .62), (4.6, 1.8, .9), color)
        cube(f'/Vehicles/{kind}/Cabin', (-2.5, 0., 1.23), (2.45, 1.52, .55), (.12, .15, .18))
        if kind != 'Sumo':
            cube(f'/Vehicles/{kind}/Beacon', (-2.4, 0., 2.05), (1.5, 1.3, .16), color)
    stage.GetRootLayer().Save()
    return path


def build_run(frames_path, out_path, vehicles_ref):
    """One run's frames -> a layer with /Run/Fleet (PointInstancer, time-sampled). Returns its numbers."""
    import numpy as np
    from pxr import Sdf, Usd, UsdGeom, Vt
    ids = set()
    times = []
    for frame in read_frames(frames_path):
        times.append(float(frame['t']))
        ids.update(c[0] for c in frame['cars'])
    ids = sorted(ids)
    slot = {vid: k for k, vid in enumerate(ids)}
    n = len(ids)
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetTimeCodesPerSecond(TCPS)
    stage.SetStartTimeCode(round(times[0] * TCPS))
    stage.SetEndTimeCode(round(times[-1] * TCPS))
    run = UsdGeom.Xform.Define(stage, '/Run')
    stage.SetDefaultPrim(run.GetPrim())
    fleet = UsdGeom.PointInstancer.Define(stage, '/Run/Fleet')
    protos = []
    for kind, _ in KINDS:
        p = stage.DefinePrim(f'/Run/Fleet/Prototypes/{kind}', 'Xform')
        p.GetReferences().AddReference(vehicles_ref, f'/Vehicles/{kind}')
        protos.append(p.GetPath())
    fleet.CreatePrototypesRel().SetTargets(protos)
    positions = np.zeros((n, 3), np.float32)
    positions[:, 2] = HIDDEN_Z
    quats = np.zeros((n, 4), np.float64)
    quats[:, 0] = 1.
    proto = np.zeros(n, np.int32)
    pos_attr, ori_attr = fleet.CreatePositionsAttr(), fleet.CreateOrientationsAttr()
    idx_attr, inv_attr = fleet.CreateProtoIndicesAttr(), fleet.CreateInvisibleIdsAttr()
    fleet.CreateIdsAttr().Set(Vt.Int64Array(list(range(n))))
    last_proto, last_hidden = None, None
    roles_seen = [0] * len(KINDS)
    on_road_most = 0
    with Sdf.ChangeBlock():
        for frame in read_frames(frames_path):
            code = Usd.TimeCode(round(float(frame['t']) * TCPS))
            seen = np.zeros(n, bool)
            for c in frame['cars']:
                k = slot[c[0]]
                positions[k] = (c[1], c[2], c[3])
                quats[k] = yaw_quat(c[4])
                r = role_index(c[6])
                proto[k] = r
                roles_seen[r] += 1
                seen[k] = True
            on_road_most = max(on_road_most, int(seen.sum()))
            pos_attr.Set(Vt.Vec3fArray.FromNumpy(positions), code)
            ori_attr.Set(quath_array(quats), code)
            if last_proto is None or not np.array_equal(proto, last_proto):
                idx_attr.Set(Vt.IntArray.FromNumpy(proto), code)
                last_proto = proto.copy()
            hidden = np.flatnonzero(~seen)
            if last_hidden is None or not np.array_equal(hidden, last_hidden):
                inv_attr.Set(Vt.Int64Array.FromNumpy(hidden.astype(np.int64)), code)
                last_hidden = hidden
    stage.GetRootLayer().Save()
    return dict(cars=n, frames=len(times), start=times[0], end=times[-1], on_road_most=on_road_most,
                role_car_frames=dict(zip((k for k, _ in KINDS), roles_seen)))


def quath_array(quats):
    """(n, 4) array of (real, i, j, k) -> Vt.QuathArray."""
    from pxr import Gf, Vt
    try:
        import numpy as np
        # Vt's buffer layout for a quaternion is (i, j, k, real)
        return Vt.QuathArray.FromNumpy(np.ascontiguousarray(quats[:, [1, 2, 3, 0]], np.float16))
    except Exception:
        return Vt.QuathArray([Gf.Quath(float(w), float(i), float(j), float(k)) for w, i, j, k in quats])


def build(runs_dir, out_dir, vehicles=None, default=None):
    from pxr import Sdf, Usd, UsdGeom
    runs_dir, out_dir = Path(runs_dir), Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    found = sorted(runs_dir.glob('share-*.frames.jsonl.gz'))
    if not found:
        raise SystemExit(f'No share-*.frames.jsonl.gz in {runs_dir} (experiments/record_share_runs.py writes them)')
    if vehicles is None:
        write_vehicles(out_dir / 'replay-vehicles.usda')
        vehicles_ref = './replay-vehicles.usda'
    else:
        vehicles_ref = str(Path(vehicles).resolve())
    runs = []
    for frames_path in found:
        share = float(re.match(r'share-(\d+)', frames_path.name).group(1))
        name = f'share-{round(share):03d}'
        info = build_run(frames_path, out_dir / f'{name}.usdc', vehicles_ref)
        meta_path = runs_dir / f'{name}.json'
        meta = json.loads(meta_path.read_text(encoding='utf-8')) if meta_path.is_file() else {}
        info.update(share=share, layer=f'./{name}.usdc', **{k: meta[k] for k in
                    ('seed', 'total', 'hive', 'behaviour', 'collisions', 'teleports', 'realtime_factor') if k in meta})
        runs.append(info)
        print(f'{name}: {info["cars"]} cars, {info["frames"]} frames, {info["start"]:.1f}-{info["end"]:.1f} s', flush=True)
    stage = Usd.Stage.CreateNew(str(out_dir / 'share-replay.usda'))
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetTimeCodesPerSecond(TCPS)
    stage.SetStartTimeCode(round(max(r['start'] for r in runs) * TCPS))
    stage.SetEndTimeCode(round(min(r['end'] for r in runs) * TCPS))
    world = UsdGeom.Xform.Define(stage, '/World')
    stage.SetDefaultPrim(world.GetPrim())
    UsdGeom.Xform.Define(stage, '/World/Traffic')
    replay = UsdGeom.Xform.Define(stage, '/World/Traffic/Replay').GetPrim()
    variants = replay.GetVariantSets().AddVariantSet(VARIANT_SET)
    for r in runs:
        variants.AddVariant(variant_name(r['share']))
        variants.SetVariantSelection(variant_name(r['share']))
        with variants.GetVariantEditContext():
            replay.GetReferences().AddReference(r['layer'])
    pick = variant_name(default) if default is not None else variant_name(runs[-1]['share'])
    variants.SetVariantSelection(pick)
    replay.SetCustomDataByKey('share_replay', dict(schema='share_replay_v01', variant_set=VARIANT_SET,
                                                    runs={variant_name(r['share']): {k: v for k, v in r.items()
                                                          if isinstance(v, (int, float, str))} for r in runs}))
    stage.GetRootLayer().Save()
    (out_dir / 'share-replay.json').write_text(json.dumps(dict(variant_set=VARIANT_SET, default=pick, runs=runs),
                                                          indent=1) + '\n', encoding='utf-8')
    return out_dir / 'share-replay.usda', runs


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--runs', required=True, help='the folder experiments/record_share_runs.py wrote')
    ap.add_argument('--out', required=True)
    ap.add_argument('--vehicles', help='a vehicles layer with /Vehicles/{Sumo,Policy,Asking,Helping} (default: block cars)')
    ap.add_argument('--default', type=float, help='the share selected when the stage opens (default: the highest)')
    a = ap.parse_args(argv)
    path, runs = build(a.runs, a.out, a.vehicles, a.default)
    print(f'{path}: variant set {VARIANT_SET!r} with {", ".join(variant_name(r["share"]) for r in runs)}')


if __name__ == '__main__':
    main()

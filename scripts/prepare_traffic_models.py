"""Prepare the human-driven traffic models for the live viewer from the local vehicle pack. Local assets only.

The pack (one `vehicles.usd` holding every model, a friend's copy; author and licence are not recorded in the file)
is NOT in the repository and must never be: this script reads it where it lies and writes one small file per model
under `vehicles/sim_ready/traffic-pack/<version>/` of the maintainer's checkout, a folder git ignores. Nothing here
copies a pack asset into a tracked path. scripts/live_isaac_viewer.py draws the SUMO (human) cars with these models
when the folder's manifest.json is there, and as it always did when it is not.

Each model is written in the frame the viewer's car poses use, the one the prepared Americano has: metres, Z up,
+X forward, the nose at x = 0, the lateral middle at y = 0, the tyres on z = 0. Which end is the front is read from
the model's own wheel names (front against back/rear).

The pack's textures did not come with it (they point at an art server), so each body is one mesh with one material:
the script binds a plain paint to the body, a dark tyre to the wheels and an opaque dark glass to the windows. The
viewer gives each car its paint colour by overriding that one paint, so lights, trim and plates take the paint too.

Models are only those near the length SUMO simulates (4.8 m, highway_v05_demand.LENGTH): the pack's semi tractor
(7.6 m), bus and trailers would be drawn over the car behind them.

Run with any Python that has OpenUSD (`pxr`), in isolated mode because the pack is a downloaded file:

    runtimes/simready-validation/venv/Scripts/python.exe -I scripts/prepare_traffic_models.py
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

MAINTAINER = Path(r'C:\Users\hudso\Documents\highwaysim')
PACK = 'vehicles/sim_ready/americano-i7-ev/source/vehicles.usd'
OUT = 'vehicles/sim_ready/traffic-pack/v01'
LOT = '/Root/vehicles/Vehicle_Group_Parking_Lot_01/'

# Paints for human cars. None is near the role colours the viewer marks the policy's cars with (orange, red for
# asking, green for helping), so a far-off human car is not read as one of ours.
PALETTE = dict(white=(.85, .85, .83), silver=(.55, .57, .6), graphite=(.12, .13, .15), black=(.02, .02, .025),
               blue=(.02, .08, .4), sky=(.2, .45, .75), sand=(.55, .42, .25), burgundy=(.22, .01, .04),
               teal=(.02, .3, .32))
# name, prim in the pack, what it is, paints, share of human cars (relative)
MODELS = (
    ('MonarchM3', '/Root/vehicles/sm_MonarchM3_a1_1', 'sedan', ('white', 'black', 'blue', 'burgundy'), 4),
    ('Rhino', LOT + 'sm_Rhino_a1_09', 'SUV', ('graphite', 'silver', 'burgundy', 'white'), 4),
    ('JumpyG', '/Root/vehicles/sm_JumpyG_a1_1', 'minivan', ('sky', 'sand', 'white', 'teal'), 3),
    ('Kuruma', LOT + 'sm_Kuruma_a1_04', 'hatchback', ('silver', 'blue', 'black', 'sand'), 4),
    ('MailTruck', '/Root/vehicles/sm_MailTruck_a1_03', 'delivery van', ('white', 'sky', 'graphite', 'teal'), 1),
)


def prepare(pack, out, name, path):
    """One model -> out/<name>.usdc. Returns its size and triangle count."""
    import numpy as np
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, '/Model').GetPrim()
    stage.SetDefaultPrim(root)
    Usd.ModelAPI(root).SetKind('component')
    geo = UsdGeom.Xform.Define(stage, '/Model/Geo').GetPrim()
    geo.GetReferences().AddReference(str(pack), path)
    geo.SetInstanceable(False)
    while True:                                       # the pack instances its models; overrides need plain prims
        nested = [p for p in Usd.PrimRange(geo) if p.IsInstance()]
        if not nested:
            break
        for p in nested:
            p.SetInstanceable(False)
    order = geo.GetAttribute('xformOpOrder')
    (order if order else geo.CreateAttribute('xformOpOrder', Sdf.ValueTypeNames.TokenArray)).Set([])

    def bounds(prim):
        r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render']).ComputeWorldBound(prim).ComputeAlignedRange()
        return np.array(r.GetMin()), np.array(r.GetMax())

    lo, hi = bounds(geo)
    axis = 0 if hi[0] - lo[0] >= hi[1] - lo[1] else 1
    ends = dict(front=[], rear=[])
    meshes = [p for p in Usd.PrimRange(geo) if p.IsA(UsdGeom.Mesh)]
    for p in meshes:
        n = p.GetName().lower()
        if 'wheel' in n or 'brake' in n:
            end = 'front' if 'front' in n else 'rear' if ('back' in n or 'rear' in n) else None
            if end:
                a, b = bounds(p)
                ends[end].append((a[axis] + b[axis]) / 2.)
    if not ends['front'] or not ends['rear']:
        raise ValueError(f'{name}: no front and rear wheel names to tell the front by')
    forward = 1. if np.mean(ends['front']) > np.mean(ends['rear']) else -1.
    turn = (0. if forward > 0 else 180.) if axis == 0 else (-90. if forward > 0 else 90.)
    scale = UsdGeom.GetStageMetersPerUnit(Usd.Stage.Open(str(pack), Usd.Stage.LoadNone))
    x = UsdGeom.Xformable(geo)
    x.ClearXformOpOrder()
    place = x.AddTranslateOp(opSuffix='place')
    x.AddRotateZOp(opSuffix='place').Set(turn)
    x.AddScaleOp(opSuffix='place').Set(Gf.Vec3f(scale, scale, scale))
    lo, hi = bounds(geo)
    place.Set(Gf.Vec3d(-hi[0], -(lo[1] + hi[1]) / 2., -lo[2]))

    def look(tag, color, metallic, rough, coat):
        m = UsdShade.Material.Define(stage, f'/Model/Looks/{tag}')
        s = UsdShade.Shader.Define(stage, f'/Model/Looks/{tag}/Shader')
        s.CreateIdAttr('UsdPreviewSurface')
        s.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        s.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
        s.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(rough)
        s.CreateInput('clearcoat', Sdf.ValueTypeNames.Float).Set(coat)
        s.CreateInput('clearcoatRoughness', Sdf.ValueTypeNames.Float).Set(.05)
        m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(), 'surface')
        return m

    paint = look('Paint', PALETTE['silver'], .15, .35, 1.)      # the viewer overrides this colour per car
    tyre = look('Tyre', (.03, .03, .03), 0., .7, 0.)
    brake = look('Brake', (.25, .25, .27), .8, .4, 0.)
    glass = look('Glass', (.015, .02, .025), 0., .05, 1.)
    triangles, old = 0, set()
    for p in meshes:
        counts = p.GetAttribute('faceVertexCounts').Get()
        triangles += int(np.maximum(np.asarray(counts) - 2, 0).sum()) if counts is not None and len(counts) else 0
        bound = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
        if bound:
            old.add(bound.GetPath())
        n, was = p.GetName().lower(), (bound.GetPath().name.lower() if bound else '')
        new = glass if 'glass' in was or 'glass' in n else tyre if 'wheel' in n else brake if 'brake' in n else paint
        UsdShade.MaterialBindingAPI.Apply(p).Bind(new, UsdShade.Tokens.strongerThanDescendants)
    for path_ in old:                                 # the pack's materials name textures that are not there
        stage.GetPrimAtPath(path_).SetActive(False)
    lo, hi = bounds(geo)
    out.mkdir(parents=True, exist_ok=True)
    stage.Flatten().Export(str(out / f'{name}.usdc'))
    check = Usd.Stage.Open(str(out / f'{name}.usdc'))
    missing = [str(a.GetPath()) for p in check.Traverse() for a in p.GetAttributes()
               if a.GetTypeName() == Sdf.ValueTypeNames.Asset and a.Get() and a.Get().path and not a.Get().resolvedPath]
    if check.GetCompositionErrors() or check.GetRootLayer().GetExternalReferences() or missing:
        raise ValueError(f'{name}: the written file is not self-contained: {missing[:3]}')
    size = [round(float(hi[i] - lo[i]), 3) for i in range(3)]
    if not (abs(hi[0]) < 1e-3 and abs(lo[1] + hi[1]) < 1e-3 and abs(lo[2]) < 1e-3):
        raise ValueError(f'{name}: not placed nose at 0, centred, on the ground: {lo} {hi}')
    return dict(file=f'{name}.usdc', length_m=size[0], width_m=size[1], height_m=size[2], triangles=triangles,
                turned_deg=turn, meshes=len(meshes))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--pack', type=Path, default=MAINTAINER / PACK)
    parser.add_argument('--out', type=Path, default=MAINTAINER / OUT)
    args = parser.parse_args()
    import subprocess
    out = args.out.resolve()
    ignored = subprocess.run(['git', 'check-ignore', '-q', str(out / 'x.usdc')], cwd=str(out.parent.parent.parent
                             if out.parent.parent.parent.is_dir() else MAINTAINER)).returncode == 0
    if not ignored:
        raise SystemExit(f'{out} is not ignored by git; pack assets must stay out of the repository')
    models = []
    for name, path, kind, paints, weight in MODELS:
        row = dict(name=name, kind=kind, weight=weight, paints={p: PALETTE[p] for p in paints},
                   **prepare(args.pack.resolve(), out, name, path))
        models.append(row)
        print(json.dumps(row), flush=True)
    manifest = dict(version=1, frame='metres, Z up, +X forward, nose at x=0, centred on y=0, tyres on z=0',
                    source='local vehicle pack (vehicles.usd); author and licence not recorded in the file; '
                           'local use only, never commit or publish', sumo_length_m=4.8, models=models)
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=1), encoding='utf-8')
    print('wrote', out / 'manifest.json')


if __name__ == '__main__':
    main()

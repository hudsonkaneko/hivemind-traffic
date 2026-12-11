"""Road files for the whole-loop physics test: which road model and which surface manifest the physics server
(scripts/live_physics_loop_server.py) is given for the loop network (outputs/live-loop/la-sandbox-net-01).

The server reads road heights from the lane graph a "corridor manifest" names, after checking that the manifest
belongs to the network (scripts/render_i110_merge_replay.read_model_surface). For the road as built that manifest
exists beside the loop network (traffic/la_sandbox.road_model_manifest wrote it: every way of the model). For the
rounded copy of the road (highway_usd/la_10_110_smooth, slope breaks rounded at the four ramp corridors only) no
whole-loop manifest exists: the copy's folder holds manifests for the four ramp corridors. smooth_manifest() writes
the missing one: the as-built manifest with the rounded lane graph and its digest in place of the as-built one, the
change traffic/smooth_road.smoothed_manifest makes for a corridor. It is a JSON file under outputs/ and nothing else:
no road is built, Isaac Sim is not needed, and nothing is written under highway_usd/.

    python -m traffic.loop_physics_road       # write the rounded road's manifest, check both, print what was found

traffic/live_physics.road_files cannot be used for the loop (it looks for the manifest inside the rounded copy's
folder); road_files() here is its counterpart for the loop network. Plain Python, numpy only.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

from traffic import physics_link, smooth_road

ROOT = Path(__file__).resolve().parents[1]

NETWORK = 'outputs/live-loop/la-sandbox-net-01/network.net.xml'      # traffic/la_sandbox.SANDBOX_DIR
OUT_DIR = 'outputs/learned-driver/physics-loop/road'


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def as_built_manifest(network=None):
    """The whole-loop manifest for the road as built: beside the network, checked to belong to it."""
    network = Path(network) if network else ROOT / NETWORK
    path = network.parent / 'corridor-manifest.json'
    if not path.is_file():
        raise FileNotFoundError(f'{path} is missing (traffic/la_sandbox.road_model_manifest writes it)')
    if json.loads(path.read_text(encoding='utf-8')).get('network_sha256') != sha256(network):
        raise ValueError(f'{path} belongs to a different network than {network}')
    return path


def smooth_manifest(out_dir=None, network=None):
    """Write the whole-loop manifest for the rounded road and return its path: <out_dir>/<network folder>-smooth-
    manifest.json, default folder outputs/learned-driver/physics-loop/road. Written again only when it would differ."""
    network = Path(network) if network else ROOT / NETWORK
    out_dir = (Path(out_dir) if out_dir else ROOT / OUT_DIR).resolve()
    if not out_dir.is_relative_to(ROOT / 'outputs'):
        raise ValueError('The manifest is written under outputs/ only')
    source = as_built_manifest(network)
    manifest = json.loads(source.read_text(encoding='utf-8'))
    as_built = smooth_road.MODEL_DIR / 'lanegraph.json'
    named = (ROOT / manifest['lanegraph']).resolve()
    if named != as_built.resolve() or manifest['lanegraph_sha256'] != sha256(as_built):
        raise ValueError(f'{source} does not name the lane graph of the road as built, unchanged')
    rounded = smooth_road.SMOOTH_LANEGRAPH
    out = smooth_road.smoothed_manifest(manifest, rounded.relative_to(ROOT).as_posix(), sha256(rounded))
    out['smoothed_by'] = 'traffic/loop_physics_road.smooth_manifest: the lane graph named, nothing else'
    source = source.resolve()
    out['source_manifest'] = dict(sha256=sha256(source), path=source.relative_to(ROOT).as_posix()
                                  if source.is_relative_to(ROOT) else str(source))
    text = json.dumps(out, indent=1) + '\n'
    path = out_dir / f'{network.parent.name}-smooth-manifest.json'
    if not path.is_file() or path.read_text(encoding='utf-8') != text:
        out_dir.mkdir(parents=True, exist_ok=True)
        with open(path, 'w', encoding='utf-8', newline='\n') as handle:
            handle.write(text)
    return path


def road_files(road, network=None, out_dir=None):
    """(road model, surface manifest) for the loop network. 'smooth': the rounded copy and the manifest written by
    smooth_manifest. 'model': the LA model as built and the manifest beside the network."""
    if road == 'smooth':
        return smooth_road.SMOOTH_MODEL, smooth_manifest(out_dir, network)
    if road == 'model':
        return ROOT / physics_link.ROAD_MODEL, as_built_manifest(network)
    raise ValueError(f"road: 'smooth' or 'model', not {road!r}")


def check(out_dir=None, network=None):
    """Offline check of both manifests with the server's own reader: each must pass it against the loop network and
    give the same lanes, every lane of the lane graph. Returns what was found; raises where that does not hold."""
    from scripts.render_i110_merge_replay import read_model_surface
    network = Path(network) if network else ROOT / NETWORK
    found, surfaces = dict(network=str(network), network_sha256=sha256(network)), {}
    for road in ('model', 'smooth'):
        model, manifest = road_files(road, network, out_dir)
        surfaces[road], info = read_model_surface(manifest, network)
        graph = json.loads(Path(info['lanegraph']).read_text(encoding='utf-8'))
        found[road] = dict(road_model=str(model), road_model_present=model.is_file(), manifest=str(manifest),
                           manifest_network_sha256=json.loads(manifest.read_text(encoding='utf-8'))['network_sha256'],
                           lanegraph=info['lanegraph'], lanegraph_sha256=info['lanegraph_sha256'],
                           lanes=len(surfaces[road]), lanes_in_lanegraph=len(graph['lanes']))
        if len(surfaces[road]) != len(graph['lanes']) or not model.is_file():
            raise ValueError(f'{road}: {found[road]}')
    a, b = surfaces['model'], surfaces['smooth']
    if sorted(a) != sorted(b) or any(len(a[k]['points']) != len(b[k]['points']) for k in a):
        raise ValueError('The rounded lane graph does not have the lanes and points of the road as built')
    plan = max(max(abs(p[0] - q[0]), abs(p[1] - q[1])) for k in a for p, q in zip(a[k]['points'], b[k]['points']))
    moved = {k: max(abs(p[2] - q[2]) for p, q in zip(a[k]['points'], b[k]['points'])) for k in a}
    moved = {k: v for k, v in moved.items() if v > 0.}
    found['rounded_against_as_built'] = dict(largest_plan_move_m=plan, lanes_with_a_height_change=len(moved),
                                             ways_with_a_height_change=len({k.rsplit('_', 1)[0] for k in moved}),
                                             largest_height_change_m=max(moved.values(), default=0.))
    if plan > 1e-6:
        raise ValueError(f'The rounded lane graph moved a lane {plan:.3f} m in plan')
    return found


if __name__ == '__main__':
    print(json.dumps(check(), indent=1))

"""Build SUMO merge corridors on the LA I-10 / I-110 model's roads plus an acceleration lane (layout v3).

Plan v16's decision v16-2 option B, planned in documentation/highway-merge-accel-lane-plan.md (step A1) and
started with the user's "Yes, start A0-A2" (decision v16-11, November 30, 2026). Today's corridors
(scripts/build_la_10_110_corridors_exact.py, layout v2) plus one lane, so the road is the only difference:

- the three CA-110 through lanes (centerlines, 3.66 m width, deck height) and the model's speed limits (29.1 m/s
  mainline, 20.1 m/s ramp), taken from the model's lane graph exactly as layout v2 takes them;
- the model's on-ramp centerline, unchanged, up to where it is one lane width (3.66 m) right of the right lane's
  centerline: about 12.5 m before the model's merge point northbound and 35.1 m southbound (step A0);
- from there, an acceleration lane parallel to the right lane and 3.66 m to its right, at the mainline's speed
  limit, ending at a lane drop at ACCEL_END_M past the model's merge point. Step A0 fixed that end from the
  model's decks (documentation/evidence/v16-accel-lane/a0-measure.md): the lane, the model's own 2.40 m right
  shoulder and 0.60 m barrier, and then a 300 ft (91.44 m) taper all fit before the next roadway. SUMO has no
  taper, so its lane ends where the taper would start;
- no yield line: the ramp runs straight into the acceleration lane on a plain link, and ramp cars merge by
  changing lanes, as on round 18's networks (scripts/build_la_10_110_corridors.py).

The layout is the environments' corridor layout (traffic/highway_v05_demand.py), as round 18's:

    sb1 (3 through lanes) -> n1 -> sb2, sb3 (4 lanes; lane 0 is the acceleration lane)
    -> n3 (the acceleration lane ends) -> sb4, sb5 (3 lanes)
    mlk_on (the ramp) -> n1 -> sb2 lane 0

Today's networks, the 3D model and every recorded result are unchanged. No traffic is run here.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts import build_la_10_110_corridors as v1  # noqa: E402
from scripts import build_la_10_110_corridors_exact as exact  # noqa: E402

GEOMETRY_VERSION = 'la_10_110_corridor_v3_accel_lane'
SITES = v1.SITES
EVIDENCE = 'documentation/evidence/v16-accel-lane/a0-measure.md'
# Step A0: where the acceleration lane's full width ends, in metres past the model's merge point (the start of the
# merge way), so that the lane, the model's 2.40 m right shoulder and 0.60 m barrier and a 91.44 m taper fit.
ACCEL_END_M = {'la-110-nb-pasadena-onramp': 153.6, 'la-110-sb-adams-onramp': 110.6}
TAPER_M = 91.44            # 300 ft: in the 3D model only (step A4); SUMO's lane ends where it would start
MAX_RAMP_SNAP_M = .05      # the model ramp's crossing point against the acceleration lane's start
MAX_ACCEL_OFFSET_ERROR_M = .05
# n2 and n4 only continue the road. Where the road is straight there, netconvert gives them a zero-length junction
# (a lane of two equal points, as round 18's southbound n4), which traffic/road_grade.py cannot profile. Both get
# an explicit junction this deep along the road, the depth netconvert computed at today's networks' n2 to n4.
CONTINUATION_DEPTH_M = .32


def _station_offset(reference, points):
    """Station along the reference line and offset to its right (metres) of each (x, y) point."""
    a = reference[:-1, :2]
    d = reference[1:, :2] - a
    seg2 = np.maximum((d * d).sum(1), 1e-12)
    s0 = v1.arclength(reference)[:-1]
    out = []
    for p in np.asarray(points, float)[:, :2]:
        u = np.clip(((p - a) * d).sum(1) / seg2, 0., 1.)
        distance = np.linalg.norm(p - (a + u[:, None] * d), axis=1)
        i = int(distance.argmin())
        cross = d[i, 0] * (p[1] - a[i, 1]) - d[i, 1] * (p[0] - a[i, 0])
        out.append((s0[i] + u[i] * np.sqrt(seg2[i]), -distance[i] if cross > 0 else distance[i]))
    return np.asarray(out)


def accel_start(lanes, site, reference):
    """Where the model's ramp centerline is one lane width right of the right lane's centerline.

    Returns the reference station there, the model ramp cut at that point (its last point moved onto the
    acceleration lane's start, by at most MAX_RAMP_SNAP_M across the road), the distance moved across the road
    and in height, the ramp length at the cut and the model ramp's point there.
    """
    ramp = v1.join([v1.lane_of(lanes, *lane.rsplit('_', 1))['pts'] for lane in site['ramp_lanes']])
    s = v1.arclength(ramp)
    tail = np.arange(max(0., s[-1] - 150.), s[-1], .05)
    points = np.column_stack([np.interp(tail, s, ramp[:, j]) for j in range(3)])
    station, offset = _station_offset(reference, points).T
    outside = np.flatnonzero(offset >= v1.LANE_WIDTH)
    if not len(outside) or outside[-1] + 1 >= len(tail):
        raise ValueError('The model ramp does not cross one lane width from the right lane')
    k = int(outside[-1])
    f = (offset[k] - v1.LANE_WIDTH) / (offset[k] - offset[k + 1])
    cut = tail[k] + f * (tail[k + 1] - tail[k])
    start = float(station[k] + f * (station[k + 1] - station[k]))
    keep = ramp[s < cut - 1e-6]
    crossing = np.array([np.interp(cut, s, ramp[:, j]) for j in range(3)])
    lane_start = v1.lane_shape(reference, np.array([start]), -v1.LANE_WIDTH)[0]
    snap = float(np.linalg.norm(lane_start[:2] - crossing[:2]))
    if snap > MAX_RAMP_SNAP_M:
        raise ValueError(f'The model ramp crosses {snap:.3f} m from the acceleration lane start')
    return start, np.vstack([keep, lane_start]), snap, float(lane_start[2] - crossing[2]), float(cut), crossing


def continuation_shape(reference, station, n, accel):
    """A closed rectangle across the road, CONTINUATION_DEPTH_M deep, centred on the station."""
    half = CONTINUATION_DEPTH_M / 2
    right = -(accel + .5) * v1.LANE_WIDTH
    left = (n - .5) * v1.LANE_WIDTH
    a, b = np.array([station - half]), np.array([station + half])
    corners = [v1.lane_shape(reference, s, o)[0] for s, o in ((a, right), (b, right), (b, left), (a, left), (a, right))]
    return np.asarray(corners)


def plain_xml(lanes, ident):
    site = SITES[ident]
    n = site['through_lanes']
    reference, gore, total = exact.site_geometry(lanes, site)
    start = gore - site['upstream_m']
    lane_start, ramp, snap, snap_dz, ramp_cut, crossing = accel_start(lanes, site, reference)
    lane_end = gore + ACCEL_END_M[ident]
    if not (start < lane_start < gore < lane_end and total - lane_end >= 2 * 21.):
        raise ValueError('The acceleration lane does not fit the corridor')
    stops = [start, lane_start, (lane_start + lane_end) / 2, lane_end, (lane_end + total) / 2, total]
    main_speed, ramp_speed = exact.model_speeds(lanes, site)
    nodes, edges, connections = ET.Element('nodes'), ET.Element('edges'), ET.Element('connections')
    shapes = {}
    for index, station in enumerate(stops):
        offset = (n - 1) / 2 * v1.LANE_WIDTH - (v1.LANE_WIDTH / 2 if 1 <= index <= 3 else 0.)
        point = v1.lane_shape(reference, np.array([station]), offset)[0]
        node = ET.SubElement(nodes, 'node', id=f'n{index}', x=f'{point[0]:.3f}', y=f'{point[1]:.3f}',
                             z=f'{point[2]:.3f}', type='priority' if 0 < index < 5 else 'dead_end')
        if index in (2, 4):
            node.set('shape', v1.shape_text(continuation_shape(reference, station, n, index == 2)))
    for index in range(1, 6):
        accel = index in (2, 3)
        count = n + accel
        stations = v1.stations_between(stops[index - 1], stops[index])
        centre = (n - 1) / 2 * v1.LANE_WIDTH - (v1.LANE_WIDTH / 2 if accel else 0.)
        edge = ET.SubElement(edges, 'edge', {'id': f'sb{index}', 'from': f'n{index-1}', 'to': f'n{index}',
            'numLanes': str(count), 'speed': f'{main_speed}', 'priority': '3', 'width': f'{v1.LANE_WIDTH}',
            'spreadType': 'center', 'shape': v1.shape_text(v1.lane_shape(reference, stations, centre))})
        for sumo_index in range(count):                 # SUMO index 0 is the rightmost lane
            through = sumo_index - accel                # -1 is the acceleration lane, right of the right lane
            shape = v1.lane_shape(reference, stations, through * v1.LANE_WIDTH)
            shapes[f'sb{index}_{sumo_index}'] = shape
            ET.SubElement(edge, 'lane', index=str(sumo_index), shape=v1.shape_text(shape), width=f'{v1.LANE_WIDTH}')
    ET.SubElement(nodes, 'node', id='ramp_start', x=f'{ramp[0][0]:.3f}', y=f'{ramp[0][1]:.3f}',
                  z=f'{ramp[0][2]:.3f}', type='dead_end')
    ramp_edge = ET.SubElement(edges, 'edge', {'id': 'mlk_on', 'from': 'ramp_start', 'to': 'n1', 'numLanes': '1',
        'speed': f'{ramp_speed}', 'priority': '2', 'width': f'{v1.LANE_WIDTH}', 'spreadType': 'center',
        'shape': v1.shape_text(ramp)})
    ET.SubElement(ramp_edge, 'lane', index='0', shape=v1.shape_text(ramp), width=f'{v1.LANE_WIDTH}')
    shapes['mlk_on_0'] = ramp

    def connect(a, b, x, y):
        ET.SubElement(connections, 'connection', {'from': a, 'to': b, 'fromLane': str(x), 'toLane': str(y)})
    for lane in range(n):
        connect('sb1', 'sb2', lane, lane + 1)
    connect('mlk_on', 'sb2', 0, 0)                      # a plain link: no yield line
    for lane in range(n + 1):
        connect('sb2', 'sb3', lane, lane)
    for lane in range(1, n + 1):                        # the acceleration lane (sb3 lane 0) ends at n3
        connect('sb3', 'sb4', lane, lane - 1)
    for lane in range(n):
        connect('sb4', 'sb5', lane, lane)
    model_ramp = v1.join([v1.lane_of(lanes, *lane.rsplit('_', 1))['pts'] for lane in site['ramp_lanes']])
    layout = dict(stations_m=[float(s - start) for s in stops], upstream_m=site['upstream_m'],
                  accel_start_m=float(lane_start - gore), accel_end_m=float(lane_end - gore),
                  auxiliary_length_m=float(lane_end - lane_start), accel_taper_m_3d_only=TAPER_M,
                  corridor_length_m=float(total - start), downstream_m=float(total - gore),
                  ramp_length_m=float(v1.arclength(ramp)[-1]), model_ramp_length_m=float(v1.arclength(model_ramp)[-1]),
                  model_ramp_cut_m=ramp_cut, ramp_snap_m=snap, ramp_snap_dz_m=snap_dz, mainline_speed_m_s=main_speed,
                  ramp_speed_m_s=ramp_speed)
    return nodes, edges, connections, layout, shapes, reference, (model_ramp, ramp_cut, crossing)


def validate(network_path, lanes, ident, ramp_parts):
    """Compiled checks: round 18's layout checks, no yield link, the model's speeds, the ramp against the model's
    up to the cut, the acceleration lane one lane width right of the right lane, and the lane drop."""
    site = SITES[ident]
    n = site['through_lanes']
    model_ramp, ramp_cut, crossing = ramp_parts
    checks = v1.validate(network_path, lanes, ident)
    passed_v1 = checks.pop('passed')
    root = ET.parse(network_path).getroot()
    plain = [c for c in root.findall('connection') if not c.get('from').startswith(':')]
    link = next(c for c in plain if c.get('from') == 'mlk_on')
    lane_elements = {lane.get('id'): lane for lane in root.findall('./edge/lane')}
    main_speed, ramp_speed = exact.model_speeds(lanes, site)
    edges = {e.get('id'): e for e in root.findall('edge') if e.get('function') != 'internal'}
    speeds = {lane.get('id'): float(lane.get('speed')) for e in edges.values() for lane in e.findall('lane')}
    speed_ok = all(abs(v - (ramp_speed if k == 'mlk_on_0' else main_speed)) < 1e-6 for k, v in speeds.items())
    s = v1.arclength(model_ramp)
    model_part = np.vstack([model_ramp[s < ramp_cut - 1e-6], crossing]).tolist()   # the model ramp up to the cut
    ramp_deviation = max((v1.point_to_polyline(p, model_part) for p in v1._shape(lane_elements['mlk_on_0'])[1:-1]),
                         default=0.)
    offsets = []
    for edge in ('sb2', 'sb3'):
        right_lane = [list(p) for p in v1._shape(lane_elements[f'{edge}_1'])]
        offsets += [v1.point_to_polyline(p, right_lane) for p in v1._shape(lane_elements[f'{edge}_0'])[1:-1]]
    ends = [c for c in plain if c.get('from') == 'sb3' and c.get('fromLane') == '0']
    accel_length = sum(float(lane_elements[k].get('length')) for k in ('sb2_0', 'sb3_0'))
    degenerate = sorted(k for k, lane in lane_elements.items()
                        if len({(round(x, 4), round(y, 4)) for x, y in v1._shape(lane)}) < 2)
    continuation = {k: float(lane.get('length')) for k, lane in lane_elements.items()
                    if k.startswith((':n2_', ':n4_'))}
    checks.update(round18_layout_checks=passed_v1, ramp_link_state=link.get('state'),
                  ramp_link_visibility=link.get('visibility'), model_speeds=speed_ok,
                  max_ramp_deviation_m=ramp_deviation,
                  accel_offset_m=[min(offsets), max(offsets)], accel_lane_drop=not ends,
                  accel_lane_compiled_m=accel_length, degenerate_lanes=degenerate,
                  continuation_lane_m=[min(continuation.values()), max(continuation.values())])
    checks['passed'] = bool(passed_v1 and link.get('state') == 'M' and link.get('visibility') is None and speed_ok
                            and ramp_deviation <= exact.MAX_RAMP_DEVIATION_M and not ends and not degenerate
                            and max(abs(o - v1.LANE_WIDTH) for o in offsets) <= MAX_ACCEL_OFFSET_ERROR_M)
    return checks


def build(output, ident, lanegraph=None):
    output = Path(output).resolve()
    if not output.is_relative_to(ROOT / 'outputs') or output.exists():
        raise ValueError('Use a fresh project output directory')
    lanes, graph = v1.load_lanes(lanegraph)
    nodes, edges, connections, layout, _, _, ramp_parts = plain_xml(lanes, ident)
    output.mkdir(parents=True)
    for name, data in [('nodes.nod.xml', nodes), ('edges.edg.xml', edges), ('connections.con.xml', connections)]:
        v1.write_xml(output / name, data)
    from traffic.sumo_backend import find_sumo_binary
    binary = find_sumo_binary().with_name('netconvert.exe' if os.name == 'nt' else 'netconvert')
    arguments = ['--node-files', 'nodes.nod.xml', '--edge-files', 'edges.edg.xml',
                 '--connection-files', 'connections.con.xml', '--output-file', 'network.raw.net.xml',
                 '--no-turnarounds', 'true', '--offset.disable-normalization', 'true',
                 '--check-lane-foes.all', 'true']
    result = subprocess.run([str(binary), *arguments], cwd=output, capture_output=True, text=True, timeout=60)
    (output / 'netconvert.log').write_text(result.stdout + result.stderr, encoding='utf-8')
    result.check_returncode()
    tree = ET.parse(output / 'network.raw.net.xml')       # drops netconvert's timestamp comments
    ET.indent(tree, space='    ')
    tree.write(output / 'network.net.xml', encoding='utf-8', xml_declaration=True)
    checks = validate(output / 'network.net.xml', lanes, ident, ramp_parts)
    if not checks['passed']:
        (output / 'failed-geometry.json').write_text(json.dumps(checks, indent=2) + '\n')
        raise ValueError(f'Compiled corridor {ident} failed its checks: {checks}')
    site = SITES[ident]
    version = subprocess.run([str(binary), '--version'], capture_output=True, text=True, timeout=15, check=True).stdout
    manifest = dict(geometry_version=GEOMETRY_VERSION, id=ident, direction=site['direction'],
        through_lanes=site['through_lanes'], network=(output / 'network.net.xml').relative_to(ROOT).as_posix(),
        network_sha256=v1.sha256(output / 'network.net.xml'), layout=layout, compiled_checks=checks,
        model=v1.MODEL, lanegraph=v1.LANEGRAPH, lanegraph_sha256=v1.sha256(ROOT / (lanegraph or v1.LANEGRAPH)),
        model_origin=graph['origin'], model_frame=graph['frame'],
        lane_graph_ways=dict(upstream=list(site['upstream_ways']), downstream=list(site['downstream_ways']),
                             ramp_lanes=list(site['ramp_lanes']), merge_way=site['merge_way']),
        from_model=['through-lane centerlines, count and 3.66 m width', 'deck elevation along those lanes',
                    'the ramp lane centerline, unchanged up to where it is one lane width right of the right lane',
                    'lane speed limits (lanegraph speed, m/s)'],
        not_in_model=['the acceleration lane: 3.66 m right of the right lane from the ramp cut to accel_end_m, at '
                      'the mainline speed limit, ending at a lane drop (fixed from the model decks in step A0; '
                      f'{EVIDENCE})',
                      'the ramp joins the acceleration lane on a plain link (no yield line)',
                      'downstream road split at the acceleration lane middle, end and the middle of the rest, for '
                      'the environment edge names; the two plain splits (n2, n4) get a '
                      f'{CONTINUATION_DEPTH_M:g} m deep junction shape',
                      'vehicles are capped at 26.8224 m/s (60 mph) by the environments, below the 65 mph mainline'],
        accel_lane=dict(start_m=layout['accel_start_m'], end_m=layout['accel_end_m'],
                        length_m=layout['auxiliary_length_m'], offset_m=v1.LANE_WIDTH, speed_m_s=layout['mainline_speed_m_s'],
                        taper_m_3d_only=TAPER_M, evidence=EVIDENCE,
                        rule='full width while the lane, the model 2.40 m right shoulder and 0.60 m barrier and then '
                             'a 91.44 m taper fit beside the model road; SUMO ends the lane where the taper starts'),
        note=site['note'], input_sha256={k: v1.sha256(output / k) for k in ('nodes.nod.xml', 'edges.edg.xml',
                                                                              'connections.con.xml')},
        source_sha256={p: v1.sha256(ROOT / p) for p in ('scripts/build_la_10_110_corridors_accel.py',
                                                         'scripts/build_la_10_110_corridors_exact.py',
                                                         'scripts/build_la_10_110_corridors.py')},
        netconvert_version=version.strip(), command=['netconvert', *arguments],
        attribution='Road geometry (c) OpenStreetMap contributors, ODbL, via the LA I-10/I-110 OpenUSD model')
    (output / 'corridor-manifest.json').write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n',
                                                    encoding='utf-8')
    from traffic.road_grade import RoadGrade     # every lane within 4 m of a model lane, as the environments need
    manifest['road_grade_lanes'] = RoadGrade(output / 'network.net.xml', output / 'corridor-manifest.json').info['lanes']
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'outputs/highway-flow-rl/v16/la-corridors-accel-01')
    args = parser.parse_args(argv)
    output = args.output.resolve()
    if not output.is_relative_to(ROOT / 'outputs') or output.exists():
        raise ValueError('Corridor output must be a fresh project outputs directory')
    output.mkdir(parents=True)
    entries = [build(output / ident, ident) for ident in SITES]
    bank = dict(geometry_version=GEOMETRY_VERSION, corridors=[{k: e[k] for k in
        ('id', 'direction', 'through_lanes', 'network', 'network_sha256', 'layout')} for e in entries],
        model=v1.MODEL, traffic_run=False, learning_performed=False)
    (output / 'bank.json').write_text(json.dumps(bank, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    print(json.dumps([dict(id=e['id'], sha256=e['network_sha256'], road_grade_lanes=e['road_grade_lanes'],
                           **{k: round(e['layout'][k], 3) for k in ('accel_start_m', 'accel_end_m', 'auxiliary_length_m',
                                                                    'ramp_length_m', 'model_ramp_length_m', 'ramp_snap_m',
                                                                    'ramp_snap_dz_m', 'corridor_length_m', 'downstream_m')},
                           checks={k: (round(v, 3) if isinstance(v, float) else v)
                                   for k, v in e['compiled_checks'].items()}) for e in entries], indent=1))


if __name__ == '__main__':
    main()

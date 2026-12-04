"""Hive-mind showcase: an LA corridor for the merge into the close line, cut from the LA I-10/I-110 model.

The user, December 4, 2026: "Stage on LA model", in answer to "Film this merge on this road, or stage it on the LA
model first?" (documentation/hivemind-line-merge-v01.md, decision M-1).

**The site.** Of the model's 341 lanes, one is an on-ramp that joins as a lane of its own and then ends beside a
through lane; every other lane end in the model is two connector lanes squeezing into one. It is on the I-10
eastbound collector, up in the 10/110 stack, 14 m above the ground:

- the connector from CA-110 and Adams Boulevard (lane graph lanes 148356702_0 and 1050929552_0) becomes lane 2 of
  way 25448272;
- that lane is full width for about 60 m. Over the next 90 m the model moves it into lane 1, and both lanes list lane
  1's continuation (1035902840_1) as their successor;
- 115 m further on, lane 1 leaves the freeway at the Grand Avenue / Olive Street / Convention Center exit.

**The corridor** follows the merging line's own lane through all of that, as scripts/build_la_10_110_corridors_exact.py
does for the benchmark's two LA corridors:

- SUMO coordinates are the model's ENU coordinates;
- every SUMO lane's shape is the model's own lane centreline, heights included, and its speed is the model's;
- the edges carry the names the environments address a corridor by: sb1 to sb5 for the road, mlk_on for the ramp.

It has:

- **one through lane:** the line's lane, from model lane 2 of way 519326495 through lane 1 of ways 1035902839,
  25448272, 1035902840 and 519308884, then the exit's lanes 148356759_0, 885411248_0 and 31290544_0. The lane to its
  left, which goes on along I-10, is left out: no car of the scene uses it;
- **the added lane** (25448272_2) as an auxiliary lane on sb2, with the model's taper, ending where the model ends it;
- **the ramp:** the connector lane that runs straight on (148356702_0; the connector's other lane widens out and
  tapers back into it) and 1050929552_0, joining the added lane.

**Added for SUMO:**

- the added lane has no link into the road beyond it, so a car on it must change lanes before it ends. The model
  joins it to the through lane's continuation, and SUMO would let a car drive through that join without changing
  lanes;
- n3 and n4, where the road only continues, are junctions 0.32 m deep (`CONTINUATION_NODES`), as on the main
  session's acceleration-lane roads, so that no junction lane is a single point.

`python -m traffic.hivemind_la_site` builds the corridor into a fresh directory and prints its manifest. Nothing is
simulated here.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from scripts import build_la_10_110_corridors as V1

ROOT = Path(__file__).resolve().parents[1]
SITE_ID = 'la-10-eb-grand-added-lane'
DIRECTION = 'I-10 eastbound collector, 10/110 stack, toward the Grand Avenue exit'
GEOMETRY_VERSION = 'la_10_110_corridor_hivemind_merge_v01'
OUTPUT = 'outputs/hivemind-mappo/la-merge-01/road'
THROUGH_LANES = 1
# Each edge's lanes, SUMO index 0 (the right-hand lane) first; each lane is a chain of model lanes, in driving order.
EDGES = (
    ('sb1', (('519326495_2', '1035902839_1'),)),
    ('sb2', (('25448272_2',), ('25448272_1',))),
    ('sb3', (('1035902840_1', '519308884_1'),)),
    ('sb4', (('148356759_0',),)),
    ('sb5', (('885411248_0', '31290544_0'),)),
)
RAMP = ('mlk_on', ('148356702_0', '1050929552_0'))
AUXILIARY_LANE = 'sb2_0'        # the added lane: no link onward
CONNECTIONS = (('sb1', 0, 'sb2', 1), ('mlk_on', 0, 'sb2', 0), ('sb2', 1, 'sb3', 0), ('sb3', 0, 'sb4', 0),
               ('sb4', 0, 'sb5', 0))
MAX_DEVIATION_M = V1.MAX_LANE_DEVIATION_M      # every compiled lane against its model lanes
FULL_WIDTH_M = 3.6              # the added lane counts as full width while its centre is this far from lane 1's
# n3 and n4 only continue the road. There the model's lanes meet end to end, and netconvert gives n3 a junction lane
# of two equal points, which traffic/road_grade.py cannot profile. As on the main session's acceleration-lane roads
# (scripts/build_la_10_110_corridors_accel.py, CONTINUATION_DEPTH_M), both get an explicit junction this deep along
# the road, the depth netconvert gives the benchmark's own LA roads where they continue.
CONTINUATION_NODES = ('n3', 'n4')
CONTINUATION_DEPTH_M = .32
LANE_GRAPH_WAYS = dict(upstream=[519326495, 1035902839],
                       downstream=[25448272, 1035902840, 519308884, 148356759, 885411248, 31290544],
                       ramp_lanes=list(RAMP[1]), merge_way=25448272)
# The corridor as built on December 4, 2026; a rebuild reproduces the checksum (tests/test_hivemind_la_site.py).
# Outputs stay out of Git, so a checkout builds it with `python -m traffic.hivemind_la_site`.
NETWORK = f'{OUTPUT}/network.net.xml'
NETWORK_SHA256 = '598a27111a89ef7a9a60f7a77a2ac5008502132e9895f715a95a881fc32c4d47'
GEOMETRY_NOTE = ('I-10 eastbound collector in the 10/110 stack, as in the LA I-10/I-110 model: the connector from '
                 'CA-110 and Adams Boulevard joins as an added lane, full width for 65 m, that the model merges into '
                 'the through lane over the next 86 m; one through lane, which leaves at the Grand Avenue exit 115 m '
                 'on; the lane left of it, on along I-10, left out; model speed limits 65 mph on the collector and '
                 '45 mph on the connector and the exit; OSM-derived, ODbL')
VISIBILITY = ('no yield link: the connector runs into the added lane and cars merge by changing lanes; SUMO default '
              'sensing; not surveyed sight distance')


def model_lanes():
    """{lane id: lane} of the model's lane graph, and the graph itself."""
    return V1.load_lanes(V1.LANEGRAPH)


def chain(lanes, ids):
    """One SUMO lane's shape and speed from a chain of model lanes: each must be the previous one's successor and all
    must have the same speed limit."""
    for a, b in zip(ids, ids[1:]):
        if b not in lanes[a]['succ']:
            raise ValueError(f'Model lane {b} does not follow {a}')
    speeds = {float(lanes[lane]['speed']) for lane in ids}
    if len(speeds) != 1:
        raise ValueError(f'Model lanes {ids} have several speed limits: {sorted(speeds)}')
    return V1.join([lanes[lane]['pts'] for lane in ids]), speeds.pop()


def _distance(point, line):
    return V1.point_to_polyline(point, [tuple(p) for p in line])


def geometry(lanes):
    """Every SUMO lane's (shape, speed, model lanes), and the facts the scene and the checks use."""
    shapes = {}
    for edge, chains in EDGES:
        for index, ids in enumerate(chains):
            shape, speed = chain(lanes, ids)
            shapes[f'{edge}_{index}'] = dict(shape=shape, speed=speed, model=list(ids))
    shape, speed = chain(lanes, RAMP[1])
    shapes[f'{RAMP[0]}_0'] = dict(shape=shape, speed=speed, model=list(RAMP[1]))
    # the joins the corridor relies on, as the model states them
    if '25448272_2' not in lanes[RAMP[1][-1]]['succ'] or '25448272_1' not in lanes['1035902839_1']['succ']:
        raise ValueError('The ramp or the through lane does not lead into way 25448272 as expected')
    if not set(lanes['25448272_2']['succ']) & set(lanes['25448272_1']['succ']):
        raise ValueError('The added lane does not end in the through lane in the model')
    added, through = shapes[AUXILIARY_LANE]['shape'], shapes['sb2_1']['shape']
    s = V1.arclength(added)
    offsets = np.array([_distance(p, through) for p in added])
    full = s[offsets >= FULL_WIDTH_M]
    lengths = {lane: float(V1.arclength(v['shape'])[-1]) for lane, v in shapes.items()}
    facts = dict(lane_lengths_m=lengths, added_lane_m=float(s[-1]),
                 added_full_width_m=float(full.max()) if full.size else 0.,
                 added_offset_at_start_m=float(offsets[0]), added_offset_at_end_m=float(offsets[-1]),
                 ramp_m=lengths[f'{RAMP[0]}_0'], upstream_m=lengths['sb1_0'],
                 downstream_m=sum(lengths[f'sb{i}_0'] for i in (3, 4, 5)),
                 speeds_m_s={lane: v['speed'] for lane, v in shapes.items()})
    return shapes, facts


def plain_xml(lanes):
    """The corridor as netconvert's node, edge and connection files, and its geometry facts."""
    shapes, facts = geometry(lanes)
    nodes, edges, connections = ET.Element('nodes'), ET.Element('edges'), ET.Element('connections')

    def point(xyz):
        return dict(x=f'{xyz[0]:.3f}', y=f'{xyz[1]:.3f}', z=f'{xyz[2]:.3f}')

    def middle(edge, end):
        lane_shapes = [shapes[f'{edge}_{i}']['shape'] for i in range(len(dict(EDGES)[edge]))]
        return np.mean([shape[end] for shape in lane_shapes], axis=0)

    names = [edge for edge, _ in EDGES]
    ET.SubElement(nodes, 'node', id='n0', type='dead_end', **point(middle(names[0], 0)))
    for index, edge in enumerate(names, start=1):
        last = index == len(names)
        node = ET.SubElement(nodes, 'node', id=f'n{index}', type='dead_end' if last else 'priority',
                             **point(middle(edge, -1)))
        if node.get('id') in CONTINUATION_NODES:
            node.set('shape', V1.shape_text(_continuation(shapes[f'{edge}_0']['shape'],
                                                          shapes[f'{names[index]}_0']['shape'])))
    ramp_lane = shapes[f'{RAMP[0]}_0']
    ET.SubElement(nodes, 'node', id='ramp_start', type='dead_end', **point(ramp_lane['shape'][0]))
    for index, (edge, chains) in enumerate(EDGES, start=1):
        lane_shapes = [shapes[f'{edge}_{i}'] for i in range(len(chains))]
        centre = lane_shapes[0]['shape'] if len(lane_shapes) == 1 else _centre(*[v['shape'] for v in lane_shapes])
        element = ET.SubElement(edges, 'edge', {
            'id': edge, 'from': f'n{index - 1}', 'to': f'n{index}', 'numLanes': str(len(chains)),
            'speed': f'{max(v["speed"] for v in lane_shapes)}', 'priority': '3', 'width': f'{V1.LANE_WIDTH}',
            'spreadType': 'center', 'shape': V1.shape_text(centre)})
        for i, lane in enumerate(lane_shapes):
            ET.SubElement(element, 'lane', index=str(i), shape=V1.shape_text(lane['shape']), speed=f'{lane["speed"]}',
                          width=f'{V1.LANE_WIDTH}')
    element = ET.SubElement(edges, 'edge', {
        'id': RAMP[0], 'from': 'ramp_start', 'to': 'n1', 'numLanes': '1', 'speed': f'{ramp_lane["speed"]}',
        'priority': '2', 'width': f'{V1.LANE_WIDTH}', 'spreadType': 'center',
        'shape': V1.shape_text(ramp_lane['shape'])})
    ET.SubElement(element, 'lane', index='0', shape=V1.shape_text(ramp_lane['shape']), speed=f'{ramp_lane["speed"]}',
                  width=f'{V1.LANE_WIDTH}')
    for a, i, b, j in CONNECTIONS:
        ET.SubElement(connections, 'connection', {'from': a, 'to': b, 'fromLane': str(i), 'toLane': str(j)})
    return nodes, edges, connections, shapes, facts


def _centre(a, b):
    """The line midway between two lane shapes, at the first shape's points (the edge's own shape)."""
    s_a, s_b = V1.arclength(a), V1.arclength(b)
    stations = s_a / s_a[-1] * s_b[-1]
    return (a + V1.resample(b, stations)) / 2.


def _continuation(before, after):
    """A closed rectangle one lane wide and `CONTINUATION_DEPTH_M` deep, centred where the lane `before` ends and the
    lane `after` begins (the same point in the model), square to the road there."""
    joint = before[-1]
    if np.linalg.norm(after[0][:2] - joint[:2]) > 1e-3:
        raise ValueError('The lanes do not meet end to end')
    tangent = (after[1][:2] - after[0][:2]) / np.linalg.norm(after[1][:2] - after[0][:2]) + \
        (before[-1][:2] - before[-2][:2]) / np.linalg.norm(before[-1][:2] - before[-2][:2])
    tangent /= np.linalg.norm(tangent)
    normal = np.array([-tangent[1], tangent[0]])
    half, side = CONTINUATION_DEPTH_M / 2., V1.LANE_WIDTH / 2.
    corners = [joint[:2] + a * half * tangent + b * side * normal for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1),
                                                                               (-1, -1))]
    return np.column_stack([np.asarray(corners), np.full(len(corners), joint[2])])


def validate(network_path, lanes, shapes):
    """Compiled checks: lane counts, exactly the intended links, the added lane's end, model speeds, fidelity to the
    model's lines (the junction lanes against the two model lanes they join), and no lane of two equal points."""
    root = ET.parse(network_path).getroot()
    edges = {e.get('id'): e for e in root.findall('edge') if e.get('function') != 'internal'}
    counts = {edge: len(element.findall('lane')) for edge, element in edges.items()}
    expected = {edge: len(chains) for edge, chains in EDGES}
    expected[RAMP[0]] = 1
    plain = [c for c in root.findall('connection') if not c.get('from').startswith(':')]
    links = sorted((c.get('from'), int(c.get('fromLane')), c.get('to'), int(c.get('toLane'))) for c in plain)
    lane_elements = {lane.get('id'): lane for lane in root.findall('./edge/lane')}
    deviation, speeds_ok = {}, True
    for edge, element in edges.items():
        for lane in element.findall('lane'):
            model = shapes[lane.get('id')]
            line = model['shape'].tolist()
            deviation[lane.get('id')] = max(_distance(p, line) for p in V1._shape(lane))
            speeds_ok &= abs(float(lane.get('speed')) - model['speed']) < 1e-6
    for c in plain:
        joined = np.vstack([shapes[f'{c.get("from")}_{c.get("fromLane")}']['shape'],
                            shapes[f'{c.get("to")}_{c.get("toLane")}']['shape']]).tolist()
        deviation[c.get('via')] = max(_distance(p, joined) for p in V1._shape(lane_elements[c.get('via')]))
    degenerate = sorted(k for k, lane in lane_elements.items()
                        if len({(round(x, 4), round(y, 4)) for x, y in V1._shape(lane)}) < 2)
    checks = dict(lane_counts=counts == expected, links=links == sorted(CONNECTIONS),
                  added_lane_ends=not any(c.get('from') == AUXILIARY_LANE.rsplit('_', 1)[0] and c.get('fromLane') == '0'
                                          for c in plain),
                  model_speeds=bool(speeds_ok), max_lane_deviation_m=max(deviation.values()),
                  lane_deviation_m={k: round(v, 4) for k, v in sorted(deviation.items())},
                  degenerate_lanes=degenerate,
                  junction_lane_m={k: float(v.get('length')) for k, v in sorted(lane_elements.items())
                                   if k.startswith(':')})
    checks['passed'] = bool(checks['lane_counts'] and checks['links'] and checks['added_lane_ends']
                            and checks['model_speeds'] and checks['max_lane_deviation_m'] <= MAX_DEVIATION_M
                            and not degenerate)
    return checks


def build(output=OUTPUT):
    """Write the corridor into a fresh directory under outputs/ and return its manifest."""
    output = (ROOT / output).resolve() if not Path(output).is_absolute() else Path(output).resolve()
    if not output.is_relative_to(ROOT / 'outputs') or output.exists():
        raise ValueError('Use a fresh project output directory')
    lanes, graph = model_lanes()
    nodes, edges, connections, shapes, facts = plain_xml(lanes)
    output.mkdir(parents=True)
    for name, data in (('nodes.nod.xml', nodes), ('edges.edg.xml', edges), ('connections.con.xml', connections)):
        V1.write_xml(output / name, data)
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
    checks = validate(output / 'network.net.xml', lanes, shapes)
    if not checks['passed']:
        (output / 'failed-geometry.json').write_text(json.dumps(checks, indent=2) + '\n', encoding='utf-8')
        raise ValueError(f'The compiled corridor failed its checks: {checks}')
    version = subprocess.run([str(binary), '--version'], capture_output=True, text=True, timeout=15,
                             check=True).stdout
    manifest = dict(
        geometry_version=GEOMETRY_VERSION, id=SITE_ID, direction=DIRECTION, through_lanes=THROUGH_LANES,
        network=(output / 'network.net.xml').relative_to(ROOT).as_posix(),
        network_sha256=V1.sha256(output / 'network.net.xml'), layout=facts, compiled_checks=checks,
        model=V1.MODEL, lanegraph=V1.LANEGRAPH, lanegraph_sha256=V1.sha256(ROOT / V1.LANEGRAPH),
        model_origin=graph['origin'], model_frame=graph['frame'], lane_graph_ways=LANE_GRAPH_WAYS,
        sumo_lanes={lane: v['model'] for lane, v in sorted(shapes.items())},
        from_model=['every lane centreline, with its height, unchanged', 'the added lane and its taper',
                    'lane speed limits (lanegraph speed, m/s)', 'where the ramp, the added lane and the through lane '
                    'join'],
        not_in_model=['the added lane has no link onward, so a car must change lanes before it ends; the model joins '
                      'it to the through lane\'s continuation',
                      f'n3 and n4, where the road only continues, are junctions {CONTINUATION_DEPTH_M:g} m deep, as '
                      'on the acceleration-lane roads (netconvert gives n3 a junction lane of two equal points)',
                      'the lane left of the through lane (on along I-10) is left out of the corridor',
                      'vehicles are capped at 26.8224 m/s (60 mph) by the environments, below the 65 mph mainline'],
        input_sha256={k: V1.sha256(output / k) for k in ('nodes.nod.xml', 'edges.edg.xml', 'connections.con.xml')},
        source_sha256={p: V1.sha256(ROOT / p) for p in ('traffic/hivemind_la_site.py',
                                                         'scripts/build_la_10_110_corridors.py')},
        netconvert_version=version.strip(), command=['netconvert', *arguments],
        attribution='Road geometry (c) OpenStreetMap contributors, ODbL, via the LA I-10/I-110 OpenUSD model')
    (output / 'corridor-manifest.json').write_text(json.dumps(manifest, indent=2, sort_keys=True) + '\n',
                                                    encoding='utf-8')
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--output', default=OUTPUT, help='a fresh directory under outputs/')
    args = parser.parse_args(argv)
    manifest = build(args.output)
    print(json.dumps({k: manifest[k] for k in ('id', 'network', 'network_sha256', 'layout', 'compiled_checks')},
                     indent=1))


if __name__ == '__main__':
    main()

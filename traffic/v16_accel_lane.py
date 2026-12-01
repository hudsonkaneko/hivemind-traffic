"""Plan v16's acceleration-lane roads (documentation/highway-merge-accel-lane-plan.md, step A1; decision v16-11,
"Yes, start A0-A2", November 30, 2026): the two LA corridors with an acceleration lane, and the six benchmark cases
moved onto them.

- **The roads** (scripts/build_la_10_110_corridors_accel.py, layout v3, in outputs/highway-flow-rl/v16/
  la-corridors-accel-01): today's model roads (layout v2, the model's lanes and speed limits) plus a 3.66 m lane right
  of the right lane, from where the model's ramp is one lane width out to a lane drop, with no yield line. The
  lengths come from the model's decks (step A0, documentation/evidence/v16-accel-lane/a0-measure.md). Checksums are
  pinned below; a rebuild reproduces them (tests/test_v16_accel_lane.py).
- **The cases:** each of v15's six LA cases (benchmark cases 8-13) with only its case id, network, checksum,
  geometry and visibility note changed. The id follows today's with "accel" in place of "model" and v16's prefix,
  e.g. v12-val-la-nb-pasadena-model-merge-8of16-medium becomes v16-val-la-nb-pasadena-accel-merge-8of16-medium.
  Traffic, seeds, horizons and every other field stay as they are, so the road is the only difference.
- **The same start points** (step A2b; decision v16-15, "Yes, make it fair", November 30, 2026): A2 found that the
  demand writer places a mainline car at a distance along the through lanes that counts edge lengths but not
  junctions (traffic/highway_v05_demand._main_position), and today's merge junction is longer than the new road's, so
  in 11 of the 60 LA-merge study rows some mainline cars started 15-62 m from their start on today's road, and every
  ramp car 1.84 m (northbound) or 1.93 m (southbound) further along the ramp. A case with `start_points` (rows of
  'v16-study-accel-b', experiments/v16_pool.py) has its traffic written on today's road by the environment's own
  writer, and every car is then moved onto this road's lane of the same kind (the same through lane counted from the
  right, or the ramp) at the same world point (`write_same_start`). Speeds, departure times, routes, driver profiles
  and assignments are today's. A start that falls inside one of this road's junctions moves to the nearer lane end
  (at most JUNCTION_LIMIT_M; the shift is recorded in the demand manifest's scenario).
- **Not changed:** today's networks, the v12 and v14 contracts, the 3D model and every recorded result. Results on
  these roads are a separate series, never pooled with today's.
"""
from __future__ import annotations

import hashlib
import math
import xml.etree.ElementTree as ET
from copy import deepcopy
from pathlib import Path

from traffic import highway_flow_rl_v12_contract as v12

ROOT = Path(__file__).resolve().parents[1]
GEOMETRY_VERSION = 'la_10_110_corridor_v3_accel_lane'
MODEL_EXACT = v12.LAYOUTS['model_exact']['geometry_version']
OUTPUT = 'outputs/highway-flow-rl/v16/la-corridors-accel-01'
BUILDER = 'scripts/build_la_10_110_corridors_accel.py'
EVIDENCE = 'documentation/evidence/v16-accel-lane/a0-measure.md'
OLD_PREFIX, PREFIX = 'v12-val-la-', 'v16-val-la-'
# Metres from today's merge point along the right lane: where the lane starts (the model ramp one lane width out)
# and where its full width ends (step A0). SUMO's lane ends there; the 91.44 m taper is for the 3D model only.
CORRIDORS = {
    'la-110-nb-pasadena-onramp': dict(short='nb-pasadena-accel', accel_start_m=-12.46, accel_end_m=153.6,
        network=f'{OUTPUT}/la-110-nb-pasadena-onramp/network.net.xml',
        network_sha256='01623411735f5463389b5644a4f7602f0fa8381d95404cf72338d10090ced24f'),
    'la-110-sb-adams-onramp': dict(short='sb-adams-accel', accel_start_m=-35.14, accel_end_m=110.6,
        network=f'{OUTPUT}/la-110-sb-adams-onramp/network.net.xml',
        network_sha256='e7ef70bea9e2087e6c3fefb99b7d358661de13af125e22c0123a210d8a3ae641'),
}
GEOMETRY_NOTE = ('CA-110 through lanes, on-ramp and speed limits as in the LA I-10/I-110 model, plus an acceleration '
                 'lane the model does not have: 3.66 m right of the right lane from where the model ramp is one lane '
                 'width out to a lane drop (northbound 166.1 m from 12.5 m before the model merge point, southbound '
                 '145.7 m from 35.1 m before), lengths from the model decks; no yield line; model speed limits 65 mph '
                 'mainline and 45 mph ramp, vehicles capped at 60 mph; OSM-derived, ODbL')
VISIBILITY = ('no yield link: the ramp runs into the acceleration lane and cars merge by changing lanes; SUMO default '
              'sensing on the cut corridor; not surveyed sight distance')
START_METHOD = 'world start point on the model road'
JUNCTION_LIMIT_M = 10.        # a start inside a junction of the new road moves to the nearer lane end, at most this far
SAME_POINT_M = .05            # a moved start this close to its point on today's road is the same point


def accel_case_id(case):
    """Today's LA case id with v16's prefix and the acceleration-lane road's short name."""
    old = v12.LA_CORRIDORS_EXACT[case['corridor']]['short']
    head = OLD_PREFIX + old + '-'
    if not case['id'].startswith(head):
        raise ValueError(f"{case['id']} is not one of today's LA model-road case ids")
    return PREFIX + CORRIDORS[case['corridor']]['short'] + '-' + case['id'][len(head):]


def accel_row(row, *, same_start=False):
    """A copy of one of today's LA model-road rows on the acceleration-lane road (only the case's road fields change).
    With `same_start`, the case also names today's road as the source of every car's start point (step A2b)."""
    case = row['case']
    if case.get('geometry_version') != MODEL_EXACT or case.get('corridor') not in CORRIDORS:
        raise ValueError(f"{case['id']} is not on one of today's LA model roads")
    site = CORRIDORS[case['corridor']]
    moved = deepcopy(row)
    moved['case'].update(id=accel_case_id(case), network=site['network'], network_sha256=site['network_sha256'],
                         geometry_version=GEOMETRY_VERSION, geometry_note=GEOMETRY_NOTE,
                         visibility_assumption=VISIBILITY)
    if same_start:
        moved['case']['start_points'] = dict(method=START_METHOD, network=case['network'],
                                             network_sha256=case['network_sha256'])
    return moved


def on_accel_roads(rows, *, same_start=False):
    """The rows with every LA model-road case moved onto the acceleration-lane roads; the other rows unchanged."""
    return [accel_row(row, same_start=same_start) if row['case'].get('geometry_version') == MODEL_EXACT
            else deepcopy(row) for row in rows]


def case_ids(cfg):
    """The six new case ids, in benchmark order (cases 8-13)."""
    from traffic import v15_benchmark
    return [accel_row(row)['case']['id'] for row in v15_benchmark.cases(cfg)
            if row['case'].get('geometry_version') == MODEL_EXACT]


# --------------------------------------------------------------------------- the same start points (step A2b)

_LANES = {}


def lane_table(network):
    """{lane id: dict(edge, index, length, internal, shape)} of a SUMO network file, cached per process. The shape is
    the lane's centre line in plan view (x, y)."""
    key = str(Path(network).resolve())
    if key not in _LANES:
        lanes = {}
        for edge in ET.parse(key).getroot().findall('edge'):
            for lane in edge.findall('lane'):
                shape = [tuple(float(v) for v in point.split(',')[:2]) for point in lane.get('shape').split()]
                lanes[lane.get('id')] = dict(edge=edge.get('id'), index=int(lane.get('index')),
                                             length=float(lane.get('length')),
                                             internal=edge.get('function') == 'internal', shape=shape)
        _LANES[key] = lanes
    return _LANES[key]


def _arc(shape):
    arc = [0.]
    for (x0, y0), (x1, y1) in zip(shape, shape[1:]):
        arc.append(arc[-1] + math.hypot(x1 - x0, y1 - y0))
    return arc


def point_at(lane, position):
    """The plan-view point of a lane position. SUMO spreads a lane's positions evenly over its shape, so a position
    is scaled by the shape's length over the lane's length."""
    shape, arc = lane['shape'], _arc(lane['shape'])
    offset = max(0., min(arc[-1], position * arc[-1] / lane['length']))
    for i in range(len(shape) - 1):
        if offset <= arc[i + 1] or i == len(shape) - 2:
            span = arc[i + 1] - arc[i]
            t = 0. if span <= 0. else (offset - arc[i]) / span
            (x0, y0), (x1, y1) = shape[i], shape[i + 1]
            return x0 + t * (x1 - x0), y0 + t * (y1 - y0)
    return shape[-1]


def project(lane, point):
    """(lane position, distance, outside) of the lane's nearest point to `point`; `outside` when that point is the
    lane's first or last point and `point` lies beyond it."""
    shape, arc = lane['shape'], _arc(lane['shape'])
    best = None
    for i in range(len(shape) - 1):
        (x0, y0), (x1, y1) = shape[i], shape[i + 1]
        dx, dy = x1 - x0, y1 - y0
        span2 = dx * dx + dy * dy
        t = 0. if span2 <= 0. else ((point[0] - x0) * dx + (point[1] - y0) * dy) / span2
        inside = min(1., max(0., t))
        distance = math.hypot(point[0] - (x0 + inside * dx), point[1] - (y0 + inside * dy))
        if best is None or distance < best[0] - 1e-12:
            outside = (i == 0 and t < 0.) or (i == len(shape) - 2 and t > 1.)
            best = (distance, arc[i] + inside * math.sqrt(span2), outside)
    distance, offset, outside = best
    return min(lane['length'], max(0., offset * lane['length'] / arc[-1])), distance, outside


def move_start(row, today_graph, road_graph, today_lanes, road_lanes):
    """One demand row's start moved to the same world point on this road: (lane id, route edge index, lane index,
    position, shift in metres, how). The lane is this road's lane of the same kind as today's start lane (the
    through lane with the same index from the right, or the ramp) on the vehicle's route."""
    from traffic.highway_v05_demand import MAIN_ROUTE, RAMP_ROUTE
    route = MAIN_ROUTE if row['route'] == 'main' else RAMP_ROUTE
    point = point_at(today_lanes[row['lane_id']], row['position'])
    kind = today_graph.identity(row['lane_id'])
    best = None
    for edge in route:
        for lid in road_graph.edges.get(edge, ()):
            if road_graph.lanes[lid]['internal'] or road_graph.identity(lid) != kind:
                continue
            position, distance, outside = project(road_lanes[lid], point)
            if best is None or (outside, distance) < best[0]:
                best = ((outside, distance), lid, position)
    if best is None:
        raise ValueError(f"No lane of kind {kind} for {row['slot']} on this road")
    (outside, distance), lid, position = best
    if outside and distance > JUNCTION_LIMIT_M:
        raise ValueError(f"{row['slot']} starts {distance:.1f} m from any lane of its kind on this road")
    how = 'junction' if outside else ('same' if distance <= SAME_POINT_M else 'offset')
    if how == 'offset':
        raise ValueError(f"{row['slot']}'s start is {distance:.2f} m to the side of this road's lane {lid}")
    edge = road_graph.lanes[lid]['edge']
    return lid, list(route).index(edge), road_graph.lanes[lid]['index'], position, distance, how


def _connected_gaps(graph, rows):
    """{(rear slot, front slot): bumper gap} between initial vehicles on connected lanes, as the demand writer's
    validation measures them (traffic/highway_v05_demand.validate_initial_spawns)."""
    from traffic.highway_v05_demand import LENGTH, MAIN_ROUTE, RAMP_ROUTE
    initial = [row for row in rows if row['initial_cohort']]
    gaps = {}
    for rear in initial:
        route = MAIN_ROUTE if rear['route'] == 'main' else RAMP_ROUTE
        distances = graph.distances(rear['lane_id'], rear['position'], route)
        for front in initial:
            if rear is front or front['lane_id'] not in distances:
                continue
            distance = distances[front['lane_id']] + front['position']
            if distance >= 0.:
                gaps[(rear['slot'], front['slot'])] = distance - LENGTH
    return gaps


def write_same_start(env, write, path, seed, start_points):
    """The environment's demand with every car at its world start point on today's road (step A2b).

    `write` is the environment's own demand writer (bound before this wrapper replaced it). It runs once with the
    environment's lane graph swapped for today's road, so the traffic is exactly today's; each row is then moved onto
    this road (`move_start`), the routes file is rewritten with the moved departEdge, departLane and departPos only,
    and the environment's population manifest gets the moved rows. Refused when today's road isn't the pinned file,
    when a start would move more than JUNCTION_LIMIT_M, or when the gaps between connected cars on this road fall
    below the demand writer's own spawn gap, or differ from today's by more than a junction's worth."""
    from traffic.highway_v05_demand import DemandManifest, _safe_gap
    today = (ROOT / start_points['network']).resolve()
    if hashlib.sha256(today.read_bytes()).hexdigest() != start_points['network_sha256']:
        raise ValueError('The start-point road changed')
    road_graph = env.graph
    today_graph = type(road_graph)(today, road_graph.through_lanes)
    env.graph = today_graph
    try:
        write(path, seed)
    finally:
        env.graph = road_graph
    today_rows = list(env.population_manifest)
    today_lanes, road_lanes = lane_table(today), lane_table(env.network)
    moved, shifts = [], []
    for row in today_rows:
        lid, edge, lane, position, distance, how = move_start(row, today_graph, road_graph, today_lanes, road_lanes)
        moved.append(dict(row, edge=edge, lane=lane, position=position, lane_id=lid))
        if how != 'same':
            shifts.append(dict(slot=row['slot'], vehicle_id=row['vehicle_id'], how=how, shift_m=round(distance, 3),
                               today=[row['lane_id'], round(row['position'], 3)], road=[lid, round(position, 3)]))
    before, after = _connected_gaps(today_graph, today_rows), _connected_gaps(road_graph, moved)
    by_slot = {row['slot']: row for row in moved}
    for pair, gap in after.items():
        rear, front = by_slot[pair[0]], by_slot[pair[1]]
        if gap + 1e-8 < _safe_gap(rear['speed'], front['speed']) or abs(gap - before.get(pair, math.inf)) > JUNCTION_LIMIT_M:
            raise ValueError(f'Moved start gap {pair[0]} -> {pair[1]}: {gap:.2f} m here, {before.get(pair)} today')
    for row in moved:
        if not 0. <= row['position'] <= road_graph.lanes[row['lane_id']]['length']:
            raise ValueError(f"Moved start outside its lane: {row['slot']}")
    tree = ET.parse(path)
    by_vehicle = {row['vehicle_id']: row for row in moved}
    for vehicle in tree.getroot().iter('vehicle'):
        row = by_vehicle[vehicle.get('id')]
        vehicle.set('departEdge', str(row['edge']))
        vehicle.set('departLane', str(row['lane']))
        vehicle.set('departPos', str(float(row['position'])))
    tree.write(path, encoding='utf-8', xml_declaration=True)
    scenario = dict(env.population_manifest.scenario, start_points=dict(
        method=START_METHOD, network=start_points['network'], network_sha256=start_points['network_sha256'],
        moved_vehicles=len(moved), not_same_point=shifts))
    env.population_manifest = DemandManifest(moved, scenario)
    return env.population_manifest

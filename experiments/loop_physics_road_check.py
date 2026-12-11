"""Where on the whole LA loop a PhysX car cannot follow SUMO's lanes: an offline road check (December 10, 2026).

A PhysX policy car steers along SUMO's lane centreline (traffic/physical_drive.py). On the four ramp corridors
SUMO's lanes are the 3D model's lanes to about a centimetre. On the loop network (outputs/live-loop/
la-sandbox-net-01) they are not: each way has one mean centreline with parallel lanes, and where the model's two
lanes run into one, SUMO keeps two to the way's end. So before any physics run on the loop this file walks every
lane a car can be on and compares it with the model's meshes. No Isaac, no SUMO: numpy, the network's XML and the
USD text layers only.

    python experiments/loop_physics_road_check.py                       # the sweep; writes road-check.json
    python experiments/loop_physics_road_check.py --cars outputs/learned-driver/rule-dev/loop-s875 \
        outputs/learned-driver/dev-d10/loop-s875 --count 24             # policy cars whose saved path is clean

What is walked: the 296 lanes of the circulating ways and the junction lanes between two of them, sampled every
0.25 m of SUMO lane position (a position is scaled onto the lane's shape by shape length / lane length. That is
SUMO's rule: checked on December 10, 2026 against SUMO 1.27.1's own simulation.convert2D on 688 lanes of the
loop network at 9 positions each, the largest difference was 0.0083 m, on two junction lanes 0.1 m long, and
0.0000 m on every other lane; the check is not part of this file). Per sample, for the road as built
(highway_usd/la_10_110/layers/roads.usda) and for the rounded copy (the same meshes with the points of
highway_usd/la_10_110_smooth/road_overrides.usda):

- barrier: the plan distance from the lane centre to the nearest Barrier mesh face at the car's level. The body
  is PHYSX_HALF_WIDTH_M to each side, so under that the body is in the barrier;
- no deck: a wheel track (TRACK_M either side of the centre) or the centre with no Deck mesh under it at the
  car's level. Only decks are in the tire ground group (scripts/live_physics_server.py);
- step: the height of a wheel track changes between two samples by more than STEP_M_LIMIT beyond what the deck's
  slope gives ('one_sided' when the other track has no step within 1 m), and 'raised': a track rides more than
  STEP_M_LIMIT above the deck the car's centre is on (the edge of a neighbouring roadway's deck);
- lip (watched, not avoided): such a step of LIP_M to STEP_M_LIMIT;
- model lane: the plan distance from SUMO's lane centre to the nearest lane of the model's lane graph on the
  same level. The physics server refuses a car more than 4 m from every model lane;
- crossing (watched): where the lane crosses another checked lane in plan more than OTHER_LEVEL_M higher or
  lower. A PhysX car's SUMO shadow is placed by x, y alone, so there it can land on the other road. Measured
  with SUMO 1.27.1: when the other lane is on a later way of the car's own route, SUMO puts the car on it at
  every point within half a lane's width of that lane; experiments/learned_driver_physics_loop.py places the
  shadow by its own lane's name there (`--at-crossings`);
- kink (watched): where SUMO's lane shape turns by KINK_DEG or more at one point. Many of the loop network's
  junction lanes of about 8 m move a lane sideways with two corners of 14 to 21 degrees. A physics car cannot
  turn on a point, and a wheel track drawn beside such a corner jumps along the deck's slope there, which reads
  as a lip of 1 to 2 cm that the deck does not have.

`road-check.json` holds, for every lane and both roads, the verdict 'ok' or the faults with their s-range, a flat
list `avoid` of [lane, s0, s1, reason], the same stretches with where each comes from (`avoid_detail`) and a
list `watch`. `bad_place(lane, s)` answers from that file; given the lane the car came from and the lane it goes
to, it leaves out the margins of places the car does not pass. `choose_cars(run, count)` ranks the policy cars of
a saved SUMO loop run (experiments/la_sandbox_check.py's traces.npz, with experiments/learned_driver_run.py's
positions.npz when it is there) by whether their path stays off every avoided place; `clean_in_all(runs)` keeps
the cars that are clean in several runs.

The margins of `avoid` are choices, not measurements: a barrier counts from SIDE_MARGIN_M outside the body's
edge, and every stretch is lengthened by BEFORE_M ahead of it and AFTER_M after it (a car's position is its front
bumper and its body is 5 m long), over the lanes before and after where the lane is too short.

Simplifications, all stated in the file it writes:
- a barrier is its faces in plan, cut to the part between BARRIER_ABOVE_M[0] and BARRIER_ABOVE_M[1] above the
  car's deck (a body's sill and roof: assumed, not read from the vehicle package). A barrier's foot slopes, so
  its toe at deck height is about 0.1 m nearer than that face; the toe's distance is written beside it;
- the body is a strip of its half width along SUMO's centreline: no cut-in of a 5 m body on a curve, no tracking
  error, no lane change;
- a wheel track is a line, not a tire's width; a quad of a mesh is two triangles (0-1-2, 0-2-3), which need not
  be PhysX's split; a change of height spread over more than one sample spacing counts as slope, not as a step;
- "the car's level" is the Deck mesh under the lane centre nearest the height the model's lane graph gives the
  lane's own way, and every deck within LEVEL_M of it; the highest of those under a point carries the wheel.
  SUMO's own lane heights are not used for this: around long junctions they are up to 2.06 m off the deck;
- only Deck and Barrier meshes of /World/Freeway are read (not bridge bodies, piers, poles, street tiles), from
  the model's source layer, not from la_10_110_flat.usdc that the server loads.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
NETWORK = 'outputs/live-loop/la-sandbox-net-01/network.net.xml'
ROADS = 'highway_usd/la_10_110/layers/roads.usda'
ROUNDED = 'highway_usd/la_10_110_smooth/road_overrides.usda'
LANE_GRAPH = 'highway_usd/la_10_110/lanegraph.json'
LANE_GRAPH_ROUNDED = 'highway_usd/la_10_110_smooth/lanegraph.json'
OUT = 'outputs/learned-driver/physics-loop/road/road-check.json'

SAMPLE_M = .25                # along SUMO's lane position
PHYSX_HALF_WIDTH_M = 1.105    # half of the PhysX body's 2.21 m (experiments/learned_driver_physics.PHYSX_BODY_M)
PHYSX_LENGTH_M = 5.           # its length; SUMO's position is the front bumper
TRACK_M = .85                 # a wheel track, either side of the lane centre
LEVEL_M = 1.                  # decks within this of the car's own deck are on the car's level
OTHER_LEVEL_M = 2.            # a lane this much higher or lower is on another level
STEP_M_LIMIT = .03            # a step or a raised track over this is a fault
LIP_M = .008                  # a smaller step from this size is watched
KINK_DEG = 5.                 # a turn of SUMO's lane shape at one point from this size is watched
SERVER_LIMIT_M = 4.           # scripts/live_physics_server.py refuses a car farther than this from every model lane
BARRIER_ABOVE_M = (.15, 1.60)  # a barrier face counts between these heights above the car's deck (assumed)
SEARCH_M = 5.                 # barriers and model lanes farther than this are not measured
# the margins of `avoid` (choices)
SIDE_MARGIN_M = .30           # a barrier this close to the body's edge is avoided too
BEFORE_M = 6.                 # 60 mph is 2.7 m a decision: two decisions of warning before the front bumper is there
AFTER_M = 6.                  # the 5 m body behind the front bumper, and 1 m
JOIN_M = 1.                   # faulty samples closer than this are one stretch
AVOIDED = ('barrier', 'no_deck', 'step', 'raised', 'model_lane')
WATCHED = ('lip', 'crossing', 'kink')


# ---- the network -------------------------------------------------------------------------------------------------
def read_network(path, circulating=None):
    """SUMO's lanes ({id: edge, index, internal, length, shape [n, 3]}), the next lanes along every connection
    (junction lanes included), the junction lanes of each lane-to-lane link, and the lanes to check: those of the
    circulating ways (manifest.json beside the network, or `circulating`) and the junction lanes between two."""
    path = Path(path)
    root = ET.parse(path).getroot()
    lanes = {}
    for edge in root.iter('edge'):
        for lane in edge.findall('lane'):
            shape = np.array([[float(v) for v in p.split(',')] for p in lane.get('shape').split()], float)
            if shape.shape[1] == 2:
                shape = np.column_stack([shape, np.zeros(len(shape))])
            lanes[lane.get('id')] = dict(edge=edge.get('id'), index=int(lane.get('index')),
                                         internal=edge.get('function') == 'internal',
                                         length=float(lane.get('length')), shape=shape)
    ahead, links, starts = {lid: [] for lid in lanes}, {}, []
    for c in root.iter('connection'):
        a, b = f"{c.get('from')}_{c.get('fromLane')}", f"{c.get('to')}_{c.get('toLane')}"
        if a not in lanes or b not in lanes:
            continue
        ahead[a].append(c.get('via') or b)
        if not lanes[a]['internal']:
            starts.append((a, b, c.get('via')))
    via = {}
    for a, b, first in starts:                       # the junction lanes from a to b, in driving order
        chain = [first] if first else []
        while chain and ahead[chain[-1]] and lanes[ahead[chain[-1]][0]]['internal']:
            chain.append(ahead[chain[-1]][0])
        via[a, b] = chain
        links.setdefault(a, [])
        if b not in links[a]:
            links[a].append(b)
    if circulating is None:
        manifest = json.loads((path.parent / 'manifest.json').read_text(encoding='utf-8'))
        circulating = manifest['circulating_edges']
    keep = set(circulating)
    normal = sorted(lid for lid, lane in lanes.items() if not lane['internal'] and lane['edge'] in keep)
    # the lanes the policy's cars keep to (traffic/la_sandbox.SandboxGraph.going_on): each leads to another such
    on = set(normal)
    while True:
        dead = {lid for lid in on if not any(nxt in on for nxt in links.get(lid, ()))}
        if not dead:
            break
        on -= dead
    between, left_out = {}, set()
    for (a, b), chain in via.items():
        for lid in chain:
            if lanes[a]['edge'] in keep and lanes[b]['edge'] in keep:
                between[lid] = (a, b)
            else:
                left_out.add(lid)
    for lid in between:
        lanes[lid]['between'] = between[lid]
    behind = {lid: [] for lid in lanes}
    for a, following in ahead.items():
        for b in following:
            behind[b].append(a)
    return dict(lanes=lanes, ahead=ahead, behind=behind, links=links, via=via, normal=normal,
                junction=sorted(between), policy=on, left_out=sorted(left_out - set(between)), keep=keep)


def lane_points(lane, positions, heading=None):
    """x, y, z, the unit direction and the left normal at SUMO lane positions on a lane. `heading`: the direction
    of a lane whose shape has no length in plan (three 0.1 m junction lanes are one point twice)."""
    shape = lane['shape']
    seg = np.diff(shape, axis=0)
    run = np.linalg.norm(seg, axis=1)
    done = np.concatenate([[0.], np.cumsum(run)])
    along = np.asarray(positions, float) * (done[-1] / lane['length'] if lane['length'] > 0. else 1.)
    k = np.clip(np.searchsorted(done, along, side='right') - 1, 0, len(run) - 1)
    u = np.clip((along - done[k]) / np.where(run[k] > 0., run[k], 1.), 0., 1.)
    xyz = shape[k] + u[:, None] * seg[k]
    flat = np.hypot(seg[:, 0], seg[:, 1])
    good = np.flatnonzero(flat > 1e-9)
    if not len(good):
        if heading is None:
            raise ValueError('a lane without length in plan')
        direction = np.tile(np.asarray(heading, float), (len(along), 1))
        return xyz, direction, np.column_stack([-direction[:, 1], direction[:, 0]])
    use = good[np.clip(np.searchsorted(good, k), 0, len(good) - 1)]      # a segment without plan length: the next
    direction = seg[use, :2] / flat[use, None]
    return xyz, direction, np.column_stack([-direction[:, 1], direction[:, 0]])


def lane_position(lane, x, y):
    """SUMO lane position of the point of a lane nearest (x, y) in plan, and the distance to it."""
    shape = lane['shape']
    a, d = shape[:-1, :2], np.diff(shape[:, :2], axis=0)
    run3 = np.linalg.norm(np.diff(shape, axis=0), axis=1)
    done = np.concatenate([[0.], np.cumsum(run3)])
    u = np.clip(((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) / np.maximum((d * d).sum(axis=1), 1e-12), 0., 1.)
    off = np.hypot(x - a[:, 0] - u * d[:, 0], y - a[:, 1] - u * d[:, 1])
    k = int(np.argmin(off))
    factor = lane['length'] / done[-1] if done[-1] > 0. else 1.
    return float((done[k] + u[k] * run3[k]) * factor), float(off[k])


# ---- the model's meshes ------------------------------------------------------------------------------------------
def read_meshes(path, kinds=('Deck', 'Barrier'), group='Freeway'):
    """{(roadway, kind): points [n, 3], faces [m, 4]} of a USD text layer (faces are absent in a layer of overs).
    Reads the layout the model's layers have: /World/<group>/<roadway>/<mesh>, one attribute a line."""
    found, here, road, mesh = {}, None, None, None
    with open(path, encoding='utf-8') as f:
        for line in f:
            text = line.lstrip()
            depth = len(line) - len(text)
            if depth == 4 and text.startswith(('def ', 'over ')):
                here, road, mesh = text.split('"')[1], None, None
            elif depth == 8 and text.startswith(('def ', 'over ')):
                road, mesh = text.split('"')[1], None
            elif depth == 12 and text.startswith(('def ', 'over ')):
                name = text.split('"')[1]
                mesh = found.setdefault((road, name), {}) if here == group and name in kinds else None
            elif depth == 16 and mesh is not None:
                if text.startswith('int[] faceVertexCounts'):
                    counts = np.array(text[text.index('=') + 1:].strip().strip('[]').split(','), int)
                    if (counts != 4).any():
                        raise ValueError(f'{path}: {road} has faces that are not quads')
                elif text.startswith('int[] faceVertexIndices'):
                    mesh['faces'] = np.array(text[text.index('=') + 1:].strip().strip('[]').split(','),
                                             int).reshape(-1, 4)
                elif text.startswith('point3f[] points'):
                    numbers = text[text.index('=') + 1:].strip().strip('[]').replace('(', '').replace(')', '')
                    mesh['points'] = np.array(numbers.split(','), float).reshape(-1, 3)
    return found


def road_meshes(roads_path, rounded_path=None):
    """The Deck and Barrier meshes as two tables of quads. Each: corners [m, 4, 2] in plan, heights of the corners
    on the road as built and on the rounded copy [m, 4] (the same where the copy moved nothing), the roadway's
    number, and the roadways' names."""
    built = read_meshes(roads_path)
    moved = read_meshes(rounded_path) if rounded_path and Path(rounded_path).is_file() else {}
    tables, moved_in_plan = {}, 0.
    for kind in ('Deck', 'Barrier'):
        names = sorted(road for road, k in built if k == kind)
        corners, z_built, z_round, owner = [], [], [], []
        for number, road in enumerate(names):
            mesh = built[road, kind]
            points, faces = mesh['points'], mesh['faces']
            other = moved.get((road, kind), {}).get('points', points)
            if other.shape != points.shape:
                raise ValueError(f'{road} {kind}: the rounded copy has another number of points')
            moved_in_plan = max(moved_in_plan, float(np.abs(other[:, :2] - points[:, :2]).max()))
            corners.append(points[faces][:, :, :2])
            z_built.append(points[faces][:, :, 2])
            z_round.append(other[faces][:, :, 2])
            owner.append(np.full(len(faces), number))
        tables[kind] = dict(names=names, xy=np.concatenate(corners), z=dict(model=np.concatenate(z_built),
                            smooth=np.concatenate(z_round)), owner=np.concatenate(owner))
    tables['rounded_meshes'] = sorted(f'{road}/{kind}' for road, kind in moved if (road, kind) in built)
    tables['rounded_moved_in_plan_m'] = moved_in_plan
    return tables


# ---- points against boxes: a grid --------------------------------------------------------------------------------
def near_pairs(px, py, low, high, cell, chunk=150000):
    """Yields (points, boxes) index arrays, the points in rising order: every pair whose point lies in a grid cell
    the box [low, high] touches. Every pair with the point inside the box is among them."""
    low, high = np.asarray(low, float), np.asarray(high, float)
    if not len(low) or not len(px):
        return
    ox, oy = float(low[:, 0].min()) - cell, float(low[:, 1].min()) - cell
    x0, x1 = np.floor((low[:, 0] - ox) / cell).astype(np.int64), np.floor((high[:, 0] - ox) / cell).astype(np.int64)
    y0, y1 = np.floor((low[:, 1] - oy) / cell).astype(np.int64), np.floor((high[:, 1] - oy) / cell).astype(np.int64)
    tall = y1 - y0 + 1
    count = (x1 - x0 + 1) * tall
    box = np.repeat(np.arange(len(low)), count)
    k = np.arange(int(count.sum())) - np.repeat(np.cumsum(count) - count, count)
    wide = int(y1.max()) + 3
    key = (x0[box] + k // tall[box]) * wide + (y0[box] + k % tall[box])
    order = np.argsort(key, kind='stable')
    key, box = key[order], box[order]
    for first in range(0, len(px), chunk):
        x, y = px[first:first + chunk], py[first:first + chunk]
        cx, cy = np.floor((x - ox) / cell).astype(np.int64), np.floor((y - oy) / cell).astype(np.int64)
        inside = (cy >= 0) & (cy < wide - 1) & (cx >= 0)
        mine = np.where(inside, cx * wide + cy, -1)
        a, b = np.searchsorted(key, mine, side='left'), np.searchsorted(key, mine, side='right')
        n = b - a
        if not n.sum():
            continue
        points = np.repeat(np.arange(len(x)), n)
        boxes = box[np.repeat(a, n) + np.arange(int(n.sum())) - np.repeat(np.cumsum(n) - n, n)]
        yield points + first, boxes


def first_of_groups(group, *order):
    """Indices of the first row of every group after sorting by `order` (most important first) within a group."""
    if not len(group):
        return np.zeros(0, int)
    rank = np.lexsort(tuple(reversed(order)) + (group,))
    return rank[np.concatenate([[True], group[rank][1:] != group[rank][:-1]])]


def triangles(xy, z):
    """A table of quads as triangles (0-1-2, 0-2-3): for each the quad's number, the two linear forms of the
    barycentric weights of corners 0 and 1, and the corner heights; triangles without area in plan are left out."""
    out = dict(quad=[], form=[], z={road: [] for road in z}, box=[])
    for corners in ((0, 1, 2), (0, 2, 3)):
        a, b, c = (xy[:, i] for i in corners)
        area = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
        ok = np.abs(area) > 1e-9
        a, b, c, area = a[ok], b[ok], c[ok], area[ok]
        w0 = np.column_stack([(b[:, 1] - c[:, 1]), (c[:, 0] - b[:, 0]),
                              -(b[:, 1] - c[:, 1]) * c[:, 0] - (c[:, 0] - b[:, 0]) * c[:, 1]]) / area[:, None]
        w1 = np.column_stack([(c[:, 1] - a[:, 1]), (a[:, 0] - c[:, 0]),
                              -(c[:, 1] - a[:, 1]) * c[:, 0] - (a[:, 0] - c[:, 0]) * c[:, 1]]) / area[:, None]
        out['quad'].append(np.flatnonzero(ok))
        out['form'].append(np.column_stack([w0, w1]))
        out['box'].append(np.column_stack([np.minimum(np.minimum(a, b), c), np.maximum(np.maximum(a, b), c)]))
        for road in z:
            out['z'][road].append(z[road][ok][:, list(corners)])
    return dict(quad=np.concatenate(out['quad']), form=np.concatenate(out['form']), box=np.concatenate(out['box']),
                z={road: np.concatenate(rows) for road, rows in out['z'].items()})


def inside_triangles(px, py, table, cell=3.):
    """Yields (point, triangle, w0, w1, w2) for every triangle of `table` a point lies in (plan)."""
    box = table['box']
    for points, tris in near_pairs(px, py, box[:, :2], box[:, 2:], cell):
        f = table['form'][tris]
        x, y = px[points], py[points]
        w0, w1 = f[:, 0] * x + f[:, 1] * y + f[:, 2], f[:, 3] * x + f[:, 4] * y + f[:, 5]
        w2 = 1. - w0 - w1
        ok = (w0 >= -1e-9) & (w1 >= -1e-9) & (w2 >= -1e-9)
        yield points[ok], tris[ok], w0[ok], w1[ok], w2[ok]


# ---- the sweep ---------------------------------------------------------------------------------------------------
def samples(net, spacing=SAMPLE_M):
    """Every checked lane's sample positions as one table: lane number, s, x, y, z, direction and left normal, and
    each lane's slice."""
    names = net['normal'] + net['junction']
    rows, where, at = [], {}, 0
    for number, lid in enumerate(names):
        lane = net['lanes'][lid]
        n = int(math.floor(lane['length'] / spacing + 1e-9))
        s = np.arange(n + 1) * spacing
        if lane['length'] - s[-1] > 1e-6:
            s = np.append(s, lane['length'])
        before = net['lanes'][lane['between'][0]] if lane['internal'] else None      # its direction, if needed
        heading = lane_points(before, [before['length']])[1][0] if before else None
        xyz, direction, left = lane_points(lane, s, heading)
        rows.append(np.column_stack([np.full(len(s), number), s, xyz, direction, left]))
        where[lid] = slice(at, at + len(s))
        at += len(s)
    table = np.concatenate(rows)
    return dict(names=names, where=where, lane=table[:, 0].astype(int), s=table[:, 1], xyz=table[:, 2:5],
                direction=table[:, 5:7], left=table[:, 7:9])


def deck_support(S, decks, own_height):
    """What carries the car at every sample, on both roads. `own_height`: {road: the lane graph's height of the
    car's own way at every sample}. Returns {road: level [n] (the deck under the lane centre nearest that height,
    or that height where there is none), height [3, n], deck [3, n] and the deck's slope there (slope [3, n, 2]:
    dz/dx, dz/dy) for the centre, the left and the right wheel track (nan and -1 without a deck on the car's
    level), lookup(point, deck) -> that deck's height under a point of the 3n (nan where it is not there)}."""
    n = len(S['s'])
    px = np.concatenate([S['xyz'][:, 0], S['xyz'][:, 0] + TRACK_M * S['left'][:, 0],
                         S['xyz'][:, 0] - TRACK_M * S['left'][:, 0]])
    py = np.concatenate([S['xyz'][:, 1], S['xyz'][:, 1] + TRACK_M * S['left'][:, 1],
                         S['xyz'][:, 1] - TRACK_M * S['left'][:, 1]])
    table = triangles(decks['xy'], decks['z'])
    point, deck, height, slope = [], [], {road: [] for road in decks['z']}, {road: [] for road in decks['z']}
    for points, tris, w0, w1, w2 in inside_triangles(px, py, table):
        point.append(points)
        deck.append(decks['owner'][table['quad'][tris]])
        f = table['form'][tris]
        for road in height:
            z = table['z'][road][tris]
            height[road].append(w0 * z[:, 0] + w1 * z[:, 1] + w2 * z[:, 2])
            slope[road].append(np.column_stack([f[:, 0] * (z[:, 0] - z[:, 2]) + f[:, 3] * (z[:, 1] - z[:, 2]),
                                                f[:, 1] * (z[:, 0] - z[:, 2]) + f[:, 4] * (z[:, 1] - z[:, 2])]))
    point = np.concatenate(point) if point else np.zeros(0, int)
    deck = np.concatenate(deck) if deck else np.zeros(0, int)
    height = {road: np.concatenate(rows) if rows else np.zeros(0) for road, rows in height.items()}
    slope = {road: np.concatenate(rows) if rows else np.zeros((0, 2)) for road, rows in slope.items()}
    sample = point % n
    centre = np.flatnonzero(point < n)
    out, decks_n = {}, len(decks['names'])
    for road, z in height.items():
        wanted = own_height[road]
        own = centre[first_of_groups(point[centre], np.abs(z[centre] - wanted[point[centre]]))]
        own = own[np.abs(z[own] - wanted[point[own]]) <= LEVEL_M]
        level = wanted.copy()
        level[point[own]] = z[own]
        on_level = np.flatnonzero(np.abs(z - level[sample]) <= LEVEL_M)
        top = on_level[first_of_groups(point[on_level], -z[on_level])]
        carried, by, tilt = np.full(3 * n, np.nan), np.full(3 * n, -1), np.full((3 * n, 2), np.nan)
        carried[point[top]], by[point[top]], tilt[point[top]] = z[top], deck[top], slope[road][top]
        key = point[on_level] * decks_n + deck[on_level]
        best = on_level[first_of_groups(key, -z[on_level])]
        keys, values = point[best] * decks_n + deck[best], z[best]      # rising, as first_of_groups sorts by key

        def lookup(points, which, keys=keys, values=values):
            which = np.asarray(which)
            asked = np.asarray(points) * decks_n + which
            if not len(keys):
                return np.full(len(asked), np.nan)
            k = np.clip(np.searchsorted(keys, asked), 0, len(keys) - 1)
            return np.where((keys[k] == asked) & (which >= 0), values[k], np.nan)
        apart = np.abs(z[own] - wanted[point[own]])
        out[road] = dict(level=level, height=carried.reshape(3, n), deck=by.reshape(3, n),
                         slope=tilt.reshape(3, n, 2), xy=np.column_stack([px, py]).reshape(3, n, 2), lookup=lookup,
                         deck_off_lane_graph_most_m=float(apart.max()) if len(apart) else None)
    return out


def track_steps(S, support):
    """Per sample and wheel track (0 left, 1 right): the step in height on the way to the lane's next sample, and
    how far the track rides above the deck the car's centre is on.

    A step is what the height's change differs by from what the deck's own slope gives, at the first sample and
    at the second: where the two differ in sign the surface only bends between them (0); where they agree the
    smaller is the step. So a change spread over more than one sample spacing counts as slope, not as a step."""
    n = len(S['s'])
    step, raised = np.zeros((2, n)), np.zeros((2, n))
    i = np.flatnonzero(S['lane'][1:] == S['lane'][:-1])                  # i and i + 1 on one lane
    centre = support['deck'][0]
    for side in (0, 1):
        track = side + 1
        h, d, tilt, xy = support['height'][track], support['deck'][track], support['slope'][track], support['xy'][track]
        both = i[(d[i] >= 0) & (d[i + 1] >= 0)]
        move, change = xy[both + 1] - xy[both], h[both + 1] - h[both]
        r1, r2 = change - (tilt[both] * move).sum(axis=1), change - (tilt[both + 1] * move).sum(axis=1)
        step[side, both] = np.where(np.sign(r1) == np.sign(r2), np.where(np.abs(r1) < np.abs(r2), r1, r2), 0.)
        j = np.flatnonzero((d >= 0) & (centre >= 0) & (d != centre))
        under = support['lookup'](track * n + j, centre[j])
        raised[side, j] = np.where(np.isnan(under), 0., h[j] - under)
    return step, raised


def _to_segment(x, y, a, b, u0=0., u1=1.):
    """Plan distance from points to the part u0..u1 of segments a-b."""
    d = b - a
    u = ((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) / np.maximum((d * d).sum(axis=1), 1e-12)
    u = np.clip(u, u0, u1)
    return np.hypot(x - a[:, 0] - u * d[:, 0], y - a[:, 1] - u * d[:, 1])


def barrier_distance(S, barriers, levels):
    """Per road, for every sample (inf beyond SEARCH_M): 'face', the plan distance to the nearest barrier face on
    the car's level where that face is BARRIER_ABOVE_M[0] or more above the car's deck, 'owner', that barrier's
    roadway, and 'outline', the distance to the barriers' plan outlines whatever their height above the deck (the
    foot of a barrier slopes: its toe is about 0.1 m nearer than its face)."""
    n = len(S['s'])
    px, py = S['xyz'][:, 0], S['xyz'][:, 1]
    xy = barriers['xy']
    out = {road: dict(face=np.full(n, np.inf), owner=np.full(n, -1), outline=np.full(n, np.inf)) for road in levels}

    def keep(road, name, points, quads, distance):
        ok = distance <= SEARCH_M
        points, quads, distance = points[ok], quads[ok], distance[ok]
        first = first_of_groups(points, distance)
        nearer = distance[first] < out[road][name][points[first]]
        out[road][name][points[first][nearer]] = distance[first][nearer]
        if name == 'face':
            out[road]['owner'][points[first][nearer]] = barriers['owner'][quads[first][nearer]]

    def on_level(road, points, quads):
        z, level = barriers['z'][road][quads], levels[road][points]
        return (z.max(axis=1) > level + BARRIER_ABOVE_M[0]) & (z.min(axis=1) < level + BARRIER_ABOVE_M[1])

    low, high = xy.min(axis=1), xy.max(axis=1)
    for points, quads in near_pairs(px, py, low - SEARCH_M, high + SEARCH_M, 2. * SEARCH_M, chunk=50000):
        for road in levels:
            ok = on_level(road, points, quads)
            p, q = points[ok], quads[ok]
            x, y, corners, z = px[p], py[p], xy[q], barriers['z'][road][q]
            floor = levels[road][p] + BARRIER_ABOVE_M[0]
            outline, face = np.full(len(p), np.inf), np.full(len(p), np.inf)
            crossed, ends = np.zeros(len(p), int), [np.zeros((len(p), 2)), np.zeros((len(p), 2))]
            for k in range(4):                       # the quad's four sides, each cut to its part above `floor`
                a, b, za, zb = corners[:, k], corners[:, (k + 1) % 4], z[:, k], z[:, (k + 1) % 4]
                outline = np.minimum(outline, _to_segment(x, y, a, b))
                up_a, up_b = za >= floor, zb >= floor
                t = np.clip((floor - za) / np.where(zb != za, zb - za, 1.), 0., 1.)
                face = np.minimum(face, np.where(up_a | up_b, _to_segment(x, y, a, b, np.where(up_a, 0., t),
                                                                          np.where(up_b, 1., t)), np.inf))
                crosses = up_a != up_b               # ...and the line across the face at that height
                at = a + t[:, None] * (b - a)
                for which in (0, 1):
                    ends[which] = np.where((crosses & (crossed == which))[:, None], at, ends[which])
                crossed += crosses
            face = np.minimum(face, np.where(crossed == 2, _to_segment(x, y, ends[0], ends[1]), np.inf))
            keep(road, 'outline', p, q, outline)
            keep(road, 'face', p, q, face)
    table = triangles(xy, barriers['z'])             # a point inside a face's outline: 0
    for points, tris, w0, w1, w2 in inside_triangles(px, py, table):
        quads = table['quad'][tris]
        for road in levels:
            ok = on_level(road, points, quads)
            z = table['z'][road][tris]
            above = w0 * z[:, 0] + w1 * z[:, 1] + w2 * z[:, 2] >= levels[road][points] + BARRIER_ABOVE_M[0]
            keep(road, 'outline', points[ok], quads[ok], np.zeros(int(ok.sum())))
            keep(road, 'face', points[ok & above], quads[ok & above], np.zeros(int((ok & above).sum())))
    return out


def read_lane_graph(path):
    """The lanes of a model lane graph as plan segments with heights (a [m, 3], b [m, 3]) and each one's way."""
    graph = json.loads(Path(path).read_text(encoding='utf-8'))
    a, b, way = [], [], []
    for lane in graph['lanes']:
        points = np.asarray(lane['pts'], float)
        a.append(points[:-1])
        b.append(points[1:])
        way.append(np.full(len(points) - 1, int(lane['way'])))
    return np.concatenate(a), np.concatenate(b), np.concatenate(way)


def own_way_heights(S, net, graph):
    """The road's height at every sample as a model lane graph has it: the height of the nearest point, in plan,
    of the lanes of the SUMO lane's own way (a junction lane: of the two ways it joins). SUMO's own heights are
    not used to tell the car's level: around a long junction SUMO's lanes are up to 2.06 m off the deck under
    them (node n50)."""
    a, b, way = graph
    n, reach = len(S['s']), 2. * SEARCH_M
    number = lambda edge: int(edge[1:]) if edge[1:].isdigit() else -1
    ways = np.full((2, n), -1, np.int64)
    for lid, part in S['where'].items():
        lane = net['lanes'][lid]
        ends = [net['lanes'][end]['edge'] for end in lane['between']] if lane['internal'] else [lane['edge']] * 2
        ways[0, part], ways[1, part] = number(ends[0]), number(ends[1])
    out, off = S['xyz'][:, 2].copy(), np.full(n, np.inf)       # no lane of the own way within reach: SUMO's height
    px, py = S['xyz'][:, 0], S['xyz'][:, 1]
    low, high = np.minimum(a, b)[:, :2] - reach, np.maximum(a, b)[:, :2] + reach
    for points, segs in near_pairs(px, py, low, high, 2. * reach):
        own = (way[segs] == ways[0, points]) | (way[segs] == ways[1, points])
        points, segs = points[own], segs[own]
        p, d = a[segs], b[segs] - a[segs]
        x, y = px[points], py[points]
        u = np.clip(((x - p[:, 0]) * d[:, 0] + (y - p[:, 1]) * d[:, 1]) /
                    np.maximum(d[:, 0] ** 2 + d[:, 1] ** 2, 1e-12), 0., 1.)
        distance = np.hypot(x - p[:, 0] - u * d[:, 0], y - p[:, 1] - u * d[:, 1])
        first = first_of_groups(points, distance)
        nearer = distance[first] < off[points[first]]
        k = first[nearer]
        off[points[k]], out[points[k]] = distance[k], p[k, 2] + u[k] * d[k, 2]
    return out, off


def model_lane_distance(S, graph, own_height):
    """Plan distance from every sample to the nearest model lane within OTHER_LEVEL_M of the road's height there
    (inf beyond 2 SEARCH_M)."""
    a, b, _ = graph
    n, reach = len(S['s']), 2. * SEARCH_M
    px, py = S['xyz'][:, 0], S['xyz'][:, 1]
    out = np.full(n, np.inf)
    low, high = np.minimum(a, b)[:, :2] - reach, np.maximum(a, b)[:, :2] + reach
    for points, segs in near_pairs(px, py, low, high, 2. * reach):
        p, q = a[segs], b[segs]
        d = q - p
        x, y = px[points], py[points]
        u = np.clip(((x - p[:, 0]) * d[:, 0] + (y - p[:, 1]) * d[:, 1]) /
                    np.maximum(d[:, 0] ** 2 + d[:, 1] ** 2, 1e-12), 0., 1.)
        distance = np.hypot(x - p[:, 0] - u * d[:, 0], y - p[:, 1] - u * d[:, 1])
        ok = np.abs(p[:, 2] + u * d[:, 2] - own_height[points]) <= OTHER_LEVEL_M
        points, distance = points[ok], distance[ok]
        first = first_of_groups(points, distance)
        out[points[first]] = np.minimum(out[points[first]], distance[first])
    return out


def crossings(net, names, height=None):
    """Where two checked lanes cross in plan on different levels: rows (lane, s, other lane, other s, height
    difference), each crossing once for each of its two lanes. `height(lane, s)`: the road's height there; without
    it SUMO's own lane heights are compared."""
    lane, a, b, start, factor = [], [], [], [], []
    for number, lid in enumerate(names):
        shape = net['lanes'][lid]['shape']
        run = np.linalg.norm(np.diff(shape, axis=0), axis=1)
        parts = np.maximum(np.ceil(run / 10.), 1).astype(int)        # no piece longer than 10 m: small boxes
        k = np.repeat(np.arange(len(run)), parts)
        u = (np.arange(len(k)) - np.repeat(np.cumsum(parts) - parts, parts)) / parts[k]
        shape = np.vstack([shape[k] + u[:, None] * (shape[k + 1] - shape[k]), shape[-1:]])
        run = np.linalg.norm(np.diff(shape, axis=0), axis=1)
        lane.append(np.full(len(run), number))
        a.append(shape[:-1])
        b.append(shape[1:])
        start.append(np.concatenate([[0.], np.cumsum(run)[:-1]]))
        factor.append(np.full(len(run), net['lanes'][lid]['length'] / run.sum() if run.sum() > 0 else 1.))
    lane, a, b, start, factor = (np.concatenate(v) for v in (lane, a, b, start, factor))
    middle = (a[:, :2] + b[:, :2]) / 2.
    longest = float(np.hypot(*(b[:, :2] - a[:, :2]).T).max())
    low, high = np.minimum(a, b)[:, :2] - longest / 2., np.maximum(a, b)[:, :2] + longest / 2.
    rows = []
    for i, j in near_pairs(middle[:, 0], middle[:, 1], low, high, max(longest, 5.)):
        keep = lane[i] < lane[j]
        i, j = i[keep], j[keep]
        p, r, q, t = a[i, :2], b[i, :2] - a[i, :2], a[j, :2], b[j, :2] - a[j, :2]
        cross = r[:, 0] * t[:, 1] - r[:, 1] * t[:, 0]
        ok = np.abs(cross) > 1e-12
        safe = np.where(ok, cross, 1.)
        u = ((q[:, 0] - p[:, 0]) * t[:, 1] - (q[:, 1] - p[:, 1]) * t[:, 0]) / safe
        v = ((q[:, 0] - p[:, 0]) * r[:, 1] - (q[:, 1] - p[:, 1]) * r[:, 0]) / safe
        ok &= (u >= 0.) & (u <= 1.) & (v >= 0.) & (v <= 1.)
        i, j, u, v = i[ok], j[ok], u[ok], v[ok]
        dz = (a[j, 2] + v * (b[j, 2] - a[j, 2])) - (a[i, 2] + u * (b[i, 2] - a[i, 2]))
        run_i, run_j = np.linalg.norm(b[i] - a[i], axis=1), np.linalg.norm(b[j] - a[j], axis=1)
        for k in range(len(i)):
            one, other = names[lane[i[k]]], names[lane[j[k]]]
            si, sj = (start[i[k]] + u[k] * run_i[k]) * factor[i[k]], (start[j[k]] + v[k] * run_j[k]) * factor[j[k]]
            apart = float(dz[k]) if height is None else height(other, sj) - height(one, si)
            if abs(apart) > OTHER_LEVEL_M:
                rows.append((one, float(si), other, float(sj), apart))
                rows.append((other, float(sj), one, float(si), -apart))
    return sorted(set(rows))


def kinks(lane, least=KINK_DEG):
    """[(s, degrees to the left)] where a lane's shape turns by `least` degrees or more at one of its points."""
    shape = lane['shape']
    step = np.diff(shape, axis=0)
    flat = np.hypot(step[:, 0], step[:, 1])
    done = np.cumsum(np.linalg.norm(step, axis=1))
    ok = flat > 1e-6
    if ok.sum() < 2:
        return []
    heading = np.arctan2(step[ok, 1], step[ok, 0])
    turn = np.degrees((np.diff(heading) + np.pi) % (2. * np.pi) - np.pi)
    factor = lane['length'] / done[-1] if done[-1] > 0. else 1.
    return [(float(done[ok][k] * factor), float(turn[k])) for k in np.flatnonzero(np.abs(turn) >= least)]


def stretches(s, flags, join=JOIN_M):
    """[(first, last)] sample indices of the runs of True in `flags`, runs closer than `join` metres made one."""
    index = np.flatnonzero(flags)
    if not len(index):
        return []
    cut = np.flatnonzero(s[index[1:]] - s[index[:-1]] > join + 1e-9)
    first, last = np.concatenate([[index[0]], index[cut + 1]]), np.concatenate([index[cut], [index[-1]]])
    return list(zip(first.tolist(), last.tolist()))


def lane_report(S, part, road, numbers, deck_names, barrier_names):
    """One lane on one road: its numbers, its faults and what is watched, each with the s-range."""
    s = S['s'][part]
    offset = part.start
    support, barrier = numbers['support'][road], numbers['barrier'][road]
    step, raised = numbers['steps'][road]
    faults, watch = [], []
    r3 = lambda v: None if v is None or not math.isfinite(v) else round(float(v), 3)
    near, toe, owner = barrier['face'][part], barrier['outline'][part], barrier['owner']
    for a, b in stretches(s, near < PHYSX_HALF_WIDTH_M):
        k = a + int(np.argmin(near[a:b + 1]))
        inside = near[a:b + 1] < TRACK_M
        faults.append(dict(kind='barrier', s0=r3(s[a]), s1=r3(s[b]), nearest_m=r3(near[k]), at_s=r3(s[k]),
                           body_edge_m=r3(near[k] - PHYSX_HALF_WIDTH_M), toe_nearest_m=r3(float(toe[a:b + 1].min())),
                           inside_wheel_track_m=r3(float(np.diff(s[a:b + 1])[inside[1:] & inside[:-1]].sum())),
                           barrier_of=barrier_names[owner[offset + k]]))
    margin = (near >= PHYSX_HALF_WIDTH_M) & (near < PHYSX_HALF_WIDTH_M + SIDE_MARGIN_M)
    for a, b in stretches(s, margin):
        k = a + int(np.argmin(near[a:b + 1]))
        faults.append(dict(kind='barrier', margin_only=True, s0=r3(s[a]), s1=r3(s[b]), nearest_m=r3(near[k]),
                           at_s=r3(s[k]), body_edge_m=r3(near[k] - PHYSX_HALF_WIDTH_M),
                           toe_nearest_m=r3(float(toe[a:b + 1].min())), barrier_of=barrier_names[owner[offset + k]]))
    for track, name in ((0, 'centre'), (1, 'left'), (2, 'right')):
        for a, b in stretches(s, support['deck'][track][part] < 0):
            faults.append(dict(kind='no_deck', track=name, s0=r3(s[a]), s1=r3(s[b])))
    for side, name in ((0, 'left'), (1, 'right')):
        mine, other = step[side][part], step[1 - side][part]
        for k in np.flatnonzero(np.abs(mine) >= LIP_M):
            alone = not (np.abs(other[(s >= s[k] - 1.) & (s <= s[k] + 1.)]) >= LIP_M).any()
            decks = support['deck'][side + 1][part]
            row = dict(kind='step' if abs(mine[k]) > STEP_M_LIMIT else 'lip', track=name, s0=r3(s[k]),
                       s1=r3(s[min(k + 1, len(s) - 1)]), step_cm=round(float(mine[k]) * 100., 1), one_sided=alone,
                       from_deck=deck_names[decks[k]], to_deck=deck_names[decks[min(k + 1, len(s) - 1)]])
            (faults if row['kind'] == 'step' else watch).append(row)
        up = raised[side][part]
        for a, b in stretches(s, up > STEP_M_LIMIT):
            k = a + int(np.argmax(up[a:b + 1]))
            faults.append(dict(kind='raised', track=name, s0=r3(s[a]), s1=r3(s[b]),
                               most_cm=round(float(up[k]) * 100., 1), at_s=r3(s[k]),
                               on_deck=deck_names[support['deck'][side + 1][part][k]],
                               car_on_deck=deck_names[support['deck'][0][part][k]]))
    far = np.minimum(numbers['model_lane'][part], 2. * SEARCH_M)        # 10 stands for "10 m or more"
    for a, b in stretches(s, far > SERVER_LIMIT_M):
        faults.append(dict(kind='model_lane', s0=r3(s[a]), s1=r3(s[b]), most_m=r3(float(far[a:b + 1].max()))))
    for at, other, other_s, dz in numbers['crossings'].get(S['names'][S['lane'][part.start]], ()):
        watch.append(dict(kind='crossing', s0=r3(at), s1=r3(at), other_lane=other, other_s=r3(other_s),
                          other_is_higher_by_m=round(dz, 2)))
    for at, degrees in numbers['kinks'].get(S['names'][S['lane'][part.start]], ()):
        watch.append(dict(kind='kink', s0=r3(at), s1=r3(at), degrees_left=round(degrees, 1)))
    k = int(np.argmin(near))
    out = dict(verdict='ok' if not faults else 'faults',
               barrier_nearest_m=r3(near[k]), barrier_nearest_at_s=r3(s[k]) if math.isfinite(near[k]) else None,
               body_edge_to_barrier_m=r3(near[k] - PHYSX_HALF_WIDTH_M), barrier_toe_nearest_m=r3(float(toe.min())),
               model_lane_most_m=r3(float(far.max())), crossings=sum(1 for w in watch if w['kind'] == 'crossing'))
    if faults:
        out['faults'] = sorted(faults, key=lambda f: (f['s0'], f['kind']))
    if watch:
        out['watch'] = sorted(watch, key=lambda f: (f['s0'], f['kind']))
    return out


def spread(net, lane, s0, s1, before=BEFORE_M, after=AFTER_M):
    """A stretch lengthened by `before` ahead of it and `after` behind its end: [(lane, s0, s1, part, neighbour)].
    Where it passes the lane's ends it is carried over to every lane before ('before', with the lane that follows
    on the way to the stretch) and every lane after ('after', with the lane it came through); 'at' is the
    stretch's own lane."""
    lanes, out, seen = net['lanes'], [], set()

    def add(lid, a, b, part, neighbour):
        length = lanes[lid]['length']
        out.append((lid, max(0., a), min(length, b), part, neighbour))
        if (lid, 'back') not in seen and a < 0.:
            seen.add((lid, 'back'))
            for other in net['behind'][lid]:
                add(other, lanes[other]['length'] + a, lanes[other]['length'], 'before', lid)
        if (lid, 'on') not in seen and b > length:
            seen.add((lid, 'on'))
            for other in net['ahead'][lid]:
                add(other, 0., b - length, 'after', lid)
    add(lane, s0 - before, s1 + after, 'at', None)
    return out


def merged(rows):
    """[lane, s0, s1, reason] rows with the overlapping ones of a lane and reason made one."""
    out = []
    for row in sorted(rows):
        last = out[-1] if out else None
        if last and last[0] == row[0] and last[3] == row[3] and row[1] <= last[2] + 1e-9:
            last[2] = max(last[2], row[2])
        else:
            out.append(list(row))
    return out


def flat_lists(net, lanes_report, road):
    """The road's `avoid` and `watch` lists from the lanes' faults, with the margins: [lane, s0, s1, reason], and
    the avoided stretches again with where each comes from (`bad_place` reads those)."""
    avoid, watch, detail = [], [], []
    for lid, report in lanes_report.items():
        for fault in report[road].get('faults', ()):
            for other, a, b, part, neighbour in spread(net, lid, fault['s0'], fault['s1']):
                avoid.append((other, round(a, 2), round(b, 2), fault['kind']))
                row = dict(lane=other, s0=round(a, 2), s1=round(b, 2), reason=fault['kind'], part=part, fault_lane=lid,
                           fault_s0=fault['s0'], fault_s1=fault['s1'], margin_only=bool(fault.get('margin_only')))
                if part == 'before':
                    row['next_lane'] = neighbour
                elif part == 'after':
                    row['previous_lane'] = neighbour
                detail.append(row)
        for item in report[road].get('watch', ()):
            watch += [(other, round(a, 2), round(b, 2), item['kind'])
                      for other, a, b, _, _ in spread(net, lid, item['s0'], item['s1'], 2., 2.)]
    order = lambda rows: sorted(merged(rows), key=lambda r: (r[0], r[1], r[3]))
    return order(avoid), order(watch), detail


def sweep(root=ROOT, network=NETWORK, roads=ROADS, rounded=ROUNDED, lane_graph=LANE_GRAPH,
          lane_graph_rounded=LANE_GRAPH_ROUNDED, spacing=SAMPLE_M, circulating=None, log=print):
    """The whole check. Returns the table that `main` writes."""
    root, started = Path(root), time.perf_counter()
    net = read_network(root / network, circulating)
    meshes = road_meshes(root / roads, root / rounded)
    S = samples(net, spacing)
    graph = read_lane_graph(root / lane_graph)
    own_height, own_off = {}, {}
    own_height['model'], own_off['model'] = own_way_heights(S, net, graph)
    own_height['smooth'], own_off['smooth'] = own_way_heights(S, net, read_lane_graph(root / lane_graph_rounded)) \
        if (root / lane_graph_rounded).is_file() else (own_height['model'], own_off['model'])
    log(f'{len(S["names"])} lanes ({len(net["normal"])} circulating, {len(net["junction"])} junction), '
        f'{len(S["s"])} samples every {spacing} m; {len(meshes["Deck"]["names"])} decks with '
        f'{len(meshes["Deck"]["xy"])} quads, {len(meshes["Barrier"]["names"])} barriers with '
        f'{len(meshes["Barrier"]["xy"])} quads; read in {time.perf_counter() - started:.1f} s')
    support = deck_support(S, meshes['Deck'], own_height)
    log(f'decks under the cars: {time.perf_counter() - started:.1f} s')
    numbers = dict(support=support, steps={road: track_steps(S, support[road]) for road in support},
                   barrier=barrier_distance(S, meshes['Barrier'], {road: support[road]['level'] for road in support}))
    log(f'barriers: {time.perf_counter() - started:.1f} s')
    numbers['model_lane'] = model_lane_distance(S, graph, own_height['model'])
    height = lambda lid, s: float(np.interp(s, S['s'][S['where'][lid]], own_height['model'][S['where'][lid]]))
    crossed = {}
    for lane, at, other, other_s, dz in crossings(net, S['names'], height):
        crossed.setdefault(lane, []).append((at, other, other_s, dz))
    by_sumo_height = {tuple(sorted((lane, other))) for lane, _, other, _, _ in crossings(net, S['names'])}
    sumo_off = np.abs(S['xyz'][:, 2] - own_height['model'])
    numbers['crossings'] = crossed
    numbers['kinks'] = {lid: kinks(net['lanes'][lid]) for lid in S['names']}
    turns = [(abs(degrees), lid) for lid, rows in numbers['kinks'].items() for _, degrees in rows]
    lanes_report = {}
    for lid in S['names']:
        lane, part = net['lanes'][lid], S['where'][lid]
        row = dict(length=lane['length'], kind='junction' if lane['internal'] else 'circulating',
                   policy_cars_use_it=(lid in net['policy']) if not lane['internal'] else
                   all(end in net['policy'] for end in lane['between']))
        if lane['internal']:
            row['between'] = list(lane['between'])
        for road in support:
            row[road] = lane_report(S, part, road, numbers, meshes['Deck']['names'], meshes['Barrier']['names'])
        row['verdict'] = 'ok' if all(row[road]['verdict'] == 'ok' for road in support) else 'faults'
        lanes_report[lid] = row
    by_road = {road: flat_lists(net, lanes_report, road) for road in support}
    union = lambda k: sorted(merged([tuple(r) for road in by_road for r in by_road[road][k]]),
                             key=lambda r: (r[0], r[1], r[3]))
    detail = {}
    for road in by_road:                             # a stretch that is the same on both roads: one row
        for row in by_road[road][2]:
            detail.setdefault(json.dumps(row, sort_keys=True), dict(row, roads=[]))['roads'].append(road)
    pairs = {tuple(sorted((lane, other))) for lane, rows in crossed.items() for _, other, _, _ in rows}
    normal_pairs = {p for p in pairs if not p[0].startswith(':') and not p[1].startswith(':')}
    way = lambda lid: net['lanes'][lid]['edge']
    totals = {}
    for road in support:
        kinds = {}
        for lid, row in lanes_report.items():
            for fault in row[road].get('faults', ()):
                kind = fault['kind'] + ('_margin_only' if fault.get('margin_only') else '')
                kinds.setdefault(kind, set()).add(lid)
            for item in row[road].get('watch', ()):
                kinds.setdefault(item['kind'], set()).add(lid)
        totals[road] = dict(lanes_ok=sum(1 for r in lanes_report.values() if r[road]['verdict'] == 'ok'),
                            lanes_with_faults=sum(1 for r in lanes_report.values() if r[road]['verdict'] != 'ok'),
                            lanes_by_kind={k: len(v) for k, v in sorted(kinds.items())},
                            avoid_stretches=len(by_road[road][0]),
                            avoid_m=round(sum(b - a for _, a, b, _ in by_road[road][0]), 1),
                            least_barrier_m=min((r[road]['barrier_nearest_m'] for r in lanes_report.values()
                                                 if r[road]['barrier_nearest_m'] is not None), default=None),
                            most_from_model_lane_m=max(r[road]['model_lane_most_m'] or 0.
                                                       for r in lanes_report.values()))
    took = time.perf_counter() - started
    log(f'done in {took:.1f} s')
    return dict(
        schema='loop_physics_road_check_v01', made='experiments/loop_physics_road_check.py',
        what='offline geometry only: SUMO lane centrelines against the model\'s Deck and Barrier meshes; no physics, '
             'no SUMO run',
        network=network, roads=dict(model=roads, smooth=f'{roads} with the points of {rounded}'),
        lane_graph=lane_graph, lane_graph_rounded=lane_graph_rounded, rounded_meshes=len(meshes['rounded_meshes']),
        rounded_moved_in_plan_m=meshes['rounded_moved_in_plan_m'],
        settings=dict(sample_m=spacing, physx_half_width_m=PHYSX_HALF_WIDTH_M, physx_length_m=PHYSX_LENGTH_M,
                      wheel_track_m=TRACK_M, level_m=LEVEL_M, other_level_m=OTHER_LEVEL_M,
                      step_limit_m=STEP_M_LIMIT, lip_m=LIP_M, kink_deg=KINK_DEG, server_limit_m=SERVER_LIMIT_M,
                      barrier_band_above_deck_m=list(BARRIER_ABOVE_M), search_m=SEARCH_M),
        margins=dict(note='choices, not measurements', barrier_side_m=SIDE_MARGIN_M, before_m=BEFORE_M,
                     after_m=AFTER_M, watch_before_after_m=2.,
                     carried_over='onto every lane before and after where a stretch passes its lane\'s end'),
        simplifications=[
            'a barrier is its faces in plan, cut to the part from the band\'s lower to its upper height above the '
            'car\'s deck; toe_nearest_m is the outline with the sloping foot down to the deck',
            'the band is assumed (a body\'s sill and roof), not read from the vehicle package',
            'the body is a strip of its half width along SUMO\'s lane centreline: no cut-in on curves, no tracking '
            'error, no lane change',
            'a wheel track is a line 0.85 m from the centre, not a tire\'s width',
            'a mesh quad is two triangles (0-1-2, 0-2-3), which need not be PhysX\'s split',
            'a step is a change of a wheel track\'s height between two samples beyond what the deck\'s slope at either '
            'sample gives; a change spread over more than one sample spacing counts as slope',
            'the car\'s level is the Deck mesh under the lane centre nearest the lane graph\'s height of the lane\'s '
            'own way (each road\'s own lane graph), and the decks within level_m of it; the highest of those under a '
            'point carries the wheel. SUMO\'s lane heights are not used for this (see '
            'sumo_height_off_lane_graph_most_m)',
            'only Deck and Barrier meshes under /World/Freeway of the model\'s source layer are read: not bridge '
            'bodies, piers, poles or street tiles, and not la_10_110_flat.usdc that the server loads',
            'a model lane is on the same level when within other_level_m of the own way\'s height (as-built lane '
            'graph)',
            'crossings are between the lanes\' shape lines as SUMO has them, between checked lanes only; the two '
            'heights are the as-built lane graph\'s',
            'a lane position is scaled onto the lane\'s shape by shape length / lane length (SUMO\'s rule: '
            'against SUMO 1.27.1\'s convert2D on 688 lanes at 9 positions each the largest difference was 0.0083 m)',
            'a kink is a turn at one point of SUMO\'s lane shape; it is a fault of the centreline, not of the road'],
        samples_without_own_way_lane_within_10_m=int(np.isinf(own_off['model']).sum()),
        own_way_lane_most_m=round(float(own_off['model'][np.isfinite(own_off['model'])].max()), 3),
        sumo_height_off_lane_graph_most_m=round(float(sumo_off.max()), 2),
        sumo_height_off_lane_graph_over_half_m_samples=int((sumo_off > .5).sum()),
        deck_off_lane_graph_most_m={road: round(support[road]['deck_off_lane_graph_most_m'] or 0., 3)
                                    for road in support},
        lanes_checked=dict(circulating=len(net['normal']), junction=len(net['junction']),
                           junction_left_out_not_between_circulating_ways=len(net['left_out']),
                           policy_cars_keep_to=len(net['policy']),
                           metres=round(sum(net['lanes'][lid]['length'] for lid in S['names']), 1),
                           samples=int(len(S['s']))),
        crossings=dict(lane_pairs=len(pairs), circulating_lane_pairs=len(normal_pairs),
                       circulating_way_pairs=len({tuple(sorted((way(a), way(b)))) for a, b in normal_pairs}),
                       lane_pairs_by_sumo_heights=len(by_sumo_height),
                       circulating_lane_pairs_by_sumo_heights=len({p for p in by_sumo_height
                                                                   if ':' not in p[0] + p[1]})),
        kinks=dict(over_5_deg=sum(1 for d, _ in turns if d >= 5.), over_10_deg=sum(1 for d, _ in turns if d >= 10.),
                   lanes_with_one_over_10_deg=len({lid for d, lid in turns if d >= 10.}),
                   most_deg=round(max((d for d, _ in turns), default=0.), 1),
                   most_on=max(turns, default=(0., None))[1]),
        totals=totals, seconds=round(took, 1),
        avoid=union(0), watch=union(1), avoid_detail=list(detail.values()),
        avoid_by_road={road: by_road[road][0] for road in by_road},
        watch_by_road={road: by_road[road][1] for road in by_road},
        lanes=lanes_report)


# ---- asking the table --------------------------------------------------------------------------------------------
_TABLES, _BY_LANE = {}, {}


def load(table=None):
    """The check's table: a dict as `sweep` returns it, or the path of a road-check.json (default: OUT)."""
    if isinstance(table, dict):
        return table
    path = Path(table) if table is not None else ROOT / OUT
    key = str(path.resolve())
    if key not in _TABLES:
        _TABLES[key] = json.loads(path.read_text(encoding='utf-8'))
    return _TABLES[key]


def _by_lane(table, road=None):
    """{lane: [row of avoid_detail]} of the table (one road's rows when `road` is given)."""
    cache = _BY_LANE.setdefault(id(table), (table, {}))[1]   # the table is kept, so its id is never another's
    if road not in cache:
        out = {}
        for row in table['avoid_detail']:
            if road is None or road in row['roads']:
                out.setdefault(row['lane'], []).append(row)
        cache[road] = out
    return cache[road]


def _reasons(rows, s0, s1, came_from, goes_to, reasons, margin):
    """The rows of one lane that apply to a car between s0 and s1 of it (see `bad_place`)."""
    found = []
    for row in rows:
        if row['s0'] - 1e-9 > s1 or s0 > row['s1'] + 1e-9 or row['reason'] not in reasons:
            continue
        if row['margin_only'] and not margin:
            continue
        if row['part'] == 'before' and goes_to and row['next_lane'] not in goes_to:
            continue
        if row['part'] == 'after' and came_from and row['previous_lane'] not in came_from:
            continue
        found.append(row)
    return found


def bad_place(lane, s, table=None, road=None, reasons=AVOIDED, came_from=None, goes_to=None, margin=True):
    """The reason a PhysX car must not be at position `s` of `lane` (margins included), or None. More than one
    reason: joined by '+'.

    `road`: 'model' or 'smooth' for one road's list; by default a place bad on either. `came_from`, `goes_to`: the
    lane the car was on before this one and the lane its route takes next (junction lanes count). A stretch's
    margins reach into the lanes before and after it, and several lanes can lead to one lane: with these given, a
    car that came by another lane, or leaves by another, is not stopped for a place it does not pass. Without
    them every such lane counts. `margin=False` leaves out the stretches where a barrier is only within
    SIDE_MARGIN_M of the body's edge."""
    rows = _by_lane(load(table), road).get(lane, ())
    came, goes = ((name,) if isinstance(name, str) else name for name in (came_from, goes_to))
    found = sorted({row['reason'] for row in _reasons(rows, s, s, came, goes, reasons, margin)})
    return '+'.join(found) if found else None


def watched_place(lane, s, table=None, road=None):
    """What is watched at position `s` of `lane` (lips, crossings on another level, kinks; 2 m either side), or
    None."""
    table = load(table)
    rows = table['watch'] if road is None else table['watch_by_road'][road]
    found = sorted({reason for name, s0, s1, reason in rows if name == lane and s0 - 1e-9 <= s <= s1 + 1e-9})
    return '+'.join(found) if found else None


# ---- the cars of a saved run -------------------------------------------------------------------------------------
def _natural(name):
    head, _, tail = name.rpartition('_')
    return (head, int(tail)) if tail.isdigit() else (name, -1)


def car_paths(run, net=None, root=ROOT, network=NETWORK):
    """The stretches of lane each policy car of a saved loop run drove: {car: [(lane, s0, s1, t0, t1)]}, and how
    exact they are. `run`: the run's folder, its traces.npz or its cars.csv.

    traces.npz has every car's lane each 0.1 s (-1 on a junction lane) and no position. With positions.npz (x, y
    each 0.2 s) a lane's first and last stretch are cut at the car's place; a lane driven from the lane before
    it to the lane after it counts whole, as do the junction lanes between. Without positions.npz every lane the
    car was on counts whole."""
    run = Path(run)
    folder = run if run.is_dir() else run.parent
    net = net or read_network(Path(root) / network)
    data = np.load(folder / 'traces.npz')
    ids, names = [str(v) for v in data['ids']], [str(v) for v in data['lanes']]
    cars = [c for c in ids if c.startswith('agent_')]
    if (folder / 'cars.csv').is_file():
        with open(folder / 'cars.csv', newline='', encoding='utf-8') as f:
            listed = [row['car'] for row in csv.DictReader(f) if row.get('who') == 'policy']
        cars = [c for c in ids if c in set(listed)] or cars
    places = None
    if (folder / 'positions.npz').is_file():
        p = np.load(folder / 'positions.npz')
        column = {str(v): k for k, v in enumerate(p['ids'])}
        places = (np.asarray(p['t'], float), p['xy'], column)
    lanes, out = net['lanes'], {}
    for car in sorted(cars, key=_natural):
        trace = data['lane'][:, ids.index(car)]
        on = np.flatnonzero(trace >= 0)
        if not len(on):
            out[car] = []
            continue
        change = np.flatnonzero(trace[on][1:] != trace[on][:-1])
        first, last = np.concatenate([[on[0]], on[change + 1]]), np.concatenate([on[change], [on[-1]]])
        visits = [(names[trace[a]], (a + 1) * .1, (b + 1) * .1) for a, b in zip(first.tolist(), last.tolist())]
        rows = []
        for k, (lid, t0, t1) in enumerate(visits):
            came = visits[k - 1][0] if k else None
            goes = visits[k + 1][0] if k + 1 < len(visits) else None
            s0, s1 = 0., lanes[lid]['length']
            linked_in, linked_out = (came, lid) in net['via'], (lid, goes) in net['via']
            if places is not None and not (linked_in and linked_out):
                t, xy, column = places
                mine = np.flatnonzero((t >= t0 - .05) & (t <= t1 + .05))
                at = [lane_position(lanes[lid], *xy[i, column[car]])[0] for i in mine
                      if car in column and np.isfinite(xy[i, column[car]]).all()]
                if at:                               # a lane change or the run's start or end: 0.2 s between places
                    if not linked_in:
                        s0 = max(0., min(at) - BEFORE_M)
                    if not linked_out:
                        s1 = min(lanes[lid]['length'], max(at) + BEFORE_M)
            if linked_in:
                rows += [(j, 0., lanes[j]['length'], t0, t0) for j in net['via'][came, lid]]
            elif k and first[k] - last[k - 1] > 1:   # a lane change on a junction: every junction lane it may have used
                rows += [(j, 0., lanes[j]['length'], t0, t0) for (a, b), chain in net['via'].items()
                         if a == came or b == lid for j in chain]
            rows.append((lid, s0, s1, round(t0, 1), round(t1, 1)))
        if on[-1] < len(trace) - 1 and visits:         # the run ended on a junction lane: every one ahead
            rows += [(j, 0., lanes[j]['length'], visits[-1][2], visits[-1][2])
                     for (a, b), chain in net['via'].items() if a == visits[-1][0] for j in chain]
        out[car] = rows
    return out, ('lane changes and the run\'s ends cut at the car\'s place (positions.npz)' if places is not None
                 else 'every lane counted whole (no positions.npz)')


def choose_cars(run, count=24, table=None, road=None, net=None, root=ROOT, network=NETWORK, margin=True):
    """The policy cars of a saved SUMO loop run, the best for a physics run first: cars whose saved path stays off
    every avoided place, then those with the fewest watched places on it (crossings of their own path on another
    level first, then kinks of 10 degrees or more, then lips), then by name. Returns dict(chosen: the first
    `count` names, clean: every clean car, cars: one row a car, how).

    A crossing counts as "of the car's own path" when the other lane's way is one the car drives within 13 ways
    after or 10 before (a stand-in for the route SUMO maps its shadow onto). `margin=False`: as in `bad_place`.
    A saved SUMO path is a guide, not a promise: physics will not repeat it exactly."""
    table = load(table)
    net = net or read_network(Path(root) / network)
    paths, how = car_paths(run, net=net, root=root, network=network)
    avoid = _by_lane(table, road)
    way = lambda lid: [net['lanes'][end]['edge'] for end in net['lanes'][lid].get('between', (lid,))]
    rows = []
    for car, path in paths.items():
        hits, seen = [], set()
        ways, order = [], []                         # the ways the car drove, and each path row's place among them
        for lane, *_ in path:
            if not lane.startswith(':') and (not ways or ways[-1] != net['lanes'][lane]['edge']):
                ways.append(net['lanes'][lane]['edge'])
            order.append(max(len(ways) - 1, 0))
        for k, (lane, s0, s1, t0, t1) in enumerate(path):
            came, goes = set(), set()                # back and on to the next lane of a way: where a junction lane
            for j in range(k - 1, -1, -1):           # is not known, every one the car may have used is in the path
                came.add(path[j][0])
                if not path[j][0].startswith(':'):
                    break
            for j in range(k + 1, len(path)):
                goes.add(path[j][0])
                if not path[j][0].startswith(':'):
                    break
            for row in _reasons(avoid.get(lane, ()), s0, s1, came, goes, AVOIDED, margin):
                fault = (row['reason'], row['fault_lane'], row['fault_s0'], row['fault_s1'], row['margin_only'])
                if all(fault != h['fault'] for h in hits):       # a fault once, at the first lane that meets it
                    hits.append(dict(fault=fault, reason=row['reason'], lane=row['fault_lane'], s0=row['fault_s0'],
                                     s1=row['fault_s1'], margin_only=row['margin_only'], met_on=lane,
                                     on_that_lane_from_s=round(t0, 1), to_s=round(t1, 1)))
            report = table['lanes'].get(lane, {})
            for which in ((road,) if road else ('model', 'smooth')):
                for item in report.get(which, {}).get('watch', ()):
                    if not (s0 <= item['s1'] and item['s0'] <= s1):
                        continue
                    kind = item['kind']
                    if kind == 'kink' and abs(item['degrees_left']) >= 10.:
                        kind = 'sharp_kink'
                    if kind == 'crossing' and set(way(item['other_lane'])) & set(ways[max(order[k] - 10, 0):
                                                                                     order[k] + 14]):
                        kind = 'own_crossing'
                    seen.add((lane, item['s0'], kind, item.get('track'), item.get('other_lane')))
        for hit in hits:
            del hit['fault']
        count_of = lambda kind: sum(1 for item in seen if item[2] == kind)
        rows.append(dict(car=car, clean=not hits, avoided_places=hits, crossings_of_own_path=count_of('own_crossing'),
                         other_crossings=count_of('crossing'), kinks_of_10_deg=count_of('sharp_kink'),
                         smaller_kinks=count_of('kink'), lips=count_of('lip'), ways=len(ways)))
    rows.sort(key=lambda r: (not r['clean'], len(r['avoided_places']), r['crossings_of_own_path'],
                             r['kinks_of_10_deg'], r['lips'], _natural(r['car'])))
    clean = [r['car'] for r in rows if r['clean']]
    return dict(run=str(run), how=how, policy_cars=len(rows), clean=clean, chosen=[r['car'] for r in rows[:count]],
                chosen_all_clean=len(clean) >= count, cars=rows)


def clean_in_all(runs, count=24, table=None, road=None, root=ROOT, network=NETWORK, margin=True):
    """Policy cars that are clean in every one of `runs` (the rule run and the network's run of one seed, say),
    those with the fewest watched places over the runs first (as `choose_cars` orders them)."""
    net = read_network(Path(root) / network)
    each = [choose_cars(run, count, table, road, net=net, root=root, network=network, margin=margin) for run in runs]
    worst = {}
    for result in each:
        for row in result['cars']:
            mine = (row['crossings_of_own_path'], row['kinks_of_10_deg'], row['lips'])
            worst[row['car']] = tuple(max(a, b) for a, b in zip(worst.get(row['car'], (0, 0, 0)), mine))
    clean = set(each[0]['clean']).intersection(*(set(r['clean']) for r in each[1:]))
    order = sorted(clean, key=lambda car: (worst[car], _natural(car)))
    return dict(runs=[str(r) for r in runs], how=[r['how'] for r in each], policy_cars=each[0]['policy_cars'],
                clean_in_all=sorted(clean, key=_natural), clean_count=len(clean), chosen=order[:count],
                clean_and_no_crossing_of_own_path=sorted((c for c in clean if worst[c][0] == 0), key=_natural),
                most_watched={car: dict(zip(('crossings_of_own_path', 'kinks_of_10_deg', 'lips'), worst[car]))
                              for car in order},
                each=each)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', default=OUT, help='the table to write, or to read with --cars')
    p.add_argument('--network', default=NETWORK)
    p.add_argument('--sample', type=float, default=SAMPLE_M, help='metres between samples along a lane')
    p.add_argument('--cars', nargs='+', help='saved loop runs (folders): rank their policy cars from the table')
    p.add_argument('--count', type=int, default=24)
    p.add_argument('--road', choices=('model', 'smooth'), help='with --cars: one road\'s list (default: either)')
    p.add_argument('--no-margin', action='store_true',
                   help='with --cars: leave out stretches where a barrier is only within the side margin of the body')
    args = p.parse_args(argv)
    out = Path(args.out) if Path(args.out).is_absolute() else ROOT / args.out
    if args.cars:
        result = clean_in_all(args.cars, args.count, out, args.road, network=args.network, margin=not args.no_margin)
        for each in result['each']:
            print(f"{each['run']}: {len(each['clean'])} of {each['policy_cars']} policy cars clean ({each['how']})")
            for row in each['cars']:
                for hit in row['avoided_places']:
                    print(f"  {row['car']}: {hit['reason']}{' (margin only)' if hit['margin_only'] else ''} on "
                          f"{hit['lane']} s {hit['s0']} to {hit['s1']}; met on {hit['met_on']}, there from "
                          f"{hit['on_that_lane_from_s']} to {hit['to_s']} s")
        print(f"clean in all {len(args.cars)} runs: {result['clean_count']}: {' '.join(result['clean_in_all'])}")
        own = result['clean_and_no_crossing_of_own_path']
        print(f"of those, no crossing of their own path on another level: {len(own)}: {' '.join(own)}")
        print(f"first {args.count}: {' '.join(result['chosen'])}")
        return result
    table = sweep(network=args.network, spacing=args.sample)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(table, indent=1), encoding='utf-8', newline='\n')
    for road, total in table['totals'].items():
        print(f'{road}: {json.dumps(total)}')
    print(f"crossings on another level: {json.dumps(table['crossings'])}")
    print(f"avoid: {len(table['avoid'])} stretches; watch: {len(table['watch'])}; written to {out}")
    return table


if __name__ == '__main__':
    main()
    sys.exit(0)

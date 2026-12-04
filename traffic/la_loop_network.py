"""The whole LA I-10 / I-110 model as one SUMO network, its simulation loops included.

The model (highway_usd/la_10_110, from OpenStreetMap, ODbL; the user's primary road model from November 18, 2026)
routes every freeway carriageway that leaves the mapped area around the outside on an elevated ring and back into
one that enters it (its README, "Simulation loops"). Its lane graph (`lanegraph.json`) has 341 lanes on 149 ways.
296 lanes form one circulating network, so a car can drive forever.

This module turns that lane graph into SUMO plain XML and lets netconvert build the network. The model file is read
and never changed.

- **One edge per way.** The lane graph splits ways at every junction, and every lane of a way has the same number
  of points. The edge's shape is the mean of its lanes' centrelines, with the model's z. Coordinates are the model's
  own ENU metres (+X east, +Y north), so SUMO positions are model positions.
- **Lane order.** The model counts lanes from the left (0 = leftmost); SUMO counts from the right. Lane `k` of a
  `count`-lane way is SUMO lane `count - 1 - k`.
- **Connections.** Lane by lane, from the model's `succ` lists. Width is 3.66 m (the model's) and the speed is the
  lane's `speed`.
- **Circulation.** `circulating_edges` gives the edges of the largest strongly connected set of ways. A car is kept
  on it by `extend_route`, which appends random successor ways before its route runs out. Street on-ramps (entries)
  and off-ramps (exits) are not used.

Nothing here runs traffic or a policy.
"""
from __future__ import annotations

import collections
import hashlib
import json
import os
import random
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / 'highway_usd/la_10_110'
LANEGRAPH = MODEL / 'lanegraph.json'
LANE_WIDTH = 3.66
SCHEMA = 'la_loop_network_v02'


def load(path=LANEGRAPH):
    graph = json.loads(Path(path).read_text(encoding='utf-8'))
    lanes = {lane['id']: lane for lane in graph['lanes']}
    ways = collections.defaultdict(list)
    for lane in graph['lanes']:
        ways[lane['way']].append(lane)
    for members in ways.values():
        members.sort(key=lambda lane: lane['index'])
    return graph, lanes, dict(ways)


def edge_id(way):
    return f'w{way}'


def sumo_index(lane):
    return lane['count'] - 1 - lane['index']


def way_successors(lanes, ways):
    out = {}
    for way, members in ways.items():
        out[way] = sorted({lanes[s]['way'] for lane in members for s in lane['succ']})
    return out


def circulating_ways(lanes, ways):
    """The largest strongly connected set of ways (successors only; a lane change never leaves its way)."""
    succ = way_successors(lanes, ways)
    index, low, stack, on, out, counter = {}, {}, [], set(), [], [0]

    def visit(v):                                       # iterative Tarjan
        work = [(v, iter(succ[v]))]
        index[v] = low[v] = counter[0]
        counter[0] += 1
        stack.append(v)
        on.add(v)
        while work:
            node, it = work[-1]
            advanced = False
            for w in it:
                if w not in index:
                    index[w] = low[w] = counter[0]
                    counter[0] += 1
                    stack.append(w)
                    on.add(w)
                    work.append((w, iter(succ[w])))
                    advanced = True
                    break
                if w in on:
                    low[node] = min(low[node], index[w])
            if advanced:
                continue
            work.pop()
            if work:
                low[work[-1][0]] = min(low[work[-1][0]], low[node])
            if low[node] == index[node]:
                component = []
                while True:
                    w = stack.pop()
                    on.discard(w)
                    component.append(w)
                    if w == node:
                        break
                out.append(component)
    for v in succ:
        if v not in index:
            visit(v)
    return set(max(out, key=len))


def plain_xml(lanes, ways):
    """SUMO nodes, edges and connections for every way of the model."""
    succ = way_successors(lanes, ways)
    pred = collections.defaultdict(list)
    for way, after in succ.items():
        for other in after:
            pred[other].append(way)
    # a node joins the end of a way with the start of each of its successors (and their other predecessors)
    parent = {}

    def find(key):
        parent.setdefault(key, key)
        while parent[key] != key:
            parent[key] = parent[parent[key]]
            key = parent[key]
        return key

    def union(a, b):
        parent[find(a)] = find(b)
    for way, after in succ.items():
        for other in after:
            union(('end', way), ('start', other))
    centre = {}
    for way, members in ways.items():
        points = [[sum(lane['pts'][i][k] for lane in members) / len(members) for k in range(3)]
                  for i in range(len(members[0]['pts']))]
        centre[way] = points
    node_points = collections.defaultdict(list)
    for way, points in centre.items():
        node_points[find(('start', way))].append(points[0])
        node_points[find(('end', way))].append(points[-1])
    names = {key: f'n{i}' for i, key in enumerate(sorted(node_points, key=str))}
    # A node where two or more ways join into one is a merge: cars from both sides take turns ("zipper"). As a
    # priority node SUMO made one side give way on every lane, and in steady traffic its cars waited for minutes
    # with an empty lane ahead (live scene, December 4, 2026: the 4-lane ways 9000000013 and 9000000014 into the
    # 5-lane 9000000012, and a 1-lane ramp into 2 lanes at node n35).
    into = collections.Counter(find(('end', way)) for way in centre)
    out_of = collections.Counter(find(('start', way)) for way in centre)
    nodes = ET.Element('nodes')
    for key, points in sorted(node_points.items(), key=lambda kv: names[kv[0]]):
        x, y, z = (sum(p[k] for p in points) / len(points) for k in range(3))
        kind = 'zipper' if into[key] >= 2 and out_of[key] == 1 else 'priority'
        ET.SubElement(nodes, 'node', id=names[key], x=f'{x:.3f}', y=f'{y:.3f}', z=f'{z:.3f}', type=kind)
    edges = ET.Element('edges')
    for way, members in sorted(ways.items()):
        shape = ' '.join(f'{x:.3f},{y:.3f},{z:.3f}' for x, y, z in centre[way])
        ET.SubElement(edges, 'edge', id=edge_id(way), **{'from': names[find(('start', way))],
                                                       'to': names[find(('end', way))]},
                      numLanes=str(len(members)), speed=f'{max(l["speed"] for l in members):.2f}',
                      width=str(LANE_WIDTH), shape=shape, spreadType='center',
                      name=str(members[0].get('destinationRef') or members[0].get('road') or ''))
    connections = ET.Element('connections')
    for way, members in sorted(ways.items()):
        for lane in members:
            for target in lane['succ']:
                other = lanes[target]
                ET.SubElement(connections, 'connection', **{'from': edge_id(way), 'to': edge_id(other['way']),
                                                            'fromLane': str(sumo_index(lane)),
                                                            'toLane': str(sumo_index(other))})
    return nodes, edges, connections


def _write(path, root):
    tree = ET.ElementTree(root)
    ET.indent(tree, space='    ')
    tree.write(path, encoding='utf-8', xml_declaration=True)


def build(output, lanegraph=LANEGRAPH):
    """Write the plain XML, run netconvert, and return the manifest (also written as manifest.json)."""
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    graph, lanes, ways = load(lanegraph)
    nodes, edges, connections = plain_xml(lanes, ways)
    for name, data in (('nodes.nod.xml', nodes), ('edges.edg.xml', edges), ('connections.con.xml', connections)):
        _write(output / name, data)
    from traffic.sumo_backend import find_sumo_binary
    binary = find_sumo_binary().with_name('netconvert.exe' if os.name == 'nt' else 'netconvert')
    arguments = ['--node-files', 'nodes.nod.xml', '--edge-files', 'edges.edg.xml',
                 '--connection-files', 'connections.con.xml', '--output-file', 'network.net.xml',
                 '--no-turnarounds', 'true', '--offset.disable-normalization', 'true',
                 '--junctions.join', 'false', '--geometry.remove', 'false',
                 # the model's ways meet at small kinks (up to about 21 degrees over 2 m) where its road is smooth;
                 # SUMO's turn-speed limit slowed cars there by up to 18.8 m/s (v02, December 4, 2026)
                 '--junctions.limit-turn-speed', '-1']
    result = subprocess.run([str(binary), *arguments], cwd=output, capture_output=True, text=True, timeout=300)
    (output / 'netconvert.log').write_text(result.stdout + result.stderr, encoding='utf-8')
    result.check_returncode()
    circulating = sorted(circulating_ways(lanes, ways))
    manifest = dict(schema=SCHEMA, lanegraph=str(Path(lanegraph).relative_to(ROOT)).replace('\\', '/'),
                    lanegraph_sha256=hashlib.sha256(Path(lanegraph).read_bytes()).hexdigest(),
                    ways=len(ways), lanes=len(lanes), circulating_ways=len(circulating),
                    circulating_lanes=sum(len(ways[w]) for w in circulating),
                    circulating_edges=[edge_id(w) for w in circulating],
                    successors={edge_id(w): [edge_id(s) for s in after]
                                for w, after in way_successors(lanes, ways).items()},
                    loops={loop['corner']: dict(length_m=round(loop['length'], 1), lanes=loop['lanes'])
                           for loop in graph.get('loops', ())})
    (output / 'manifest.json').write_text(json.dumps(manifest, indent=1) + '\n', encoding='utf-8')
    return manifest


def extend_route(manifest, route, rng, min_edges=4, add=12):
    """`route` (edge ids, the car's current edge first) lengthened by random circulating successors."""
    keep = set(manifest['circulating_edges'])
    route = list(route)
    while len(route) < min_edges + add:
        options = [e for e in manifest['successors'][route[-1]] if e in keep]
        if not options:
            break
        route.append(rng.choice(options))
    return route

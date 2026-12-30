"""Live traffic on the whole LA I-10 / I-110 model, circulating forever on the model's own loops.

The network comes from traffic/la_loop_network.py. Every car drives the circulating network: the four elevated
loops, the I-10 and I-110 mainlines and the interchange connectors. Its route is lengthened with random successor
roads before it runs out, so no car ever leaves, and no car is recycled or teleported by this module.

The drivers are the live scene's three human IDM profiles (traffic/live_profiles.LIVE_PROFILES: the benchmark's, following
closer and pulling away faster), plus `controlled` cars of the benchmark's own type. The controlled cars are what the policy will drive. Here SUMO still drives them,
so this module tests the road and the loop only, not the policy.

The scene is a kinematic SUMO run. Nothing in it is physics.
"""
from __future__ import annotations

import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path

from traffic.highway_v05_demand import CAP, LENGTH, MIN_GAP, PROFILES, RAMP_ROUTE
from traffic.la_loop_network import build, extend_route
from traffic.lane_sections import along_lane_sections
from traffic.live_profiles import LIVE_PROFILES

NETWORK_DIR = 'outputs/live-loop/la-net-02'     # v02: merge nodes are zipper nodes
START_GAP_M = 30.              # bumper to bumper at the start
START_SPEED = 12.
START_END_M = 40.              # a start spot is at least this far before its lane ends
START_AHEAD_M = 300.          # and its first stretch this long follows lane links, with no lane change


def vehicle_types_file(path, profiles=LIVE_PROFILES):
    root = ET.Element('routes')
    # lcStrategic / lcAssertive: background cars move toward the lanes their route needs earlier and take a
    # slightly shorter gap; with SUMO's defaults cars reached the end of a lane (the last 70 m of way 9000000012)
    # still needing to change and stood there (live scene, December 4, 2026). Background cars only.
    common = dict(length=str(LENGTH), minGap=str(MIN_GAP), emergencyDecel='9', maxSpeed=str(CAP), speedDev='0',
                  sigma='0', lcStrategic='4', lcAssertive='1.5')
    ET.SubElement(root, 'vType', id='controlled', carFollowModel='Krauss', tau='1.5', accel='2', decel='4.5',
                  speedFactor='1', color='1,0.42,0.05', **common)
    for name, profile in profiles.items():
        ET.SubElement(root, 'vType', id=name, carFollowModel='IDM',
                      **{key: str(value) for key, value in profile.items()}, **common)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)



_SURFACE = []


def use_road_surface(lanegraph=None):
    """Draw cars on this lane graph's road heights from now on (None: the model's own, highway_usd/la_10_110). The
    physics scene on the rounded road copy (--road smooth) passes that copy's lane graph: its corridors' decks moved
    (by up to 3.6 m), and SUMO's cars on another corridor than the one driven are drawn there too."""
    from traffic.road_surface import LANEGRAPH, RoadSurface
    _SURFACE[:] = [RoadSurface(lanegraph or LANEGRAPH)]


def on_model_road(cars, back_m=2.3):
    """Each drawn car's height from the LA model's road surface under its middle (traffic/road_surface.py), in
    place of SUMO's, whose junctions are flat. Only the drawing changes. `cars`: frame rows [id, x, y, z, angle,
    ...] with SUMO's front-bumper pose; changed in place and returned."""
    if not cars:
        return cars
    if not _SURFACE:
        from traffic.road_surface import RoadSurface
        _SURFACE.append(RoadSurface())
    import numpy as np
    a = np.array([c[1:5] for c in cars], float)
    yaw = np.radians(90. - a[:, 3])
    z = _SURFACE[0].height(a[:, 0] - back_m * np.cos(yaw), a[:, 1] - back_m * np.sin(yaw), a[:, 2])
    for c, h in zip(cars, z):
        c[3] = round(float(h), 3)
    return cars


class LaLive:
    """One SUMO run of the LA model with `total` cars, `ours` of them of the controlled type."""

    def __init__(self, out, total=600, ours=24, seed=1):
        from traffic.live_runtime import ROOT
        self.root, self.out = Path(ROOT), Path(out).resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        network_dir = self.root / NETWORK_DIR
        if not (network_dir / 'manifest.json').exists():
            build(network_dir)
        import json
        self.manifest = json.loads((network_dir / 'manifest.json').read_text(encoding='utf-8'))
        self.network = network_dir / 'network.net.xml'
        self.rng = random.Random(seed)
        self.conn = None
        self.serial = 0
        self.health = dict(collisions=0, teleports=0, emergency=0, extended=0)
        self.start(total, ours, seed)

    # ------------------------------------------------------------------------------------------------------------
    def start(self, total, ours, seed):
        import libsumo
        if self.conn is not None:
            self.conn.close()
        self.rng = random.Random(seed)
        types = self.out / 'types.rou.xml'
        vehicle_types_file(types)
        libsumo.start(['sumo', '-n', str(self.network), '-r', str(types), '--step-length', '0.1',
                       '--no-step-log', 'true', '--no-warnings', 'true', '--collision.action', 'warn',
                       '--time-to-teleport', '-1', '--eager-insert', 'true', '--seed', str(seed)])
        self.conn = libsumo
        self.total, self.ours = int(total), int(ours)
        self.health = dict(collisions=0, teleports=0, emergency=0, extended=0, scene_seed=seed)
        self._place(self.total, self.ours)

    def _lanes(self):
        """(edge, sumo lane index, length) of every circulating lane."""
        out = []
        lane = self.conn.lane
        for edge in self.manifest['circulating_edges']:
            count = self.conn.edge.getLaneNumber(edge)
            for i in range(count):
                out.append((edge, i, lane.getLength(f'{edge}_{i}')))
        return out

    def _place(self, total, ours):
        """`total` cars evenly over every circulating lane, start to end, `ours` of them controlled."""
        lanes = self._lanes()
        pitch = LENGTH + START_GAP_M
        spots = []
        for edge, index, length in lanes:
            usable = length - 2 * pitch
            if usable <= 0:
                continue
            for k in range(int(usable // pitch) + 1):
                spots.append((edge, index, pitch + k * pitch + LENGTH))
        self.rng.shuffle(spots)
        # Only spots SUMO can start a car on at the start speed (December 4, 2026: six cars a scene were refused,
        # "junction too close", "too many lane changes required", "slow lane ahead", and never appeared): the car's
        # next road is one its own lane leads to, the start speed suits this lane and the next, and the lane's end
        # is at least START_END_M ahead.
        lane = self.conn.lane
        chosen = []
        keep = set(self.manifest['circulating_edges'])
        for edge, index, position in spots:
            if len(chosen) == total:
                break
            lane_id = f'{edge}_{index}'
            if lane.getLength(lane_id) - position < START_END_M:
                continue
            # follow the lane's own links for START_AHEAD_M, so no lane change is needed early on
            path, current, ahead, speed = [], lane_id, lane.getLength(lane_id) - position, START_SPEED
            while ahead < START_AHEAD_M:
                links = [link[0] for link in lane.getLinks(current) if link[0].rsplit('_', 1)[0] in keep]
                if not links:
                    break
                current = self.rng.choice(links)
                path.append(current.rsplit('_', 1)[0])
                speed = min(speed, .9 * lane.getMaxSpeed(current))
                ahead += lane.getLength(current)
            if ahead < START_AHEAD_M:
                continue
            speed = min(speed, .9 * lane.getMaxSpeed(lane_id))
            chosen.append((edge, index, position, path, speed))
        spots = chosen
        mine = set(self.rng.sample(range(len(spots)), min(ours, len(spots))))
        profiles = sorted(PROFILES)
        for k, (edge, index, position, path, speed) in enumerate(spots):
            vid = f'agent_{len([m for m in mine if m < k])}' if k in mine else f'sumo_{k}'
            route_id = f'r_{vid}'
            self.conn.route.add(route_id, extend_route(self.manifest, [edge, *path], self.rng))
            self.conn.vehicle.add(vid, route_id, typeID='controlled' if k in mine else profiles[k % 3],
                                  depart='now', departLane=str(index), departPos=f'{position:.2f}',
                                  departSpeed=f'{speed:.2f}')
        self.placed = len(spots)

    # ------------------------------------------------------------------------------------------------------------
    def step(self):
        c = self.conn
        c.simulationStep()
        self.health['collisions'] += c.simulation.getCollidingVehiclesNumber()
        self.health['teleports'] += c.simulation.getStartingTeleportNumber()
        self.health['emergency'] += len(c.simulation.getEmergencyStoppingVehiclesIDList())
        # routes: a car with three roads or fewer left gets more before it can run out
        if int(round(c.simulation.getTime() * 10)) % 5 == 0:
            for vid in c.vehicle.getIDList():
                route, at = c.vehicle.getRoute(vid), c.vehicle.getRouteIndex(vid)
                if len(route) - at <= 3:
                    c.vehicle.setRoute(vid, extend_route(self.manifest, route[at:], self.rng))
                    self.health['extended'] += 1

    def frame(self):
        v = self.conn.vehicle
        cars = []
        for vid in v.getIDList():
            x, y, z = v.getPosition3D(vid)
            cars.append([vid, round(x, 3), round(y, 3), round(z, 3), round(v.getAngle(vid), 2),
                         round(v.getSpeed(vid), 2), int(vid.startswith('agent_')), 0])
        return dict(t=round(self.conn.simulation.getTime(), 2), cars=cars)

    def density(self, skip=()):
        """Cars per km per lane on each loop and on the rest of the circulating network (`skip`: edges left out)."""
        groups = {}
        for edge in self.manifest['circulating_edges']:
            if edge in skip:
                continue
            way = int(edge[1:])
            group = 'loop' if way >= 9000000000 else 'interchange'
            groups.setdefault(group, set()).add(edge)
        out = {}
        for name, edges in groups.items():
            lane_km = sum(self.conn.lane.getLength(f'{e}_{i}') for e in edges
                          for i in range(self.conn.edge.getLaneNumber(e))) / 1000.
            cars = sum(self.conn.edge.getLastStepVehicleNumber(e) for e in edges)
            out[name] = dict(cars=cars, per_km_lane=round(cars / lane_km, 1))
        return out

    def close(self):
        if self.conn is not None:
            self.conn.close()
            self.conn = None


class LaLoop(LaLive):
    """LaLive with the interface the live traffic server drives (experiments/live_traffic_server.py --scene la).

    The controlled cars are SUMO-driven here: this is the road-and-loop test. `health['policy']` says so."""

    def __init__(self, out, total=600, ours=24, seed=1):
        self.scene = 1
        super().__init__(out, total=total, ours=ours, seed=seed)
        self.env = self

    def start(self, total, ours, seed):
        super().start(total, ours, seed)
        self.steps = 0
        self._loop = dict(deficit=0, added=0, removed=0, recycled=0, recycled_ours=0)
        self.health.update(scene=self.scene, total=int(total), ours=int(ours), steps=0, decisions=0,
                           hard_brakes_ours=0, policy='none (SUMO drives every car)')

    def restart(self, total, ours, seed=None):
        self.scene += 1
        self.start(total, ours, self.scene if seed is None else seed)
        return self

    @property
    def time(self):
        return self.conn.simulation.getTime()

    @property
    def agents(self):
        return [v for v in self.conn.vehicle.getIDList() if v.startswith('agent_')]

    def present(self):
        return self.conn.vehicle.getIDCount() + len(self.conn.simulation.getPendingVehicles())

    def set_total(self, total):
        """Add SUMO cars at random free places on the circulating roads, or take SUMO cars off at random."""
        difference = int(total) - self.present()
        profiles = sorted(PROFILES)
        if difference > 0:
            edges = self.manifest['circulating_edges']
            weights = [self.conn.lane.getLength(f'{e}_0') * self.conn.edge.getLaneNumber(e) for e in edges]
            for _ in range(difference):
                edge = self.rng.choices(edges, weights)[0]
                self.serial += 1
                vid, route_id = f'sumo_new.{self.serial}', f'r_new.{self.serial}'
                self.conn.route.add(route_id, extend_route(self.manifest, [edge], self.rng))
                self.conn.vehicle.add(vid, route_id, typeID=profiles[self.serial % 3], depart='now',
                                      departLane='free', departPos='random_free', departSpeed='avg')
                self._loop['added'] += 1
        elif difference < 0:
            pending = list(self.conn.simulation.getPendingVehicles())
            natives = [v for v in self.conn.vehicle.getIDList() if not v.startswith('agent_')]
            self.rng.shuffle(natives)
            for vid in (pending + natives)[:-difference]:
                self.conn.vehicle.remove(vid)
                self._loop['removed'] += 1
        self.health['total'] = int(total)
        return self.present()

    def step(self):
        super().step()
        self.steps += 1
        self.health['steps'] = self.steps
        if self.steps == 20:                     # start places SUMO refused (too close to a junction): taken back
            for vid in self.conn.simulation.getPendingVehicles():
                self.conn.vehicle.remove(vid)

    def frame(self):
        out = super().frame()
        along_lane_sections(out['cars'], self.conn.vehicle, self.network)
        on_model_road(out['cars'])
        out.update(present=self.present(), ours_on_road=len(self.agents), health=dict(self.health),
                   density=self.density(), loop={k: v for k, v in self._loop.items() if isinstance(v, int)})
        return out


# ----------------------------------------------------------------------------------------------------------------
# The policy on the LA model: the benchmark's Adams on-ramp corridor, cut from this same model, driven by the policy,
# inside the whole model's SUMO traffic.

CORRIDOR = 'la-110-sb-adams-onramp'
BENCHMARK_CORRIDORS = 'outputs/highway-flow-rl/v12/la-corridors-exact-01'
LIVE_CORRIDORS = 'outputs/live-loop/la-corridors-live-01'          # scripts/build_la_live_corridors.py
# The corridors cut from the LA model, by short name: (corridor id, hivemind-train row, folder of its network). All use
# the same edge ids (sb1-sb5, mlk_on), so the live loop drives any of them unchanged. The live-only corridors borrow
# the Adams row (A1-adams-16of16: only cars of ours on the ramp) with their own network.
CORRIDORS = dict(adams=(CORRIDOR, 20, BENCHMARK_CORRIDORS),                       # CA-110 southbound
                 pasadena=('la-110-nb-pasadena-onramp', 0, BENCHMARK_CORRIDORS),  # A1-pasadena-16of16, CA-110 NB
                 centre=('la-10-wb-centre-onramp', 20, LIVE_CORRIDORS),           # I-10 westbound, centre
                 nwloop=('la-10-eb-nw-loop-onramp', 20, LIVE_CORRIDORS))          # I-10 eastbound, NW loop exit


def _folder(corridor):
    return next((d for c, _, d in CORRIDORS.values() if c == corridor), BENCHMARK_CORRIDORS)


def corridor_manifest(corridor=CORRIDOR):
    return f'{_folder(corridor)}/{corridor}/corridor-manifest.json'


def corridor_network(root, corridor):
    """(network path from the project root, sha256) of a live-only corridor, or None for a benchmark one (the row's
    own network)."""
    if _folder(corridor) == BENCHMARK_CORRIDORS:
        return None
    import json
    m = json.loads((Path(root) / corridor_manifest(corridor)).read_text(encoding='utf-8'))
    return m['network'], m['network_sha256']


ZIPPER_CORRIDORS = 'outputs/live-loop/la-corridors-zipper-01'      # built on first use by `merge_network`


def priority_network(root, corridor, row_network):
    """The path of the corridor's network as cut, with the ramp a yield entry: the live-only corridor's own, or for a
    benchmark corridor the row's (`row_network`)."""
    cut = corridor_network(root, corridor)
    path = Path(cut[0] if cut is not None else row_network)
    return path if path.is_absolute() else Path(root) / path


def declare_ramp_entries(env, reference):
    """Give the environment's lane graph the yield entries of `reference`, the same corridor with its priority node.

    The lane graph reads a ramp's yield entry from a connection of state 'm'. With a zipper merge node SUMO compiles
    that connection as 'Z', so the graph of a zipper copy has no entry: the environment's merge context is then off
    for the ramp (`entry_active` False), and driver v09-ramp's merge plan, which starts from that context, never
    runs. Found December 6, 2026 on the merge drive's scenes: with the zipper copy the ramp car had no plan at any
    decision and braked at 4.5 m/s^2 at the merge point on its side-by-side rule alone. The live scene had run that
    way since the zipper node went in (3ab376c). Only the node's type differs between the two networks, so the
    entries are copied after checking that their lanes exist here with the same lengths, each marked `zipper` (a
    ramp driver may plan for SUMO's zipper rule: traffic/ramp_driver.RAMP's zip_rear_s). Returns the entries' lanes."""
    graph = env.graph
    cut = type(graph)(str(reference), graph.through_lanes)
    for source, entry in cut.yield_entries.items():
        for lane in (source, entry['target'], entry.get('via')):
            if lane is None:
                continue
            if lane not in graph.lanes or abs(graph.lanes[lane]['length'] - cut.lanes[lane]['length']) > .5:
                raise ValueError(f'{reference}: lane {lane} of a yield entry differs from the network of the scene')
    graph.yield_entries = {source: dict(entry, zipper=True) for source, entry in cut.yield_entries.items()}
    return sorted(graph.yield_entries)
NETCONVERT_ARGUMENTS = ('--node-files', 'nodes.nod.xml', '--edge-files', 'edges.edg.xml',
                        '--connection-files', 'connections.con.xml', '--output-file', 'network.raw.net.xml',
                        '--no-turnarounds', 'true', '--offset.disable-normalization', 'true',
                        '--check-lane-foes.all', 'true')   # scripts/build_la_10_110_corridors_exact.build's


def merge_network(root, corridor, node='zipper'):
    """(network path from the project root, sha256) of the corridor's network with its merge node of type `node`.

    'priority' is the corridor as cut (`corridor_network`): the ramp yields, and SUMO's main-road cars do not react
    to a ramp car until it is in the junction. 'zipper' is a copy whose merge node (the ramp's end) is a SUMO zipper
    node: SUMO's cars on both ways adjust their speed to take turns, as on the background network (la-net-02). Only
    the node's type differs: the copy is compiled from the corridor's own node, edge and connection files with the
    builder's netconvert arguments. Our cars ignore SUMO's junction rules either way (speed mode 96).

    The copy is written once to ZIPPER_CORRIDORS/<corridor>/ with the corridor's manifest (its network and digest
    replaced) and built again when the corridor's network has changed."""
    if node == 'priority':
        return corridor_network(root, corridor)
    if node != 'zipper':
        raise ValueError(f'Unknown merge node type {node!r}')
    import hashlib
    import json
    import shutil
    import subprocess
    root = Path(root)
    source = root / _folder(corridor) / corridor
    target = root / ZIPPER_CORRIDORS / corridor
    digest = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()   # noqa: E731
    source_manifest = json.loads((source / 'corridor-manifest.json').read_text(encoding='utf-8'))
    relative = f'{ZIPPER_CORRIDORS}/{corridor}/network.net.xml'
    made = target / 'corridor-manifest.json'
    if made.is_file() and (target / 'network.net.xml').is_file():
        m = json.loads(made.read_text(encoding='utf-8'))
        if (m.get('merge_node_source_sha256') == source_manifest['network_sha256']
                and m.get('network_sha256') == digest(target / 'network.net.xml')):
            return relative, m['network_sha256']
    target.mkdir(parents=True, exist_ok=True)
    for name in ('edges.edg.xml', 'connections.con.xml'):
        shutil.copyfile(source / name, target / name)
    edges = ET.parse(source / 'edges.edg.xml').getroot()
    merge = next(e.get('to') for e in edges.iter('edge') if e.get('id') == RAMP_ROUTE[0])
    nodes = ET.parse(source / 'nodes.nod.xml')
    for n in nodes.getroot().iter('node'):
        if n.get('id') == merge:
            n.set('type', 'zipper')
    nodes.write(target / 'nodes.nod.xml', encoding='utf-8', xml_declaration=True)
    from traffic.sumo_backend import find_sumo_binary
    import os
    binary = find_sumo_binary().with_name('netconvert.exe' if os.name == 'nt' else 'netconvert')
    result = subprocess.run([str(binary), *NETCONVERT_ARGUMENTS], cwd=target, capture_output=True, text=True,
                            timeout=60)
    (target / 'netconvert.log').write_text(result.stdout + result.stderr, encoding='utf-8')
    result.check_returncode()
    tree = ET.parse(target / 'network.raw.net.xml')            # drops netconvert's timestamp comments
    ET.indent(tree, space='    ')
    tree.write(target / 'network.net.xml', encoding='utf-8', xml_declaration=True)
    junction = next(j for j in tree.getroot().iter('junction') if j.get('id') == merge)
    if junction.get('type') != 'zipper':
        raise ValueError(f'Corridor {corridor}: node {merge} compiled as {junction.get("type")}, not zipper')
    sha = digest(target / 'network.net.xml')
    manifest = dict(source_manifest, network=relative, network_sha256=sha, merge_node=merge, merge_node_type='zipper',
                    merge_node_source=source_manifest['network'],
                    merge_node_source_sha256=source_manifest['network_sha256'],
                    merge_node_note='live scene only: the corridor with its merge node a SUMO zipper node; '
                                    'not a benchmark network')
    made.write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    return relative, sha


CORRIDOR_MANIFEST = corridor_manifest()


def corridor_ways(root, corridor=CORRIDOR):
    """Lane-graph ways the corridor network was cut from (its through road and its on-ramp)."""
    import json
    m = json.loads((Path(root) / corridor_manifest(corridor)).read_text(encoding='utf-8'))['lane_graph_ways']
    ramp = {int(lane.rsplit('_', 1)[0]) for lane in m['ramp_lanes']}
    return {*m['upstream'], *m['downstream'], *ramp}


class LaPolicyLoop:
    """Two SUMO runs drawn as one scene on the LA model, with the interface of experiments/live_traffic_server.py.

    - **Corridor (the policy).** traffic.live_loop.LiveLoop on hivemind-train row 20 (A1-adams-16of16), whose network is
      the LA model's southbound CA-110 at the Adams on-ramp, cut from this model's lane graph in model coordinates.
      The benchmark's environment and the driver rule:hivemind-v05 drive our cars there; SUMO drives the rest. A car
      at the end of the corridor goes back to its start (the live loop's recycling).
    - **Background (SUMO).** LaLive on the whole model, every car SUMO-driven and circulating on the model's loops.
      Its cars are not drawn while they are on the corridor's ways, so the corridor shows the policy run only.

    The two runs do not exchange cars: a background car reaching the corridor disappears there and reappears after
    it; the corridor's traffic is its own. Everything drawn is a kinematic SUMO replay, not physics."""

    # The corridor's merge node in SUMO (`merge_network`). 'zipper': SUMO's main-road cars adjust their speed for a
    # ramp car instead of ignoring it until it is in the junction (the user, December 6, 2026: the cars "shouldn't be
    # slowing down when merging"; documentation/live-merge-speed-v01.md). The physics scene keeps 'priority'.
    merge_node = 'zipper'

    def __init__(self, out, total=1500, ours=12, seed=1, corridor='adams'):
        from traffic.live_loop import LiveLoop
        from traffic.live_runtime import ROOT
        self.out = Path(out)
        self.corridor, row, _ = CORRIDORS[corridor]
        self.network = merge_network(ROOT, self.corridor, self.merge_node)
        self.hidden = {f'w{w}' for w in corridor_ways(ROOT, self.corridor)}
        self.scene = 0
        self.policy = self.background = None
        self._LiveLoop, self._row = LiveLoop, row
        self.env = self
        self.restart(total, ours, seed)

    # sizes ------------------------------------------------------------------------------------------------------
    def corridor_cars(self, total):
        """Cars on the corridor for `total` in the whole scene: its share of the lane length, 20 to 160. It does not
        depend on how many the policy drives, so the policy share can change with the traffic held the same."""
        return min(int(total), max(20, min(160, round(int(total) * (self.share or 0.)))))

    def _split(self, total, ours):
        corridor = max(int(ours), self.corridor_cars(total))
        return min(corridor, total), max(0, total - corridor)

    def restart(self, total, ours, seed=None):
        self.scene += 1
        seed = self.scene if seed is None else int(seed)
        for part in (self.policy, self.background):
            if part is not None:
                part.close()
        self.background = LaLive(self.out / 'background', total=0, ours=0, seed=seed)
        if not hasattr(self, 'share'):
            c = self.background.conn
            network_km = sum(c.lane.getLength(f'{e}_{i}') for e in self.background.manifest['circulating_edges']
                             for i in range(c.edge.getLaneNumber(e)) if e not in self.hidden) / 1000.
            self.share = None
        corridor_total, background_total = self._split(total, ours) if self.share else (min(total, max(ours + 20, 60)), 0)
        self.policy = self._LiveLoop(self.out / 'corridor', total=corridor_total, ours=ours, seed=seed, row=self._row,
                                     backend='traci', network=self.network,
                                     entries_from=(self.corridor if self.merge_node != 'priority' else None))
        if self.share is None:
            graph = self.policy.env.graph
            corridor_km = sum(l['length'] for l in graph.lanes.values() if not l['internal']) / 1000.
            self.share = corridor_km / (corridor_km + network_km)
            corridor_total, background_total = self._split(total, ours)
            if corridor_total != self.policy.health['total']:
                self.policy.env.set_total(corridor_total)
        self.background.start(background_total, 0, seed)
        self._background_place_skip()
        self.health = dict(self.policy.health)
        self.health.update(scene=self.scene, total=int(total), ours=int(ours), policy=f'{self.policy.driver_name} (corridor)',
                           merge_node=self.merge_node,
                           corridor_cars=int(corridor_total))
        return self

    def _hidden_road(self, road):
        """True on the corridor's ways and on the junction lanes leading into or out of them. The background network
        has its own junction lanes on the corridor's Adams merge (`:n27_*`, 43.3 m); its cars were drawn driving
        through the policy's merge without seeing its cars (live physics frames goal-ramp-15, agent_8 at 140.5 s)."""
        if road in self.hidden:
            return True
        if not road.startswith(':'):
            return False
        inner = self.__dict__.get('_hidden_inner')
        if inner is None:
            c = self.background.conn
            inner = set()
            for e in c.edge.getIDList():
                if e.startswith(':'):
                    continue
                for i in range(c.edge.getLaneNumber(e)):
                    for link in c.lane.getLinks(f'{e}_{i}'):
                        to, via = link[0].rsplit('_', 1)[0], link[4]
                        if via and (e in self.hidden or to in self.hidden):
                            inner.add(via.rsplit('_', 1)[0])
            self._hidden_inner = inner
        return road in inner

    def _background_place_skip(self):
        """Background cars that started on the corridor's ways are taken off (the corridor has its own traffic)."""
        c = self.background.conn
        for vid in list(c.vehicle.getIDList()):
            if c.vehicle.getRoadID(vid) in self.hidden:
                c.vehicle.remove(vid)

    # the server's interface ---------------------------------------------------------------------------------------
    @property
    def time(self):
        return self.policy.env.time

    @property
    def agents(self):
        return self.policy.env.agents

    @property
    def _loop(self):
        return self.policy.env._loop

    def present(self):
        return self.policy.env.present() + self.background.conn.vehicle.getIDCount() + \
            len(self.background.conn.simulation.getPendingVehicles())

    def set_total(self, total):
        corridor_total, background_total = self._split(int(total), self.health['ours'])
        self.policy.env.set_total(corridor_total)
        self.health['corridor_cars'] = int(corridor_total)
        bg = self.background
        bg_now = bg.conn.vehicle.getIDCount() + len(bg.conn.simulation.getPendingVehicles())
        difference = background_total - bg_now
        c = bg.conn
        if difference > 0:
            edges = [e for e in bg.manifest['circulating_edges'] if e not in self.hidden]
            weights = [c.lane.getLength(f'{e}_0') * c.edge.getLaneNumber(e) for e in edges]
            profiles = sorted(PROFILES)
            for _ in range(difference):
                bg.serial += 1
                edge = bg.rng.choices(edges, weights)[0]
                vid, route_id = f'bg_new.{bg.serial}', f'r_bg_new.{bg.serial}'
                c.route.add(route_id, extend_route(bg.manifest, [edge], bg.rng))
                c.vehicle.add(vid, route_id, typeID=profiles[bg.serial % 3], depart='now', departLane='free',
                              departPos='random_free', departSpeed='avg')
        elif difference < 0:
            victims = list(c.simulation.getPendingVehicles()) + list(c.vehicle.getIDList())
            for vid in victims[:-difference]:
                c.vehicle.remove(vid)
        self.health['total'] = int(total)
        return self.present()

    def step(self):
        self.policy.step()
        self.background.step()
        bg = self.background
        if int(round(bg.conn.simulation.getTime() * 10)) == 20:
            for vid in bg.conn.simulation.getPendingVehicles():    # start places SUMO refused
                bg.conn.vehicle.remove(vid)
        h = self.policy.health
        self.health.update(steps=h['steps'], decisions=h['decisions'], hard_brakes_ours=h['hard_brakes_ours'],
                           collisions=h['collisions'] + bg.health['collisions'],
                           teleports=h['teleports'] + bg.health['teleports'],
                           collisions_corridor=h['collisions'], collisions_background=bg.health['collisions'],
                           emergency_background=bg.health['emergency'])
        self.health.update({k: h[k] for k in ('overrides_ours', 'safety_overrides_ours', 'safety_override_share_ours', 'stopped_free_ours', 'jerk_over_10_ours',
                                              'override_share_ours') if k in h})

    def frame(self):
        corridor = self.policy.frame()
        v = self.background.conn.vehicle
        cars = list(corridor['cars'])
        for vid in v.getIDList():
            if self._hidden_road(v.getRoadID(vid)):
                continue
            x, y, z = v.getPosition3D(vid)
            cars.append([f'bg:{vid}', round(x, 3), round(y, 3), round(z, 3), round(v.getAngle(vid), 2),
                         round(v.getSpeed(vid), 2), 0, 0])
        on_model_road(cars)
        density = {f'corridor {k}': d for k, d in corridor['density'].items()}
        density.update(self.background.density(self.hidden))
        return dict(t=corridor['t'], cars=cars, present=self.present(), ours_on_road=corridor['ours_on_road'],
                    health=dict(self.health), density=density, loop=corridor['loop'])

    def close(self):
        for part in (self.policy, self.background):
            if part is not None:
                part.close()

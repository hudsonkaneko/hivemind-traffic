"""Live loop test, viewer side: Isaac Sim draws the live I-110 scene and holds the sliders. Kinematic, no physics.

Run with Isaac Sim's Python (C:/isaacsim/python.bat). The traffic (SUMO plus the hive-mind policy) runs in the traffic
venv (experiments/live_traffic_server.py); with --launch-server this script starts it and stops it on exit. Every
pose drawn is SUMO's, streamed at 0.1 s of simulated time and blended between frames for display: the cars here are
a kinematic replay of the live SUMO run, not physics.

The stage is composed with OpenUSD's own tools:

- **payload**: the road (`road.usda`, built once from the SUMO lanes, as scripts/render_i110_merge_replay.py builds
  it) is a payload of /World/Road, and the full car model is a payload inside each car prototype, so either can be
  unloaded without changing the stage;
- **references**: /World/Traffic/Fleet/Prototypes/{Sumo,Policy} reference `vehicles.usda`, the one layer that
  holds the car prototypes;
- **variant set** `detail` on each prototype: `full` (the SimReady Americano i7 EV, physics switched off in an
  override, as the replay renders do) or `proxy` (a block car of a few prims), switched from the window;
- **instancing**: the default fleet is one UsdGeom.PointInstancer with two prototypes. Each frame writes three
  arrays on one prim (positions, orientations, and which prototype), and `invisibleIds` hides the unused slots.
  `--fleet-mode instanceable` makes one prim per car slot with an instanceable reference (scene-graph instancing)
  and `--fleet-mode plain` the same without instancing, for comparison; `--bench` times all three.
- **human cars**: with the full car and the local traffic models prepared (scripts/prepare_traffic_models.py; like
  the Americano they are local files, never in the repository), each SUMO (human) car is drawn as one of those
  models in one of its paints, fixed by the car's id; the policy's cars stay the Americano with their role marks.
  Each model-and-paint is one more prototype of the same PointInstancer (and a block of its size and paint for
  cars far from the camera). SUMO simulates every car 4.8 m long whatever is drawn. `--human-models single`, or
  no prepared models, draws every SUMO car as the one Sumo prototype.

Windows. Isaac Sim's own window crashes on this workstation (December 3, 2026: an access violation in NVIDIA's shader
compiler about ten seconds after it opens, with an empty stage and with the stock isaac-sim.bat as well; driver
621.01, Isaac Sim 6.0.1-rc.7), while headless Isaac Sim renders cleanly. The default `--window desktop` therefore runs
Isaac Sim headless, captures each rendered frame and shows it in a desktop window (scripts/live_window.py, which holds
the same sliders and buttons); `--window isaac` opens Isaac Sim's own window with the panel below, for a machine where
that window works.

The window "Live loop test" holds the sliders: cars in the scene (SUMO cars added or taken off at once) and cars the
policy drives (0-24, which starts a new scene), the camera views, and the scene's numbers as the server reports
them.

The view `free` is a camera the person flies (scripts/free_camera.py holds the maths): in the desktop window, drag
with the left mouse button over the image to look around, W/A/S/D to move along the view, Q/E (or Ctrl/Space) down
and up, Shift four times as fast, the mouse wheel to change the speed. It starts from the pose of the camera shown
before. The window sends only what is held and dragged; this script moves the pose once per rendered frame by the
wall-clock time since the frame before. A scripted test (`--test`) flies it with the steps `free` and `fly`.
"""
from __future__ import annotations

import argparse
import bisect
import collections
import json
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from scripts import free_camera as F  # noqa: E402  (pure Python: no Isaac Sim imports)

NETWORK = ROOT / 'outputs/highway-flow-rl/v02/network-screen-01/candidate/network.net.xml'
LA_NETWORK = ROOT / 'outputs/live-loop/la-net-01/network.net.xml'     # traffic/la_loop_network.py builds it
LA_CORRIDOR_NETWORK = ROOT / 'outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp/network.net.xml'
LA_MODEL = ROOT / 'highway_usd/la_10_110/la_10_110.usda'
# --road-model: the LA model the view draws. Both have the same decks, lane paint, lane graph, origin and units
# (highway_usd/la_10_110_city/PROVENANCE.md); city adds textures, a textured sky, buildings, sidewalks and street
# props. Only the drawing changes: SUMO and the traffic server use the same lanes with either.
ROAD_MODELS = {'standard': LA_MODEL, 'city': ROOT / 'highway_usd/la_10_110_city/la_10_110.usda'}
LA_VIEWS = dict(overview='Overview_FromSouth', merge='Interchange_FromSE', loops='TopDown_WithLoops')
SANDBOX_LEVEL = (2000, 80)          # experiments/live_traffic_server.DEFAULTS['la-sandbox']
# Where the sandbox's free camera starts (eye, target; metres): 60 m up beside the I-10 main lanes, looking along
# them, where cars and the pins over policy cars can be told apart
SANDBOX_FREE_START = ((600., -420., 60.), (396., -163., 7.))
MAINTAINER = Path(r'C:\Users\hudso\Documents\highwaysim')       # the maintainer's checkout (worktrees share its venvs)


def traffic_python(root=ROOT, environ=None, maintainer=MAINTAINER):
    """The traffic environment's Python (SUMO and the policy; never Isaac's): HIVEMIND_TRAFFIC_PYTHON, then
    `traffic_python` in the checkout's hivemind.local.json (documentation/portable-demos.md), then the checkout's
    own .venv-traffic or .venv (documentation/clean-clone.md), then the maintainer's. The first that exists."""
    environ = os.environ if environ is None else environ
    named = [environ.get('HIVEMIND_TRAFFIC_PYTHON')]
    try:
        named.append(json.loads((root / 'hivemind.local.json').read_text(encoding='utf-8')).get('traffic_python'))
    except (OSError, ValueError, AttributeError):
        pass
    exe = 'Scripts/python.exe' if os.name == 'nt' else 'bin/python'
    last = maintainer / '.venv-traffic' / exe
    for candidate in [*named, root / '.venv-traffic' / exe, root / '.venv' / exe, last]:
        if candidate:
            path = Path(os.path.expandvars(str(candidate))).expanduser()
            path = path if path.is_absolute() else root / path
            if path.is_file():
                return path
    return last


def simready_vehicle(root=ROOT, maintainer=MAINTAINER):
    """The prepared car (a local asset, not in the repository): the checkout's, else the maintainer's. Without it
    the viewer draws the block car (`--vehicle proxy`)."""
    relative = 'vehicles/sim_ready/americano-i7-ev/v14/assets/vehicle.usda'
    return root / relative if (root / relative).is_file() else maintainer / relative


HUMAN = 'Human_'        # name prefix of the human-driven (SUMO) car prototypes, one per model and paint


def traffic_models(root=ROOT, maintainer=MAINTAINER):
    """The models human-driven (SUMO) cars are drawn with, one entry per model and paint: local assets that
    scripts/prepare_traffic_models.py writes from the vehicle pack (not in the repository), the checkout's, else
    the maintainer's. [] without them: every SUMO car is then the one Sumo prototype, as before."""
    relative = 'vehicles/sim_ready/traffic-pack/v01/manifest.json'
    path = root / relative if (root / relative).is_file() else maintainer / relative
    try:
        models = json.loads(path.read_text(encoding='utf-8'))['models']
    except (OSError, ValueError, KeyError):
        return []
    out = []
    for model in models:
        file = path.parent / model['file']
        if not file.is_file() or not model.get('paints'):
            continue
        for paint, color in model['paints'].items():
            out.append(dict(name=f'{HUMAN}{len(out):02d}', model=model['name'], paint=paint, file=file,
                            color=tuple(color), size=(model['length_m'], model['width_m'], model['height_m']),
                            weight=float(model.get('weight', 1.)) / len(model['paints'])))
    return out


def human_cumulative(humans):
    """Running totals of the entries' weights, for human_pick."""
    total, out = 0., []
    for human in humans:
        total += human['weight']
        out.append(total)
    return out


def human_pick(vid, cumulative):
    """Which model-and-paint a human car wears: fixed by the car's id (the same car keeps its look for a whole
    run and across runs), spread over the entries by their weights."""
    u = zlib.crc32(str(vid).encode()) / 2. ** 32 * cumulative[-1]
    return min(bisect.bisect_right(cumulative, u), len(cumulative) - 1)


def ensure_network(network, python=None, run=None):
    """The LA lanes this viewer reads (outputs/ is not in the repository): where the file is missing, as in a fresh
    clone, traffic/la_loop_network.py builds it from the tracked road model with the traffic environment's Python
    (netconvert comes with that environment's SUMO). True when it was built."""
    network = Path(network)
    if network.is_file():
        return False
    import subprocess
    (run or subprocess.run)([str(python or TRAFFIC_PYTHON), '-c',
                             'import sys; from traffic.la_loop_network import build; build(sys.argv[1])',
                             str(network.parent)], cwd=str(ROOT), check=True)
    if not network.is_file():
        raise FileNotFoundError(f'{network} was not built; see {network.parent / "netconvert.log"}')
    return True


TRAFFIC_PYTHON = traffic_python()
SIMREADY = simready_vehicle()
HUMAN_MODELS = traffic_models()
PORT = 47110
SUMO_COLOR, POLICY_COLOR = (.55, .6, .66), (1., .42, .05)
# --scene la-integrated (experiments/share_sweep.Cell) sends each car's role in the cooperation layer: a hivemind car
# asking for a gap (red) and one opening a gap for it (green); other hivemind cars stay orange
ASKING_COLOR, HELPING_COLOR = (.95, .12, .15), (.15, .85, .4)
# the prototypes, in the order of the role number a frame carries (0 SUMO, 1 hivemind, 2 asking, 3 helping)
FAR = 'Far'             # name suffix of the far (block car) copy of each role's prototype
COOP_PIN_M = 1.5        # radius of the pin always drawn over asking (red) and helping (green) cars
KINDS = (('Sumo', SUMO_COLOR), ('Policy', POLICY_COLOR), ('Asking', ASKING_COLOR), ('Helping', HELPING_COLOR))
FLEET_MODES = ('points', 'instanceable', 'plain')
SHARE_SCENES = ('la-integrated', 'la-sumo-hive')    # scenes whose frames carry roles and whose share is of all cars
VIEWS = ('overview', 'merge', 'follow', 'chase', 'free')
# The LA model's detailed interchange: |x|, |y| <= about 705 m in the model frame (ENU metres, origin where the I-10
# and I-110 mainlines cross; highway_usd/la_10_110*/lanegraph.json). The four simulation loops lie outside it and hold
# 62% of all lane length, so a car picked at random spends most of its time on them.
DETAIL_HALF_M = 700.
CHASE_PICK_HALF_M = 520.    # the follow and chase cameras only take up a car this far in


def in_detail(x, y, half=DETAIL_HALF_M):
    return abs(x) <= half and abs(y) <= half


def pick_follow(cars, current, detail=True):
    """The car the follow and chase cameras track. cars: {id: (x, y, z, yaw radians, hivemind)}.
    detail=False: the old rule (keep the current hivemind car; else the first hivemind id). detail=True: keep the
    current hivemind car while it is inside the detailed interchange; else a hivemind car inside CHASE_PICK_HALF_M
    heading inwards, the farthest from the centre (the longest stay ahead of it), else the one nearest the centre;
    with none inside, the old rule."""
    if current in cars and cars[current][4] and (not detail or in_detail(*cars[current][:2])):
        return current
    ours = sorted(v for v, c in cars.items() if c[4])
    if detail:
        inside = [v for v in ours if in_detail(*cars[v][:2], CHASE_PICK_HALF_M)]
        inbound = [v for v in inside
                   if -cars[v][0] * math.cos(cars[v][3]) - cars[v][1] * math.sin(cars[v][3]) > 0.]
        if inbound:
            return max(inbound, key=lambda v: math.hypot(*cars[v][:2]))
        if inside:
            return min(inside, key=lambda v: math.hypot(*cars[v][:2]))
    return ours[0] if ours else (next(iter(cars)) if cars else None)


# --- the link to the traffic server --------------------------------------------------------------------------
class Link:
    """Receives frames on a thread; the main loop takes the two newest. Sends the sliders' settings."""

    def __init__(self, port):
        self.port, self.sock, self.frames = port, None, collections.deque(maxlen=3)
        self.lock, self.alive = threading.Lock(), True
        self.gap = None                 # wall seconds between frames as they arrive (smoothed): the blend's interval
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.alive:
            try:
                sock = socket.create_connection(('127.0.0.1', self.port), timeout=2.)
            except OSError:
                time.sleep(.5)
                continue
            sock.settimeout(None)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.sock = sock
            try:
                while self.alive:
                    head = self._exact(sock, 4)
                    if head is None:
                        break
                    body = self._exact(sock, struct.unpack('>I', head)[0])
                    if body is None:
                        break
                    self._arrived(body)
            except OSError:
                pass
            self.sock = None

    def _arrived(self, body):
        frame = json.loads(body)
        frame['_received'] = now = time.perf_counter()
        with self.lock:
            if self.frames:
                gap = min(max(now - self.frames[-1]['_received'], .005), 5.)
                self.gap = gap if self.gap is None else .8 * self.gap + .2 * gap
            self.frames.append(frame)

    def tick(self, now):
        """(frames, alpha) to draw at wall time `now`: the two newest frames, blended by the time since the newest
        arrived over the measured interval between arrivals (alpha None: blend works it out)."""
        return self.latest(), None

    @staticmethod
    def _exact(sock, size):
        out = b''
        while len(out) < size:
            chunk = sock.recv(size - len(out))
            if not chunk:
                return None
            out += chunk
        return out

    def send(self, **message):
        sock = self.sock
        if sock is None:
            return False
        data = json.dumps(message).encode()
        try:
            sock.sendall(struct.pack('>I', len(data)) + data)
            return True
        except OSError:
            return False

    def latest(self):
        with self.lock:
            return list(self.frames)[-2:]


class BufferedLink(Link):
    """Buffer-ahead playback (--buffer SECONDS). The server steps as fast as it can (--ahead) and every frame is
    kept, as the bytes received; the viewer plays them by simulated time at `speed` x real time once `preroll`
    seconds of simulated time are in hand, blending the two frames either side of the play time, so motion is
    smooth at the render rate whatever the server's speed. When playback catches up with the newest frame it waits
    there ("buffering") until `preroll` is in hand again. A new scene (another share, total or a restart) empties
    the buffer. The free camera and every view work as live: only the traffic is from a few seconds or minutes
    before. Memory: about 35 kB per frame at 600 cars, 10 frames per simulated second (about 200 MB for 10 minutes).
    """

    def __init__(self, port, preroll=60., speed=1., keep_s=1800.):
        self.preroll, self.speed, self.keep_s = float(preroll), float(speed), float(keep_s)
        self.buffer = collections.deque()       # (t, scene, bytes)
        self.play_t, self.playing, self.scene, self.last_wall = None, False, None, None
        self.parsed = {}                         # t -> frame, for the two frames being blended
        super().__init__(port)

    def _arrived(self, body):
        frame = json.loads(body)
        scene = frame.get('health', {}).get('scene')
        with self.lock:
            if scene != self.scene:              # a new scene: what was buffered is another scene's
                self.buffer.clear()
                self.parsed.clear()
                self.scene, self.play_t, self.playing = scene, None, False
            if not self.buffer or frame['t'] > self.buffer[-1][0]:
                self.buffer.append((float(frame['t']), scene, body))
            while self.buffer and self.buffer[-1][0] - self.buffer[0][0] > self.keep_s:
                self.buffer.popleft()

    def _frame(self, item):
        t, _, body = item
        frame = self.parsed.get(t)
        if frame is None:
            frame = self.parsed[t] = json.loads(body)
            frame['_received'] = time.perf_counter()
        return frame

    def status(self):
        with self.lock:
            if not self.buffer:
                return dict(ahead_s=0., playing=False, preroll_s=self.preroll, speed=self.speed)
            newest = self.buffer[-1][0]
            at = self.buffer[0][0] if self.play_t is None else self.play_t
            return dict(ahead_s=round(newest - at, 1), playing=self.playing, preroll_s=self.preroll,
                        speed=self.speed)

    def tick(self, now):
        with self.lock:
            wall, self.last_wall = self.last_wall, now
            if not self.buffer:
                return [], None
            first, newest = self.buffer[0][0], self.buffer[-1][0]
            if self.play_t is None:
                self.play_t = first
            if self.playing and wall is not None:
                self.play_t += (now - wall) * self.speed
            if self.play_t >= newest:            # caught up: wait for the server
                self.play_t, self.playing = newest, False
            elif not self.playing and newest - self.play_t >= min(self.preroll, self.keep_s / 2.):
                self.playing = True
            self.play_t = max(self.play_t, first)
            # the frames either side of the play time; older ones are dropped after keep_s
            items = self.buffer
            lo, hi = 0, len(items) - 1
            while lo < hi:                        # the last frame at or before play_t
                mid = (lo + hi + 1) // 2
                if items[mid][0] <= self.play_t + 1e-9:
                    lo = mid
                else:
                    hi = mid - 1
            a = items[lo]
            b = items[lo + 1] if lo + 1 < len(items) else a
            pair = [self._frame(a), self._frame(b)]
            for t in [t for t in self.parsed if t not in (a[0], b[0])]:
                del self.parsed[t]
            alpha = 1. if b[0] <= a[0] else (self.play_t - a[0]) / (b[0] - a[0])
            return pair, max(0., min(1., alpha))


# --- static layers, written once ---------------------------------------------------------------------------------
def write_layers(out, network, vehicle='full', road_layer=True, marker=0., humans=()):
    """road.usda (the payload of /World/Road) and vehicles.usda (the prototypes, with the `detail` variant set)."""
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade
    sys.path.insert(0, str(ROOT))
    from scripts import render_i110_merge_replay as R

    out.mkdir(parents=True, exist_ok=True)
    lanes = R.read_lanes(network)

    def new(name, root):
        stage = Usd.Stage.CreateNew(str(out / name))
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, root).GetPrim())
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        return stage

    def mesh(stage, path, polygons, color):
        item = UsdGeom.Mesh.Define(stage, path)
        item.CreatePointsAttr([p for polygon in polygons for p in polygon])
        item.CreateFaceVertexCountsAttr([4] * len(polygons))
        item.CreateFaceVertexIndicesAttr(list(range(4 * len(polygons))))
        item.CreateSubdivisionSchemeAttr('none')
        item.CreateDoubleSidedAttr(True)
        item.CreateDisplayColorAttr([Gf.Vec3f(*color)])

    def cube(stage, path, position, scale, color):
        item = UsdGeom.Cube.Define(stage, path)
        item.CreateSizeAttr(1.)
        item.AddTranslateOp().Set(Gf.Vec3d(*position))
        item.AddScaleOp().Set(Gf.Vec3f(*scale))
        item.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        return item

    points = [p for lane in lanes.values() for p in lane['points']]
    bounds = [(min(p[i] for p in points), max(p[i] for p in points)) for i in range(3)]
    road = new('road.usda', '/Road') if road_layer else None
    if road_layer:
        _road_meshes(road, lanes, bounds, mesh, cube, R)

    return _vehicles(out, vehicle, new, cube, R, lanes, bounds, marker, humans)


def _road_meshes(road, lanes, bounds, mesh, cube, R):
    cube(road, '/Road/Ground', (sum(bounds[0]) / 2, sum(bounds[1]) / 2, bounds[2][0] - 1.2),
         (bounds[0][1] - bounds[0][0] + 600., bounds[1][1] - bounds[1][0] + 600., 1.), (.2, .26, .2))
    for identity, lane in lanes.items():
        path = '/Road/Lane_' + identity.encode().hex()
        UsdGeom.Xform.Define(road, path).GetPrim().SetCustomDataByKey('sumo_lane_id', identity)
        mesh(road, path + '/Surface', R.road_quads(lane, 0., lane['width']), (.17, .18, .2))
        if not identity.startswith(':'):
            mesh(road, path + '/LeftBoundary', R.road_quads(lane, lane['width'] / 2, .12, True), (.85, .85, .8))
            if identity.endswith('_0'):
                mesh(road, path + '/RightEdge', R.road_quads(lane, -lane['width'] / 2, .14), (.9, .9, .85))
    road.GetRootLayer().Save()


# the hivemind car's marks (fidelity check, December 14: the 1.5 x 1.3 m plate floated 0.4 m over the 1.61 m roof and
# the 5.4 x 2.4 m underglow stuck out round the 5.0 x 2.2 m car, so it looked like a car on a yellow tray)
MARK_ROOF_M = 1.68
MARK_PLATE = (1.1, .9, .08)
MARK_UNDERGLOW = (4.6, 1.9, .04)


def _vehicles(out, vehicle, new, cube, R, lanes, bounds, marker=0., humans=()):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade
    prepared = None
    if vehicle == 'full' and SIMREADY.is_file():
        try:
            R.author_prepared_main(out, SIMREADY)        # prepared-main.usda: the car, physics off, nose at x=0
            prepared = './prepared-main.usda'
        except Exception as error:                          # the proxy still works; say why the full car is missing
            print('full car unavailable, proxy only:', repr(error), flush=True)

    cars = new('vehicles.usda', '/Vehicles')
    material = {}
    looks = [('Beacon', POLICY_COLOR, POLICY_COLOR), ('Paint', POLICY_COLOR, (0, 0, 0))]
    looks += [(f'Beacon{kind}', color, color) for kind, color in KINDS[2:]]
    for name, color, emissive in looks:
        shader_path = f'/Vehicles/Looks/{name}'
        look = UsdShade.Material.Define(cars, shader_path)
        shader = UsdShade.Shader.Define(cars, shader_path + '/Shader')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive) * 4.)
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.4)
        look.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        material[name] = look
    for kind, color in KINDS:
        root = UsdGeom.Xform.Define(cars, f'/Vehicles/{kind}').GetPrim()
        Usd.ModelAPI(root).SetKind('component')
        variants = root.GetVariantSets().AddVariantSet('detail')
        for option in ('proxy', 'full'):
            variants.AddVariant(option)
            variants.SetVariantSelection(option)
            with variants.GetVariantEditContext():
                if option == 'proxy' or prepared is None:
                    cube(cars, f'/Vehicles/{kind}/Body', (-2.3, 0., .62), (4.6, 1.8, .9), color)
                    cube(cars, f'/Vehicles/{kind}/Cabin', (-2.5, 0., 1.23), (2.45, 1.52, .55), (.12, .15, .18))
                else:
                    model = UsdGeom.Xform.Define(cars, f'/Vehicles/{kind}/Model').GetPrim()
                    model.GetPayloads().AddPayload(prepared)          # deferred-loadable car model
        variants.SetVariantSelection('full' if prepared else 'proxy')
        if kind != 'Sumo':                                             # the policy's mark, in both details
            glow = material['Beacon' if kind == 'Policy' else f'Beacon{kind}']
            beacon = cube(cars, f'/Vehicles/{kind}/Beacon', (-2.4, 0., MARK_ROOF_M), MARK_PLATE, color)
            UsdShade.MaterialBindingAPI.Apply(beacon.GetPrim()).Bind(glow)
            ring = cube(cars, f'/Vehicles/{kind}/Underglow', (-2.4, 0., .04), MARK_UNDERGLOW, color)
            UsdShade.MaterialBindingAPI.Apply(ring.GetPrim()).Bind(glow)
            # a pin over the car, to pick the policy's cars out from far above; asking and helping cars always get
            # one (Hudson, December 11: only yellow and grey could be told apart at 600 cars, with 3 to 6 cars in a
            # job at a time, their colour only on the roof plate and underglow)
            size = marker if kind == 'Policy' else max(marker, COOP_PIN_M)
            if size > 0.:
                marker_was, marker = marker, size
                top = MARK_ROOF_M + 3. * marker
                pole = UsdGeom.Cylinder.Define(cars, f'/Vehicles/{kind}/Marker/Pole')
                pole.CreateAxisAttr('Z')
                pole.CreateHeightAttr(top - MARK_ROOF_M)
                pole.CreateRadiusAttr(.12 * marker)
                UsdGeom.XformCommonAPI(pole).SetTranslate(Gf.Vec3d(-2.3, 0., (top + MARK_ROOF_M) / 2.))
                ball = UsdGeom.Sphere.Define(cars, f'/Vehicles/{kind}/Marker/Ball')
                ball.CreateRadiusAttr(marker)
                UsdGeom.XformCommonAPI(ball).SetTranslate(Gf.Vec3d(-2.3, 0., top + marker))
                for item in (pole, ball):
                    item.CreateDisplayColorAttr([Gf.Vec3f(*color)])
                    UsdShade.MaterialBindingAPI.Apply(item.GetPrim()).Bind(glow)
                marker = marker_was
    # human-driven cars: one prototype per model and paint (traffic_models). `full` is the model (a payload) with
    # its one paint overridden to this entry's colour; `proxy` a block of the model's size in the same colour
    for human in humans if vehicle == 'full' else ():
        path = f"/Vehicles/{human['name']}"
        root = UsdGeom.Xform.Define(cars, path).GetPrim()
        Usd.ModelAPI(root).SetKind('component')
        root.SetCustomDataByKey('traffic_model', f"{human['model']} {human['paint']}")
        length, width, height = human['size']
        variants = root.GetVariantSets().AddVariantSet('detail')
        for option in ('proxy', 'full'):
            variants.AddVariant(option)
            variants.SetVariantSelection(option)
            with variants.GetVariantEditContext():
                if option == 'proxy':
                    cube(cars, f'{path}/Body', (-length / 2., 0., .17 + .25 * height),
                         (length, .82 * width, .5 * height), human['color'])
                    cube(cars, f'{path}/Cabin', (-.52 * length, 0., .17 + .68 * height),
                         (.55 * length, .7 * width, .36 * height), (.12, .15, .18))
                else:
                    model = UsdGeom.Xform.Define(cars, f'{path}/Model').GetPrim()
                    model.GetPayloads().AddPayload(Path(os.path.relpath(human['file'], out)).as_posix()
                                                   if Path(human['file']).drive == Path(out).resolve().drive
                                                   else Path(human['file']).as_posix())
                    paint = cars.OverridePrim(f'{path}/Model/Looks/Paint/Shader')
                    paint.CreateAttribute('inputs:diffuseColor', Sdf.ValueTypeNames.Color3f).Set(
                        Gf.Vec3f(*human['color']))
        variants.SetVariantSelection('full')
    cars.GetRootLayer().Save()
    return lanes, bounds, prepared is not None


def role_index(ours):
    """A frame's role number (0 SUMO, 1 hivemind, 2 asking, 3 helping; older scenes send 0 or 1) as a prototype."""
    role = int(ours)
    return role if 0 <= role < len(KINDS) else 1


# --- the fleet ---------------------------------------------------------------------------------------------------
class Fleet:
    """Car slots on the stage. `points`: one PointInstancer; `instanceable`/`plain`: one prim per slot."""

    def __init__(self, stage, mode, capacity, vehicles_layer, near_cars=0, humans=()):
        from pxr import Sdf, UsdGeom
        self.stage, self.mode, self.capacity = stage, mode, capacity
        # human-driven (role 0) cars drawn with the traffic models (`points` only): prototypes after the role ones
        self.humans = list(humans) if mode == 'points' else []
        self.human_cum, self.human_of = human_cumulative(self.humans), {}
        self.human_base = self.human_far = 0
        # level of detail by distance (`points` only): the `near_cars` cars nearest the camera use the prototypes as
        # they are (the full car when detail is full); every other car uses a copy of its role's prototype held at
        # the `proxy` detail. 0: every car as the prototypes are. Hudson, December 11: 17 FPS with the full car at
        # 2,500 cars, against about 60 with block cars.
        self.near_cars, self.eye = int(near_cars), None
        self.root = '/World/Traffic/Fleet'
        if stage.GetPrimAtPath(self.root):
            stage.RemovePrim(self.root)
        self.slot_of, self.free = {}, list(range(capacity - 1, -1, -1))
        self.proto = [0] * capacity
        self.hidden = set(range(capacity))
        if mode == 'points':
            instancer = UsdGeom.PointInstancer.Define(stage, self.root)
            protos = []
            for i, (kind, _) in enumerate(KINDS):
                path = f'{self.root}/Prototypes/{kind}'
                prim = stage.DefinePrim(path, 'Xform')
                prim.GetReferences().AddReference(vehicles_layer, f'/Vehicles/{kind}')
                protos.append(path)
            if self.near_cars > 0:                   # prototypes len(KINDS)..: the far copies, always the block car
                for kind, _ in KINDS:
                    path = f'{self.root}/Prototypes/{kind}{FAR}'
                    prim = stage.DefinePrim(path, 'Xform')
                    prim.GetReferences().AddReference(vehicles_layer, f'/Vehicles/{kind}')
                    detail = prim.GetVariantSets().GetVariantSet('detail')
                    if detail:
                        detail.SetVariantSelection('proxy')
                    protos.append(path)
            self.human_base = self.human_far = len(protos)
            for human in self.humans:
                path = f"{self.root}/Prototypes/{human['name']}"
                stage.DefinePrim(path, 'Xform').GetReferences().AddReference(vehicles_layer,
                                                                           f"/Vehicles/{human['name']}")
                protos.append(path)
            if self.near_cars > 0 and self.humans:   # their far copies: blocks of each model's size and paint
                self.human_far = len(protos)
                for human in self.humans:
                    path = f"{self.root}/Prototypes/{human['name']}{FAR}"
                    prim = stage.DefinePrim(path, 'Xform')
                    prim.GetReferences().AddReference(vehicles_layer, f"/Vehicles/{human['name']}")
                    prim.GetVariantSets().GetVariantSet('detail').SetVariantSelection('proxy')
                    protos.append(path)
            instancer.CreatePrototypesRel().SetTargets([Sdf.Path(p) for p in protos])
            self.instancer = instancer
            self._write_arrays([(0., 0., -500.)] * capacity, [0.] * capacity, force_proto=True)
        else:
            from pxr import Gf
            UsdGeom.Xform.Define(stage, self.root)
            self.ops = []
            # built once with the Usd API, which is not safe inside an Sdf.ChangeBlock (per-frame writes use one)
            for slot in range(capacity):
                path = f'{self.root}/car_{slot:04d}'
                car = UsdGeom.Xform.Define(stage, path)
                translate, rotate = car.AddTranslateOp(), car.AddRotateZOp()
                translate.Set(Gf.Vec3d(0., 0., -500.))
                rotate.Set(0.)
                for kind, _ in KINDS:
                    model = stage.DefinePrim(f'{path}/{kind}', 'Xform')
                    model.GetReferences().AddReference(vehicles_layer, f'/Vehicles/{kind}')
                    model.SetInstanceable(mode == 'instanceable')
                    UsdGeom.Imageable(model).CreateVisibilityAttr('inherited' if kind == 'Sumo' else 'invisible')
                UsdGeom.Imageable(car.GetPrim()).CreateVisibilityAttr('invisible')
                self.ops.append(path)
            self.layer = stage.GetEditTarget().GetLayer()

    def assign(self, ids):
        """Slots for the cars of this frame; slots of cars that left go back to the free list."""
        current = set(ids)
        for vid in [v for v in self.slot_of if v not in current]:
            self.free.append(self.slot_of.pop(vid))
        for vid in ids:
            if vid not in self.slot_of and self.free:
                self.slot_of[vid] = self.free.pop()
        return self.slot_of

    def far_cars(self, cars):
        """The cars drawn with the far (block car) prototypes: all but the `near_cars` nearest the camera."""
        if self.near_cars <= 0 or self.eye is None or len(cars) <= self.near_cars:
            return frozenset()
        import numpy as np
        ids = list(cars)
        xy = np.array([cars[v][:2] for v in ids], np.float64)
        d = np.hypot(xy[:, 0] - self.eye[0], xy[:, 1] - self.eye[1])
        near = np.argpartition(d, self.near_cars - 1)[:self.near_cars]
        keep = np.ones(len(ids), bool)
        keep[near] = False
        return frozenset(ids[i] for i in np.flatnonzero(keep))

    def _write_arrays(self, positions, yaws, protos=None, force_proto=False):
        from pxr import Gf, Vt
        import numpy as np
        inst = self.instancer
        inst.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(np.asarray(positions, np.float32)))
        inst.GetOrientationsAttr().Set(Vt.QuathArray([Gf.Quath(math.cos(y / 2), 0., 0., math.sin(y / 2))
                                                      for y in yaws]))
        if force_proto or protos is not None:
            inst.GetProtoIndicesAttr().Set(Vt.IntArray(protos if protos is not None else self.proto))

    def draw(self, cars):
        """cars: {id: (x, y, z, yaw_rad, ours)} -> the stage."""
        from pxr import Gf, Sdf
        slots = self.assign(list(cars))
        visible = set()
        if self.mode == 'points':
            import numpy as np
            positions = np.zeros((self.capacity, 3), np.float32)
            positions[:, 2] = -500.
            yaws = [0.] * self.capacity
            protos, changed = list(self.proto), False
            far = self.far_cars(cars)
            for vid, (x, y, z, yaw, ours) in cars.items():
                slot = slots.get(vid)
                if slot is None:
                    continue
                positions[slot] = (x, y, z)
                yaws[slot] = yaw
                visible.add(slot)
                role = role_index(ours)
                if role == 0 and self.humans:        # a human car: its own model and paint, by its id
                    look = self.human_of.get(vid)
                    if look is None:
                        look = self.human_of[vid] = human_pick(vid, self.human_cum)
                    role = (self.human_far if vid in far else self.human_base) + look
                elif vid in far:
                    role += len(KINDS)
                if protos[slot] != role:
                    protos[slot], changed = role, True
            self._write_arrays(positions, yaws, protos if changed else None)
            self.proto = protos
            hidden = set(range(self.capacity)) - visible
            if hidden != self.hidden:
                from pxr import Vt
                self.instancer.GetInvisibleIdsAttr().Set(Vt.Int64Array(sorted(hidden)))
                self.hidden = hidden
            return len(visible)
        layer = self.layer
        with Sdf.ChangeBlock():
            for vid, (x, y, z, yaw, ours) in cars.items():
                slot = slots.get(vid)
                if slot is None:
                    continue
                path = self.ops[slot]
                layer.GetAttributeAtPath(f'{path}.xformOp:translate').default = Gf.Vec3d(x, y, z)
                layer.GetAttributeAtPath(f'{path}.xformOp:rotateZ').default = math.degrees(yaw)
                visible.add(slot)
                role = role_index(ours)
                if self.proto[slot] != role or slot in self.hidden:
                    for k, (kind, _) in enumerate(KINDS):
                        layer.GetAttributeAtPath(f'{path}/{kind}.visibility').default = \
                            'inherited' if k == role else 'invisible'
                    self.proto[slot] = role
            for slot in visible - (set(range(self.capacity)) - self.hidden):
                layer.GetAttributeAtPath(f'{self.ops[slot]}.visibility').default = 'inherited'
            for slot in (set(range(self.capacity)) - self.hidden) - visible:
                layer.GetAttributeAtPath(f'{self.ops[slot]}.visibility').default = 'invisible'
        self.hidden = set(range(self.capacity)) - visible
        return len(visible)


# --- the links between hivemind cars -------------------------------------------------------------------------------
# A frame's `links` (traffic/hive_links.py): [from, to, kind], data flowing from -> to. Each is drawn as an arc of
# glowing beads over the two cars that run from the sender to the receiver.
# (kind, name, colour, bead spacings a second, bead size)
JPEG_QUALITY = 85       # of the frames sent to the desktop window and the recorder (--jpeg-quality)

LINK_KINDS = ((1, 'Follow', (.0, .85, 1.), 1.5, 1.),      # driving the short gap behind a hivemind leader: cyan
              (2, 'Closing', (.45, 0., 1.), 1., .6),       # (.3, .1, 1.) read near-white lavender by day       # allowed the short gap but not that close, or catching up
                                                          # to join a line: violet, smaller
              (3, 'Braking', (1., .05, .03), 6., 1.6),    # the leader of a linked pair braking: red, fast, big
              (4, 'Report', (1., .1, .7), 2.5, 1.),       # a slow way reported, and the car that rerouted on it: pink
              # the leader of a tight pair accelerating: green (a yellower green than the old viewer's green
              # 'helping' cars, and those are car colours, not lines)
              (5, 'Accelerating', (.05, 1., .12), 4., 1.6))
# Seen in Isaac Sim on December 12: an emissive colour x 8 rendered violet as white, and per-instance `scales` written
# every frame were not drawn (every bead stayed the prototype's 1 m). So the glow is the colour x LINK_GLOW (violet
# less), and a bead's size is its prototype: one sphere per kind and per radius in LINK_RADII, chosen by index.
# link-nodes-1 (12-14): red at 3 read salmon and violet at 1.2 pale lavender by day (tone mapping toward white)
LINK_GLOW = {'Follow': 2.5, 'Closing': .8, 'Braking': 1.4, 'Report': 2.5, 'Accelerating': 3.5}
LINK_RADII = (.1, .16, .3, .6, 1.2, 2.4, 4.5)
LINK_PAIR_M = .16        # bead radius of a link between two cars near the camera (x the kind's size)
LINK_BEADS = 8
LINK_ROOF_M, LINK_BACK_M = 2.3, 2.3          # the arc's ends: over the middle of the car (a pose is the car's nose)
LINK_EYE_M = 7.                              # a link with a point nearer the camera than this is not drawn
LINK_PAIR_FAR_M = .35                        # a pair's beads grow with distance up to this radius (fidelity check 12-14: 1.8 m
                                            # beads 700 m away read as cyan clouds hiding the cars)
LINK_NEAR_M = 150.                           # links of kinds 1-3 longer than this are stale (a car recycled): not drawn


def link_rise(length, report):
    """How high a link's arc stands over its ends: a low bow between two cars (80 m links stood several car heights
    tall in Isaac Sim), 12% of its length for a report across the map."""
    import numpy as np
    return np.where(report, np.clip(.12 * length, .8, 80.), np.clip(.06 * length, .4, 1.6))


def links_clear_of(pos, eye, near=LINK_EYE_M):
    """Which links (rows of n x points x 3) have no point within `near` metres of the camera: one passing beside the
    camera filled a quarter of the picture."""
    import numpy as np
    if eye is None or not len(pos):
        return np.ones(len(pos), bool)
    return np.linalg.norm(pos - np.asarray(eye, np.float64)[None, None, :], axis=2).min(axis=1) > near


def link_beads(cars, links, now, eye=None, beads=LINK_BEADS):
    """(positions n x beads x 3, radii n x beads, kind index n) for the links whose two cars are in `cars`
    ({id: (x, y, z, yaw_rad, role)}). Beads sit on a parabola from sender to receiver, as high as 12% of its length,
    and move along it with time; they grow with the link's length and with the camera's distance (`eye`), so a pair
    15 m apart reads as a thin line from the roadside and a rerouting report 2 km long as a string of orbs from above."""
    import numpy as np
    index = {kind: i for i, (kind, *_rest) in enumerate(LINK_KINDS)}
    a, b, k = [], [], []
    for src, dst, kind in links:
        p, q = cars.get(src), cars.get(dst)
        if p is None or q is None or kind not in index:
            continue
        a.append((p[0] - LINK_BACK_M * math.cos(p[3]), p[1] - LINK_BACK_M * math.sin(p[3]), p[2] + LINK_ROOF_M))
        b.append((q[0] - LINK_BACK_M * math.cos(q[3]), q[1] - LINK_BACK_M * math.sin(q[3]), q[2] + LINK_ROOF_M))
        k.append(index[kind])
    if not a:
        return np.zeros((0, beads, 3), np.float32), np.zeros((0, beads), np.float32), np.zeros(0, np.int32)
    a, b, k = np.asarray(a, np.float64), np.asarray(b, np.float64), np.asarray(k, np.int32)
    length = np.linalg.norm(b - a, axis=1)
    keep = (length > .5) & ((length < LINK_NEAR_M) | (k == index[4]))
    a, b, k, length = a[keep], b[keep], k[keep], length[keep]
    hz = np.array([kind[3] for kind in LINK_KINDS])[k]
    u = ((np.arange(beads)[None, :] + (now * hz)[:, None] % 1.) / beads)                 # n x beads, in 0..1
    pos = a[:, None, :] + (b - a)[:, None, :] * u[:, :, None]
    pos[:, :, 2] += 4. * link_rise(length, k == index[4])[:, None] * u * (1. - u)
    # a pair's beads are thin whatever its length (an 80 m link drew 1 m balls beside the camera); only a report,
    # hundreds of metres long and looked at from above, grows with its length
    radius = np.where(k == index[4], np.clip(length / (beads * 10.), LINK_PAIR_M, LINK_RADII[-1]), LINK_PAIR_M)
    radius = radius[:, None] * np.ones((1, beads))
    if eye is not None:                         # about the same size on screen from far away
        away = np.linalg.norm(pos - np.asarray(eye, np.float64)[None, None, :], axis=2)
        grow = np.where(k == index[4], LINK_RADII[-1], LINK_PAIR_FAR_M)[:, None]
        radius = np.maximum(radius, np.minimum(away / 400., grow))
    radius *= np.array([kind[4] for kind in LINK_KINDS])[k][:, None]
    radius = np.where((k == index[4])[:, None], radius, np.minimum(radius, LINK_PAIR_FAR_M))   # after the kind's size
    clear = links_clear_of(pos, eye)
    return pos[clear].astype(np.float32), radius[clear].astype(np.float32), k[clear]


LINK_LINE_POINTS = 9
# (width m, most at once) of each kind's line, in LINK_KINDS' order. Beads on a link up to 80 m long were loose dots in
# Isaac Sim (December 12), so every link is also a thin glowing line along the same arc; the violet kind is a line only.
LINK_LINES = ((.2, 700), (.1, 1500), (.26, 700), (1.2, 100), (.26, 700))


LINK_RIBBON_M = 1.95                      # --link-style ribbon: height of the straight roof-to-roof line
LINK_RIBBON_WIDTH = .6                    # x each kind's line width
LINK_NODE_WIDTH = .12                     # --link-style nodes: every segment's width (m, before distance widening)
LINK_RIBBON_SIDE_M = 1.8                  # a ribbon link whose cars are further apart sideways is not drawn


def link_lines(cars, links, points=LINK_LINE_POINTS, eye=None, flat=False, cross=False):
    """(positions n x points x 3, kind index n): each link's arc as a polyline from sender to receiver, the same arc
    `link_beads` moves its beads along. flat (--link-style ribbon): links between cars go straight from roof to roof,
    just over the roof marks, so the links of a line join into one continuous ribbon through its cars (no bow per
    pair to stack up when cars are close); a report keeps its arc."""
    import numpy as np
    index = {kind: i for i, (kind, *_rest) in enumerate(LINK_KINDS)}
    a, b, k = [], [], []
    for src, dst, kind in links:
        p, q = cars.get(src), cars.get(dst)
        if p is None or q is None or kind not in index:
            continue
        a.append((p[0] - LINK_BACK_M * math.cos(p[3]), p[1] - LINK_BACK_M * math.sin(p[3]), p[2] + LINK_ROOF_M))
        b.append((q[0] - LINK_BACK_M * math.cos(q[3]), q[1] - LINK_BACK_M * math.sin(q[3]), q[2] + LINK_ROOF_M))
        k.append(index[kind])
    if not a:
        return np.zeros((0, points, 3), np.float32), np.zeros(0, np.int32)
    a, b, k = np.asarray(a, np.float64), np.asarray(b, np.float64), np.asarray(k, np.int32)
    length = np.linalg.norm(b - a, axis=1)
    keep = (length > .5) & ((length < LINK_NEAR_M) | (k == index[4]))
    a, b, k, length = a[keep], b[keep], k[keep], length[keep]
    u = np.linspace(0., 1., points)[None, :]
    report = k == index[4]
    if flat and cross and len(a):
        near = report | (length < LINK_NODES_MAX_M)
        a, b, k, length = a[near], b[near], k[near], length[near]
        report = k == index[4]
    if flat and not cross and len(a):
        # a ribbon only along a lane: a link between cars in different lanes drew a roof-high rope across the road
        # (first Isaac check 12-14), so it is left out (a report keeps its arc)
        yaw = np.asarray([cars[src][3] for src, dst, kind in links
                          if cars.get(src) is not None and cars.get(dst) is not None and kind in index],
                         np.float64)[keep]
        d = b - a
        side = np.abs(d[:, 0] * np.sin(yaw) - d[:, 1] * np.cos(yaw))
        inline = report | (side < LINK_RIBBON_SIDE_M)
        a, b, k, length, report = a[inline], b[inline], k[inline], length[inline], report[inline]
    if flat:
        a[~report, 2] += LINK_RIBBON_M - LINK_ROOF_M
        b[~report, 2] += LINK_RIBBON_M - LINK_ROOF_M
    pos = a[:, None, :] + (b - a)[:, None, :] * u[:, :, None]
    rise = link_rise(length, report)
    if flat:
        rise = np.where(report, rise, 0.)
    pos[:, :, 2] += 4. * rise[:, None] * u * (1. - u)
    clear = links_clear_of(pos, eye)
    return pos[clear].astype(np.float32), k[clear]


LINK_WIDE_MAX = 2.5
LINK_WIDE_MIN = .35                       # close up a 0.2 m line drew as a ~1 m tube (fidelity check 3)


def no_shadow(prim):
    """The RTX renderer's primvar: the prim casts no shadow (the links are light, not objects on the road)."""
    from pxr import Sdf, UsdGeom
    UsdGeom.PrimvarsAPI(prim).CreatePrimvar('doNotCastShadows', Sdf.ValueTypeNames.Bool).Set(True)


def line_widening(pos, eye, points=LINK_LINE_POINTS, most=LINK_WIDE_MAX):
    """Each line's width factor: its middle's distance to the camera over 60 m, from 1 to `most`. Until December 14
    one factor for every line, from the NEAREST line, up to 16: in a wide view every far line became a 3.5 m tube."""
    import numpy as np
    if eye is None or not len(pos):
        return np.ones(len(pos), np.float32)
    away = np.linalg.norm(pos[:, points // 2, :] - np.asarray(eye, np.float32), axis=1)
    return np.clip(away / 60., LINK_WIDE_MIN, most).astype(np.float32)


class LinkLines:
    """The links as glowing lines: one BasisCurves prim per kind (its own emissive look and width), a fixed number of
    polylines each, so only the points are written per frame; a line not in use lies under the road."""

    def __init__(self, stage, points=LINK_LINE_POINTS, flat=False, cross=False):
        from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt
        import numpy as np
        self.points, self.curves, self.buffers, self.shown = points, [], [], [0] * len(LINK_KINDS)
        self.flat, self.cross = bool(flat), bool(cross)
        self.wide = 1.
        root = '/World/Traffic/LinkLines'
        if stage.GetPrimAtPath(root):
            stage.RemovePrim(root)
        UsdGeom.Xform.Define(stage, root)
        for (_kind, name, color, _hz, _size), (width, most) in zip(LINK_KINDS, LINK_LINES):
            look = UsdShade.Material.Define(stage, f'{root}/Looks/{name}')
            shader = UsdShade.Shader.Define(stage, f'{root}/Looks/{name}/Shader')
            shader.CreateIdAttr('UsdPreviewSurface')
            shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
            shader.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color) * LINK_GLOW[name])
            shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.5)
            look.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
            curves = UsdGeom.BasisCurves.Define(stage, f'{root}/{name}')
            curves.CreateTypeAttr('linear')
            curves.CreateWrapAttr('nonperiodic')
            curves.CreateCurveVertexCountsAttr(Vt.IntArray([points] * most))
            # one width per point ('vertex'): with one per curve ('uniform') Isaac drew neighbouring segments of
            # a chain at 5 and 30 px (link-nodes-2, 12-15), so the per-curve widths were not honoured
            curves.CreateWidthsAttr(Vt.FloatArray([width] * (most * points)))
            curves.SetWidthsInterpolation('vertex')
            curves.CreateDisplayColorAttr([Gf.Vec3f(*color)])
            UsdShade.MaterialBindingAPI.Apply(curves.GetPrim()).Bind(look)
            no_shadow(curves.GetPrim())
            buffer = np.zeros((most, points, 3), np.float32)
            buffer[:, :, 0] = np.linspace(0., 1., points)[None, :]      # never zero length, under the road
            buffer[:, :, 2] = -500.
            curves.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(buffer.reshape(-1, 3)))
            self.curves.append(curves)
            self.buffers.append(buffer)

    def draw(self, cars, links, eye=None):
        """The frame's links over the blended car poses; returns how many lines are drawn. Each line widens with its
        own distance to the camera (line_widening), so far lines stay visible without hiding the cars."""
        from pxr import Vt
        import numpy as np
        if not links and not any(self.shown):
            return 0
        pos, kinds = link_lines(cars, links, self.points, eye, flat=self.flat, cross=self.cross)
        wide = line_widening(pos, eye, self.points)
        if self.flat and not self.cross:
            wide = np.where(kinds == 3, wide, wide * LINK_RIBBON_WIDTH)
        self.wide = float(wide.max()) if len(wide) else 1.
        drawn = 0
        for i, (curves, buffer) in enumerate(zip(self.curves, self.buffers)):
            mine = pos[kinds == i][:len(buffer)]
            n = len(mine)
            if not n and not self.shown[i]:
                continue
            buffer[:n] = mine
            buffer[n:self.shown[i], :, 2] = -500.
            curves.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(buffer.reshape(-1, 3)))
            # nodes style: every kind the same width (violet at 0.06 m was the faintest line)
            base = LINK_NODE_WIDTH if self.cross else LINK_LINES[i][0]
            widths = np.full(len(buffer), base, np.float32)
            widths[:n] *= wide[kinds == i][:len(buffer)]
            curves.GetWidthsAttr().Set(Vt.FloatArray.FromNumpy(np.repeat(widths, self.points)))
            self.shown[i] = n
            drawn += n
        return drawn


class LinkBeads:
    """The links on the stage: one PointInstancer of glowing spheres, a prototype per link kind and bead radius."""

    def __init__(self, stage, capacity=1500, beads=LINK_BEADS):
        from pxr import Gf, Sdf, UsdGeom, UsdShade
        import numpy as np
        self.capacity, self.beads, self.shown = int(capacity), beads, 0
        root = '/World/Traffic/Links'
        if stage.GetPrimAtPath(root):
            stage.RemovePrim(root)
        self.instancer = UsdGeom.PointInstancer.Define(stage, root)
        protos = []
        for _kind, name, color, _hz, _size in LINK_KINDS:
            look = UsdShade.Material.Define(stage, f'{root}/Looks/{name}')
            shader = UsdShade.Shader.Define(stage, f'{root}/Looks/{name}/Shader')
            shader.CreateIdAttr('UsdPreviewSurface')
            shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
            shader.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color) * LINK_GLOW[name])
            shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.5)
            look.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
            for i, radius in enumerate(LINK_RADII):
                ball = UsdGeom.Sphere.Define(stage, f'{root}/Prototypes/{name}_{i}')
                ball.CreateRadiusAttr(radius)
                ball.CreateDisplayColorAttr([Gf.Vec3f(*color)])
                UsdShade.MaterialBindingAPI.Apply(ball.GetPrim()).Bind(look)
                no_shadow(ball.GetPrim())
                protos.append(ball.GetPath())
        self.instancer.CreatePrototypesRel().SetTargets(protos)
        n = self.capacity * beads
        self._pos = np.zeros((n, 3), np.float32)
        self._pos[:, 2] = -500.
        self._proto = np.zeros(n, np.int32)
        self.sizes = (0., 0.)                   # smallest and largest bead radius drawn last, for the log
        self._write(protos=True)

    def _write(self, protos=False):
        from pxr import Vt
        inst = self.instancer
        inst.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(self._pos))
        if protos:
            inst.GetProtoIndicesAttr().Set(Vt.IntArray.FromNumpy(self._proto))

    def draw(self, cars, links, now, eye=None):
        """The frame's links over the blended car poses; returns how many are drawn."""
        import numpy as np
        if not links and not self.shown:
            return 0
        pos, radius, kinds = link_beads(cars, links, now, eye, self.beads)
        n = min(len(kinds), self.capacity)
        m = n * self.beads
        self._pos[:m] = pos[:n].reshape(-1, 3)
        self._pos[m:self.shown * self.beads, 2] = -500.            # the slots of links that ended: under the road
        # the prototype with the nearest radius, in the bead's kind
        edges = np.sqrt(np.asarray(LINK_RADII[:-1]) * np.asarray(LINK_RADII[1:]))
        size = np.searchsorted(edges, radius[:n].reshape(-1))
        proto = (np.repeat(kinds[:n], self.beads) * len(LINK_RADII) + size).astype(np.int32)
        changed = not np.array_equal(self._proto[:m], proto)
        self._proto[:m] = proto
        self._write(protos=changed)
        self.shown = n
        if n:
            self.sizes = (LINK_RADII[int(size.min())], LINK_RADII[int(size.max())])
        return n


# --- roof nodes (--link-style nodes) ---------------------------------------------------------------------------
# Hudson 12-14: no beads; every linked hivemind car a small white node on its roof, each link a thin straight segment
# node to node in the link's colour, so a long chain reads as one line made of its pairs.
NODE_RADIUS_M = .22              # .14 vanished into the line's glow beyond ~25 m (link-nodes-1)
LINK_NODES_MAX_M = 60.          # nodes style: a segment longer than this is not drawn (cross-lane links ran up to
                                # 358 m, median 64 m, as wires across the carriageways)
NODE_COLOR, NODE_GLOW = (1., 1., 1.), 1.2
NODE_TUCK_Z = .5                # a car with no link: its node rides inside the body (instances never appear or vanish:
                                # the denoiser dropped instances that did, Isaac check 3)


def node_points(cars):
    """{id: (x, y, z)} of each car's roof node: where its links' segments start and end."""
    return {vid: (p[0] - LINK_BACK_M * math.cos(p[3]), p[1] - LINK_BACK_M * math.sin(p[3]), p[2] + LINK_RIBBON_M)
            for vid, p in cars.items()}


def linked_cars(cars, links, nodes=None):
    """The cars at either end of a link the nodes style draws: not a report, both cars on the road, and the
    segment shorter than LINK_NODES_MAX_M."""
    nodes = node_points(cars) if nodes is None else nodes
    return {v for src, dst, kind in links if kind != 4 and src in nodes and dst in nodes
            and math.dist(nodes[src], nodes[dst]) < LINK_NODES_MAX_M for v in (src, dst)}


class RoofNodes:
    """One PointInstancer of white spheres, an instance per fleet slot that follows its car."""

    def __init__(self, stage, capacity=4000):
        from pxr import Gf, Sdf, UsdGeom, UsdShade
        import numpy as np
        self.capacity, self.shown = int(capacity), 0
        root = '/World/Traffic/LinkNodes'
        if stage.GetPrimAtPath(root):
            stage.RemovePrim(root)
        self.instancer = UsdGeom.PointInstancer.Define(stage, root)
        look = UsdShade.Material.Define(stage, f'{root}/Looks/Node')
        shader = UsdShade.Shader.Define(stage, f'{root}/Looks/Node/Shader')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*NODE_COLOR))
        shader.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*NODE_COLOR) * NODE_GLOW)
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.4)
        look.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        ball = UsdGeom.Sphere.Define(stage, f'{root}/Prototypes/Node')
        ball.CreateRadiusAttr(NODE_RADIUS_M)
        ball.CreateDisplayColorAttr([Gf.Vec3f(*NODE_COLOR)])
        UsdShade.MaterialBindingAPI.Apply(ball.GetPrim()).Bind(look)
        no_shadow(ball.GetPrim())
        self.instancer.CreatePrototypesRel().SetTargets([ball.GetPath()])
        self.instancer.CreateProtoIndicesAttr().Set([0] * self.capacity)
        self._pos = np.zeros((self.capacity, 3), np.float32)
        self._pos[:, 2] = -500.
        self.slot_of, self.free = {}, list(range(self.capacity - 1, -1, -1))
        self._write()

    def _write(self):
        from pxr import Vt
        self.instancer.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(self._pos))

    def draw(self, cars, links, slot_of=None):
        """Nodes on the cars at either end of a link between cars (not a report); returns how many."""
        import numpy as np
        if slot_of is None:
            for vid in [v for v in self.slot_of if v not in cars]:
                self.free.append(self.slot_of.pop(vid))
            for vid in cars:
                if vid not in self.slot_of and self.free:
                    self.slot_of[vid] = self.free.pop()
            slot_of = self.slot_of
        nodes = node_points(cars)
        linked = linked_cars(cars, links, nodes)
        used = np.zeros(self.capacity, bool)
        n = 0
        for vid, (x, y, z) in nodes.items():
            slot = slot_of.get(vid)
            if slot is None or slot >= self.capacity:
                continue
            used[slot] = True
            on = vid in linked
            n += on
            self._pos[slot] = (x, y, z if on else z - LINK_RIBBON_M + NODE_TUCK_Z)
        self._pos[~used, 2] = -500.
        self._write()
        self.shown = n
        return n


# --- lone-car dots --------------------------------------------------------------------------------------------------
# A hivemind car with no link drawn gets a small glowing green dot hovering over its roof, so it stands apart from the
# grey SUMO cars; the dot goes while one of its links is drawn. A dot is one car on its own, lines are cars working
# together. One size at every distance: far away the dot is small.
DOT_COLOR, DOT_GLOW = (.02, 1., .08), 2.     # (.15, 1, .3) x 3 read pale mint in Isaac, not green
DOT_RADIUS_M = .25
DOT_FADE_S = .4                 # a dot grows in or shrinks away over this long; a link drawn for one frame only dents it
DOT_GAP_M = .5                  # roof to the dot's underside
DOT_TUCK_Z = .6                 # a dot not shown rides inside its car's body (instances never appear or vanish: the
                                # denoiser dropped instances that did, Isaac check 3 of the brake lights)


def lone_cars(cars, linked):
    """The hivemind cars (role 1) that have no drawn link: the ones that get a dot."""
    return {vid for vid, (_, _, _, _, role) in cars.items() if role == 1 and vid not in linked}


class LoneDots:
    """One PointInstancer of glowing green spheres, an instance per fleet slot that follows its car. Each slot keeps a
    level, 0 to 1, that moves toward 1 while its car is a lone hivemind car and toward 0 otherwise, DOT_FADE_S end to
    end; the dot's scale is its level."""

    def __init__(self, stage, capacity=4000, on=True):
        from pxr import Gf, Sdf, UsdGeom, UsdShade
        import numpy as np
        self.capacity, self.shown = int(capacity), 0
        root = '/World/Traffic/LoneDots'
        if stage.GetPrimAtPath(root):
            stage.RemovePrim(root)
        self.instancer = UsdGeom.PointInstancer.Define(stage, root)
        look = UsdShade.Material.Define(stage, f'{root}/Looks/Dot')
        shader = UsdShade.Shader.Define(stage, f'{root}/Looks/Dot/Shader')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*DOT_COLOR))
        shader.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*DOT_COLOR) * DOT_GLOW)
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.4)
        look.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        ball = UsdGeom.Sphere.Define(stage, f'{root}/Prototypes/Dot')
        ball.CreateRadiusAttr(DOT_RADIUS_M)
        ball.CreateDisplayColorAttr([Gf.Vec3f(*DOT_COLOR)])
        UsdShade.MaterialBindingAPI.Apply(ball.GetPrim()).Bind(look)
        no_shadow(ball.GetPrim())
        self.instancer.CreatePrototypesRel().SetTargets([ball.GetPath()])
        self.instancer.CreateProtoIndicesAttr().Set([0] * self.capacity)
        self._pos = np.zeros((self.capacity, 3), np.float32)
        self._pos[:, 2] = -500.
        self._level = np.zeros(self.capacity, np.float32)
        self._owner = np.full(self.capacity, None, object)
        self._last, self.fading, self._scale = None, 0, None
        self._write()
        self.set_on(on)

    def _write(self):
        from pxr import Vt
        import numpy as np
        self.instancer.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(self._pos))
        scale = np.where(self._level > 0., self._level, 1.).astype(np.float32)
        if self._scale is None or not np.array_equal(scale, self._scale):       # only while a dot is fading
            self._scale = scale
            self.instancer.GetScalesAttr().Set(Vt.Vec3fArray.FromNumpy(np.repeat(scale[:, None], 3, axis=1)))

    def set_on(self, on):
        from pxr import UsdGeom
        self.on = bool(on)
        imageable = UsdGeom.Imageable(self.instancer)
        imageable.MakeVisible() if self.on else imageable.MakeInvisible()
        if not self.on:
            self.shown, self._last = 0, None

    def draw(self, cars, linked, slot_of, now):
        """Dots over the lone hivemind cars, fading with their levels; a dot at level 0 rides inside its car.
        Returns how many cars are lone."""
        import numpy as np
        if not self.on:
            return 0
        step = 1. if self._last is None else min(1., max(0., now - self._last) / DOT_FADE_S)
        self._last = now
        lone = lone_cars(cars, linked)
        rows = [(slot, vid, car) for vid, car in cars.items()
                if (slot := slot_of.get(vid)) is not None and slot < self.capacity]
        used = np.zeros(self.capacity, bool)
        if rows:
            slots = np.fromiter((slot for slot, _, _ in rows), np.int64, len(rows))
            vids = np.empty(len(rows), object)
            vids[:] = [vid for _, vid, _ in rows]
            x, y, z, yaw = np.array([car[:4] for _, _, car in rows], np.float64).T
            target = np.fromiter((vid in lone for _, vid, _ in rows), np.float32, len(rows))
            level = np.where(self._owner[slots] != vids, 0., self._level[slots])     # a new car starts from nothing
            level = level + np.clip(target - level, -step, step)
            self._owner[slots], self._level[slots], used[slots] = vids, level, True
            self._pos[slots, 0] = x - LINK_BACK_M * np.cos(yaw)
            self._pos[slots, 1] = y - LINK_BACK_M * np.sin(yaw)
            self._pos[slots, 2] = z + np.where(level > 0., MARK_ROOF_M + DOT_GAP_M + DOT_RADIUS_M, DOT_TUCK_Z)
        self._pos[~used, 2] = -500.
        self._level[~used] = 0.
        self._owner[~used] = None
        self.fading = int(((self._level > 0.) & (self._level < 1.)).sum())
        self._write()
        self.shown = len(lone)
        return self.shown


# --- brake lights ---------------------------------------------------------------------------------------------------
# Every car's brake lights, from its speed in successive SUMO frames (works with any server or arm; no SUMO call).
# Lit while the car slows (smoothed) or stands; brighter while it brakes hard. Held briefly, so a brake that SUMO
# switches on and off every 0.1 s step shows as one steady brake, as a real car's lights would.
BRAKE_ON, BRAKE_OFF = -.6, -.2          # m/s2 of the smoothed deceleration: lights on below ON, off above OFF
# Hard look: the SMOOTHED deceleration below -2.5 m/s2 (a real hard brake lasts). Until the first Isaac check (12-14)
# one -3 m/s2 step lit it, and SUMO's -4/+0.7 on/off steps in queues made the lamps pulse every 1-2 s.
BRAKE_HARD = -2.5
BRAKE_SMOOTH_S = .3                     # smoothing time of the deceleration
BRAKE_HOLD_S, BRAKE_HARD_HOLD_S = 1., 1.5               # check 3: shorter holds blinked (25 off-blinks under 1 s
                                                         # and 15 hard-normal-hard dips in 20 s at the I-10 queue)
BRAKE_TUCK = (.55, -.45)        # an unlit look rides this far forward and down from its place: inside the body
BRAKE_STOPPED = .3                      # m/s: a car standing (in a queue) keeps its brake lights on
# (name, lamp size, colour, glow). A glow of 6-18 rendered orange in Isaac (tone mapping), so deep red, less glow.
# Check 2: at 2.5 vs 7 both saturated to the same red, so the normal look is now dim and only the hard one glows.
# Check 3: a glow of 8 rendered amber (tone mapping) and .9 was not visibly dimmer, so: normal barely glows, hard is
# pure red at a moderate glow and larger.
BRAKE_LOOKS = (('On', (.05, .24, .11), (.45, 0., 0.), .35),
               ('Hard', (.07, .32, .16), (1., 0., 0.), 3.))
# models the lamps sit on (length, width, height) m, nose at x=0: the hivemind car (SimReady, 4.97 m at lamp height,
# measured 12-14) and the block car of the proxy detail; human models bring their own from the pack's manifest
BRAKE_POLICY_CAR, BRAKE_BLOCK_CAR = (4.97, 1.95, 1.6), (4.6, 1.8, 1.5)


BRAKE_HUMAN_INSET_M = .13      # the pack's length_m is the bumper; the tail at lamp height is ~0.07-0.14 m shorter


def lamp_place(size, inset=0.):
    """(x, y, z) of the left lamp's centre on a car of `size` (length, width, height): flush with its tail, inside
    its rounded corners (0.30 x width; 0.36 hung past the corner from a three-quarter view), at tail-light height."""
    length, width, height = size
    return -(length - inset + .01), .30 * width, min(max(.62 * height, .8), 1.35)


def lamp_models(fleet, full):
    """(sizes, model of each Fleet prototype index): the car each prototype draws, for the lamps' place."""
    kinds = len(KINDS)
    sizes = [BRAKE_POLICY_CAR if full else BRAKE_BLOCK_CAR, BRAKE_BLOCK_CAR]
    of = [0] * kinds + [1] * kinds                      # role prototypes, then their far (block car) copies
    humans = getattr(fleet, 'humans', ()) or ()
    if humans:
        of = of[:fleet.human_base] + [0] * max(0, fleet.human_base - len(of))
        for human in humans:
            of.append(len(sizes))
            sizes.append(tuple(human['size']))
        if fleet.human_far != fleet.human_base:
            for i, human in enumerate(humans):           # their far copies: blocks of the same size
                of.append(2 + i)
    return sizes, of


class BrakeState:
    """{id: 0 off / 1 lit / 2 hard} from the frames' speeds (car tuple field 5) and times; no pxr."""

    def __init__(self):
        self.t, self.v, self.a, self.lit, self.hard_until, self.lit_until = None, {}, {}, {}, {}, {}

    def update(self, frame):
        t = float(frame['t'])
        if self.t is not None and t <= self.t:
            return self.lit
        dt = None if self.t is None else t - self.t
        k = 1. if dt is None else min(1., dt / BRAKE_SMOOTH_S)
        v_now, a_now, lit = {}, {}, {}
        for c in frame['cars']:
            vid, v = c[0], float(c[5])
            v_now[vid] = v
            old = self.v.get(vid)
            raw = 0. if old is None or not dt or dt > 1. else (v - old) / dt
            a = self.a.get(vid, 0.) + k * (raw - self.a.get(vid, 0.))
            a_now[vid] = a
            was = self.lit.get(vid, 0)
            on = a < BRAKE_ON or (was and a < BRAKE_OFF) or v < BRAKE_STOPPED
            if on:
                self.lit_until[vid] = t + BRAKE_HOLD_S
            if a <= BRAKE_HARD:
                self.hard_until[vid] = t + BRAKE_HARD_HOLD_S
            level = 2 if self.hard_until.get(vid, -1.) > t else 1 if self.lit_until.get(vid, -1.) > t else 0
            if level:
                lit[vid] = level
        for gone in [v for v in self.hard_until if v not in v_now]:
            self.hard_until.pop(gone)
        for gone in [v for v in self.lit_until if v not in v_now]:
            self.lit_until.pop(gone)
        self.t, self.v, self.a, self.lit = t, v_now, a_now, lit
        return lit


class BrakeLights:
    """One PointInstancer: a prototype per car model and look (two red lamps flush with that model's tail), and two
    instances per car slot (normal, hard) that follow the car all the time. A look that is off is not taken away: it
    rides tucked inside the body (BRAKE_TUCK), so the lamps light by moving half a metre, not by appearing. Isaac
    check 3 (12-14): every instance that appeared, changed prototype or jumped from under the road went missing for
    a frame or two under the denoiser (21% of lit frames on a moving car), so prototypes only change when a slot gets
    a car of another model. `sizes`: (length, width, height) per model (lamp_models)."""

    def __init__(self, stage, capacity=4000, sizes=(BRAKE_BLOCK_CAR,)):
        from pxr import Gf, Sdf, UsdGeom, UsdShade
        import numpy as np
        self.capacity, self.shown, self.state = int(capacity), 0, BrakeState()
        root = '/World/Traffic/BrakeLights'
        if stage.GetPrimAtPath(root):
            stage.RemovePrim(root)
        self.instancer = UsdGeom.PointInstancer.Define(stage, root)
        protos, looks = [], []
        for name, size, color, glow in BRAKE_LOOKS:
            look = UsdShade.Material.Define(stage, f'{root}/Looks/{name}')
            shader = UsdShade.Shader.Define(stage, f'{root}/Looks/{name}/Shader')
            shader.CreateIdAttr('UsdPreviewSurface')
            shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
            shader.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color) * glow)
            shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.4)
            look.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
            looks.append((name, size, color, look))
        for m, car in enumerate(sizes):                 # prototype index = model * 2 + look
            x, y, z = lamp_place(car, 0. if m < 2 else BRAKE_HUMAN_INSET_M)     # 0, 1: hivemind car and block car
            for name, size, color, look in looks:
                proto = UsdGeom.Xform.Define(stage, f'{root}/Prototypes/{name}_{m:02d}')
                for side, sy in (('L', y), ('R', -y)):
                    lamp = UsdGeom.Cube.Define(stage, f'{proto.GetPath()}/{side}')
                    lamp.CreateSizeAttr(1.)
                    xf = UsdGeom.XformCommonAPI(lamp)
                    xf.SetTranslate(Gf.Vec3d(x + size[0] / 2., sy, z))
                    xf.SetScale(Gf.Vec3f(*size))
                    lamp.CreateDisplayColorAttr([Gf.Vec3f(*color)])
                    UsdShade.MaterialBindingAPI.Apply(lamp.GetPrim()).Bind(look)
                    no_shadow(lamp.GetPrim())
                protos.append(proto.GetPath())
        self.instancer.CreatePrototypesRel().SetTargets(protos)
        n = 2 * self.capacity                           # instance 2 * slot: normal look, 2 * slot + 1: hard look
        self._pos = np.zeros((n, 3), np.float32)
        self._pos[:, 2] = -500.
        self._yaw = np.zeros(n, np.float32)
        self._proto = np.tile(np.array([0, 1], np.int32), self.capacity)
        self.slot_of, self.free = {}, list(range(self.capacity - 1, -1, -1))
        self._write(protos=True)

    def _write(self, protos=False):
        from pxr import Gf, Vt
        inst = self.instancer
        inst.GetPositionsAttr().Set(Vt.Vec3fArray.FromNumpy(self._pos))
        import numpy as np
        q = np.zeros((len(self._yaw), 4), np.float16)     # numpy order (i, j, k, real): a turn about z
        q[:, 2], q[:, 3] = np.sin(self._yaw / 2), np.cos(self._yaw / 2)
        inst.GetOrientationsAttr().Set(Vt.QuathArray.FromNumpy(q))
        if protos:
            inst.GetProtoIndicesAttr().Set(Vt.IntArray.FromNumpy(self._proto))

    def draw(self, cars, frame, model_of=None, slot_of=None):
        """cars: the blended poses {id: (x, y, z, yaw, ours)}; frame: the newest SUMO frame; model_of(id): the car's
        lamp model (default 0); slot_of: {id: slot} of the fleet (a car keeps its slot while it is on the road), else
        slots of our own. Returns how many cars have lamps lit."""
        import numpy as np
        lit = self.state.update(frame)
        if slot_of is None:
            for vid in [v for v in self.slot_of if v not in cars]:
                self.free.append(self.slot_of.pop(vid))
            for vid in cars:
                if vid not in self.slot_of and self.free:
                    self.slot_of[vid] = self.free.pop()
            slot_of = self.slot_of
        used = np.zeros(self.capacity, bool)
        changed, n = False, 0
        dx, dz = BRAKE_TUCK
        for vid, pose in cars.items():
            slot = slot_of.get(vid)
            if slot is None or slot >= self.capacity:
                continue
            used[slot] = True
            level = lit.get(vid, 0)
            n += level > 0
            model = model_of(vid) if model_of is not None else 0
            c, si = math.cos(pose[3]), math.sin(pose[3])
            for look in (0, 1):
                i = 2 * slot + look
                on = level >= look + 1 if look == 0 else level == 2
                if look == 0 and level == 2:
                    on = False                          # the hard look replaces the normal one
                if on:
                    self._pos[i] = pose[:3]
                else:                                   # tucked inside the body, a little forward and down
                    self._pos[i] = (pose[0] + dx * c, pose[1] + dx * si, pose[2] + dz)
                self._yaw[i] = pose[3]
                proto = 2 * model + look
                if self._proto[i] != proto:
                    self._proto[i], changed = proto, True
        gone = np.repeat(~used, 2)
        self._pos[gone, 2] = -500.
        self._write(protos=changed)
        self.shown = n
        return n


# --- blending between SUMO frames ---------------------------------------------------------------------------------
def blend(frames, now, interval, alpha=None):
    """{id: (x, y, z, yaw, ours)} at `now`: the two newest frames blended by wall-clock time (display one frame
    behind, so motion is smooth). A car that jumped more than 30 m (the loop's recycling) is drawn where it is now."""
    if not frames:
        return {}
    newest = frames[-1]
    poses = {c[0]: c for c in newest['cars']}
    if len(frames) < 2:
        alpha, older = 1., {}
    else:
        older = {c[0]: c for c in frames[-2]['cars']}
        if alpha is None:
            alpha = max(0., min(1., (now - newest['_received']) / max(interval, 1e-3)))
    out = {}
    for vid, c in poses.items():
        x, y, z, angle = c[1], c[2], c[3], c[4]
        o = older.get(vid)
        if o is not None and math.hypot(x - o[1], y - o[2]) < 30.:
            x = o[1] + (x - o[1]) * alpha
            y = o[2] + (y - o[2]) * alpha
            z = o[3] + (z - o[3]) * alpha
            turn = ((angle - o[4] + 180.) % 360.) - 180.
            angle = o[4] + turn * alpha
        out[vid] = (x, y, z, math.radians(90. - angle), c[6])
    return out


def apply_render_settings(args):
    """The renderer's settings from the options. Called when the app starts AND after the stage is made: on Hudson's
    PC (December 13) values set only at start were back at Isaac Sim's own by the time the stage was up (DLSS in
    performance mode although DLAA was asked for)."""
    import carb.settings
    put = carb.settings.get_settings().set
    mode = getattr(args, 'render_mode', 'default')
    if mode != 'default':                           # RealTimePathTracing (Isaac Sim 6's own), RaytracedLighting, PathTracing
        put('/rtx/rendermode', mode)
    if args.denoiser == 'off':
        put('/rtx-transient/dldenoiser/enabled', False)
    elif args.denoiser == 'on':
        put('/rtx-transient/dldenoiser/enabled', True)
    if args.antialias != 'default':                 # RTX post anti-aliasing: 0 none, 1 TAA, 2 FXAA, 3 DLSS, 4 DLAA
        put('/rtx/post/aa/op', dict(none=0, taa=1, fxaa=2, dlss=3, dlaa=4)[args.antialias])
    if getattr(args, 'dlss_mode', None):            # 0 performance, 1 balanced, 2 quality
        put('/rtx/post/dlss/execMode', dict(performance=0, balanced=1, quality=2)[args.dlss_mode])


def render_settings(args):
    """What the renderer is set to, as Isaac Sim reports it (for viewer.jsonl): the answer to "why is it blurry"."""
    out = dict(width=args.width, height=args.height, jpeg_quality=JPEG_QUALITY)
    try:
        import carb.settings
        get = carb.settings.get_settings().get
        for name, key in (('render_mode', '/rtx/rendermode'), ('renderer', '/renderer/active'),
                          ('aa_op', '/rtx/post/aa/op'), ('dlss_mode', '/rtx/post/dlss/execMode'),
                          ('denoiser', '/rtx-transient/dldenoiser/enabled'),
                          ('resolution_scale', '/rtx/post/resample/fractionalResolution'),
                          ('motion_blur', '/rtx/post/motionblur/enabled'), ('dof', '/rtx/post/dof/enabled'),
                          ('pathtracing_spp', '/rtx/pathtracing/spp'),
                          ('viewport_w', '/app/renderer/resolution/width'),
                          ('viewport_h', '/app/renderer/resolution/height')):
            out[name] = get(key)
    except Exception as error:
        out['error'] = repr(error)
    return out


# --- the window ----------------------------------------------------------------------------------------------------
class Panel:
    def __init__(self, viewer):
        import omni.ui as ui
        self.viewer, self.pending, self.last_change = viewer, {}, {}
        self.window = ui.Window('Live loop test', width=420, height=640)
        with self.window.frame:
            with ui.VStack(spacing=6, height=0):
                ui.Label('Cars in the scene (SUMO adds or removes cars at once)')
                self.total = ui.SimpleIntModel(viewer.args.total)
                ui.IntSlider(self.total, min=10, max=viewer.args.max_total)
                ui.Label('Cars the hive-mind policy drives (0-24; starts a new scene)')
                self.ours = ui.SimpleIntModel(viewer.args.ours)
                ui.IntSlider(self.ours, min=0, max=24)
                self.share = ui.Label('')
                with ui.HStack(height=26, spacing=4):
                    ui.Button('New scene', clicked_fn=lambda: viewer.link.send(cmd='restart'))
                    self.pause_button = ui.Button('Pause', clicked_fn=self._pause)
                    ui.Button('Detail: full/proxy', clicked_fn=viewer.toggle_detail)
                    ui.Button('Lone-car dots', clicked_fn=viewer.toggle_dots)
                with ui.HStack(height=26, spacing=4):
                    ui.Button('Overview', clicked_fn=lambda: viewer.set_view('overview'))
                    ui.Button('Merge', clicked_fn=lambda: viewer.set_view('merge'))
                    ui.Button('Follow policy car', clicked_fn=lambda: viewer.set_view('follow'))
                    ui.Button('Chase', clicked_fn=lambda: viewer.set_view('chase'))
                    # in this window Isaac Sim's own viewport navigation moves the camera (not run: the window
                    # crashes on this workstation); the keys of scripts/free_camera.py are the desktop window's
                    ui.Button('Free camera', clicked_fn=lambda: viewer.set_view('free'))
                ui.Spacer(height=4)
                self.stats = ui.Label('waiting for the traffic server...', word_wrap=True)
        self.total.add_value_changed_fn(lambda m: self._changed('total', m.get_value_as_int()))
        self.ours.add_value_changed_fn(lambda m: self._changed('ours', m.get_value_as_int()))
        self.paused = False
        self._share()

    def _share(self):
        total, ours = self.total.get_value_as_int(), self.ours.get_value_as_int()
        self.share.text = f'Policy share: {ours} of {total} cars ({100. * ours / max(total, 1):.0f}%)'

    def _changed(self, key, value):
        self.pending[key] = value
        self.last_change[key] = time.perf_counter()
        self._share()

    def _pause(self):
        self.paused = not self.paused
        self.viewer.link.send(cmd='pause', value=self.paused)
        self.pause_button.text = 'Resume' if self.paused else 'Pause'

    def poll(self):
        """Settings go out once a slider has been still for 0.4 s (no flood of restarts while dragging)."""
        now = time.perf_counter()
        for key in list(self.pending):
            if now - self.last_change[key] >= .4 and self.viewer.link.send(cmd=key, value=self.pending[key]):
                self.viewer.log('command', cmd=key, value=self.pending.pop(key))

    def set(self, key, value):
        """Scripted test: move a slider as a person would."""
        if key == 'share':
            self._changed('share', int(value))
            return
        (self.total if key == 'total' else self.ours).set_value(int(value))


class _Text:
    text = ''


class RemotePanel:
    """The desktop window's side of the panel: the same settings, debounce and scripted moves as Panel."""

    def __init__(self, viewer):
        self.viewer, self.pending, self.last_change = viewer, {}, {}
        self.values = dict(total=viewer.args.total, ours=viewer.args.ours)
        self.stats, self.paused = _Text(), False

    def share_pct(self):
        """The policy's share of the cars on the section it drives, from the server's last report."""
        h = self.viewer.health or {}
        section = h.get('corridor_cars') or h.get('total') or self.values['total']
        return round(100. * h.get('ours', self.values['ours']) / max(section, 1))

    def share_text(self):
        h = self.viewer.health or {}
        total, ours = self.values['total'], h.get('ours', self.values['ours'])
        if h.get('corridor_cars'):
            return (f"Policy drives {ours} of {h['corridor_cars']} cars on the Adams section ({self.share_pct()}%), "
                    f"{ours} of {total} in the scene")
        return f'Policy share: {ours} of {total} cars ({100. * ours / max(total, 1):.0f}%)'

    def _changed(self, key, value):
        self.values[key] = int(value)
        self.pending[key] = int(value)
        self.last_change[key] = time.perf_counter()

    def handle(self, message):
        cmd = message.get('cmd')
        if cmd == 'slider' and message.get('key') == 'share':
            self._changed('share', message['value'])
        elif cmd == 'slider' and message.get('key') in ('total', 'ours'):
            if self.values[message['key']] != int(message['value']):
                self._changed(message['key'], message['value'])
        elif cmd == 'restart':
            self.viewer.link.send(cmd='restart')
            self.viewer.log('command', cmd='restart')
        elif cmd == 'pause':
            self.paused = not self.paused
            self.viewer.link.send(cmd='pause', value=self.paused)
            self.viewer.log('command', cmd='pause', value=self.paused)
        elif cmd == 'detail':
            self.viewer.toggle_detail()
        elif cmd == 'dots':
            self.viewer.toggle_dots()
        elif cmd == 'view' and message.get('value') in VIEWS:
            self.viewer.set_view(message['value'])
        elif cmd == 'fly':                      # keys held, mouse drag, wheel: the free camera's input
            self.viewer.fly_input(message)
        elif cmd == 'quit':
            self.viewer.quit = True

    poll = Panel.poll

    def set(self, key, value):
        self._changed(key, value)


class FrameOut:
    """Headless Isaac Sim to the desktop window: each rendered frame as a JPEG, the sliders' moves back."""

    def __init__(self, port, width, height):
        self.port, self.conn, self.lock = port, None, threading.Lock()
        self.commands, self.busy, self.sent = collections.deque(), False, 0
        self.outbox = collections.deque(maxlen=1)
        self.ready = threading.Event()
        # seconds per frame at each stage, the last 120: asking the renderer until the pixels arrive, the copy out of
        # the renderer's buffer, the JPEG, the socket
        self.timing = {k: collections.deque(maxlen=120) for k in ('capture', 'copy', 'encode', 'send')}
        server = self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(('127.0.0.1', port))
        server.listen(1)
        threading.Thread(target=self._accept, daemon=True).start()
        threading.Thread(target=self._send_loop, daemon=True).start()

    def _accept(self):
        while True:
            try:
                conn, _ = self.server.accept()
            except OSError:
                return
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.lock:
                self.conn = conn
            threading.Thread(target=self._read, args=(conn,), daemon=True).start()

    def _read(self, conn):
        try:
            while True:
                head = Link._exact(conn, 4)
                body = None if head is None else Link._exact(conn, struct.unpack('>I', head)[0])
                if body is None:
                    break
                self.commands.append(json.loads(body))
        except OSError:
            pass
        with self.lock:
            if self.conn is conn:
                self.conn = None
        self.commands.append(dict(cmd='window closed'))

    def connected(self):
        return self.conn is not None

    def capture(self, header):
        """Ask the renderer for the current frame; it is encoded and sent when it arrives. One at a time."""
        if self.busy or not self.connected():
            return
        from omni.kit.viewport.utility import capture_viewport_to_buffer, get_active_viewport
        self.busy = True
        asked = time.perf_counter()

        def done(buffer, size, width, height, fmt):
            import ctypes
            import numpy as np
            try:
                arrived = time.perf_counter()
                ctypes.pythonapi.PyCapsule_GetPointer.restype = ctypes.c_void_p
                ctypes.pythonapi.PyCapsule_GetPointer.argtypes = [ctypes.py_object, ctypes.c_char_p]
                pointer = ctypes.pythonapi.PyCapsule_GetPointer(buffer, None)
                pixels = np.ctypeslib.as_array((ctypes.c_ubyte * size).from_address(pointer))
                self.outbox.append((header, pixels.reshape(height, width, 4)[:, :, :3].copy()))
                self.timing['capture'].append(arrived - asked)
                self.timing['copy'].append(time.perf_counter() - arrived)
                self.ready.set()
            finally:
                self.busy = False
        capture_viewport_to_buffer(get_active_viewport(), done)

    def _send_loop(self):
        import io
        from PIL import Image
        while True:
            self.ready.wait()
            self.ready.clear()
            try:
                header, pixels = self.outbox.popleft()
            except IndexError:
                continue
            data, t0 = io.BytesIO(), time.perf_counter()
            Image.fromarray(pixels).save(data, format='JPEG', quality=JPEG_QUALITY)
            head, jpeg = json.dumps(header).encode(), data.getvalue()
            t1 = time.perf_counter()
            with self.lock:
                conn = self.conn
            if conn is None:
                continue
            try:
                conn.sendall(struct.pack('>I', len(head)) + head + struct.pack('>I', len(jpeg)) + jpeg)
                self.sent += 1
                self.timing['encode'].append(t1 - t0)
                self.timing['send'].append(time.perf_counter() - t1)
            except OSError:
                pass

    def timing_ms(self):
        """Mean milliseconds per frame at each stage over the last frames sent."""
        return {k: round(1000. * sum(v) / len(v), 1) for k, v in ((k, list(v)) for k, v in self.timing.items()) if v}

    def close(self):
        try:
            self.server.close()
        except OSError:
            pass


# --- the viewer ------------------------------------------------------------------------------------------------------
# --- share replay: recorded runs switched by an OpenUSD variant set ------------------------------------------------
def nearest_variant(names, share):
    """The variant of `names` (share_000, share_050, ...) whose share is nearest `share` percent."""
    def pct(name):
        return float(name.rsplit('_', 1)[1])
    return min(names, key=lambda n: (abs(pct(n) - float(share)), pct(n))) if names else None


class ReplayLink:
    """--replay: plays the share replay (scripts/build_share_replay.py) instead of a traffic server. It takes the
    window's commands as a server would: `share` picks the recorded run nearest the slider (the variant set
    `share` on /World/Traffic/Replay), `pause` holds the clock, `restart` plays from the start. Nothing is
    simulated: the frame drawn is the stage's time samples at the timeline's time, so 2,000 cars cost the same as
    600. The variant switch recomposes one prim, once per move of the slider.

    The fleet of the replay is its own PointInstancer, inside the referenced run layer; the live Fleet is not
    used."""

    def __init__(self, stage, path, speed=1.):
        from pxr import Sdf
        self.stage, self.speed, self.path = stage, float(speed), str(Path(path).resolve())
        layer = Sdf.Layer.FindOrOpen(self.path)
        self.tcps = layer.timeCodesPerSecond or 10.
        self.start, self.end = layer.startTimeCode, layer.endTimeCode
        prim = stage.DefinePrim('/World/Traffic/Replay', 'Xform')
        prim.GetReferences().AddReference(self.path, '/World/Traffic/Replay')
        self.variants = prim.GetVariantSets().GetVariantSet('share')
        self.names = list(self.variants.GetVariantNames())
        self.info = (prim.GetCustomDataByKey('share_replay') or {}).get('runs', {})
        stage.SetTimeCodesPerSecond(self.tcps)
        stage.SetStartTimeCode(self.start)
        stage.SetEndTimeCode(self.end)
        import omni.timeline
        self.timeline = omni.timeline.get_timeline_interface()
        self.timeline.set_time_codes_per_second(self.tcps)
        self.timeline.set_start_time(self.start / self.tcps)
        self.timeline.set_end_time(self.end / self.tcps)
        self.paused, self.t, self.last = False, self.start / self.tcps, None
        self.gap = .1
        self.events = collections.deque(maxlen=5)

    @property
    def selected(self):
        return self.variants.GetVariantSelection()

    def select(self, share):
        name = nearest_variant(self.names, share)
        if name and name != self.selected:
            self.variants.SetVariantSelection(name)
            run = self.info.get(name, {})
            self.events.append(dict(event='applied', note=f"recorded run {name}: {run.get('hive', '?')} of "
                                                          f"{run.get('total', '?')} cars hivemind"))
        return name

    def send(self, **message):
        cmd, value = message.get('cmd'), message.get('value')
        if cmd == 'share':
            self.select(value)
        elif cmd == 'pause':
            self.paused = bool(value)
        elif cmd == 'restart':
            self.t = self.start / self.tcps
        elif cmd == 'rate':
            self.speed = max(.1, min(float(value), 8.))
        return True

    def tick(self, now):
        """Advance the replay clock by wall time x speed (looping) and show that time; returns a frame for the panel."""
        if self.last is not None and not self.paused:
            self.t += (now - self.last) * self.speed
            first, last = self.start / self.tcps, self.end / self.tcps
            if self.t > last:
                self.t = first + (self.t - first) % max(last - first, 1e-6)
        self.last = now
        self.timeline.set_current_time(self.t)
        name = self.selected
        run = self.info.get(name, {})
        return dict(t=round(self.t, 2), replay=dict(variant=name, variants=self.names, speed=self.speed,
                                                     paused=self.paused, end=round(self.end / self.tcps, 1), run=run),
                    health=dict(total=run.get('total', 0), ours=run.get('hive', 0), scene=name,
                                collisions=run.get('collisions', 0)),
                    events=list(self.events))


class Viewer:
    def __init__(self, args, app):
        import omni.usd
        from pxr import Gf, Sdf, UsdGeom, UsdLux
        self.args, self.app, self.health = args, app, {}
        self.out = Path(args.out).resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        self.events = (self.out / 'viewer.jsonl').open('a', encoding='utf-8')
        self.la = args.scene.startswith('la')
        # the model's own cameras; with the policy on the Adams corridor (--scene la) Merge looks at that on-ramp
        self.la_views = {k: v for k, v in LA_VIEWS.items() if not (args.scene == 'la' and k == 'merge')}
        humans = HUMAN_MODELS if getattr(args, 'human_models', 'pack') == 'pack' else []
        lanes, self.bounds, full = write_layers(self.out / 'layers', NETWORK, args.vehicle, road_layer=not self.la,
                                                 marker=args.markers, humans=humans)
        self.full_car = full
        self.humans = humans if full else []
        context = omni.usd.get_context()
        context.new_stage()
        for _ in range(3):
            app.update()
        stage = self.stage = context.get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        world = UsdGeom.Xform.Define(stage, '/World')
        stage.SetDefaultPrim(world.GetPrim())
        road = stage.DefinePrim('/World/Road', 'Xform')
        # the road: the LA model itself (its own layers, unchanged) or the corridor built from the SUMO lanes
        road_model = ROAD_MODELS[getattr(args, 'road_model', 'standard')]
        road.GetPayloads().AddPayload(str(road_model) if self.la else str(self.out / 'layers/road.usda'))
        stage.DefinePrim('/World/Traffic', 'Xform')
        dusk = getattr(args, 'light', 'day') == 'dusk'
        # the city model brings its own textured sky dome (/World/Road/Lights/Sky): the view's plain dome is left off,
        # so the sky shows and the scene is not lit by two domes
        if not (self.la and getattr(args, 'road_model', 'standard') == 'city'):
            UsdLux.DomeLight.Define(stage, '/World/Lights/Sky').CreateIntensityAttr(110. if dusk else 900.)
        sun = UsdLux.DistantLight.Define(stage, '/World/Lights/Sun')
        sun.CreateIntensityAttr(250. if dusk else 2500.)
        sun.AddRotateXYZOp().Set(Gf.Vec3f(-40., -15., 30.))
        self.vehicles_layer = str(self.out / 'layers/vehicles.usda')
        self.replay = None
        if getattr(args, 'replay', None):
            self.fleet = None
            self.link = self.replay = ReplayLink(stage, args.replay, args.play_speed)
        else:
            self.fleet = Fleet(stage, args.fleet_mode, args.capacity, self.vehicles_layer,
                               near_cars=args.full_cars if full else 0, humans=self.humans)
        self.links = LinkBeads(stage, args.link_capacity) if self.fleet is not None and args.links != 'off' else None
        self.link_lines = self.nodes = None
        if self.links is not None and args.link_style == 'lines':
            try:
                self.link_lines = LinkLines(stage)
            except Exception as error:
                print('link lines unavailable, beads only:', repr(error), flush=True)
        elif self.links is not None and args.link_style == 'nodes':
            try:
                self.link_lines = LinkLines(stage, flat=True, cross=True)
                self.nodes = RoofNodes(stage, args.capacity)
            except Exception as error:
                print('link lines unavailable, beads only:', repr(error), flush=True)
        elif self.links is not None and args.link_style == 'ribbon':
            try:
                self.link_lines = LinkLines(stage, flat=True)
            except Exception as error:
                print('link lines unavailable, beads only:', repr(error), flush=True)
        self.dots = None
        if self.fleet is not None:
            try:
                self.dots = LoneDots(stage, args.capacity, on=getattr(args, 'lone_dots', 'on') == 'on')
            except Exception as error:
                print('lone-car dots unavailable:', repr(error), flush=True)
        self.brakes = None
        if self.fleet is not None and getattr(args, 'brake_lights', 'on') == 'on':
            try:
                sizes, self.lamp_of = lamp_models(self.fleet, full)
                self.brakes = BrakeLights(stage, args.capacity, sizes)
            except Exception as error:
                print('brake lights unavailable:', repr(error), flush=True)
        self.links_drawn, self.links_logged, self.render_logged = 0, 0., False
        self.detail = 'full' if full else 'proxy'
        self.free = F.FreeCamera(limits=F.limits_from_bounds(self.bounds))
        self._cameras()
        if self.replay is None:
            self.link = BufferedLink(args.port, preroll=args.buffer, speed=args.play_speed) if args.buffer \
                else Link(args.port)
        self.quit = False
        self.window_out, self.window_shot = None, None
        if args.bench:
            self.panel = None
        elif args.window == 'desktop':
            self.panel = RemotePanel(self)
            self.window_out = FrameOut(args.window_port, args.width, args.height)
        else:
            self.panel = Panel(self)
        self.view, self.follow_id = 'overview', None
        self.fps = collections.deque(maxlen=120)
        self.last_stats = 0.
        self.started = time.perf_counter()
        apply_render_settings(args)
        for _ in range(3):
            app.update()
        self.log('render', **render_settings(args))
        self.log('start', fleet_mode=args.fleet_mode, capacity=args.capacity, full_car=full,
                 human_models=[f"{h['model']} {h['paint']}" for h in self.humans],
                 layers=str(self.out / 'layers'))

    def log(self, event, **data):
        self.events.write(json.dumps(dict(wall=round(time.time(), 2), t=round(time.perf_counter() - self.started, 2),
                                          event=event, **data)) + '\n')
        self.events.flush()

    def _cameras(self):
        from pxr import Gf, UsdGeom
        (x0, x1), (y0, y1), (z0, _) = self.bounds
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        span = max(x1 - x0, y1 - y0)
        self.cameras = {}
        for name in VIEWS:
            camera = UsdGeom.Camera.Define(self.stage, f'/World/Cameras/{name}')
            camera.CreateFocalLengthAttr(18. if name == 'overview' else 24.)
            camera.CreateHorizontalApertureAttr(36.)
            camera.CreateClippingRangeAttr(Gf.Vec2f(.5, 20000.))
            self.cameras[name] = camera
        # the overview frames the road itself (sb1 to sb5 and the ramp, from the network's lane shapes), not the
        # layers' bounds, which include the ground plane
        (rx0, rx1), (ry0, ry1), rz = self._road_extent() if not self.la else (self.bounds[0], self.bounds[1],
                                                                                   self.bounds[2][0])
        rcx, rcy, length = (rx0 + rx1) / 2, (ry0 + ry1) / 2, math.hypot(rx1 - rx0, ry1 - ry0)
        self._look('overview', (rcx + .16 * length, rcy - .20 * length, rz + .10 * length), (rcx, rcy, rz))
        merge = self._merge_point()
        self._look('merge', (merge[0] + 70., merge[1] - 40., merge[2] + 55.), merge)

    def _road_extent(self):
        import xml.etree.ElementTree as ET
        xs, ys, zs = [], [], []
        for lane in ET.parse(NETWORK).findall('.//lane'):
            if lane.get('id', '').startswith(':') or lane.get('id', '').startswith(('sb0', 'vernon')):
                continue
            for point in lane.get('shape').split():
                x, y, *z = map(float, point.split(','))
                xs.append(x), ys.append(y), zs.append(z[0] if z else 0.)
        return (min(xs), max(xs)), (min(ys), max(ys)), sum(zs) / len(zs)

    def _merge_point(self):
        """Where the MLK ramp meets the main road (start of sb2), from the network."""
        import xml.etree.ElementTree as ET
        network = NETWORK
        if self.la:
            network = LA_CORRIDOR_NETWORK                # the Adams on-ramp, where the policy drives
            if not network.exists():
                (x0, x1), (y0, y1), (z0, _) = self.bounds
                return ((x0 + x1) / 2, (y0 + y1) / 2, z0)
        for lane in ET.parse(network).findall('.//lane'):
            if lane.get('id') == 'sb2_0':
                x, y, *z = map(float, lane.get('shape').split()[0].split(','))
                return (x, y, z[0] if z else 0.)
        (x0, x1), (y0, y1), (z0, _) = self.bounds
        return ((x0 + x1) / 2, (y0 + y1) / 2, z0)

    def _look(self, name, eye, target):
        from pxr import Gf, UsdGeom
        matrix = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
        xform = UsdGeom.Xformable(self.cameras[name].GetPrim())
        ops = xform.GetOrderedXformOps()
        (ops[0] if ops else xform.AddTransformOp()).Set(matrix)

    def _enter_free(self):
        """The free camera takes the pose and the lens of the camera shown now, so the picture does not jump."""
        from omni.kit.viewport.utility import get_active_viewport
        from pxr import Usd, UsdGeom
        prim = self.stage.GetPrimAtPath(str(get_active_viewport().camera_path))
        if prim and prim.IsA(UsdGeom.Camera) and str(prim.GetPath()) != '/World/Cameras/free':
            matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            self.free.set_pose(F.pose_from_matrix([[matrix[i][j] for j in range(4)] for i in range(4)]))
            shown, mine = UsdGeom.Camera(prim), self.cameras['free']
            for get, put in ((shown.GetFocalLengthAttr, mine.GetFocalLengthAttr),
                             (shown.GetHorizontalApertureAttr, mine.GetHorizontalApertureAttr)):
                value = get().Get()
                if value:
                    put().Set(value)
        self.free.release()
        self.free.last = None
        self._place_free()

    def _place_free(self):
        self._look('free', *F.eye_target(self.free.pose))

    def set_free_pose(self, pose):
        """Put the free camera at (x, y, z, yaw, pitch) and show it (a scripted step)."""
        if self.view != 'free':
            self.set_view('free')
        self.free.set_pose(pose)
        self._place_free()
        self.log('free', pose=[round(v, 3) for v in self.free.pose])

    def fly_input(self, message):
        """The free camera's input (scripts/free_camera.py); it only moves while it is the view shown."""
        if self.view == 'free':
            self.free.handle(message, time.perf_counter())

    def _fly(self):
        if self.view == 'free' and self.free.advance(time.perf_counter()):
            self._place_free()

    def set_view(self, name):
        from omni.kit.viewport.utility import get_active_viewport
        if name == 'free' and self.view != 'free':
            self._enter_free()
        self.view = name
        if name in ('follow', 'chase'):
            self.follow_id = None
        path = f'/World/Cameras/{name}'
        if self.la and name in self.la_views:           # the model's own cameras, under its payload
            path = f'/World/Road/Cameras/{self.la_views[name]}'
        get_active_viewport().camera_path = path
        self.log('view', view=name)

    def toggle_dots(self):
        if self.dots is not None:
            self.dots.set_on(not self.dots.on)
            self.log('lone dots', on=self.dots.on)

    def toggle_detail(self):
        self.detail = 'proxy' if self.detail == 'full' else 'full'
        if self.detail == 'full' and not self.full_car:
            self.detail = 'proxy'
        kinds = {kind for kind, _ in KINDS}             # all four role prototypes, not only Sumo and Policy
        kinds |= {human['name'] for human in self.humans}       # and the human cars' (their far copies stay blocks)
        for root in [p for p in self.stage.Traverse() if p.GetName() in kinds and p.HasVariantSets()]:
            vs = root.GetVariantSets().GetVariantSet('detail')
            if vs:
                vs.SetVariantSelection(self.detail)
        self.log('detail', detail=self.detail)

    def _track(self, cars):
        if self.view not in ('follow', 'chase'):
            return
        picked = pick_follow(cars, self.follow_id, detail=self.la and self.args.chase_area == 'detail')
        if picked != self.follow_id:
            self.follow_id = picked
            if picked is not None:
                self.log('follow', car=picked, at=[round(v, 1) for v in cars[picked][:2]])
        if self.follow_id is None:
            return
        x, y, z, yaw, _ = cars[self.follow_id]
        back, up = (16., 7.) if self.view == 'chase' else (34., 26.)
        eye = (x - back * math.cos(yaw), y - back * math.sin(yaw), z + up)
        self._look(self.view, eye, (x + 12. * math.cos(yaw), y + 12. * math.sin(yaw), z + 1.))

    def _replay_stats(self, frame):
        r, h = frame['replay'], frame['health']
        self.health = h
        fps = (len(self.fps) - 1) / max(self.fps[-1] - self.fps[0], 1e-6) if len(self.fps) > 2 else 0.
        run = r['run']
        lines = [
            f"REPLAY (recorded, not live)   {frame['t']:.1f} of {r['end']:.0f} s   {r['speed']:.1f}x"
            f"   viewer {fps:.0f} FPS" + ('   PAUSED' if r['paused'] else ''),
            f"Run shown: {r['variant']}  ({run.get('hive', '?')} of {run.get('total', '?')} cars hivemind, seed "
            f"{run.get('seed', '?')}, {run.get('collisions', '?')} collisions)",
            f"Recorded runs (variant set 'share'): {', '.join(r['variants'])}; the share slider picks the nearest",
            "SUMO grey, hivemind orange, asking for a gap red, opening one green",
            f"Detail: {self.detail}   view: {self.view}"
            + (f' ({self.free.speed:.0f} m/s, Shift x{F.FAST:.0f})' if self.view == 'free' else ''),
        ]
        lines += [f"> {e['note']}" for e in frame.get('events') or () if e.get('note')]
        self.panel.stats.text = '\n'.join(lines)
        return fps

    def _stats(self, frame, drawn):
        if 'replay' in frame:
            return self._replay_stats(frame)
        h = frame.get('health', {})
        self.health = h
        if hasattr(self.panel, 'values') and 'ours' in h and not self.panel.pending:
            self.panel.values['ours'] = int(h['ours'])      # a share move changes it on the server
        section = [c for c in frame['cars'] if not str(c[0]).startswith('bg:')]
        speeds = {flag: [c[5] for c in section if bool(c[6]) == flag] for flag in (True, False)}
        mean = {flag: 3.6 * sum(v) / len(v) if v else float('nan') for flag, v in speeds.items()}
        density = frame.get('density', {})
        fps = (len(self.fps) - 1) / max(self.fps[-1] - self.fps[0], 1e-6) if len(self.fps) > 2 else 0.
        lines = [
            f"Sim time {frame['t']:.1f} s   speed {frame.get('realtime_factor', 0):.2f}x real time"
            f"   step {frame.get('step_ms', 0):.0f} ms   viewer {fps:.0f} FPS",
            f"Cars: {frame['present']} in scene, {len(frame['cars'])} on road, {drawn} drawn, "
            f"{max(0, frame['present'] - len(frame['cars']))} waiting to enter"
            f"   policy cars on road: {frame['ours_on_road']} of {h.get('ours', '?')}",
            f"Collisions {h.get('collisions', 0)}   teleports {h.get('teleports', 0)}"
            f"   hard brakes by policy cars {h.get('hard_brakes_ours', 0)}   decisions {h.get('decisions', 0)}",
            f"Loop: {frame['loop'].get('recycled', 0)} SUMO cars and {frame['loop'].get('recycled_ours', 0)} policy "
            f"cars back to the start   scene {h.get('scene', '?')}",
            f"Policy section now: mean speed {3.6 * sum(c[5] for c in section) / max(len(section), 1):.0f} km/h "
            f"over {len(section)} cars (policy " + (f"{mean[True]:.0f}" if speeds[True] else "-") + ", SUMO "
            + (f"{mean[False]:.0f}" if speeds[False] else "-") + ")",
            'Cars per km per lane: ' + '  '.join(f'{k} {v["per_km_lane"]:.0f}' for k, v in density.items()),
            f"Fleet: {self.args.fleet_mode}   detail: {self.detail}   view: {self.view}"
            + (f' ({self.free.speed:.0f} m/s, Shift x{F.FAST:.0f})' if self.view == 'free' else '')
            + ('   PAUSED' if frame.get('paused') else ''),
        ]
        coop = frame.get('coop')
        if coop is not None:
            lines.append(f"Cooperation now: {coop['asking']} asking for a gap (red), {coop['helping']} opening one "
                         f"(green); hivemind cars orange, SUMO grey")
        counts = frame.get('link_counts')
        if counts:
            lines.append(f"Links now: {counts.get('follow', 0)} driving the short gap (cyan), of them leader braking "
                         f"{counts.get('braking', 0)} (red), accelerating {counts.get('accelerating', 0)} (green); "
                         f"{counts.get('closing', 0)} allowed it, not that close (violet); "
                         f"{counts.get('report', 0)} rerouted on a report (pink); "
                         f"{counts.get('linked_cars', 0)} cars linked" + ('' if self.links is not None else ' (hidden)'))
        if self.dots is not None:
            lines.append(f'Lone-car dots: {self.dots.shown} hivemind cars with no link drawn (green)' if self.dots.on
                         else 'Lone-car dots: off')
        if isinstance(self.link, BufferedLink):
            b = self.link.status()
            state = f"playing at {b['speed']:.1f}x" if b['playing'] else \
                f"filling to {b['preroll_s']:.0f} s before playing"
            lines.append(f"Buffer: {b['ahead_s']:.0f} s of traffic ahead of what is shown, {state}")
        for event in frame.get('events') or ():
            if event and event.get('event') in ('refused', 'step failed, new scene', 'new scene refused'):
                lines.append(f"! {event.get('event')}: {event.get('error', '')[:90]}")
            elif event and event.get('note'):
                lines.append(f"> {event['note']}")
        self.panel.stats.text = '\n'.join(lines)
        return fps

    def screenshot(self, name):
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        path = self.out / 'screens' / f'{name}.png'
        path.parent.mkdir(parents=True, exist_ok=True)
        capture_viewport_to_file(get_active_viewport(), file_path=str(path))
        if self.window_out is not None:
            self.window_shot = name             # the desktop window saves what it shows next, controls and all
        for _ in range(4):
            self.app.update()
        self.log('screenshot', path=str(path))
        return path

    def frame_tick(self):
        now = time.perf_counter()
        if self.replay is not None:
            self.fps.append(now)
            return self.replay.tick(now), 0
        frames, alpha = self.link.tick(now)
        self.fps.append(now)
        if not frames:
            return None, 0
        # live: blend over the measured time between frames as they arrive (the server's real step time, slow or
        # fast), so cars glide at the render rate between 0.1 s updates; before two have arrived, the server's word
        interval = self.link.gap
        if interval is None:
            interval = .1 / max(frames[-1].get('rate', 1.), 1e-3) / max(frames[-1].get('realtime_factor', 1.), .05) \
                if frames[-1].get('realtime_factor', 1.) < .95 else .1 / max(frames[-1].get('rate', 1.), 1e-3)
        cars = blend(frames, now, interval, alpha)
        self.fleet.eye = self._eye()
        drawn = self.fleet.draw(cars)
        if self.brakes is not None:
            try:
                fleet, of = self.fleet, self.lamp_of
                slot_of = fleet.slot_of

                def model_of(vid):
                    slot = slot_of.get(vid)
                    proto = fleet.proto[slot] if slot is not None else 0
                    return of[proto] if proto < len(of) else 0
                self.brakes.draw(cars, frames[-1], model_of, slot_of)
            except Exception as error:
                self.log('brake lights failed', error=repr(error))
                self.brakes = None
        if self.links is not None:
            links = frames[-1].get('links') or ()
            if self.args.links == 'tight':                       # the pairs driving the short gap, and braking
                links = [x for x in links if x[2] != 2]
            if self.nodes is not None:                           # nodes style: no reports, no beads
                links = [x for x in links if x[2] != 4]
                try:
                    self.nodes.draw(cars, links, self.fleet.slot_of)
                except Exception as error:
                    self.log('link nodes failed', error=repr(error))
                    self.nodes = None
            if self.link_lines is not None:
                try:
                    self.link_lines.draw(cars, links, self.fleet.eye)
                except Exception as error:                       # the beads still show the links
                    self.log('link lines failed', error=repr(error))
                    self.link_lines = None
            if self.link_lines is None:
                links_beads = links
            elif self.link_lines.cross:
                links_beads = []
            else:
                # the violet kind is a line only; a ribbon has no beads between cars (reports keep theirs)
                links_beads = [x for x in links if (x[2] == 4 if self.link_lines.flat else x[2] != 2)]
            self.links_drawn = self.links.draw(cars, links_beads, now, self.fleet.eye)
            if links and now - self.links_logged > 10.:
                self.links_logged = now
                if not self.render_logged:                       # once more with traffic on screen: did they hold?
                    self.render_logged = True
                    self.log('render', when='running', **render_settings(self.args))
                self.log('links', counts=frames[-1].get('link_counts'), drawn=self.links_drawn,
                         bead_radius_m=self.links.sizes, eye=self.fleet.eye,
                         lines=self.link_lines.shown if self.link_lines is not None else None,
                         line_wide=self.link_lines.wide if self.link_lines is not None else None,
                         lone_dots=None if self.dots is None else dict(lone=self.dots.shown, fading=self.dots.fading))
        if self.dots is not None and self.dots.on:
            try:
                drawn_links = [] if self.links is None else links
                self.dots.draw(cars, linked_cars(cars, drawn_links), self.fleet.slot_of, now)
            except Exception as error:
                self.log('lone-car dots failed', error=repr(error))
                self.dots = None
        self._track(cars)
        return frames[-1], drawn

    def _eye(self):
        """Where the camera shown is (model metres), for the fleet's level of detail; None if it cannot be read."""
        try:
            from omni.kit.viewport.utility import get_active_viewport
            from pxr import Usd, UsdGeom
            prim = self.stage.GetPrimAtPath(str(get_active_viewport().camera_path))
            t = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
            return float(t[0]), float(t[1]), float(t[2])
        except Exception:
            return None

    def run(self, script):
        """The main loop: render, take frames, blend, draw, poll the sliders; `script` drives a scripted test."""
        last_record, last_sent = 0., (time.perf_counter(), 0)
        spent = dict(render=[], python=[])      # seconds per loop: Isaac Sim's update (the render), and the rest
        loop_end = None
        import gc
        pauses, began = [], [0.]                # Python's garbage collections: (seconds, generation)

        def collected(phase, info):
            if phase == 'start':
                began[0] = time.perf_counter()
            else:
                pauses.append((time.perf_counter() - began[0], info['generation']))
        gc.callbacks.append(collected)
        # Isaac Sim's Python holds a great many long-lived objects, and a full collection walked all of them: about
        # 0.22 s with nothing drawn, every 5 s or so (measured December 8, 2026, 1,500 cars). What is alive now is
        # set aside for good, so a full collection only looks at what the loop itself makes.
        gc.collect()
        gc.freeze()
        while self.app.is_running():
            loop_start = time.perf_counter()
            if loop_end is not None:
                spent['python'].append(loop_start - loop_end)
            self.app.update()
            loop_end = time.perf_counter()
            spent['render'].append(loop_end - loop_start)
            frame, drawn = self.frame_tick()
            if self.window_out is not None:
                while self.window_out.commands:
                    message = self.window_out.commands.popleft()
                    if message.get('cmd') == 'window closed':
                        self.quit = True
                    else:
                        self.panel.handle(message)
                header = dict(stats=self.panel.stats.text, share=self.panel.share_text(),
                              total=self.panel.values['total'], ours=self.panel.values['ours'],
                              share_pct=self.panel.share_pct(), view=self.view, fly_speed=round(self.free.speed, 1))
                if self.window_shot and not self.window_out.busy and self.window_out.connected():
                    header['shot'], self.window_shot = self.window_shot, None
                self.window_out.capture(header)
            if self.panel is not None:
                self.panel.poll()
            if self.quit:
                break
            elapsed = time.perf_counter() - self.started
            if frame is not None and time.perf_counter() - self.last_stats > .25:
                fps = self._stats(frame, drawn)
                self.last_stats = time.perf_counter()
                if time.perf_counter() - last_record > 1.:
                    last_record, extra = time.perf_counter(), {}
                    if self.window_out is not None:         # frames that reached the window's socket, per second
                        sent = self.window_out.sent
                        extra['window_fps'] = round((sent - last_sent[1]) / max(last_record - last_sent[0], 1e-6), 1)
                        extra['window_ms'] = self.window_out.timing_ms()
                        last_sent = (last_record, sent)
                    if self.view == 'free':
                        extra['free'] = [round(v, 2) for v in self.free.pose]
                    extra['loop_ms'] = {f'{k}_{name}': round(1000. * f(v), 1) for k, v in spent.items() if v
                                        for name, f in (('mean', lambda v: sum(v) / len(v)), ('max', max))}
                    spent = dict(render=[], python=[])
                    if pauses:
                        longest = max(pauses)
                        extra['loop_ms'].update(gc_max=round(1000. * longest[0], 1), gc_generation=longest[1],
                                                gc_count=len(pauses))
                        del pauses[:]
                    if 'replay' in frame:
                        self.log('frame', sim_t=frame['t'], replay=frame['replay']['variant'],
                                 viewer_fps=round(fps, 1), view=self.view, **extra)
                    else:
                        self.log('frame', sim_t=frame['t'], present=frame['present'], on_road=len(frame['cars']),
                                 drawn=drawn, ours=frame['ours_on_road'], viewer_fps=round(fps, 1), view=self.view,
                                 realtime_factor=frame.get('realtime_factor'), health=frame.get('health'), **extra)
            if script is not None and not script(self, elapsed, frame):
                break
            self._fly()                         # after this frame's input, so the next render shows the new pose
            if self.args.exit_after and elapsed > self.args.exit_after:
                break


# --- scripted test and bench ---------------------------------------------------------------------------------------
def scripted_test(steps):
    """steps: [(seconds, action, value)], action in total, ours, share, view, look, free, fly, shot, detail,
    restart, end.

    `free`: show the free camera; value None keeps the pose of the camera shown before, [x, y, z, yaw, pitch] (model
    metres, degrees; scripts/free_camera.py) or dict(eye=[x, y, z], target=[x, y, z]) puts it there.
    `fly`: the input a person would give, as scripts/free_camera.py takes it: dict(keys=['forward', ...],
    seconds=s) holds those keys for s seconds, `look` is a mouse drag in pixels, `turn` [yaw, pitch] degrees, `wheel`
    notches, `speed` metres per second."""
    pending = list(sorted(steps, key=lambda s: s[0]))

    def script(viewer, elapsed, frame):
        while pending and elapsed >= pending[0][0]:
            _, action, value = pending.pop(0)
            if action in ('total', 'ours', 'share'):
                viewer.panel.set(action, value)
            elif action == 'view':
                viewer.set_view(value)
            elif action == 'look':                      # value: [eye xyz, target xyz], model metres
                from omni.kit.viewport.utility import get_active_viewport
                viewer._look('overview', value[0], value[1])
                viewer.view = 'overview'
                get_active_viewport().camera_path = '/World/Cameras/overview'
                viewer.log('look', eye=value[0], target=value[1])
            elif action == 'free':
                if value is None:
                    viewer.set_view('free')
                    viewer.log('free', pose=[round(v, 3) for v in viewer.free.pose])
                else:
                    viewer.set_free_pose(F.pose_from_look(value['eye'], value['target'])
                                         if isinstance(value, dict) else value)
            elif action == 'fly':
                if viewer.view != 'free':
                    viewer.set_view('free')
                before = viewer.free.pose
                viewer.fly_input(dict(value))
                viewer.log('fly', value=value, pose=[round(v, 3) for v in before], speed=viewer.free.speed)
            elif action == 'shot':
                viewer.screenshot(value)
            elif action == 'detail':
                if viewer.detail != value:
                    viewer.toggle_detail()
            elif action == 'dots':
                if viewer.dots is not None and viewer.dots.on != (value == 'on'):
                    viewer.toggle_dots()
            elif action == 'restart':
                viewer.link.send(cmd='restart')
            elif action == 'end':
                return False
        return True
    return script


def bench(viewer, counts, frames=240, warmup=60):
    """Viewer frame time for each fleet mode and car count, with synthetic cars moving along the SUMO lanes."""
    import xml.etree.ElementTree as ET
    sys.path.insert(0, str(ROOT))
    from scripts import render_i110_merge_replay as R
    lanes = [lane for lid, lane in R.read_lanes(NETWORK).items() if not lid.startswith(':')]
    paths = []
    for lane in lanes:
        pts = lane['points']
        acc = [0.]
        for a, b in zip(pts, pts[1:]):
            acc.append(acc[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        paths.append((pts, acc))

    def pose(path, s):
        pts, acc = path
        s %= acc[-1]
        for i in range(len(acc) - 1):
            if acc[i + 1] >= s:
                u = (s - acc[i]) / max(acc[i + 1] - acc[i], 1e-9)
                a, b = pts[i], pts[i + 1]
                yaw = math.atan2(b[1] - a[1], b[0] - a[0])
                return (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), yaw)
        a = pts[-1]
        return (a[0], a[1], a[2], 0.)

    results = []
    for mode in FLEET_MODES:
        for count in counts:
            viewer.args.fleet_mode = mode
            viewer.fleet = Fleet(viewer.stage, mode, max(counts), viewer.vehicles_layer)
            for _ in range(10):
                viewer.app.update()
            times, draws = [], []
            for k in range(warmup + frames):
                t0 = time.perf_counter()
                cars = {}
                for i in range(count):
                    path = paths[i % len(paths)]
                    x, y, z, yaw = pose(path, (i // len(paths)) * 37. + k * 1.8)
                    cars[f'c{i}'] = (x, y, z, yaw, int(i % 6 == 0))
                d0 = time.perf_counter()
                viewer.fleet.draw(cars)
                d1 = time.perf_counter()
                viewer.app.update()
                if k >= warmup:
                    times.append(time.perf_counter() - t0)
                    draws.append(d1 - d0)
            times.sort()
            row = dict(mode=mode, cars=count, detail=viewer.detail, frames=frames,
                       frame_ms_mean=round(1000 * sum(times) / len(times), 2),
                       frame_ms_p95=round(1000 * times[int(.95 * len(times)) - 1], 2),
                       fps_mean=round(len(times) / sum(times), 1),
                       usd_write_ms_mean=round(1000 * sum(draws) / len(draws), 2))
            results.append(row)
            viewer.log('bench', **row)
            print('bench', row, flush=True)
    (viewer.out / 'bench.json').write_text(json.dumps(results, indent=1), encoding='utf-8')
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--out', required=True)
    parser.add_argument('--port', type=int, default=PORT)
    parser.add_argument('--buffer', type=float, default=0., metavar='SECONDS',
                        help='buffer-ahead playback: the server runs as fast as it can and the traffic is shown from a '
                             'buffer at --play-speed once this many simulated seconds are in hand (0: live)')
    parser.add_argument('--play-speed', type=float, default=1., help='with --buffer or --replay: x real time')
    parser.add_argument('--replay', metavar='USDA',
                        help='play a share replay (share-replay.usda from scripts/build_share_replay.py) instead of a '
                             'live server: the share slider switches between the recorded runs (OpenUSD variant set)')
    parser.add_argument('--share', type=float,
                        help='la-integrated, la-sumo-hive: hivemind share of all cars, percent (default 50)')
    parser.add_argument('--arm', default='hive', choices=('hive', 'hive-quiet', 'rule'),
                        help='la-integrated: the share-sweep arm')
    parser.add_argument('--workers', type=int, default=0,
                        help="la-integrated: the sandbox's helper processes for policy cars (0, as the sweep)")
    parser.add_argument('--scene', choices=('la', 'la-sandbox', 'la-integrated', 'la-sumo-hive', 'la-sumo', 'i110'),
                        default='la',
                        help='la: the LA I-10/I-110 model and its loops, the policy on its Adams on-ramp corridor '
                             '(default); la-sandbox: one run of the whole model with policy cars all over it, '
                             'no car added or removed (traffic/la_sandbox.py); la-integrated: one share-sweep cell '
                             "(route layer + cooperation on the rule driver); la-sumo-hive: the hivemind stack on "
                             "SUMO's own driver (traffic/live_sumo_hive.py), the share slider changes the share in "
                             'the running scene; la-sumo: the whole model with SUMO driving every car; i110: the '
                             'older MLK corridor')
    parser.add_argument('--behaviour', default='traffic.sumo_follow:CloseFollow+traffic.sumo_reroute:RerouteSolo',
                        help='la-sumo-hive: the layer on the hivemind cars (module:Class, or none)')
    parser.add_argument('--total', type=int, help='cars in the scene (default: 1500 on the LA model, 80 on i110)')
    parser.add_argument('--ours', type=int, help='cars the policy drives (default: 24 on the LA model, 8 on i110)')
    parser.add_argument('--max-total', type=int, default=250)
    parser.add_argument('--physics', type=int, default=0, help='with --launch-server --scene la: this many cars of ours drive as PhysX cars (a second Isaac process)')
    parser.add_argument('--capacity', type=int, default=640, help='car slots (more than the most cars at once)')
    parser.add_argument('--fleet-mode', choices=FLEET_MODES, default='points')
    parser.add_argument('--full-cars', type=int, default=150,
                        help='with the full car: this many cars nearest the camera are drawn as the full car, the rest '
                             'as block cars in the same role colours (0: every car full; points fleet only)')
    parser.add_argument('--vehicle', choices=('full', 'proxy'), default='full')
    parser.add_argument('--human-models', choices=('pack', 'single'), default='pack',
                        help='pack: with the full car, SUMO (human) cars are drawn with the local traffic models, a '
                             'model and paint fixed by each car id (scripts/prepare_traffic_models.py; without '
                             'those files, as single); single: every SUMO car is the one Sumo prototype')
    parser.add_argument('--links', choices=('on', 'tight', 'off'), default='on',
                        help='la-sumo-hive: draw the links between hivemind cars (arcs of moving beads, coloured by '
                             'kind); tight: without the violet ones (allowed the short gap, not that close)')
    parser.add_argument('--lone-dots', choices=('on', 'off'), default='on',
                        help='a glowing green dot over each hivemind car with no link drawn; it goes while one of '
                             'the car\'s links is drawn (the panel\'s "Lone-car dots" button switches it)')
    parser.add_argument('--brake-lights', choices=('on', 'off'), default='on',
                        help='red lamps at each car\'s tail while it slows or stands, brighter while it brakes hard')
    parser.add_argument('--link-style', choices=('nodes', 'lines', 'ribbon', 'beads'), default='nodes',
                        help='nodes (default): a white node on each linked car\'s roof and a thin straight segment '
                             'node to node per link, coloured by what the link does, no beads, no rerouting arcs; '
                             'lines: every link a thin glowing line, with moving beads on all but the violet kind; '
                             'ribbon: straight low lines roof to roof, so each line of cars reads as one continuous ribbon (beads only '
                             'on rerouting reports); beads: moving beads only')
    parser.add_argument('--light', choices=('day', 'dusk'), default='day',
                        help='dusk: a dim sky and sun, so the glowing links and the hivemind marks stand out')
    parser.add_argument('--road-model', choices=tuple(ROAD_MODELS), default='standard',
                        help='LA scenes: standard (highway_usd/la_10_110, default) or city (highway_usd/la_10_110_city: '
                             'the same roads and lanes with textures, a textured sky, buildings, sidewalks and street '
                             "props; the view's own sky dome is off, the model's lights the scene)")
    parser.add_argument('--link-capacity', type=int, default=1500, help='links drawn at once at most')
    parser.add_argument('--launch-server', action='store_true', help='start experiments/live_traffic_server.py')
    parser.add_argument('--test', help='a JSON list of [seconds, action, value] steps, or @file holding one: a scripted test')
    parser.add_argument('--bench', help='comma-separated car counts: time the three fleet modes, then exit')
    parser.add_argument('--exit-after', type=float)
    parser.add_argument('--window', choices=('desktop', 'isaac'), default='desktop',
                        help='desktop: headless Isaac Sim shown in scripts/live_window.py (default; Isaac Sim\'s own '
                             'window crashes on this workstation); isaac: Isaac Sim\'s own window')
    parser.add_argument('--window-port', type=int, default=47111)
    parser.add_argument('--view', choices=VIEWS, default='merge',
                        help='the camera at the start (free: the camera the person flies, scripts/free_camera.py)')
    parser.add_argument('--chase-area', choices=('detail', 'any'), default='detail',
                        help='LA scenes: detail (default) keeps the follow and chase cameras on hivemind cars inside '
                             'the detailed interchange (|x|, |y| <= 700 m), switching car when one drives out onto a '
                             'simulation loop; any: the first hivemind car, wherever it goes')
    parser.add_argument('--no-window-process', action='store_true', help='do not start scripts/live_window.py')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--render-mode', choices=('default', 'RealTimePathTracing', 'RaytracedLighting', 'PathTracing'),
                        default='default',
                        help="RTX mode. default: Isaac Sim's own (6.0.1: RealTimePathTracing). NOT WORKING on Isaac Sim "
                             '6.0.1: another mode asked for here was still RealTimePathTracing in the log '
                             "(December 13); SimulationApp's own `renderer` launch option is the next thing to try")
    parser.add_argument('--denoiser', choices=('on', 'off', 'default'), default='on',
                        help="Isaac Sim's real-time denoiser. On with DLAA gave clean moving cars on Hudson's PC "
                             '(December 13: off = heavy speckle and smear in real-time path tracing, and 38 against '
                             '45 FPS); with DLSS upscaling it had left a trail behind each moving car (December 3)')
    parser.add_argument('--markers', type=float, default=0., metavar='METRES',
                        help='put a pin over every car the policy drives: a ball of this radius on a pole (0: none)')
    parser.add_argument('--antialias', choices=('default', 'dlaa', 'dlss', 'taa', 'fxaa', 'none'), default='dlaa',
                        help="the renderer's anti-aliasing. default: Isaac Sim's own (DLSS: renders below the output "
                             'size and upscales with earlier frames, which is soft and smears moving cars); dlaa: the '
                             'same network at full size, the sharpest with frame history; fxaa and none use no '
                             'earlier frames')
    parser.add_argument('--dlss-mode', choices=('performance', 'balanced', 'quality'),
                        help='with DLSS: how far below the output size it renders (quality: the least)')
    parser.add_argument('--jpeg-quality', type=int, default=85,
                        help='of the frames sent to the desktop window and to scripts/record_live_frames.py')
    args = parser.parse_args()
    if args.road_model != 'standard' and not (args.replay or args.scene.startswith('la')):
        parser.error('--road-model applies to the LA scenes only')
    if args.replay:
        # the replay is of the LA model; the window's slider is a share of all cars; no server to start
        args.scene, args.launch_server = 'la-sumo-hive', False
        info_path = Path(args.replay).with_suffix('.json')
        if info_path.is_file():
            info = json.loads(info_path.read_text(encoding='utf-8'))
            shown = next((r for r in info['runs'] if f"share_{round(r['share']):03d}" == info['default']), {})
            args.total = args.total or shown.get('total')
            args.share = shown.get('share', args.share)
    # the LA scene's level: 1,500 cars, 24 of them the policy's (experiments/live_traffic_server.DEFAULTS; the
    # user, December 7, 2026: "Yes, 1,500 cars"; documentation/live-traffic-level-v01.md)
    total, ours = (1500, 24) if args.scene.startswith('la') else (80, 8)
    if args.scene == 'la-sandbox':
        total, ours = SANDBOX_LEVEL
    if args.scene in SHARE_SCENES:                    # the sweep's 600 cars; the server keeps the share
        total = 600
        if args.share is None and args.ours is None:
            args.share = 50.
        if args.share is not None:
            ours = round(args.share / 100. * (total if args.total is None else args.total))
    args.total = total if args.total is None else args.total
    args.ours = ours if args.ours is None else args.ours
    global NETWORK
    if args.scene.startswith('la'):
        NETWORK = LA_NETWORK
        if ensure_network(NETWORK):
            print(f'built {NETWORK} from the road model (first start in this checkout)', flush=True)
        if args.max_total == 250:
            args.max_total = 2500                     # the LA loops hold about 2,000 cars at 15 per km per lane
    args.capacity = max(args.capacity, args.max_total + 100)

    from isaacsim import SimulationApp
    headless = args.window == 'desktop' or bool(args.bench)
    app = SimulationApp({'headless': headless, 'width': args.width, 'height': args.height,
                         'window_width': args.width + 40, 'window_height': args.height + 80})
    apply_render_settings(args)
    global JPEG_QUALITY
    JPEG_QUALITY = max(1, min(int(args.jpeg_quality), 100))
    server = window = None
    try:
        if args.launch_server and not args.bench:
            out = Path(args.out).resolve()
            out.mkdir(parents=True, exist_ok=True)
            log = (out / 'server.log').open('w', encoding='utf-8')
            server = subprocess.Popen([str(TRAFFIC_PYTHON), str(ROOT / 'experiments/live_traffic_server.py'),
                                       '--scene', args.scene,
                                       '--total', str(args.total), '--ours', str(args.ours),
                                       '--physics', str(args.physics),
                                       '--port', str(args.port), '--max-total', str(args.max_total),
                                       '--out', str(out / 'traffic'), '--exit-with-viewer']
                                      + (['--share', str(args.share), '--arm', args.arm, '--workers', str(args.workers)]
                                         if args.scene == 'la-integrated' else [])
                                      + (['--share', str(args.share), '--behaviour', args.behaviour]
                                         if args.scene == 'la-sumo-hive' else [])
                                      + (['--ahead'] if args.buffer else []),
                                      cwd=str(ROOT), stdout=log, stderr=subprocess.STDOUT)
        viewer = Viewer(args, app)
        if viewer.window_out is not None and not args.no_window_process:
            window = subprocess.Popen([str(TRAFFIC_PYTHON), str(ROOT / 'scripts/live_window.py'),
                                       '--port', str(args.window_port), '--total', str(args.total),
                                       '--ours', str(args.ours), '--max-total', str(args.max_total),
                                       '--scene', str(args.scene),
                                       '--width', str(args.width), '--height', str(args.height),
                                       '--shots', str(Path(args.out).resolve() / 'window-shots'),
                                       '--exit-with-viewer'], cwd=str(ROOT))
        if args.bench:
            from omni.kit.viewport.utility import get_active_viewport
            get_active_viewport().camera_path = '/World/Cameras/overview'
            bench(viewer, [int(c) for c in args.bench.split(',')])
        else:
            if args.view == 'free':
                # Started straight into the free camera, there is no shown view to take the pose from: Kit's own
                # default camera stands at the model's origin, inside the roads, and the picture is black (seen
                # in the desktop window on December 9, 2026). So the overview is shown first.
                viewer.set_view('overview')
            viewer.set_view(args.view)
            if args.view == 'free' and args.scene in ('la-sandbox',) + SHARE_SCENES:
                viewer.set_free_pose(F.pose_from_look(*SANDBOX_FREE_START))
            script = scripted_test(json.loads(Path(args.test[1:]).read_text(encoding='utf-8') if args.test.startswith('@') else args.test)) if args.test else None
            viewer.run(script)
        viewer.log('end')
    except BaseException:
        # app.close() ends the process before Python would print an error, so it is printed here first
        import traceback
        traceback.print_exc()
        sys.stdout.flush()
        raise
    finally:
        if window is not None and window.poll() is None:
            window.terminate()
        if server is not None:
            server.terminate()
            try:
                server.wait(timeout=10)
            except Exception:
                server.kill()
        app.close()


if __name__ == '__main__':
    main()

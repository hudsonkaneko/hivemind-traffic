"""Merge drive: short staged merges at the LA model's Adams on-ramp that a person drives with accelerate and brake.

The user, December 6, 2026: "what if you make basically a simulator of merges that vary in type. like they come at
the same time or one is staggered. then give me only accelerate and brake control to get a baseline of behavior that
should be the target for training. don't do anything once we get the data", then, on the cars in the live scene:
"there's a lot of pausing slowing down and just overall not merging like people would in real life. how can we
combine this approach to rule out those breaking issues and slowing down", and "ok let's work on that".

**What this is.** The benchmark's own environment (environments/hivemind_env.HivemindEnv) on the Adams corridor of
the LA model, with one change of traffic: the cars are placed by this module, about nine seconds before the merge,
so that the ramp car and the cars of the right lane reach the merge point at a chosen offset. One car, `agent_0`,
is the driven car. Its acceleration comes from a person's two pedals, from the driver (`DRIVER`), or from the driver
until the person presses a pedal (takeover). It goes through the environment's own step, so the same limits, the
same guard and the same merge checks apply to a person as to a driver.

**A scene** (`scene`) is one merge: `role` (ramp: the driven car is the ramp car; main: it is the right-lane car
that meets a ramp car of ours), `speed` (the right lane's speed as a share of its limit), `gap_s` (the time gap
between two right-lane cars, bumper to bumper, on top of the 2.5 m standstill gap) and `offset` (0: a right-lane
car reaches the merge point at the same time as the ramp car would; 0.5: the ramp car would arrive in the middle
of a gap). `scenes` gives the grid.

**The guard switch.** With `guard=False` the driven car is not held by the environment's following and lane-end
bounds (its speed limit and its drive limit stay). What the guard would have allowed is still recorded, so a drive
shows what the guard costs. SUMO does not protect a car of ours either (the environment's control modes), so a
person can collide; a collision ends the scene and is counted.

**Nothing here is a benchmark row or a result, and nothing is trained.** The scenes are staged, SUMO only (a
kinematic simulation, not physics), on development traffic. A drive's record holds the driven car's observation,
the person's request and the driver's own request at every step, so later work can use them; this module does not.
"""
from __future__ import annotations

import gzip
import json
import math
import random
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from pathlib import Path

from traffic.highway_v05_demand import CAP, LENGTH, MAIN_ROUTE, MIN_GAP, PROFILES, RAMP_ROUTE, DemandManifest
from traffic.live_profiles import LIVE_PROFILES

SCHEMA = 'merge_drive_v01'
DRIVEN = 'agent_0'                       # the car a person drives
PARTNER = 'agent_1'                      # role main: the ramp car of ours the driven car meets
STEP_S = .1
LEAD_S = 9.                              # the ramp car's nominal time to the merge point at the start
RAMP_START_SHARE = .75                   # the ramp car's start speed, as a share of the ramp's limit
NOMINAL_ACCEL_M_S2 = 1.                  # the nominal approach: this acceleration up to the ramp's limit
AFTER_MERGE_S = 8.3                      # a scene runs this long after the merge (the post-merge window is 8 s)
LIMIT_S = 45.                            # ...and never longer than this
SPEEDS = dict(slow=.55, medium=.75, fast=.95)          # the right lane's speed, as a share of its limit
OFFSETS = (0., .25, .5, .75)
# Time gaps offered. A right-lane car is given a SUMO driver whose own time gap is at most the scene's, so the lane
# starts steady. The live scene's drivers follow at 1.0-1.3 s, the benchmark's at 1.5-2.0 s.
GAPS = dict(live=(1., 1.4, 2., 3.), benchmark=(1.5, 2., 3.))
BACKGROUNDS = dict(live=dict(node='zipper', profiles=LIVE_PROFILES),
                   benchmark=dict(node='priority', profiles=PROFILES))
OTHER_LANES = dict(gap_factor=1.5, min_gap_s=2., speed_factor=1.08)


def live_driver(background):
    """The live scene's driver for a background: by its merge node, as traffic/live_loop.LiveLoop picks it."""
    return DRIVER if BACKGROUNDS[background]['node'] == 'priority' else ZIPPER_DRIVER


# The pedals. Accelerate is the environment's strongest acceleration; brake is a firm stop; hard brake is the
# environment's limit. No pedal holds the speed. A pedal moves the request at the environment's own comfort rate
# (traffic/highway_flow_rl_v05_rewards.SETTINGS['normal_jerk_limit_m_s3']), so a held key is not a jolt; a hard
# brake is at once, as the environment allows.
PEDAL = dict(accelerate_m_s2=2., brake_m_s2=-2.5, hard_brake_m_s2=-4.5, coast_m_s2=0., jerk_m_s3=4.)
MODES = ('drive', 'takeover', 'policy')
ROLES = ('ramp', 'main')
DRIVER = 'rule:hivemind-v09-ramp'        # the live scene's driver at a priority node (traffic/live_loop.DRIVER)
ZIPPER_DRIVER = 'rule:hivemind-v19-ramp'  # and at a zipper node, the 'live' background (live_loop.ZIPPER_DRIVER)
HARD_BRAKE_M_S2 = -3.                    # a step at or under this counts as hard braking


# scenes -----------------------------------------------------------------------------------------------------------
def scene(role='ramp', speed='medium', gap_s=2., offset=.5, background='live', seed=1):
    """One staged merge, checked. `scene_id` names it."""
    if role not in ROLES:
        raise ValueError(f'role is one of {ROLES}')
    if speed not in SPEEDS:
        raise ValueError(f'speed is one of {sorted(SPEEDS)}')
    if background not in BACKGROUNDS:
        raise ValueError(f'background is one of {sorted(BACKGROUNDS)}')
    if isinstance(gap_s, bool) or not isinstance(gap_s, (int, float)) or not .5 <= gap_s <= 6.:
        raise ValueError('gap_s is 0.5 to 6 seconds')
    if isinstance(offset, bool) or not isinstance(offset, (int, float)) or not 0. <= offset < 1.:
        raise ValueError('offset is 0 or more and under 1')
    if isinstance(seed, bool) or not isinstance(seed, int) or seed < 0:
        raise ValueError('seed is a whole number, 0 or more')
    return dict(schema=SCHEMA, role=role, speed=speed, gap_s=float(gap_s), offset=float(offset),
                background=background, seed=int(seed))


def scene_id(s):
    return (f"{s['role']}-{s['background']}-{s['speed']}-gap{round(s['gap_s'] * 10):02d}"
            f"-off{round(s['offset'] * 100):02d}-s{s['seed']}")


def scenes(name='starter', role='ramp', background='live', gaps=None):
    """A named list of scenes, in a fixed shuffled order (the same scene never twice in a row).

    starter: the medium and slow lanes, every gap, the same-time and mid-gap offsets, each twice (two seeds differ
    only in the other lanes' cars), to see how alike two drives of one scene are. grid: every speed, gap and offset
    once. `gaps`: the gaps to use in place of the background's (a later round near the gap a person takes)."""
    values = tuple(gaps) if gaps is not None else GAPS[background]
    if name == 'starter':
        out = [scene(role, speed, gap, offset, background, seed)
               for speed in ('medium', 'slow') for gap in values for offset in (0., .5) for seed in (1, 2)]
    elif name == 'grid':
        out = [scene(role, speed, gap, offset, background, 1)
               for speed in SPEEDS for gap in values for offset in OFFSETS]
    else:
        raise ValueError("A scene list is 'starter' or 'grid'")
    rng = random.Random(f'{name}-{role}-{background}-{values}')
    for _ in range(200):
        rng.shuffle(out)
        keys = [(s['speed'], s['gap_s'], s['offset']) for s in out]
        if all(a != b for a, b in zip(keys, keys[1:])):
            break
    return out


# geometry and layout ----------------------------------------------------------------------------------------------
def geometry(graph, limits):
    """The corridor's merge, from the environment's lane graph: the ramp lane, the right lane before the merge, the
    junction lanes and the right lane after it, with `s`, the distance along the path from the merge point (the
    end of the ramp and of the right lane before the merge; negative before it). `limits`: {lane id: m/s}."""
    def lanes(edge):
        return sorted((lane['index'], lid) for lid, lane in graph.lanes.items()
                      if lane['edge'] == edge and not lane['internal'])
    ramp = lanes(RAMP_ROUTE[0])[0][1]
    main = [lid for _, lid in lanes(MAIN_ROUTE[0])]
    path, offsets = {}, {}
    for start in (ramp, main[0]):
        lid, s = start, -graph.lanes[start]['length']
        while lid is not None and lid not in offsets:
            offsets[lid] = s
            s += graph.lanes[lid]['length']
            following = sorted(graph.successors.get(lid, ()))
            lid = following[0] if following else None
        path[start] = s
    junction = sorted(graph.successors[ramp])[0]
    return dict(ramp_lane=ramp, main_lanes=main, ramp_junction=junction,
                main_junction=sorted(graph.successors[main[0]])[0], ramp_length_m=graph.lanes[ramp]['length'],
                main_length_m=graph.lanes[main[0]]['length'], junction_length_m=graph.lanes[junction]['length'],
                ramp_limit_m_s=float(limits[ramp]), main_limit_m_s=float(min(CAP, limits[main[0]])),
                s_offset={lid: round(value, 3) for lid, value in offsets.items()})


def nominal(geo, stream_m_s):
    """The ramp car's nominal approach: (start speed, distance covered in LEAD_S, speed at the merge point). It
    starts at RAMP_START_SHARE of the ramp's limit and moves at NOMINAL_ACCEL_M_S2 toward the lower of the ramp's
    limit and the right lane's speed. The scene's offsets are measured against this approach."""
    start = RAMP_START_SHARE * geo['ramp_limit_m_s']
    target = min(geo['ramp_limit_m_s'], stream_m_s)
    speed, distance = start, 0.
    for _ in range(round(LEAD_S / STEP_S)):
        change = max(-NOMINAL_ACCEL_M_S2 * STEP_S, min(NOMINAL_ACCEL_M_S2 * STEP_S, target - speed))
        speed += change
        distance += speed * STEP_S
    return start, distance, speed


def profile_for(gap_s, profiles, k=0):
    """A SUMO driver for a right-lane car of a lane running at `gap_s`: one whose own time gap is at most the
    lane's (so it does not brake to open the gap), taken in turn; the closest follower if none is."""
    fitting = sorted(name for name, p in profiles.items() if p['tau'] <= gap_s + 1e-9)
    if not fitting:
        return min(profiles, key=lambda name: profiles[name]['tau'])
    return fitting[k % len(fitting)]


def lane_top_speed(geo, s):
    """The fastest a lane of scene `s` can start at with any of the background's SUMO drivers in it: SUMO lets a car
    start at no more than its top speed times its driver's speed factor."""
    profiles = BACKGROUNDS[s['background']]['profiles']
    return geo['main_limit_m_s'] * min(p['speedFactor'] for p in profiles.values()) - .05


def stream_speed(geo, s):
    """The right lane's speed in scene `s`: its share of the lane's limit, and no more than `lane_top_speed`.
    Without that cap SUMO refused the fast lane's first car (25.48 m/s for a 0.94 driver, whose most is 25.21;
    December 6: the fast scenes had never been run)."""
    return min(SPEEDS[s['speed']] * geo['main_limit_m_s'], lane_top_speed(geo, s))


def layout(geo, s):
    """The scene's cars as demand rows (traffic/highway_v05_demand's form), each with `max_speed`, the speed its
    SUMO driver holds, and for a right-lane car `stream`, its place in the lane counted from the car that reaches
    the merge point at or just after the ramp car's nominal arrival (0; cars ahead are negative)."""
    profiles = BACKGROUNDS[s['background']]['profiles']
    stream = stream_speed(geo, s)
    start_speed, distance, _ = nominal(geo, stream)
    ramp_position = geo['ramp_length_m'] - distance
    if ramp_position < LENGTH + MIN_GAP:
        raise ValueError('The ramp is too short for the nominal approach')
    pitch = LENGTH + MIN_GAP + s['gap_s'] * stream
    rows = []

    def row(vid, route, lane_id, position, speed, profile, max_speed, **extra):
        rows.append(dict(slot=vid, route=route, edge=0, lane=int(lane_id.rsplit('_', 1)[1]), lane_id=lane_id,
                         position=float(position), speed=float(speed), depart=0., initial_cohort=True,
                         driver_profile=profile, vehicle_id=vid, controlled=profile is None,
                         max_speed=float(max_speed), **extra))

    ramp_car = DRIVEN if s['role'] == 'ramp' else PARTNER
    row(ramp_car, 'ramp', geo['ramp_lane'], ramp_position, start_speed, None, geo['ramp_limit_m_s'])
    # the right lane: car j's front end reaches the merge point at LEAD_S + (j + offset) * pitch / stream
    lane, length = geo['main_lanes'][0], geo['main_length_m']
    first = length - stream * LEAD_S - s['offset'] * pitch
    j = math.floor((first - (length - 5.)) / pitch) + 1
    while first - j * pitch >= LENGTH + MIN_GAP + 5.:
        position = first - j * pitch
        if position <= length - 5.:
            if j == 0 and s['role'] == 'main':
                row(DRIVEN, 'main_0', lane, position, stream, None, geo['main_limit_m_s'], stream=0)
            else:
                name = f'stream_{j}' if j >= 0 else f'stream_m{-j}'
                row(name, 'main_0', lane, position, stream, profile_for(s['gap_s'], profiles, j), stream, stream=j)
        j += 1
    # the other lanes: steady traffic a little faster, placed from the scene's seed; it keeps its lane
    rng = random.Random(f"{scene_id(s)}-lanes")
    for index, lane in enumerate(geo['main_lanes'][1:], 1):
        speed = min(geo['main_limit_m_s'] * .97, stream * OTHER_LANES['speed_factor'], lane_top_speed(geo, s))
        gap = max(OTHER_LANES['min_gap_s'], s['gap_s'] * OTHER_LANES['gap_factor'])
        step = LENGTH + MIN_GAP + gap * speed
        position, k = length - 5. - rng.random() * step, 0
        while position >= LENGTH + MIN_GAP + 5.:
            row(f'lane{index}_{k}', 'main_0', lane, position, speed, profile_for(gap, profiles, k), speed)
            position -= step * (1. + .3 * rng.random())
            k += 1
    return rows


def write(path, graph, geo, s, controlled_car_follow_model='ACC'):
    """Write the scene as a SUMO routes file; returns its rows with the scene's description. SUMO's cars are placed
    with its insertion checks off: each starts at its own driver's time gap or more, at one speed with its lane."""
    from traffic import live_loop
    rows = layout(geo, s)
    root = ET.Element('routes')
    live_loop.vehicle_types(root, controlled_car_follow_model, BACKGROUNDS[s['background']]['profiles'])
    for name, edges in live_loop.routes().items():
        ET.SubElement(root, 'route', id=name, edges=' '.join(edges))
    order = {name: i for i, name in enumerate(live_loop.routes())}
    for r in sorted(rows, key=lambda r: (order[r['route']], -r['position'], r['lane'])):
        attributes = dict(id=r['vehicle_id'], type='controlled' if r['controlled'] else r['driver_profile'],
                          route=r['route'], depart='0.0', departLane=str(r['lane']),
                          departPos=f'{r["position"]:.2f}', departSpeed=f'{r["speed"]:.2f}')
        if not r['controlled']:
            attributes['insertionChecks'] = 'none'
        vehicle = ET.SubElement(root, 'vehicle', **attributes)
        for key, value in (('research.origin', r['route']), ('research.population_slot', r['slot']),
                           ('research.initial_cohort', 'true')):
            ET.SubElement(vehicle, 'param', key=key, value=value)
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)
    scenario = dict(schema=SCHEMA, staged=True, name=scene_id(s), physical_seed=int(s['seed']),
                    traffic_mode='initial', scene=dict(s),
                    description='Merge drive: a staged merge, every car placed by rule. Not a benchmark row.')
    return DemandManifest(rows, scenario)


# pedals -----------------------------------------------------------------------------------------------------------
def pedal_target(keys):
    """What the pedals ask for, m/s^2. `keys`: dict(up, down, hard) of booleans and optionally `analog`, a game
    controller's pedals as one number (0 to 1: that share of full acceleration; 0 to -1: of the hardest brake)."""
    keys = keys or {}
    if keys.get('hard'):
        return PEDAL['hard_brake_m_s2']
    analog = keys.get('analog')
    if analog is not None and math.isfinite(float(analog)) and abs(float(analog)) > .03:
        analog = max(-1., min(1., float(analog)))
        return analog * PEDAL['accelerate_m_s2'] if analog > 0 else -analog * PEDAL['hard_brake_m_s2']
    if keys.get('down'):
        return PEDAL['brake_m_s2']
    if keys.get('up'):
        return PEDAL['accelerate_m_s2']
    return PEDAL['coast_m_s2']


def pressed(keys):
    """True when a pedal is down (takeover: the person, not the driver, decides this step)."""
    keys = keys or {}
    analog = keys.get('analog')
    return bool(keys.get('up') or keys.get('down') or keys.get('hard')
                or (analog is not None and abs(float(analog)) > .03))


def speed_room(speed, limit):
    """The most acceleration that still lets the car ease off to zero as it reaches `limit` (at three quarters of
    the comfort rate, for the 0.1 s steps): a pedal held down brings the car up to the limit and holds it there
    without a jolt. Over the limit: what brings it back in one step."""
    if speed >= limit:
        return (limit - speed) / STEP_S
    return math.sqrt(2. * .75 * PEDAL['jerk_m_s3'] * (limit - speed))


def pedal_request(target, measured, room=math.inf):
    """The acceleration asked of the environment this step: `target`, approached from the car's measured
    acceleration at the comfort rate, and no more than `room` (`speed_room`, and what the car's drive gives on this
    slope). The hardest brake is asked at once."""
    if target <= PEDAL['hard_brake_m_s2'] + 1e-6:
        return PEDAL['hard_brake_m_s2']
    step = PEDAL['jerk_m_s3'] * STEP_S
    value = max(measured - step, min(measured + step, target))
    return max(PEDAL['hard_brake_m_s2'], min(PEDAL['accelerate_m_s2'], value, max(room, measured - step)))


FLOOR_TIME_S = .5


def floor_request(request, speed, floor):
    """The driver's request with a speed floor under it (a what-if, never a driver): braking is allowed only as far
    as brings the car down onto the floor over FLOOR_TIME_S, and a car under the floor is asked to speed up to it."""
    return max(request, min(PEDAL['accelerate_m_s2'], (floor - speed) / FLOOR_TIME_S))


def to_action(acceleration):
    """m/s^2 to the environment's normalized acceleration (environments/sumo_mappo_env.action_to_acceleration)."""
    return max(-1., min(1., (acceleration + 4.5) / 3.25 - 1.))


# the environment --------------------------------------------------------------------------------------------------
def environment_class():
    """HivemindEnv with the scene's traffic and the guard switch. Built on first use: the environment's imports
    (SUMO, gymnasium) stay out of this module's import, so its layout and summary run without them."""
    from environments import highway_environment_v05 as v05_module
    from environments.hivemind_env import HivemindEnv

    class DriveEnv(HivemindEnv):
        drive_scene = None           # the scene (`scene`)
        drive_geometry = None        # `geometry` of the corridor, set at the first reset
        free_cars = frozenset()      # cars not held by the following and lane-end bounds (guard off)
        guard_ceiling = None         # {car: what the guard would have allowed at its last decision}
        _free_now = False

        def drive_prepare(self, s):
            """Before reset: the scene and the corridor's geometry. Returns how many cars the scene has (the
            environment checks at reset that every declared car is on the road)."""
            limits = {lane.get('id'): float(lane.get('speed'))
                      for lane in ET.parse(self.network).getroot().iter('lane')}
            self.drive_scene, self.drive_geometry = s, geometry(self.graph, limits)
            return len(layout(self.drive_geometry, s))

        def _write_demand(self, path, seed):
            self.population_manifest = write(path, self.graph, self.drive_geometry, self.drive_scene,
                                             getattr(self, 'controlled_car_follow_model', 'ACC'))
            self.merge_agents = tuple(r['vehicle_id'] for r in self.population_manifest
                                      if r['controlled'] and r['route'] == 'ramp')

        def drive_setup(self):
            """After reset: SUMO's cars hold their lane's speed and keep their lane, so the gap a scene offers is
            the gap the driven car meets."""
            for r in self.population_manifest:
                if not r['controlled'] and r['vehicle_id'] in self.states:
                    self.conn.vehicle.setMaxSpeed(r['vehicle_id'], r['max_speed'])
                    self.conn.vehicle.setLaneChangeMode(r['vehicle_id'], 0)

        @contextmanager
        def _drive_limited(self):
            with super()._drive_limited():
                if not self.free_cars or getattr(self, '_free_patched', False):
                    yield
                    return
                current = v05_module.acceleration_constraints

                def constraints(state, front, merge_distance):
                    bounds, ceiling = current(state, front, merge_distance)
                    if self._free_now and state.get('id') in self.free_cars:
                        self.guard_ceiling[state['id']] = ceiling
                        kept = [v for k, v in bounds.items() if k not in ('following', 'lane_end') and v is not None]
                        ceiling = float(max(-4.5, min(2., *kept)))
                    return bounds, ceiling
                self._free_patched = True
                v05_module.acceleration_constraints = constraints
                try:
                    yield
                finally:
                    v05_module.acceleration_constraints = current
                    self._free_patched = False

        def step(self, actions):
            # the guard is lifted for the decision only: the observations after the step are the environment's own
            self.guard_ceiling = {}
            self._free_now = bool(self.free_cars)
            try:
                return super().step(actions)
            finally:
                self._free_now = False

        def _advance(self):
            self._free_now = False
            return super()._advance()

    return DriveEnv


# a drive ----------------------------------------------------------------------------------------------------------
class DriveSession:
    """One scene at a time: the environment, the driver, and one decision every 0.1 s of simulated time."""

    AGENTS = tuple(f'agent_{i}' for i in range(24))

    def __init__(self, out, backend='libsumo', corridor='adams', driver=None, ramp_entries=True):
        import sys
        root = Path(__file__).resolve().parents[1]
        if str(root) not in sys.path:
            sys.path.insert(0, str(root))
        from experiments import hivemind_pool  # noqa: F401  (registers the drivers and the environment class)
        from experiments import v15_pool as P
        from traffic import la_live
        from traffic.live_loop import ROW_SET
        self.root, self.out = root, Path(out).resolve()
        (self.out / 'drives').mkdir(parents=True, exist_ok=True)
        P._worker_setup(backend, 24, self.out / 'policy-unused')
        self.P, self.cfg, self.base = P, P._W['cfg'], P._W['base']
        self.corridor, row, _ = la_live.CORRIDORS[corridor]
        self.row_template = P._W['rows'][ROW_SET][row]
        self.driver_choice = self.driver_name = driver      # None: the live scene's for each scene (`live_driver`)
        # False: the live scene as it ran from 3ab376c until the fix (a zipper copy without its ramp entry)
        self.ramp_entries = bool(ramp_entries)
        self.env = self.driver = self.record = None
        self.count = max([int(p.name.split('-')[0]) for p in (self.out / 'scenes').glob('[0-9]*-*')] or [0])
        self.Env = environment_class()

    def start(self, s, mode='drive', guard=True, floor=None):
        """Start a scene. Returns what a viewer needs once (the lanes' shapes) and the first frame.
        `floor`: a what-if for the driver alone, a share of the lane's speed its car may not go under
        (`floor_request`); the record names the driver with the floor so the fit keeps it apart."""
        import numpy as np
        from traffic import la_live
        if mode not in MODES:
            raise ValueError(f'mode is one of {MODES}')
        if floor is not None and (mode != 'policy' or not 0. < floor <= 1.):
            raise ValueError('the speed floor is a share of the lane speed (0 to 1), for the driver alone')
        self.close_scene()
        s = scene(**{k: v for k, v in s.items() if k != 'schema'})
        network = la_live.merge_network(self.root, self.corridor, BACKGROUNDS[s['background']]['node'])
        ours = 1 if s['role'] == 'ramp' else 2
        row = dict(self.row_template, controlled_count=ours, total_vehicles=24, horizon_steps=10 ** 6,
                   seed=s['seed'], hivemind={})
        if network is not None:                      # None: the row's own network (the benchmark's priority node)
            row['case'] = dict(row['case'], network=str(network[0]), network_sha256=network[1])
        reference = la_live.priority_network(self.root, self.corridor, self.row_template['case']['network'])
        self.count += 1
        directory = self.out / 'scenes' / f'{self.count:04d}-{scene_id(s)}'
        directory.mkdir(parents=True, exist_ok=True)
        env = self.base.env_for(self.cfg, row, directory, env_class=self.Env)
        # the environment checks the benchmark's population sizes at construction; the scene's own are set here,
        # before reset writes the demand (as traffic/live_loop.LiveLoop.restart does)
        env.controlled_count, env.total_vehicles = ours, env.drive_prepare(s)
        env.free_cars = frozenset() if guard else frozenset({DRIVEN})
        if BACKGROUNDS[s['background']]['node'] != 'priority' and self.ramp_entries:
            la_live.declare_ramp_entries(env, reference)   # a zipper copy has no yield entry of its own
        self.env = self.P._W['env'] = env
        self.obs, _ = env.reset(seed=s['seed'])
        env.drive_setup()
        self.driver_name = self.driver_choice or live_driver(s['background'])
        self.driver = self.P._driver(self.driver_name)
        self.np, self.mode, self.guard, self.scene = np, mode, bool(guard), s
        geo = env.drive_geometry
        stream = stream_speed(geo, s)
        self.record = dict(schema=SCHEMA, scene=s, scene_id=scene_id(s), mode=mode, guard=bool(guard),
                           driver=self.driver_name if floor is None else f'{self.driver_name} + floor {floor:.0%}',
                           floor_m_s=None if floor is None else floor * stream,
                           drive=self.count, geometry=geo, stream_m_s=stream,
                           nominal=dict(zip(('start_m_s', 'distance_m', 'merge_point_m_s'), nominal(geo, stream))),
                           cars=[{k: r[k] for k in ('vehicle_id', 'route', 'lane_id', 'position', 'speed',
                                                    'driver_profile', 'max_speed', 'controlled')}
                                 | ({'stream': r['stream']} if 'stream' in r else {})
                                 for r in env.population_manifest],
                           steps=[], simulation='SUMO (kinematic), staged scene, not a benchmark row')
        self.merged_at = None
        self.done = None
        shapes = [dict(id=lid, width=env.conn.lane.getWidth(lid),
                       shape=[[round(x, 2), round(y, 2)] for x, y in env.conn.lane.getShape(lid)])
                  for lid in sorted(env.graph.lanes)]
        return dict(scene=s, scene_id=scene_id(s), mode=mode, guard=bool(guard), lanes=shapes,
                    stream_m_s=stream, frame=self.frame())

    def step(self, keys=None):
        """One decision for every car of ours and one SUMO step. `keys`: the person's pedals (`pedal_target`)."""
        import torch
        from environments.sumo_mappo_env import action_to_acceleration
        if self.done is not None:
            return self.frame()
        np, env = self.np, self.env
        agents = list(env.agents)
        size = len(next(iter(self.obs.values())))
        local = torch.tensor(np.stack([np.asarray(self.obs[a], np.float32) if a in self.obs
                                       else np.zeros(size, np.float32) for a in self.AGENTS]))
        with torch.no_grad():
            actions, *_ = self.driver.act(local)
        chosen = {a: actions[i].numpy().astype(np.float32) for i, a in enumerate(self.AGENTS) if a in agents}
        state = env.states[DRIVEN]
        policy_request = action_to_acceleration(float(chosen[DRIVEN][0]))
        policy_lane = int(chosen[DRIVEN][1])
        human = self.mode == 'drive' or (self.mode == 'takeover' and pressed(keys))
        target = request = None
        if human:
            target = pedal_target(keys)
            # a pedal held down gives what the speed limit and the car's drive on this slope allow, as a real pedal
            # does; asking for more would be counted against the person as a guard intervention
            room = speed_room(state['speed'], min(CAP, state['allowed_speed']))
            if env.road_grade is not None:
                room = min(room, env.road_grade.ceiling(
                    state['lane_id'], state['lane_position'], state['speed'],
                    headroom_m_s2=env.drive_limit['headroom_m_s2'],
                    lookahead_s=env.drive_limit['lookahead_s'])['ceiling_m_s2'])
            request = pedal_request(target, state['acceleration'], room)
            chosen[DRIVEN] = np.array([to_action(request), 0 if self.mode == 'drive' else policy_lane], np.float32)
        floored = None
        if not human and self.record['floor_m_s'] is not None:
            floored = floor_request(policy_request, state['speed'], min(self.record['floor_m_s'], state['allowed_speed']))
            if floored > policy_request:
                chosen[DRIVEN] = np.array([to_action(floored), policy_lane], np.float32)
        observation = [round(float(x), 5) for x in self.obs[DRIVEN]]
        nxt, _, _, _, infos = env.step(chosen)
        self.obs = {a: nxt[a] for a in env.agents if a in nxt}
        info = infos[DRIVEN]
        cars = [[vid, st['lane_id'], round(st['lane_position'], 2), round(st['speed'], 3),
                 round(st['acceleration'], 3), round(st['x'], 2), round(st['y'], 2), round(st['angle'], 1)]
                for vid, st in env.states.items()]
        self.record['steps'].append(dict(
            t=round(env.time, 2), source='human' if human else 'policy',
            keys={k: keys[k] for k in ('up', 'down', 'hard', 'analog') if keys and keys.get(k) is not None} if human else None,
            target=target, request=request, policy_request=round(policy_request, 4), policy_lane=policy_lane,
            floor_request=None if floored is None else round(floored, 4),
            requested=round(info['requested_acceleration'], 4), applied=round(info['applied_acceleration'], 4),
            realized=None if info['realized_acceleration'] is None else round(info['realized_acceleration'], 4),
            ceiling=round(info['feasible_acceleration_ceiling'], 4),
            guard_ceiling=None if DRIVEN not in (env.guard_ceiling or {}) else round(env.guard_ceiling[DRIVEN], 4),
            bounds={k: None if b is None else round(max(-99., min(99., b)), 3)
                    for k, b in info['acceleration_bounds'].items()},
            override=bool(info['override']), causes=list(info['override_causes']),
            observation=observation, cars=cars))
        tracker = env.route_trackers.get(DRIVEN if self.scene['role'] == 'ramp' else PARTNER)
        if self.merged_at is None and tracker is not None and tracker.merge_complete_time_s is not None:
            self.merged_at = tracker.merge_complete_time_s
        collided = bool(env.stats.get('collisions', 0))
        if collided:
            self.finish('collision')
        elif DRIVEN not in env.agents:
            self.finish('route end')
        elif self.merged_at is not None and env.time >= self.merged_at + AFTER_MERGE_S:
            self.finish('merged')
        elif env.time - self.record['steps'][0]['t'] >= LIMIT_S:
            self.finish('time limit')
        return self.frame()

    def finish(self, reason):
        """End the scene: the environment's own merge checks, the drive's summary, and the record on disk."""
        env, record = self.env, self.record
        checks = {}
        for car in (DRIVEN, PARTNER):
            tracker = env.merge_trackers.get(car)
            if tracker is not None:
                summary = tracker.summary()
                checks[car] = dict(stable_merge=summary['stable_merge_succeeded'], status=summary['status'],
                                   failure_reasons=summary['failure_reasons'],
                                   window_complete=summary['window_complete'],
                                   quality=json.loads(json.dumps(env.quality_results.get(car), default=str)),
                                   approach_stop_s=float(env.approach_stops.get(car, 0.)))
        record.update(end=reason, collisions=int(env.stats.get('collisions', 0)),
                      teleports=int(env.stats.get('teleports', 0)), environment_checks=checks)
        record['summary'] = summarize(record)
        name = f"{record['drive']:04d}-{record['scene_id']}-{record['mode']}{'' if record['guard'] else '-free'}"
        with gzip.open(self.out / 'drives' / f'{name}.json.gz', 'wt', encoding='utf-8') as handle:
            json.dump(record, handle, separators=(',', ':'))
        line = dict(drive=record['drive'], file=f'drives/{name}.json.gz', scene=record['scene'],
                    scene_id=record['scene_id'], mode=record['mode'], guard=record['guard'],
                    driver=record['driver'], end=reason, summary=record['summary'])
        with (self.out / 'drives.jsonl').open('a', encoding='utf-8') as handle:
            handle.write(json.dumps(line) + '\n')
        self.done = line
        return line

    def frame(self):
        """What the page draws: every car's pose and the driven car's numbers."""
        env = self.env
        cars = [[vid, round(st['x'], 2), round(st['y'], 2), round(st['angle'], 1), round(st['speed'], 2),
                 1 if vid == DRIVEN else 2 if vid in self.AGENTS else 0, round(st['acceleration'], 2)]
                for vid, st in env.states.items()]
        last = self.record['steps'][-1] if self.record['steps'] else None
        state = env.states.get(DRIVEN)
        hud = None
        if state is not None:
            offsets = env.drive_geometry['s_offset']
            hud = dict(speed_m_s=round(state['speed'], 2), limit_m_s=round(min(CAP, state['allowed_speed']), 2),
                       to_merge_m=round(-(offsets.get(state['lane_id'], 0.) + state['lane_position']), 1),
                       source=last['source'] if last else None, request=last['requested'] if last else 0.,
                       applied=last['applied'] if last else 0.,
                       held=bool(last and last['applied'] < last['requested'] - 1e-4),
                       held_by=_binding(last, self.guard) if last and last['applied'] < last['requested'] - 1e-4
                       else None)
        return dict(t=round(env.time, 2), cars=cars, hud=hud, done=self.done)

    def close_scene(self):
        if self.env is not None:
            try:
                self.env.close()
            finally:
                self.env = None
                self.P._W.pop('env', None)

    def close(self):
        self.close_scene()


# what a drive shows -----------------------------------------------------------------------------------------------
def summarize(record):
    """A drive's numbers, from its record alone (no simulator): how the driven car merged, what it cost the cars
    around it, and how much the guard held it. Distances are along the right lane's path, 0 at the merge point."""
    geo, steps = record['geometry'], record['steps']
    offsets, role = geo['s_offset'], record['scene']['role']
    ramp_junction = geo['ramp_junction']
    main_path = {lid for lid in offsets if lid not in (geo['ramp_lane'], ramp_junction)}
    merger = DRIVEN if role == 'ramp' else PARTNER
    track = {}                                     # car -> [(t, lane, s, speed, accel)]
    for step in steps:
        for vid, lane, position, speed, accel, *_ in step['cars']:
            if lane in offsets:
                track.setdefault(vid, []).append((step['t'], lane, offsets[lane] + position, speed, accel))
    mine = track.get(DRIVEN, [])
    out = dict(steps=len(steps), end=record.get('end'), collision=bool(record.get('collisions')),
               human_steps=sum(s['source'] == 'human' for s in steps),
               floor_steps=sum(s.get('floor_request') is not None and s['floor_request'] > s['policy_request']
                               for s in steps),
               first_human_t=next((s['t'] for s in steps if s['source'] == 'human'), None))
    if not mine:
        return out
    t0 = steps[0]['t']
    speeds = [row[3] for row in mine]
    accels = [s['realized'] for s in steps if s['realized'] is not None]
    jerks = [abs(b - a) / STEP_S for a, b in zip(accels, accels[1:])]
    merge_rows = track.get(merger, [])
    # the merging car is "in" once it is past the junction, on the right lane after the merge
    merged = next((row for row in merge_rows if row[2] >= geo['junction_length_m'] and row[1] in main_path), None)
    at_point = next((row for row in merge_rows if row[2] >= 0.), None)
    out.update(merged=merged is not None,
               time_to_merge_point_s=None if at_point is None else round(at_point[0] - t0, 2),
               time_lost_s=None if at_point is None else round(at_point[0] - t0 - LEAD_S, 2),
               lowest_speed_m_s=round(min(speeds), 2),
               lowest_speed_share=round(min(speeds) / record['stream_m_s'], 3),
               stopped_s=round(sum(v < .5 for v in speeds) * STEP_S, 1),
               under_5_m_s_s=round(sum(v < 5. for v in speeds) * STEP_S, 1),
               hard_brake_steps=sum(a <= HARD_BRAKE_M_S2 for a in accels),
               strongest_brake_m_s2=round(min(accels), 2) if accels else None,
               strongest_acceleration_m_s2=round(max(accels), 2) if accels else None,
               peak_jerk_m_s3=round(max(jerks), 2) if jerks else None,
               guard_held_steps=sum(s['applied'] < s['requested'] - 1e-4 for s in steps),
               guard_held_by=_count(_binding(s, record.get('guard', True)) for s in steps
                                    if s['applied'] < s['requested'] - 1e-4),
               guard_would_hold_steps=sum(s['guard_ceiling'] is not None and s['guard_ceiling'] < s['requested'] - 1e-4
                                          for s in steps),
               overrides=sum(s['override'] for s in steps))
    if at_point is not None:
        out['speed_at_merge_point_m_s'] = round(at_point[3], 2)
        out['speed_at_merge_point_share'] = round(at_point[3] / record['stream_m_s'], 3)
    if merged is not None:
        t = merged[0]
        ahead, behind = _neighbours(track, merger, t, main_path | {ramp_junction, geo['ramp_lane']})
        me = merged
        out.update(merge_t=round(t - t0, 2), merge_speed_m_s=round(me[3], 2))
        if ahead is not None:
            gap = ahead[1][2] - LENGTH - me[2]
            out.update(gap_ahead_m=round(gap, 2), gap_ahead_s=round(gap / max(me[3], .1), 2), car_ahead=ahead[0])
        if behind is not None:
            gap = me[2] - LENGTH - behind[1][2]
            out.update(gap_behind_m=round(gap, 2), gap_behind_s=round(gap / max(behind[1][3], .1), 2),
                       car_behind=behind[0])
            # what the merge cost the car behind: its strongest braking from 3 s before to 6 s after
            window = [row[4] for row in track.get(behind[0], []) if t - 3. <= row[0] <= t + 6.]
            out['car_behind_strongest_brake_m_s2'] = round(min(window), 2) if window else None
        stream = {c['vehicle_id']: c['stream'] for c in record['cars'] if 'stream' in c}
        if role == 'ramp':
            # the place taken: 0 = in front of the car that came with or just after the ramp car's nominal arrival;
            # 1 = let that car by; -1 = went a car earlier
            out['place_taken'] = (stream.get(behind[0]) if behind is not None and behind[0] in stream
                                  else (stream[ahead[0]] + 1 if ahead is not None and ahead[0] in stream else None))
        else:
            # role main: whether the ramp car went in ahead of the driven car or behind it
            driven_at = next((row for row in mine if row[0] >= t), None)
            out['ramp_car_went'] = None if driven_at is None else 'ahead' if me[2] > driven_at[2] else 'behind'
        # after the merge: the closest the driven car followed, in seconds, and the least time to collision
        headways, ttcs = [], []
        for row in mine:
            if row[0] < t or row[1] not in main_path:
                continue
            front, _ = _neighbours(track, DRIVEN, row[0], main_path)
            if front is None:
                continue
            gap = front[1][2] - LENGTH - row[2]
            if row[3] > .1:
                headways.append(gap / row[3])
            if row[3] > front[1][3] + .01:
                ttcs.append(gap / (row[3] - front[1][3]))
        out['closest_following_s'] = round(min(headways), 2) if headways else None
        out['least_time_to_collision_s'] = round(min(ttcs), 2) if ttcs else None
    others = [row[4] for vid, rows in track.items() if not vid.startswith('agent_') for row in rows]
    out['other_cars_strongest_brake_m_s2'] = round(min(others), 2) if others else None
    out['other_cars_hard_brake_steps'] = sum(a <= HARD_BRAKE_M_S2 for a in others)
    checks = (record.get('environment_checks') or {}).get(merger) or {}
    out['environment'] = dict(stable_merge=checks.get('stable_merge'), failure_reasons=checks.get('failure_reasons'),
                              quality_merge=(checks.get('quality') or {}).get('qualified'),
                              speed_match_fraction=(checks.get('quality') or {}).get('speed_match_fraction'))
    return out


def _binding(step, guard=True):
    """The bound that held the driven car at a step: the lowest of the bounds in force (with the guard off, the
    following and lane-end bounds are not)."""
    bounds = {k: v for k, v in step['bounds'].items()
              if v is not None and (guard or k not in ('following', 'lane_end'))}
    return min(bounds, key=bounds.get) if bounds else 'unknown'


def _neighbours(track, car, t, lanes):
    """((id, row) ahead, (id, row) behind) of `car` at time `t` among cars on `lanes`, by distance along the path."""
    mine = next((row for row in track.get(car, ()) if abs(row[0] - t) < 1e-6), None)
    if mine is None:
        return None, None
    ahead = behind = None
    for vid, rows in track.items():
        if vid == car:
            continue
        row = next((r for r in rows if abs(r[0] - t) < 1e-6), None)
        if row is None or row[1] not in lanes:
            continue
        if row[2] > mine[2] and (ahead is None or row[2] < ahead[1][2]):
            ahead = (vid, row)
        if row[2] <= mine[2] and (behind is None or row[2] > behind[1][2]):
            behind = (vid, row)
    return ahead, behind


def _count(values):
    out = {}
    for value in values:
        out[value] = out.get(value, 0) + 1
    return out


def read(path):
    """A drive's record from its file."""
    with gzip.open(path, 'rt', encoding='utf-8') as handle:
        return json.load(handle)

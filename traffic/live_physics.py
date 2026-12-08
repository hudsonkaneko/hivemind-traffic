"""Physics for the live loop's cars of ours: each one a PhysX car in Isaac Sim, its SUMO copy a shadow.

The live scene (traffic/live_loop.LiveLoop, and traffic/la_live.LaPolicyLoop on the LA model's Adams corridor) is a
kinematic SUMO run: the driver rule:hivemind-v05 decides for each car of ours every 0.1 s and SUMO moves it. Here the
first `physics` cars of ours (agent_0 ... agent_{physics-1}) are physics instead, with the pattern of
environments/highway_flow_rl_v14_physical_env.py (the one-car physics env), for many cars:

1. the environment turns the driver's action into a filtered acceleration and a lane decision exactly as before;
2. those commands go to the physics side (scripts/live_physics_server.py, under Isaac Sim's python), never to SUMO:
   the wrapped TraCI connection intercepts setAcceleration and changeLane for physics cars;
3. the server advances every physics car 0.1 s (12 PhysX ticks at 120 Hz) along a reference path built from the SUMO
   lanes (traffic/physical_drive.py) and returns each car's measured front-bumper pose and speed;
4. each car's SUMO copy (its shadow) is placed exactly there (setSpeed + moveToXY, keepRoute 3) before SUMO steps, so
   SUMO's own cars, and the driver's next decision, react to where the physics car actually is.

The live loop takes a car of ours off at the corridor's end and puts it back at the start. The physics car is then
parked (taken out of the scene on the server) and, once SUMO has placed the car again and handed it back to the
policy, spawned at its shadow's pose: a reset, the only time a physics car's pose is written.

Two rules from the main session's branch (2026-11-17-policy-candidate), not yet on this branch, are applied here and
should be dropped when this branch takes them from there: controller 'c3' (defined in the server) and
ego_occupancy='body' (PhysicalEgoLaneGraph below, a copy of the candidate's).

What is physics and what is not: the physics cars' motion is PhysX's. Every other car (SUMO's own, and cars of ours
beyond `physics`) is SUMO's, a kinematic simulation. The SUMO shadow of a physics car is SUMO's copy at the physics
pose, used for the driver's observations and SUMO's reactions, not a second simulation of it.
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

from environments.highway_environment_v05 import ContinuousMotionLaneGraph
from environments.highway_flow_rl_v14_physical_env import (DT, SHADOW_KEEP_ROUTE, SHADOW_MATCH_THRESHOLD_M,
                                                           HighwayFlowRLV14PhysicalEnv, _ShadowConnection)
from traffic import physics_link
from traffic.live_loop import LiveLoop, LiveLoopEnv
from traffic.physical_drive import reference_path

ROOT = Path(__file__).resolve().parents[1]
SERVER = 'scripts/live_physics_server.py'
# the server's --bias-start for the next FleetDriver: 'zero' (the server's default) or 'carry' (scripts/live_physics_smoke.py
# --bias-start sets it)
BIAS_START = 'zero'
ODOMETER_CLAMP_M = .05     # largest SUMO odometer drop of a physics car held (LivePhysicsEnv._advance)
STALL_SPEED_M_S = .5
STALL_CLEAR_M = 25.
SHADOW_TOLERANCE_M = 1e-3


def road_folder(road):
    """The rounded road copy's folder for road 'smooth' or a directory; None for the model as built."""
    if road in (None, 'model'):
        return None
    from traffic import smooth_road
    folder = smooth_road.SMOOTH_DIR if road == 'smooth' else Path(road)
    return folder if folder.is_absolute() else ROOT / folder


def road_files(road, network, manifest):
    """(road model, surface manifest) for the physics server. road None or 'model': the LA model as built
    (physics_link.ROAD_MODEL) and the corridor's own manifest. road 'smooth' or a directory: the model with the
    corridors' slope breaks rounded (scripts/build_la_smooth_road.py; default highway_usd/la_10_110_smooth), whose
    lane graph the physics Surface and grade feed-forward then read. SUMO is unchanged either way: the corridor
    network and the environment's own grade-aware drive limit keep the original lane graph."""
    if road in (None, 'model'):
        return ROOT / physics_link.ROAD_MODEL, Path(manifest)
    from traffic import smooth_road
    folder = road_folder(road)
    model = folder / smooth_road.SMOOTH_MODEL.name
    smooth_manifest = folder / 'corridors' / Path(network).parent.name / 'corridor-manifest.json'
    for path in (model, smooth_manifest):
        if not path.is_file():
            raise FileNotFoundError(f'{path} is missing: run scripts/build_la_smooth_road.py (Isaac Sim python)')
    return model, smooth_manifest


class PhysicalEgoLaneGraph(ContinuousMotionLaneGraph):
    """ego_occupancy='body', copied from environments/highway_flow_rl_v14_physical_env.py on branch
    2026-11-17-policy-candidate (physics plan v01, decisions P-5 and P-6): a physics car outside a lane change
    occupies the next lane only when its body crosses the lane line; every other car keeps v05's rule."""

    def __init__(self, network, through_lanes, *, physical, maneuvering):
        super().__init__(network, through_lanes)
        self.physical, self.maneuvering = frozenset(physical), maneuvering

    def occupied_lanes(self, state):
        if state.get('id') in self.physical and not self.maneuvering(state['id']):
            offset = abs(float(state.get('lateral_position', 0.)))
            if offset + float(state.get('width', 1.8)) / 2. <= float(state.get('lane_width', 3.2)) / 2.:
                return [state['lane_id']]
        return super().occupied_lanes(state)


# ---------------------------------------------------------------------------------------------------------------
class FleetDriver(physics_link.RemoteDriver):
    """The physics side, for many cars: spawns and removes are sent with the next advance (one round trip per 0.1 s).

    Started on the first reset (Isaac Sim takes a minute or two); shared across scene restarts (a reset parks every
    car on the server)."""

    def __init__(self, output, *, network, manifest, slots, controller='c3', startup_timeout_s=900., road=None):
        self.output = Path(output)
        package = physics_link.canonical_checkout() / physics_link.VEHICLE_PACKAGE
        road_model, manifest = road_files(road, network, manifest)
        command = ['cmd', '/c', physics_link.ISAAC_PYTHON, str(ROOT / SERVER), '--output', str(self.output / 'isaac'),
                   '--vehicle-package', str(package), '--road-model', str(road_model),
                   '--surface-manifest', str(manifest), '--network', str(network), '--slots', str(int(slots)),
                   '--controller', controller, '--bias-start', BIAS_START]
        super().__init__(command, log_path=self.output / 'isaac-server.log', startup_timeout_s=startup_timeout_s,
                         cwd=ROOT)
        self.slots = int(slots)
        self.pending_spawns, self.pending_removes = {}, []
        self.telemetry, self.timing, self.still = {}, None, None
        self.still_request, self.still_background = None, ()

    def reset(self, lanes):
        if self.process is None:
            self.start()
        else:
            self._request(dict(kind='reset'))
        self.cars.clear()
        self.pending_spawns.clear()
        self.pending_removes.clear()

    def spawn(self, agent, pose):
        if agent in self.cars:
            raise ValueError(f'{agent} is already a physics car')
        if len(self.cars) >= self.slots:
            raise ValueError('Every physics slot is in use')
        self.pending_spawns[agent] = dict(pose)
        self.cars.add(agent)

    def remove(self, agent):
        if agent in self.cars:
            self.cars.discard(agent)
            if self.pending_spawns.pop(agent, None) is None:
                self.pending_removes.append(agent)

    def request_still(self, still, background=()):
        """A rendered still from the physics server at the start of the next advance: dict(name, agent[, behind,
        height, ahead, side]) or dict(name, eye, target)."""
        self.still_request, self.still_background = dict(still), list(background)

    def advance(self, commands, dt, time=None, background=()):
        message = dict(kind='advance', commands=commands, dt=dt, time=time, spawns=self.pending_spawns,
                       removes=self.pending_removes)
        if self.still_request is not None:
            message.update(still=self.still_request, background=self.still_background)
        reply = self._request(message)
        self.pending_spawns, self.pending_removes = {}, []
        self.still_request, self.still_background = None, ()
        self.telemetry, self.timing, self.still = reply.get('telemetry', {}), reply.get('timing'), reply.get('still')
        return reply['poses']

    def describe(self):
        return dict(kind='isaac_physx_fleet', slots=self.slots, server=self.server_info, server_log=str(self.log_path))


class IdealFleet:
    """Stand-in for FleetDriver in code checks (no Isaac Sim, not physics): each car executes its command exactly
    (environments/highway_flow_rl_v14_physical_env.IdealDriver), with the FleetDriver's interface and telemetry."""

    def __init__(self, slots):
        from environments.highway_flow_rl_v14_physical_env import IdealDriver
        self.ideal, self.slots = IdealDriver(), int(slots)
        self.ideal.reset(None)
        self.cars, self.pending_spawns, self.pending_removes = set(), {}, []
        self.telemetry, self.timing, self.still, self.server_info = {}, None, None, None

    def reset(self, lanes):
        self.ideal.reset(lanes)
        self.cars.clear()
        self.pending_spawns, self.pending_removes = {}, []

    def spawn(self, agent, pose):
        if agent in self.cars or len(self.cars) >= self.slots:
            raise ValueError(f'Cannot spawn {agent}')
        self.cars.add(agent)
        self.pending_spawns[agent] = dict(pose)

    def remove(self, agent):
        if agent in self.cars:
            self.cars.discard(agent)
            if self.pending_spawns.pop(agent, None) is None:
                self.pending_removes.append(agent)

    def active(self):
        return sorted(self.cars)

    def request_still(self, still, background=()):
        pass

    def advance(self, commands, dt, time=None, background=()):
        for agent in self.pending_removes:
            self.ideal.remove(agent)
        for agent, pose in self.pending_spawns.items():
            self.ideal.spawn(agent, pose)
        self.pending_spawns, self.pending_removes = {}, []
        t0 = __import__('time').perf_counter()
        before = {a: self.ideal.cars[a]['speed'] for a in commands}
        poses = self.ideal.advance(commands, dt, time=time)
        self.telemetry = {a: dict(slot=0, commanded_acceleration=commands[a]['acceleration'],
                                  measured_acceleration=(p['speed'] - before[a]) / dt, speed=p['speed'],
                                  saturated_ticks=0, hold_ticks=0, lateral_error_m=0., max_abs_lateral_error_m=0.,
                                  on_ground=[True] * 4, jounce=[0.] * 4, pitch_rad=0., roll_rad=0., vertical_speed=0.,
                                  chassis=[p['x'], p['y'], 0.], quat_wxyz=[1., 0., 0., 0.], ground=[])
                          for a, p in poses.items()}
        self.timing = dict(time=time, cars=len(commands), wall_s=__import__('time').perf_counter() - t0,
                           physics_step_s=0., control_s=0.)
        return poses

    def describe(self):
        return dict(kind='ideal fleet (code check; exact commands, not physics)', slots=self.slots)

    def close(self):
        return None


# ---------------------------------------------------------------------------------------------------------------
class LivePhysicsEnv(HighwayFlowRLV14PhysicalEnv, LiveLoopEnv):
    """LiveLoopEnv whose first `physics_count` cars of ours are driven by PhysX through `driver` (a FleetDriver)."""

    put_back_wait = False         # put-backs as before December 8, 2026: the wait for room is not run in physics

    def __init__(self, *args, driver, physics_count, ego_occupancy='body', **kwargs):
        agents = tuple(f'agent_{i}' for i in range(int(physics_count)))
        super().__init__(*args, driver=driver, physical_agents=agents, **kwargs)
        self.ego_occupancy = ego_occupancy
        if ego_occupancy == 'body':
            self.graph = PhysicalEgoLaneGraph(self.network, self.graph.through_lanes, physical=self.physical_agents,
                                              maneuvering=lambda agent: agent in self.maneuvers)
        elif ego_occupancy != 'measured':
            raise ValueError("ego_occupancy: 'body' or 'measured'")

    def reset(self, seed=None, options=None):
        self.physical_released = False
        self.physical_commands, self.physical_maneuvers = {}, {}
        self.physical_lateral_speed, self.physical_lateral_previous = {}, {}
        self.physical_placed, self.physical_log = {}, []
        self.shadow_errors, self.last_infos, self.shadow_holds = [], {}, []
        self.physical_odometer, self.odometer_clamps = {}, []
        self.physics_log = []
        result = LiveLoopEnv.reset(self, seed=seed, options=options)
        self.driver.reset(self.lanes)
        for agent in sorted(self.physical_agents):
            if agent in self.states:          # a car SUMO has not placed yet is spawned when it is handed back
                self.driver.spawn(agent, self._shadow_pose(agent))
        self.conn = _ShadowConnection(self, self.conn)
        return result

    def step(self, actions):
        result = super().step(actions)
        self.last_infos = result[4]
        return result

    def _advance(self):
        # A physics car's SUMO odometer (vehicle.getDistance) can step back by millimetres when moveToXY maps a
        # tiny forward move on a junction's internal lane to a slightly earlier route position (goal-ramp-11,
        # 115.3 s, on the ~6% upgrade at the Adams merge, after every true roll-back had been held). The merge
        # tracker (traffic/highway_v05_metrics.py) requires monotonic odometry, so for physics cars only a drop of
        # at most ODOMETER_CLAMP_M is held at the last value and counted; a larger drop (a rejoined car) passes.
        super()._advance()
        odometer = self.__dict__.setdefault('physical_odometer', {})
        for agent in list(odometer):
            if agent not in self.states:
                odometer.pop(agent)
        for agent in self.physical_agents:
            state = self.states.get(agent)
            if state is None:
                continue
            last = odometer.get(agent)
            if last is not None and last - ODOMETER_CLAMP_M <= state['distance'] < last:
                self.__dict__.setdefault('odometer_clamps', []).append((self.time, agent, last - state['distance']))
                state['distance'] = last
            odometer[agent] = state['distance']

    def loop_tick(self):
        rejoined = super().loop_tick()
        # Workaround for traffic/live_loop.py: a rejoined car gets a fresh PostMergeTracker there, but the v10 env's
        # per-car count of post-merge interventions is kept, so the next difference is negative and v10 raises
        # ("Post-merge intervention count must be a non-negative integer"). Reset with the tracker.
        for agent in rejoined:
            getattr(self, '_window_interventions', {}).pop(agent, None)
        present = set(self.conn.vehicle.getIDList())
        for agent in sorted(self.physical_agents & set(self.driver.active())):
            if agent not in present:                       # taken off at the corridor's end
                self.driver.remove(agent)
                self.physical_placed.pop(agent, None)
                self.physical_maneuvers.pop(agent, None)
        for agent in sorted(self.physical_agents):
            if agent in rejoined and agent in self.states and agent not in self.driver.active():
                self.driver.spawn(agent, self._shadow_pose(agent))
        return rejoined

    def _shadow_pose(self, agent):
        pose = super()._shadow_pose(agent)
        pose['angle'] = float(self.conn.vehicle.getAngle(agent))
        return pose

    def _advance_physical(self):
        if self.physical_released:
            return
        commands = {}
        driven = set(self.driver.active())
        for agent in sorted(self.physical_agents & driven):
            state = self.states.get(agent)
            if state is None:
                continue
            maneuver = self.physical_maneuvers.get(agent)
            if maneuver and agent not in self.maneuvers:
                self.physical_maneuvers.pop(agent)
                maneuver = None
            acceleration = self.physical_commands.get(agent, {}).get('acceleration', 0.)
            path = reference_path(self.lanes, list(state['route']), state['lane_id'], state['x'], state['y'],
                                  state['speed'], maneuver=maneuver, now=self.time)
            commands[agent] = dict(acceleration=acceleration, path=path, lane_id=state['lane_id'],
                                   maneuver=None if maneuver is None else dict(maneuver))
        if not commands and not self.driver.pending_removes:
            return
        poses = self.driver.advance(commands, DT, time=self.time)
        for agent, pose in poses.items():
            speed = max(0., float(pose['speed']))
            self.conn.vehicle.setSpeed(agent, speed)
            remaining = self._route_remaining(agent)
            arriving = remaining is not None and remaining <= speed * DT + .1
            previous = self.physical_placed.get(agent)
            heading = math.radians(90. - float(pose['angle']))
            back = None if previous is None else ((float(pose['x']) - previous[0]) * math.cos(heading)
                                                  + (float(pose['y']) - previous[1]) * math.sin(heading))
            if arriving:
                self.physical_placed.pop(agent, None)
            elif back is not None and back < 0.:
                # The physics car rolled back (stopped on an upgrade before the hold brake took). SUMO's route
                # odometry must not decrease (traffic/highway_v05_metrics raises), so the shadow stays where it was.
                self.conn.vehicle.setSpeed(agent, 0.)
                self.shadow_holds.append((self.time, agent, -back))
            else:
                self.conn.vehicle.moveToXY(agent, '', -1, float(pose['x']), float(pose['y']),
                                           angle=float(pose['angle']), keepRoute=SHADOW_KEEP_ROUTE,
                                           matchThreshold=SHADOW_MATCH_THRESHOLD_M)
                self.physical_placed[agent] = (float(pose['x']), float(pose['y']))
        for agent in set(commands) - set(poses):
            raise RuntimeError(f'Driver returned no pose for {agent}')

    def _check_shadows(self):
        """Records each shadow's distance from its physics pose after SUMO's step (the one-car env raises above
        1 mm; the live scene keeps going and counts)."""
        if self.physical_released:
            return
        present = set(self.conn.vehicle.getIDList())
        for agent, (x, y) in list(self.physical_placed.items()):
            if agent not in present:
                self.physical_placed.pop(agent, None)
                continue
            sx, sy = self.conn.vehicle.getPosition(agent)
            self.shadow_errors.append((self.time, agent, math.hypot(sx - x, sy - y)))


# ---------------------------------------------------------------------------------------------------------------
class LivePhysicsLoop(LiveLoop):
    """traffic.live_loop.LiveLoop with the first `physics` cars of ours physics cars (see the module text).

    `fleet`: a FleetDriver to share across restarts (LaPhysicsPolicyLoop passes one); without it one is made and
    owned here. `log`: write one row per physics car per decision to <out>/physics-cars.jsonl."""

    # the physics scene keeps the benchmark's SUMO drivers and (LaPhysicsPolicyLoop) the yield merge it was checked
    # with; the SUMO scene's closer-following drivers and zipper merge (December 6, 2026) have not been driven in physics
    human_profiles = None

    def __init__(self, out, total=60, ours=8, seed=1, backend='libsumo', row=None, *, physics=1, fleet=None,
                 controller='c3', log=True, road=None, network=None):
        from traffic.live_loop import ROW
        self.physics_count, self.controller, self.road = int(physics), controller, road
        if not 0 < self.physics_count <= int(ours):
            raise ValueError('physics: 1 to the number of cars of ours')
        self.fleet, self.own_fleet = fleet, fleet is None
        self.out_path = Path(out)
        self.log_file = None
        self.log_enabled = log
        self.previous_accel = {}
        self.counts = dict(decisions=0, flags=0, overrides=0, stalls=0, shadow_over_tolerance=0)
        super().__init__(out, total=total, ours=ours, seed=seed, backend=backend, row=ROW if row is None else row,
                         network=network)

    def _make_fleet(self, env):
        if self.controller == 'ideal':
            return IdealFleet(self.physics_count)
        network = Path(env.network)
        return FleetDriver(self.out_path / 'physics', network=network, manifest=network.parent / 'corridor-manifest.json',
                           slots=self.physics_count, controller=self.controller, road=self.road)

    def restart(self, total, ours, seed=None):
        base = self.base
        original = base.env_for
        loop = self

        def env_for(cfg, row, directory, env_class=None, **extra):
            env = original(cfg, row, directory, env_class=_LazyFleetEnv, physics_count=loop.physics_count,
                           driver=_FleetHandle(loop), **extra)
            return env
        base.env_for = env_for
        try:
            return super().restart(total, ours, seed)
        finally:
            base.env_for = original

    def step(self):
        env = self.env
        t0 = time.perf_counter()
        states = super().step()
        wall = time.perf_counter() - t0
        self._measure(env, wall)
        return states

    def _measure(self, env, wall):
        fleet = self.fleet
        if fleet is None:
            return
        infos = getattr(env, 'last_infos', {}) or {}
        telemetry = fleet.telemetry or {}
        fleet.telemetry = {}
        errors = {agent: d for _, agent, d in getattr(env, 'shadow_errors', [])}
        env.shadow_errors = []
        for _, agent, back in getattr(env, 'shadow_holds', []):
            self.counts['shadow_holds'] = self.counts.get('shadow_holds', 0) + 1
            self.counts['shadow_hold_max_m'] = max(self.counts.get('shadow_hold_max_m', 0.), round(back, 4))
        env.shadow_holds = []
        for _, agent, drop in getattr(env, 'odometer_clamps', []):
            self.counts['odometer_clamps'] = self.counts.get('odometer_clamps', 0) + 1
            self.counts['odometer_clamp_max_m'] = max(self.counts.get('odometer_clamp_max_m', 0.), round(drop, 4))
        env.odometer_clamps = []
        if self.log_enabled and self.log_file is None:
            self.log_file = open(self.out_path / 'physics-cars.jsonl', 'a', encoding='utf-8')
        for agent, tel in sorted(telemetry.items()):
            info = infos.get(agent) or {}
            accel = tel['measured_acceleration']
            previous = self.previous_accel.get(agent)
            jerk = None if previous is None or abs(env.time - DT - previous[0]) > 1e-6 else (accel - previous[1]) / DT
            self.previous_accel[agent] = (env.time, accel)
            leader = None
            stalled = False
            if tel['speed'] < STALL_SPEED_M_S:
                try:
                    leader = env.conn.vehicle.getLeader(agent, STALL_CLEAR_M)
                except Exception:
                    leader = None
                stalled = not leader
            row = dict(t=round(env.time, 2), agent=agent, slot=tel['slot'], speed=round(tel['speed'], 4),
                       accel_cmd=round(tel['commanded_acceleration'], 4), accel=round(accel, 4),
                       jerk=None if jerk is None else round(jerk, 3),
                       lateral_error_m=round(tel['lateral_error_m'], 4),
                       max_abs_lateral_error_m=round(tel['max_abs_lateral_error_m'], 4),
                       shadow_error_m=None if agent not in errors else round(errors[agent], 6),
                       flag=bool(info.get('native_realization_changed')), override=bool(info.get('override')),
                       causes=info.get('override_causes') or [], stalled=stalled,
                       leader=None if not leader else [leader[0], round(leader[1], 2)],
                       saturated_ticks=tel['saturated_ticks'], hold_ticks=tel['hold_ticks'],
                       on_ground=tel['on_ground'], jounce=tel['jounce'], pitch=round(tel['pitch_rad'], 5),
                       roll=round(tel['roll_rad'], 5), vz=round(tel['vertical_speed'], 4),
                       chassis=[round(c, 3) for c in tel['chassis']], quat_wxyz=[round(c, 6) for c in tel['quat_wxyz']],
                       ground=tel['ground'], bias_n=None if tel.get('bias_n') is None else round(tel['bias_n'], 1),
                       wheel_rad_s=tel.get('wheel_rad_s'), longitudinal_slip=tel.get('longitudinal_slip'))
            self.counts['decisions'] += 1
            self.counts['flags'] += row['flag']
            self.counts['overrides'] += row['override']
            self.counts['stalls'] += stalled
            self.counts['shadow_over_tolerance'] += bool(row['shadow_error_m'] and row['shadow_error_m'] > SHADOW_TOLERANCE_M)
            if self.log_file is not None:
                self.log_file.write(json.dumps(row) + '\n')
        if self.log_file is not None:
            self.log_file.write(json.dumps(dict(t=round(env.time, 2), step=dict(
                wall_s=round(wall, 4), physics=fleet.timing, cars=len(telemetry)))) + '\n')

    def frame(self):
        """LiveLoop.frame plus, for each physics car, the PhysX chassis pose of the last decision:
        physics = {agent: dict(chassis=[x, y, z], quat_wxyz=[w, x, y, z], speed)} (the chassis prim origin, not
        the front bumper). The cars list still carries SUMO's shadow pose for every car."""
        out = super().frame()
        fleet = self.fleet
        out['physics'] = {} if fleet is None else dict(getattr(self, '_last_physics', {}))
        out['physics_cars'] = sorted(fleet.active()) if fleet is not None else []
        return out

    def close(self):
        if self.log_file is not None:
            self.log_file.close()
            self.log_file = None
        super().close()
        if self.own_fleet and self.fleet is not None:
            self.fleet.close()
            self.fleet = None


class _FleetHandle:
    """Hands the env the loop's FleetDriver, made on first use (it needs the env's network)."""

    def __init__(self, loop):
        self.loop = loop

    def get(self, env):
        if self.loop.fleet is None:
            self.loop.fleet = self.loop._make_fleet(env)
        return self.loop.fleet


class _LazyFleetEnv(LivePhysicsEnv):
    """LivePhysicsEnv whose FleetDriver is resolved from the loop once the env (and its network) exists."""

    def __init__(self, *args, driver, **kwargs):
        super().__init__(*args, driver=None, **kwargs)
        self.driver = driver.get(self)
        self._loop_ref = driver.loop

    def _advance_physical(self):
        super()._advance_physical()
        tel = self.driver.telemetry or {}
        self._loop_ref._last_physics = {a: dict(chassis=t['chassis'], quat_wxyz=t['quat_wxyz'], speed=t['speed'])
                                        for a, t in tel.items()}


# ---------------------------------------------------------------------------------------------------------------
def la_physics_loop_class():
    """traffic.la_live.LaPolicyLoop with the corridor's LiveLoop replaced by LivePhysicsLoop (one FleetDriver for the
    whole run, kept across restarts). Built on call so importing this module does not import la_live's SUMO pieces."""
    from functools import partial
    from traffic.la_live import LaPolicyLoop

    class LaPhysicsPolicyLoop(LaPolicyLoop):
        merge_node = 'priority'      # see LivePhysicsLoop.human_profiles

        def __init__(self, out, total=1500, ours=12, seed=1, *, physics=1, controller='c3', road=None,
                     corridor='adams'):
            self.physics_count, self.physics_controller, self.physics_road = int(physics), controller, road
            self.shared_fleet = None
            # SUMO's cars are drawn on the road the physics server loads: on the rounded copy, its lane graph (the
            # other corridors' decks moved too, by up to 3.6 m)
            from traffic import la_live
            folder = road_folder(road)
            la_live.use_road_surface(None if folder is None else folder / 'lanegraph.json')
            super().__init__(out, total=total, ours=ours, seed=seed, corridor=corridor)

        def restart(self, total, ours, seed=None):
            # LaPolicyLoop.__init__ sets _LiveLoop to LiveLoop just before its first restart; replaced here each time
            self._LiveLoop = partial(_SharedFleetLoop, owner=self)
            result = super().restart(total, ours, seed)
            self.shared_fleet = self.policy.fleet
            return result

        def frame(self):
            out = super().frame()
            policy = self.policy
            out['physics'] = dict(getattr(policy, '_last_physics', {}))
            out['physics_cars'] = sorted(policy.fleet.active()) if policy.fleet is not None else []
            return out

        def close(self):
            super().close()
            if self.shared_fleet is not None:
                self.shared_fleet.close()
                self.shared_fleet = None

    class _SharedFleetLoop(LivePhysicsLoop):
        def __init__(self, out, *, owner, **kwargs):
            super().__init__(out, physics=min(owner.physics_count, int(kwargs.get('ours', 1))),
                             fleet=owner.shared_fleet, controller=owner.physics_controller, road=owner.physics_road,
                             **kwargs)
            self.own_fleet = False

    return LaPhysicsPolicyLoop

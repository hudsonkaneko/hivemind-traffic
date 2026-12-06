"""Isaac Sim fleet physics server for the live loop: up to N PhysX Americanos, one per car of ours, on the LA road.

Run only by traffic/live_physics.FleetDriver (under Isaac Sim's python); it connects back to the SUMO/policy process
with the same token handshake and length-prefixed JSON as traffic/physics_link.py.

What moves what (the same contract as scripts/physics_drive_server.py, for many cars):
- each physics car is the Americano v14 SimReady package (provisional physics), moved only by PhysX: every physics
  tick (120 Hz, 12 ticks per 0.1 s decision) its own traffic/physical_controller.LowLevelController turns the driver's
  command (acceleration, reference path) into drive torque, brake torque and steering on its wheels;
- a car's pose and velocity are written only when it is (re)spawned at its SUMO shadow's pose (a reset, as ADR 001
  allows) and when it is parked (taken out of the scene): the live loop recycles cars of ours from the corridor's end
  back to its start, so each physics slot is a reusable car. A parked car rests, braked, on a private static lot far
  below the road model (nothing else is there), so it never takes part in the scene;
- the road is la_10_110_flat.usdc, referenced unchanged, set up as the one-car server does (its own physics scene off,
  the freeway decks in the package's ground-surface collision group, PhysAsphalt in the tire friction table at 0.75,
  the package ground plane off);
- the fleet is the package's vehicle_ego plus N - 1 copies authored by usd/physical_fleet_scene.author_extra_vehicle
  before physics starts (each copy references the same immutable assets/vehicle.usda; collision memberships remapped);
- other cars are SUMO's and are not simulated here. For a requested still they are drawn as the one-car server's box
  cars at their SUMO poses (visual only, no colliders).

The controller version is --controller; 'c3' (speed gain 20, the main session's default since physics plan v01
decision P-4) is defined here when traffic/physical_controller.py on this branch does not have it yet.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import traceback
from dataclasses import asdict, replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from traffic import physics_link  # noqa: E402
from traffic.physical_controller import CONTROLLERS, LowLevelController, VehicleSpec, cornering_terms  # noqa: E402
from scripts.physics_drive_server import (ASPHALT_FRICTION, CAMERA, ROAD, TRAFFIC, Surface,  # noqa: E402
                                          author_background_asset, quaternion, rotate, spawn_velocity)

LIVE_CONTROLLERS = dict(CONTROLLERS)
if 'c3' not in LIVE_CONTROLLERS:      # physics plan v01 decision P-3/P-4 (main session): C2 with speed gain 20
    LIVE_CONTROLLERS['c3'] = replace(CONTROLLERS['c2'], speed_kp=20.)
DEFAULT_CONTROLLER = 'c3'
HOLD_COMMAND_M_S2 = 1e-3       # a command this close to 0 is 0 (the hold brake needs a command of 0 or less)
# A placed car's wheels spin at the tire slip they hold under its first command, slip = SPAWN_SLIP_PER_M_S2 x F +
# SPAWN_SLIP_OFFSET with F = command + g sin(pitch) + controller bias / mass (the force asked of the tires, per kg).
# Fit on 21,510 decisions of run spin-diag-01 (Pasadena, December 6; residual 0.004): this SUV's tires hold about 10%
# slip at 1 m/s^2. Placed at zero slip, each wheel gave up that spin into the car in the first decision, which then
# braked less than asked by up to 0.14 m/s^2 at 25 m/s: 68-88% of first decisions after a placement were flagged
# (500 of the four corridors' 1,905 flags, runs fin-*-01).
SPAWN_SLIP_PER_M_S2, SPAWN_SLIP_OFFSET = .0977, -.0042
BACKGROUND_LEVEL_M = 1.       # a background box more than this off the corridor deck under it is on another level

PHYSICS_HZ = 120
DECISION_S = .1
STEPS_PER_DECISION = 12
POOL = 160
LOT = '/World/Environment/ParkingLot'
LOT_DEPTH_M = 400.          # the lot's top is this far below the lowest road point
LOT_PITCH = (12., 7.)       # metres between parked cars (along x, along y)
FLEET_ROOT = '/World/Vehicles/vehicle_'


class BatchSurface(Surface):
    """Surface.height for many points at once (same answers): one numpy pass per lane for all points."""

    def heights(self, xs, ys, limit=4.):
        np = self.np
        x, y = np.asarray(xs, float)[:, None], np.asarray(ys, float)[:, None]
        dists, zs = [], []
        for a, d in self.lanes:
            n = np.maximum(d[:, 0] ** 2 + d[:, 1] ** 2, 1e-12)
            u = np.clip(((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) / n, 0., 1.)
            dist2 = (x - a[:, 0] - u * d[:, 0]) ** 2 + (y - a[:, 1] - u * d[:, 1]) ** 2
            i = np.argmin(dist2, axis=1)
            rows = np.arange(len(i))
            dists.append(np.sqrt(dist2[rows, i]))
            zs.append(a[i, 2] + u[rows, i] * d[i, 2])
        dists, zs = np.stack(dists, axis=1), np.stack(zs, axis=1)
        order = np.argsort(dists, axis=1, kind='stable')[:, :2]
        rows = np.arange(len(order))[:, None]
        d2, z2 = dists[rows, order], zs[rows, order]
        if limit is not None and (d2[:, 0] > limit).any():
            k = int(np.argmax(d2[:, 0] > limit))
            raise ValueError(f'({float(x[k, 0]):.1f}, {float(y[k, 0]):.1f}) is {float(d2[k, 0]):.2f} m from the model road')
        w = 1. / np.maximum(d2, .01) ** 2
        return (w * z2).sum(axis=1) / w.sum(axis=1)


class FleetVehicle:
    """Wheel actuators of one composed copy of the package (the PhysxVehicle.apply contract, explicit paths)."""

    def __init__(self, stage, vehicle_root, metadata):
        import omni.physx
        from pxr import PhysxSchema
        from traffic.physx_vehicle import PhysxVehicle
        self.path = vehicle_root + '/Chassis'
        self.wheel_paths = [self.path + '/' + n for n in ('FrontLeftWheel', 'FrontRightWheel', 'RearLeftWheel',
                                                           'RearRightWheel')]
        self.controllers = []
        for p in self.wheel_paths:
            prim = stage.GetPrimAtPath(p)
            if not prim or not prim.HasAPI(PhysxSchema.PhysxVehicleWheelControllerAPI):
                raise RuntimeError(f'Missing wheel controller {p}')
            self.controllers.append(PhysxSchema.PhysxVehicleWheelControllerAPI(prim))
        self.physx = omni.physx.get_physx_interface()
        self.wheelbase_m, self.track_m = float(metadata['wheelbase_m']), float(metadata['track_m'])
        self._apply = PhysxVehicle.apply
        self.view = None

    def apply(self, control, drive_nm, brake_nm):
        return self._apply(self, control, drive_nm, brake_nm)


def _tensor(sample, values, dtype='float'):
    """The tensor API's own array type for `values` (warp, torch or numpy), as run_highway_circles.reset_fleet."""
    if hasattr(sample, 'ptr') and hasattr(sample, 'device'):
        import warp as wp
        return wp.array(values, dtype=wp.float32 if dtype == 'float' else wp.uint32, device=sample.device)
    if hasattr(sample, 'detach'):
        import torch
        return torch.tensor(values, dtype=torch.float32 if dtype == 'float' else torch.int32, device=sample.device)
    import numpy as np
    return np.asarray(values, dtype=np.float32 if dtype == 'float' else np.uint32)


def _numpy(value):
    import numpy as np
    if hasattr(value, 'detach'):
        value = value.detach().cpu()
    return np.asarray(value.numpy() if hasattr(value, 'numpy') else value)


class Server:
    def __init__(self, args):
        self.args = args
        self.output = args.output
        self.frames_dir = self.output / 'stills'
        self.slots = []                 # FleetVehicle per slot
        self.agent_slot, self.free = {}, []
        self.controllers = {}
        self.saved_bias = {}          # --bias-start carry: each car's learned force bias when it was last parked
        self.decisions = 0
        self.timing = []
        self.events = []
        self.bg_slots, self.bg_free = {}, list(range(POOL))
        self.stills = []
        self.spawns = 0
        self.parks = 0

    # --- scene -------------------------------------------------------------------------------------------------
    def build(self):
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
        from traffic.rendered_physics_session import RenderedPhysicsSession
        from usd.physical_scene import PATHS
        from usd.showcase_vehicle import compose_prepared_vehicle
        from usd.physical_fleet_scene import author_extra_vehicle
        from scripts.render_i110_merge_replay import read_model_surface, surface_elevation
        import numpy as np

        args, timings = self.args, {}
        t0 = time.perf_counter()
        surface, self.surface_info = read_model_surface(args.surface_manifest, args.network)
        self.surface = BatchSurface(surface)
        rng = np.random.default_rng(1)
        pts = np.asarray([p for lane in surface.values() for p in lane['points']], float)
        probe_x = rng.uniform(pts[:, 0].min(), pts[:, 0].max(), 40)
        probe_y = rng.uniform(pts[:, 1].min(), pts[:, 1].max(), 40)
        lanes = list(surface.values())
        for k in range(6):                         # the batched height equals the renderer's, on and off lane centres
            lane = lanes[k % len(lanes)]
            x, y, _ = lane['points'][len(lane['points']) // 2]
            probe_x[k], probe_y[k] = x + .7 * (k % 3), y - .4 * (k % 2)
        batched = self.surface.heights(probe_x, probe_y, limit=None)
        for k in range(len(probe_x)):
            expected = surface_elevation(dict(x=probe_x[k], y=probe_y[k]), surface, limit=None)
            if abs(batched[k] - expected) > 1e-9:
                raise RuntimeError('Batched surface height differs from the renderer')
        self.lot_z = float(pts[:, 2].min()) - LOT_DEPTH_M
        self.lot_center = (float(pts[:, 0].mean()), float(pts[:, 1].mean()))
        timings['surface_s'] = time.perf_counter() - t0

        self.session = RenderedPhysicsSession(physics_hz=PHYSICS_HZ, render_hz=10, physics_scene_path=PATHS.physics)
        stage = self.stage = self.session.stage
        scene_dir = self.output / 'scene'
        ego = compose_prepared_vehicle(stage, scene_dir / 'vehicle', args.vehicle_package, PHYSICS_HZ)
        meta = self.meta = ego.metadata
        self.rest = float(meta.get('chassis_origin_in_v05_m', [0, 0, 1.])[2])
        # slot 0 is the package's vehicle_ego, parked; the copies are authored before the road (validation is faster
        # on the small stage) and before physics starts, as author_extra_vehicle requires
        chassis = stage.GetPrimAtPath(PATHS.chassis)
        ops = {op.GetOpType(): op for op in UsdGeom.Xformable(chassis).GetOrderedXformOps()}
        translate, orient = ops[UsdGeom.XformOp.TypeTranslate], ops[UsdGeom.XformOp.TypeOrient]
        translate.Set(type(translate.Get())(*self.parking(0)[:3]))
        quat = Gf.Quatf if orient.GetPrecision() == UsdGeom.XformOp.PrecisionFloat else Gf.Quatd
        vec = Gf.Vec3f if quat is Gf.Quatf else Gf.Vec3d
        orient.Set(quat(1., vec(0., 0., 0.)))
        t1 = time.perf_counter()
        self.fleet_authoring = []
        roots = [PATHS.vehicle]
        for k in range(1, args.slots):
            report = author_extra_vehicle(stage, PATHS.vehicle, f'p{k:02d}', self.parking(k), scene_dir / 'vehicle')
            self.fleet_authoring.append(dict(vehicle=report['vehicle'], layer=report['assembly_layer'],
                                             static_validation_passed=report['static_validation']['passed']))
            roots.append(report['vehicle'])
        timings['fleet_authoring_s'] = time.perf_counter() - t1
        # the road model, unchanged, joined as in scripts/physics_drive_server.py
        road = UsdGeom.Xform.Define(stage, ROAD).GetPrim()
        road.GetReferences().AddReference(str(args.road_model))
        stage.GetPrimAtPath(ROAD + '/PhysicsScene').SetActive(False)
        stage.GetPrimAtPath(PATHS.ground).SetActive(False)
        decks = [p.GetPath() for p in Usd.PrimRange(stage.GetPrimAtPath(ROAD + '/Freeway'))
                 if p.GetName() == 'Deck' and p.HasAPI(UsdPhysics.CollisionAPI)]
        # the private parking lot: one static box far below the model, in the same ground group
        lot = UsdGeom.Cube.Define(stage, LOT)
        lot.CreateSizeAttr(1.)
        side = 2. * (args.slots ** .5 + 2) * max(LOT_PITCH)
        lot.AddTranslateOp().Set(Gf.Vec3d(self.lot_center[0], self.lot_center[1], self.lot_z - .5))
        lot.AddScaleOp().Set(Gf.Vec3f(side, side, 1.))
        UsdPhysics.CollisionAPI.Apply(lot.GetPrim())
        lot.CreateVisibilityAttr('invisible')
        group = stage.GetPrimAtPath('/World/Physics/Resources/GroundSurfaceCollisionGroup')
        includes = group.GetRelationship('collection:colliders:includes')
        kept = [t for t in includes.GetTargets() if not t.HasPrefix(Sdf.Path(PATHS.ground))]
        includes.SetTargets(kept + decks + [Sdf.Path(LOT)])
        asphalt = Sdf.Path(ROAD + '/Looks/PhysAsphalt')
        if not stage.GetPrimAtPath(asphalt).HasAPI(UsdPhysics.MaterialAPI):
            raise RuntimeError('The road model has no PhysAsphalt physics material')
        table = stage.GetPrimAtPath('/World/Physics/Resources/WinterTireFrictionTable')
        materials = table.GetRelationship('groundMaterials')
        values = list(table.GetAttribute('frictionValues').Get())
        materials.SetTargets(list(materials.GetTargets()) + [asphalt])
        table.GetAttribute('frictionValues').Set(values + [ASPHALT_FRICTION])
        for light in [p for p in Usd.PrimRange(stage.GetPrimAtPath('/World/Lighting')) if p.HasAPI(UsdLux.LightAPI)]:
            light.SetActive(False)
        UsdLux.DomeLight.Define(stage, '/World/Lighting/Sky').CreateIntensityAttr(800.)
        sun = UsdLux.DistantLight.Define(stage, '/World/Lighting/Sun')
        sun.CreateIntensityAttr(1800.); sun.AddRotateXYZOp().Set(Gf.Vec3f(-35., -20., 35.))
        camera = UsdGeom.Camera.Define(stage, CAMERA)
        camera.CreateFocalLengthAttr(24.); camera.CreateHorizontalApertureAttr(36.)
        camera.CreateClippingRangeAttr(Gf.Vec2f(.1, 3000.)); camera.AddTransformOp()
        author_background_asset(scene_dir / 'background-vehicle.usda')
        UsdGeom.Scope.Define(stage, TRAFFIC)
        self.pool = []
        for i in range(POOL):
            root = UsdGeom.Xform.Define(stage, f'{TRAFFIC}/Car_{i:03d}')
            ops3 = (root.AddTranslateOp(), root.AddRotateZOp(), root.AddRotateYOp())
            model = UsdGeom.Xform.Define(stage, f'{TRAFFIC}/Car_{i:03d}/Model')
            model.GetPrim().GetReferences().AddReference(str(scene_dir / 'background-vehicle.usda'))
            scale = model.AddScaleOp()
            root.CreateVisibilityAttr('invisible')
            self.pool.append(dict(root=root, ops=ops3, scale=scale))
        # the controller's vehicle terms, from the package (as the one-car server)
        mass_api = UsdPhysics.MassAPI(stage.GetPrimAtPath(PATHS.chassis))
        mass = float(mass_api.GetMassAttr().Get())
        front_x = max(float(c[0]) for c in meta['wheel_centers_m'].values())
        rear_x = min(float(c[0]) for c in meta['wheel_centers_m'].values())
        tires = {}
        for name in ('FrontTire', 'RearTire'):
            graph = stage.GetPrimAtPath(PATHS.vehicle + '/Physics/' + name).GetAttribute(
                'physxVehicleTire:lateralStiffnessGraph').Get()
            tires[name] = float(graph[1]) / float(graph[0])
        self.cornering = cornering_terms(mass, front_x - rear_x, float(mass_api.GetCenterOfMassAttr().Get()[0]),
                                         front_x, rear_x, tires['FrontTire'], tires['RearTire'])
        moi = {}
        for name in ('FrontWheel', 'RearWheel'):
            moi[name] = float(stage.GetPrimAtPath(PATHS.vehicle + '/Physics/' + name).GetAttribute(
                'physxVehicleWheel:moi').Get())
        self.axles = dict(front_x_m=front_x, rear_x_m=rear_x)
        self.gains = LIVE_CONTROLLERS[args.controller]
        self.spec = VehicleSpec(mass_kg=mass, wheelbase_m=float(meta['wheelbase_m']),
                                front_bumper_m=float(meta['body_collision_center_m'][0] + meta['body_collision_dimensions_m'][0] / 2),
                                rear_axle_m=-rear_x, wheel_radius_m=float(meta['wheel_radius_m']),
                                max_drive_nm_per_wheel=args.max_drive_nm, max_brake_nm_per_wheel=args.max_brake_nm,
                                understeer_rad_per_m_s2=self.cornering['understeer_rad_per_m_s2'],
                                rear_slip_rad_per_m_s2=self.cornering['rear_slip_rad_per_m_s2'],
                                wheels=len(meta['wheel_centers_m']),
                                wheel_moi_kg_m2=(moi['FrontWheel'] + moi['RearWheel']) / 2)
        self.slots = [FleetVehicle(stage, root, meta) for root in roots]
        self.free = list(range(len(self.slots)))
        for v in self.slots:
            self.brake(v)
        t2 = time.perf_counter()
        self.session.start()
        timings['physics_start_s'] = time.perf_counter() - t2
        view = self.session.manager.get_physics_simulation_view()
        self.fleet_view = view.create_rigid_body_view(FLEET_ROOT + '*/Chassis')
        order = list(self.fleet_view.prim_paths)
        self.view_index = {p: i for i, p in enumerate(order)}
        if sorted(order) != sorted(v.path for v in self.slots):
            raise RuntimeError(f'Fleet view covers {order}, expected the {len(self.slots)} slots')
        for v in self.slots:
            v.view = view.create_rigid_body_view(v.path)
            if list(v.view.prim_paths) != [v.path]:
                raise RuntimeError('Per-car view identity mismatch')
        settle = self.settle_parked()
        self.scene = dict(road_model=str(args.road_model), road_decks_in_ground_group=len(decks),
                          road_physics_scene='deactivated in this stage', package_ground_plane='deactivated',
                          parking_lot=dict(path=LOT, top_z=self.lot_z, center=self.lot_center, side_m=side),
                          asphalt_tire_friction=ASPHALT_FRICTION, surface=self.surface_info, physics_hz=PHYSICS_HZ,
                          slots=len(self.slots), fleet=self.fleet_authoring, fleet_view=order,
                          controller=args.controller, gains=asdict(self.gains), cornering=self.cornering,
                          wheel_moi_kg_m2=moi, build_timings=timings, parked_settle=settle,
                          background='visual only, drawn for stills at SUMO poses')

    def parking(self, slot):
        cols = max(1, int(math.ceil(self.args.slots ** .5)))
        r, c = divmod(slot, cols)
        x = self.lot_center[0] + (c - (cols - 1) / 2) * LOT_PITCH[0]
        y = self.lot_center[1] + (r - (cols - 1) / 2) * LOT_PITCH[1]
        return (x, y, self.lot_z + self.rest, 0., 0., 0., 1.)

    def brake(self, vehicle):
        from traffic.driver_control import AppliedControl
        vehicle.apply(AppliedControl(0., 0., 1., 'parked', None, True), self.args.max_drive_nm, self.args.max_brake_nm)

    def settle_parked(self):
        """A second of physics with every car parked; checks they rest on the lot."""
        for _ in range(PHYSICS_HZ):
            self.session.step(publish_usd=False)
        states = self.read_all()
        worst = max(abs(s['chassis'][2] - (self.lot_z + self.rest)) for s in states)
        speed = max(math.hypot(*s['velocity'][:2]) + abs(s['velocity'][2]) for s in states)
        grounded = [sum(self.on_ground(v)) for v in self.slots]
        if worst > .5 or speed > .2 or min(grounded) < 4:
            raise RuntimeError(f'Parked cars did not settle on the lot: height error {worst:.3f} m, speed '
                               f'{speed:.3f} m/s, wheels on ground {grounded}')
        return dict(max_height_error_m=worst, max_speed_m_s=speed, wheels_on_ground=grounded)

    # --- state -------------------------------------------------------------------------------------------------
    def read_all(self):
        """Pose and velocity of every slot from the one batched view (slot order)."""
        transforms = _numpy(self.fleet_view.get_transforms())
        velocities = _numpy(self.fleet_view.get_velocities())
        out = []
        for v in self.slots:
            i = self.view_index[v.path]
            px, py, pz, qx, qy, qz, qw = map(float, transforms[i])
            q = (qw, qx, qy, qz)
            forward, left = rotate(q, (1., 0., 0.)), rotate(q, (0., 1., 0.))
            horizontal = max(math.hypot(forward[0], forward[1]), 1e-9)
            vel = [float(c) for c in velocities[i][:3]]
            yaw = math.atan2(forward[1], forward[0])
            out.append(dict(chassis=[px, py, pz], quat_wxyz=[qw, qx, qy, qz], x=px, y=py, yaw=yaw, grade=forward[2],
                            pitch_rad=math.asin(max(-1., min(1., forward[2]))),
                            roll_rad=math.asin(max(-1., min(1., left[2]))),
                            speed=(vel[0] * forward[0] + vel[1] * forward[1]) / horizontal, velocity=vel,
                            vertical_speed=vel[2],
                            bumper=(px + self.spec.front_bumper_m * forward[0], py + self.spec.front_bumper_m * forward[1]),
                            angle=(90. - math.degrees(yaw)) % 360.))
        return out

    def on_ground(self, vehicle):
        from omni.physx.bindings._physx import VEHICLE_WHEEL_STATE_IS_ON_GROUND
        return [bool(vehicle.physx.get_wheel_state(p)[VEHICLE_WHEEL_STATE_IS_ON_GROUND]) for p in vehicle.wheel_paths]

    def wheel_states(self, vehicle):
        from omni.physx.bindings._physx import (VEHICLE_WHEEL_STATE_IS_ON_GROUND, VEHICLE_WHEEL_STATE_SUSPENSION_JOUNCE,
                                                VEHICLE_WHEEL_STATE_GROUND_SHAPE, VEHICLE_WHEEL_STATE_ROTATION_SPEED,
                                                VEHICLE_WHEEL_STATE_TIRE_LONGITUDINAL_SLIP)
        states = [vehicle.physx.get_wheel_state(p) for p in vehicle.wheel_paths]
        number = lambda s, key, digits: None if s.get(key) is None else round(float(s[key]), digits)
        return dict(on_ground=[bool(s[VEHICLE_WHEEL_STATE_IS_ON_GROUND]) for s in states],
                    wheel_rad_s=[number(s, VEHICLE_WHEEL_STATE_ROTATION_SPEED, 3) for s in states],
                    longitudinal_slip=[number(s, VEHICLE_WHEEL_STATE_TIRE_LONGITUDINAL_SLIP, 5) for s in states],
                    jounce=[None if s.get(VEHICLE_WHEEL_STATE_SUSPENSION_JOUNCE) is None
                            else round(float(s[VEHICLE_WHEEL_STATE_SUSPENSION_JOUNCE]), 4) for s in states],
                    ground=sorted({str(s.get(VEHICLE_WHEEL_STATE_GROUND_SHAPE, '')) for s in states}))

    def road_grades(self, states):
        """Sine of the model road's slope between the front and rear axle, grade_preview_s ahead, for each state."""
        xs, ys, runs = [], [], []
        for s in states:
            ahead = max(float(s['speed']), 0.) * self.gains.grade_preview_s
            c, sn = math.cos(s['yaw']), math.sin(s['yaw'])
            front, rear = self.axles['front_x_m'] + ahead, self.axles['rear_x_m'] + ahead
            xs += [s['x'] + front * c, s['x'] + rear * c]
            ys += [s['y'] + front * sn, s['y'] + rear * sn]
            runs.append(front - rear)
        z = self.surface.heights(xs, ys)
        return [(z[2 * k] - z[2 * k + 1]) / math.hypot(runs[k], z[2 * k] - z[2 * k + 1]) for k in range(len(states))]

    # --- spawn and park ----------------------------------------------------------------------------------------
    def teleport(self, vehicle, pose7, velocity, wheel_speed):
        sample = vehicle.view.get_transforms()
        vehicle.physx.set_vehicle_to_rest_state(vehicle.path)
        for wheel in vehicle.wheel_paths:
            vehicle.physx.set_wheel_rotation_angle(wheel, 0.)
        vehicle.view.set_transforms(_tensor(sample, [list(pose7)]), _tensor(sample, [0], 'index'))
        vehicle.view.set_velocities(_tensor(sample, [[*velocity, 0., 0., 0.]]), _tensor(sample, [0], 'index'))
        for wheel in vehicle.wheel_paths:
            vehicle.physx.set_wheel_rotation_speed(wheel, wheel_speed)

    def spawn(self, agent, pose, first_command=None):
        """Put a free slot's car on the road under SUMO's front-bumper pose, at SUMO's speed (the one-car spawn)."""
        if agent in self.agent_slot:
            raise RuntimeError(f'{agent} is already driven')
        if not self.free:
            raise RuntimeError('No free physics slot')
        slot = self.free.pop(0)
        vehicle = self.slots[slot]
        spec = self.spec
        yaw = math.radians(90. - float(pose['angle']))
        c, s = math.cos(yaw), math.sin(yaw)
        cx, cy = pose['x'] - spec.front_bumper_m * c, pose['y'] - spec.front_bumper_m * s
        half = spec.wheelbase_m / 2
        zf, zr = self.surface.heights([cx + half * c, cx - half * c], [cy + half * s, cy - half * s])
        pitch = math.atan2(zf - zr, spec.wheelbase_m)
        z = (zf + zr) / 2 + self.rest * math.cos(pitch)
        q = quaternion(yaw, pitch)
        forward = rotate(q, (1., 0., 0.))
        velocity, along = spawn_velocity(pose['speed'], forward)
        controller = LowLevelController(self.spec, self.gains)
        if self.args.bias_start == 'carry':
            # The controller's force bias (rolling and air resistance it has learned) starts from this car's own
            # value when it was last parked (the live loop's lap: a car leaving the corridor end comes back at its
            # start), else from the median of the cars being driven. From zero, the first decisions after every
            # placement missed the command (live physics run goal-ramp-05: 110 of 153 first decisions flagged).
            others = sorted(c.bias_n for a, c in self.controllers.items() if a != agent)
            start = self.saved_bias.get(agent, others[len(others) // 2] if others else 0.)
            controller.bias_n = start
        slip = 0.
        if first_command is not None and self.args.spawn_slip:
            command = 0. if abs(float(first_command)) < HOLD_COMMAND_M_S2 else float(first_command)
            per_kg = command + 9.81 * math.sin(pitch) + controller.bias_n / spec.mass_kg
            slip = SPAWN_SLIP_PER_M_S2 * per_kg + SPAWN_SLIP_OFFSET
        self.teleport(vehicle, (cx, cy, z, q[1], q[2], q[3], q[0]), velocity,
                      along * (1. + slip) / spec.wheel_radius_m)
        self.brake(vehicle)
        self.agent_slot[agent] = slot
        self.controllers[agent] = controller
        self.spawns += 1
        self.events.append(dict(kind='spawn', agent=agent, slot=slot, time=pose.get('time'), chassis=[cx, cy, z],
                                pitch_rad=pitch, speed=pose['speed'], wheel_slip=slip))

    def park(self, agent, time_s=None):
        slot = self.agent_slot.pop(agent, None)
        if slot is None:
            return
        controller = self.controllers.pop(agent, None)
        if controller is not None:
            self.saved_bias[agent] = controller.bias_n
        vehicle = self.slots[slot]
        self.teleport(vehicle, self.parking(slot), (0., 0., 0.), 0.)
        self.brake(vehicle)
        self.free.append(slot)
        self.parks += 1
        self.events.append(dict(kind='park', agent=agent, slot=slot, time=time_s))

    # --- stills ------------------------------------------------------------------------------------------------
    def place_background(self, background):
        from pxr import Gf
        present = {}
        for b in background:
            try:
                zf = float(self.surface.heights([b['x']], [b['y']])[0])
                heading = math.radians(90. - float(b['angle']))
                length = float(b.get('length', 4.6))
                zr = float(self.surface.heights([b['x'] - length * math.cos(heading)],
                                                [b['y'] - length * math.sin(heading)])[0])
            except ValueError:            # off the corridor's model surface: not drawn
                continue
            # a car on another level within reach of a corridor lane (the street beside or under a deck) keeps its own
            # model-road height (`z`, traffic/road_surface.py), else it is drawn on the corridor's deck
            if b.get('z') is not None and abs(zf - float(b['z'])) > BACKGROUND_LEVEL_M:
                zf = zr = float(b['z'])
            present[b['id']] = (b, heading, length, zf, zr)
        for vid in [v for v in self.bg_slots if v not in present]:
            slot = self.bg_slots.pop(vid)
            self.pool[slot]['root'].GetVisibilityAttr().Set('invisible')
            self.bg_free.append(slot)
        for vid, (b, heading, length, zf, zr) in sorted(present.items()):
            if vid not in self.bg_slots:
                if not self.bg_free:
                    continue
                self.bg_slots[vid] = self.bg_free.pop(0)
            item = self.pool[self.bg_slots[vid]]
            translate, rotate_z, rotate_y = item['ops']
            translate.Set(Gf.Vec3d(b['x'], b['y'], zf))
            rotate_z.Set(math.degrees(heading))
            rotate_y.Set(-math.degrees(math.atan2(zf - zr, length)))
            item['scale'].Set(Gf.Vec3f(length / 4.6, float(b.get('width', 1.8)) / 1.8, 1.))
            item['root'].GetVisibilityAttr().Set('inherited')

    def capture(self, still, states_by_agent, now):
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        from pxr import Gf, UsdGeom
        if not hasattr(self, 'viewport'):
            self.viewport = get_active_viewport()
            self.viewport.camera_path = CAMERA
            self.viewport.resolution = tuple(self.args.resolution)
            self.frames_dir.mkdir(parents=True, exist_ok=True)
        if still.get('eye') and still.get('target'):
            eye, target = Gf.Vec3d(*still['eye']), Gf.Vec3d(*still['target'])
        else:
            s = states_by_agent[still['agent']]
            yaw, (px, py, pz) = s['yaw'], s['chassis']
            behind, height, ahead = still.get('behind', 14.), still.get('height', 5.), still.get('ahead', 8.)
            side = still.get('side', 0.)
            target = Gf.Vec3d(px + ahead * math.cos(yaw), py + ahead * math.sin(yaw), pz)
            eye = Gf.Vec3d(px - behind * math.cos(yaw) - side * math.sin(yaw),
                           py - behind * math.sin(yaw) + side * math.cos(yaw), pz + height)
        matrix = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0., 0., 1.)).GetInverse()
        UsdGeom.Xformable(self.stage.GetPrimAtPath(CAMERA)).GetOrderedXformOps()[0].Set(matrix)
        self.session.publish_transforms()
        for _ in range(4 if self.stills else 30):
            self.session.render()
        target_file = self.frames_dir / f'{still["name"]}.png'
        capture_viewport_to_file(self.viewport, str(target_file))
        deadline = time.perf_counter() + 30.
        while not target_file.exists() and time.perf_counter() < deadline:
            self.session.render()
        if not target_file.is_file():
            raise RuntimeError(f'Viewport capture timed out: {target_file.name}')
        self.stills.append(dict(name=still['name'], file=str(target_file), time=now, eye=list(eye),
                                target=list(target)))
        return str(target_file)

    # --- one decision ------------------------------------------------------------------------------------------
    def advance(self, message):
        from traffic.driver_control import AppliedControl
        wall0 = time.perf_counter()
        now = float(message['time'])
        for agent in message.get('removes', []):
            self.park(agent, now)
        for agent, pose in sorted((message.get('spawns') or {}).items()):
            first = (message.get('commands') or {}).get(agent, {}).get('acceleration')
            self.spawn(agent, pose, first_command=first)
        commands = message['commands']
        missing = sorted(set(commands) - set(self.agent_slot))
        if missing:
            raise RuntimeError(f'Commands for cars that are not driven: {missing}')
        agents = sorted(commands)
        slots = [self.agent_slot[a] for a in agents]
        all_states = self.read_all()
        start = {a: all_states[s] for a, s in zip(agents, slots)}
        still_file = None
        if message.get('still'):
            self.place_background(message.get('background', []))
            still_file = self.capture(message['still'], start, now)
        for a in agents:
            # A car rolling back must not be told to keep rolling back: the decision's reference speed starts at no
            # less than 0, and a command within HOLD_COMMAND_M_S2 of 0 is 0, so the controller's hold brake takes a
            # car stopped on a grade (goal-ramp-12: a queued car drifted back at 8 cm/s under a command of ~0).
            acceleration = float(commands[a]['acceleration'])
            if abs(acceleration) < HOLD_COMMAND_M_S2:
                acceleration = 0.
            self.controllers[a].begin_decision(time=now, acceleration=acceleration,
                                               path=commands[a]['path'], speed=max(0., start[a]['speed']))
        dt = 1. / PHYSICS_HZ
        ticks = {a: [] for a in agents}
        step_s = control_s = 0.
        states = start
        drive_max, brake_max = self.spec.max_drive_nm_per_wheel, self.spec.max_brake_nm_per_wheel
        for k in range(STEPS_PER_DECISION):
            c0 = time.perf_counter()
            grades = self.road_grades([states[a] for a in agents]) if agents else []
            for a, slot, grade in zip(agents, slots, grades):
                s = states[a]
                control = self.controllers[a].command(dict(x=s['x'], y=s['y'], yaw=s['yaw'], speed=s['speed'],
                                                           grade=s['grade'], road_grade=grade), now + k * dt, dt)
                self.slots[slot].apply(AppliedControl(control['steer_rad'], control['drive_nm'] / drive_max,
                                                      control['brake_nm'] / brake_max, 'policy_command',
                                                      self.decisions, False), drive_max, brake_max)
                ticks[a].append(control)
            c1 = time.perf_counter()
            self.session.step(publish_usd=False)
            c2 = time.perf_counter()
            all_states = self.read_all()
            states = {a: all_states[s] for a, s in zip(agents, slots)}
            control_s += (c1 - c0) + (time.perf_counter() - c2)
            step_s += c2 - c1
        self.decisions += 1
        poses, telemetry = {}, {}
        for a, slot in zip(agents, slots):
            s, t = states[a], ticks[a]
            measured = (s['speed'] - start[a]['speed']) / DECISION_S
            poses[a] = dict(x=s['bumper'][0], y=s['bumper'][1], angle=s['angle'], speed=s['speed'],
                            acceleration=measured)
            wheels = self.wheel_states(self.slots[slot])
            telemetry[a] = dict(slot=slot, commanded_acceleration=float(commands[a]['acceleration']),
                                measured_acceleration=measured, speed=s['speed'],
                                saturated_ticks=sum(x['saturated'] for x in t), hold_ticks=sum(x['hold'] for x in t),
                                drive_nm=sum(x['drive_nm'] for x in t) / len(t),
                                brake_nm=sum(x['brake_nm'] for x in t) / len(t),
                                steer_rad=t[-1]['steer_rad'], lateral_error_m=t[-1]['lateral_error_m'],
                                max_abs_lateral_error_m=max(abs(x['lateral_error_m']) for x in t),
                                heading_error_rad=t[-1]['heading_error_rad'], bias_n=t[-1]['bias_n'],
                                grade_used_range=[min(x['grade_used'] for x in t), max(x['grade_used'] for x in t)],
                                chassis=s['chassis'], quat_wxyz=s['quat_wxyz'], pitch_rad=s['pitch_rad'],
                                roll_rad=s['roll_rad'], vertical_speed=s['vertical_speed'], **wheels)
        timing = dict(time=now, cars=len(agents), wall_s=time.perf_counter() - wall0, physics_step_s=step_s,
                      control_s=control_s)
        self.timing.append(timing)
        if self.decisions % 50 == 0:
            print(f'decision {self.decisions} t={now:.1f} cars={len(agents)} wall={timing["wall_s"] * 1000:.0f} ms '
                  f'step={step_s * 1000:.0f} ms control={control_s * 1000:.0f} ms', flush=True)
        return dict(poses=poses, telemetry=telemetry, timing=timing, still=still_file)

    def report(self):
        import statistics
        walls = [t['wall_s'] for t in self.timing if t['cars']]
        steps = [t['physics_step_s'] for t in self.timing if t['cars']]
        def summary(values):
            if not values:
                return None
            ordered = sorted(values)
            return dict(mean=statistics.fmean(values), p50=ordered[len(ordered) // 2],
                        p95=ordered[int(.95 * (len(ordered) - 1))], max=ordered[-1])
        return dict(schema='live_physics_server_v01', decisions=self.decisions, slots=len(self.slots),
                    controller=self.args.controller, gains=asdict(self.gains), spec=asdict(self.spec),
                    scene=self.scene, spawns=self.spawns, parks=self.parks, stills=self.stills,
                    advance_wall_s=summary(walls), physics_step_s_per_decision=summary(steps),
                    motion_authority='PhysX (Isaac Sim) for the physics cars; SUMO for every other car',
                    provisional_physics=self.meta.get('provisional_physics'))

    # --- message loop ------------------------------------------------------------------------------------------
    def serve(self, sock):
        while True:
            message = physics_link.receive(sock)
            kind = message.get('kind')
            try:
                if kind == 'describe':
                    reply = dict(scene=self.scene, slots=len(self.slots), controller=self.args.controller,
                                 spec=asdict(self.spec), python=sys.version)
                elif kind == 'reset':
                    for agent in sorted(self.agent_slot):
                        self.park(agent, message.get('time'))
                    reply = dict(parked=len(self.slots))
                elif kind == 'advance':
                    reply = self.advance(message)
                elif kind == 'close':
                    report = self.report()
                    (self.output / 'fleet-report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
                    (self.output / 'fleet-events.json').write_text(json.dumps(dict(events=self.events,
                                                                                   timing=self.timing)),
                                                                   encoding='utf-8')
                    physics_link.send(sock, dict(report=report))
                    return
                else:
                    raise ValueError(f'Unknown message {kind!r}')
            except Exception:
                physics_link.send(sock, dict(error=traceback.format_exc()))
                raise
            physics_link.send(sock, reply)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--vehicle-package', type=Path, required=True)
    parser.add_argument('--road-model', type=Path, required=True)
    parser.add_argument('--surface-manifest', type=Path, required=True)
    parser.add_argument('--network', type=Path, required=True)
    parser.add_argument('--slots', type=int, required=True)
    parser.add_argument('--resolution', type=int, nargs=2, default=[1280, 720])
    parser.add_argument('--max-drive-nm', type=float, default=700.)
    parser.add_argument('--max-brake-nm', type=float, default=1500.)
    parser.add_argument('--link-port', type=int, required=True)
    parser.add_argument('--controller', default=DEFAULT_CONTROLLER, choices=sorted(LIVE_CONTROLLERS))
    parser.add_argument('--spawn-slip', type=int, default=1, choices=(0, 1),
                        help="1: a placed car's wheels spin at the tire slip of its first command (see spawn); 0: zero slip")
    parser.add_argument('--bias-start', default='zero', choices=('zero', 'carry'),
                        help="a placed car's controller force bias: zero (as before) or carried (see spawn)")
    args = parser.parse_args()
    if not 1 <= args.slots <= 24:
        parser.error('--slots: 1 to 24 (the live loop drives at most 24 cars of ours)')
    args.output = args.output.resolve()
    if not args.output.is_relative_to(ROOT / 'outputs') or args.output.exists():
        parser.error('Use a fresh output directory under outputs/')
    args.output.mkdir(parents=True)
    token = os.environ.pop(physics_link.TOKEN_ENV)
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'width': args.resolution[0], 'height': args.resolution[1],
                         'limit_cpu_threads': 8, 'extra_args': ['--/app/useFabricSceneDelegate=false',
                                                                '--/persistent/app/viewport/displayOptions=0']})
    server = sock = None
    try:
        import carb
        carb.settings.get_settings().set('/persistent/app/viewport/displayOptions', 0)
        server = Server(args)
        started = time.perf_counter()
        server.build()
        print(f'scene built in {time.perf_counter() - started:.1f} s ({len(server.slots)} physics slots)', flush=True)
        sock = physics_link.connect_back(args.link_port, token)
        server.serve(sock)
    except Exception:
        traceback.print_exc()
        raise
    finally:
        if sock is not None:
            sock.close()
        if server is not None and getattr(server, 'session', None) is not None:
            server.slots = []
            try:
                server.session.close()
            except Exception:
                traceback.print_exc()
        app.close()


if __name__ == '__main__':
    main()

"""Sensor calibration, the Isaac Sim side: replay a SUMO recording on the LA model with an RTX lidar on each hero car
and save every complete scan's returns. Kinematic replay, no physics, headless.

Run with Isaac Sim's Python after `experiments/sensor_calibration.py record`:

    C:/isaacsim/python.bat scripts/sensor_calibration_capture.py --run outputs/sensor-model/calib-01

The lidar is the September work's light profile (scripts/cooperative_lidar_drive.py:130-137): Example_Rotary cut to
its first 32 emitters, 7,200 Hz firing, accumulated scans, Cartesian world-frame output, not motion compensated. It
sits 1.8 m above the road at the middle of the car (a mount below the roof was blocked by the car's own body:
documentation/cooperative-lidar.md). The cars are the viewer's full car model (scripts/live_isaac_viewer.py), nose at
the car prim's origin. Each 0.1 s traffic step is three renders at 30 Hz with the cars' poses blended between the
recording's steps, as the September loop did.

Writes scans.npz (returns near any recorded car, per scan) and capture.json (settings, timing, counts).
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import sys
import time
import uuid
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

LIDAR_HEIGHT_M = 1.8
KEEP_NEAR_CAR_M = 10.      # a return is kept if it is this close (in the plane) to a recorded car at either step end


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', required=True)
    parser.add_argument('--steps', type=int, help='traffic steps to replay (default: the whole recording)')
    parser.add_argument('--instances', choices=('on', 'off'), default='off',
                        help='draw the cars as shared instances; on, cars that stop moving dropped out of the render '
                             '(December 3, 2026)')
    parser.add_argument('--start', type=int, default=0, help='first traffic step to replay')
    parser.add_argument('--shot', action='store_true', help='save a top-down picture over the first hero at the end')
    parser.add_argument('--heroes', type=int, help='use only the first N hero cars (to time fewer lidars)')
    parser.add_argument('--tag', default='', help='suffix for the output files (scans<tag>.npz, capture<tag>.json)')
    parser.add_argument('--warm-frames', type=int, default=900, help='renders to wait for the first scans, at most')
    parser.add_argument('--vehicle', choices=('full', 'proxy'), default='full')
    args = parser.parse_args()
    run = Path(args.run).resolve()
    from experiments.sensor_calibration import load_recording, step_rows
    d, info = load_recording(run)
    steps = len(d['starts']) - 1
    if args.steps:
        steps = min(steps, args.start + args.steps + 1)
    heroes = [int(h) for h in d['heroes']][:args.heroes or None]
    capacity = int(np.diff(d['starts']).max())

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'width': 640, 'height': 360, 'enable_motion_bvh': True})
    errors, summary = [], dict(passed=False)
    try:
        import omni.replicator.core as rep
        import omni.timeline
        import omni.usd
        from isaacsim.core.rendering_manager import RenderingManager
        from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor, parse_generic_model_output_data
        from pxr import Gf, UsdGeom, UsdLux
        import scripts.live_isaac_viewer as V

        _, _, full = V.write_layers(run / 'layers', V.LA_NETWORK, args.vehicle, road_layer=False)
        vehicles_layer = str(run / 'layers/vehicles.usda')
        context = omni.usd.get_context()
        context.new_stage()
        for _ in range(3):
            app.update()
        stage = context.get_stage()
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        stage.SetTimeCodesPerSecond(60)
        stage.SetFramesPerSecond(60)
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, '/World').GetPrim())
        stage.DefinePrim('/World/Road', 'Xform').GetPayloads().AddPayload(str(V.LA_MODEL))
        UsdLux.DomeLight.Define(stage, '/World/Lights/Sky').CreateIntensityAttr(900.)

        def car(path):
            prim = UsdGeom.Xform.Define(stage, path)
            ops = (prim.AddTranslateOp(), prim.AddRotateZOp())
            ops[0].Set(Gf.Vec3d(0., 0., -500.))
            ops[1].Set(0.)
            model = stage.DefinePrim(path + '/Model', 'Xform')
            model.GetReferences().AddReference(vehicles_layer, '/Vehicles/Sumo')
            model.SetInstanceable(args.instances == 'on')
            return ops

        UsdGeom.Xform.Define(stage, '/World/Traffic')
        slots = [car(f'/World/Traffic/car_{i:04d}') for i in range(capacity)]
        UsdGeom.Xform.Define(stage, '/World/Heroes')
        hero_ops = {h: car(f'/World/Heroes/hero_{k}') for k, h in enumerate(heroes)}

        packets = {h: {} for h in heroes}
        calls = collections.Counter()

        class Capture(rep.Writer):
            def __init__(self):
                self.data_structure = 'renderProduct'
                self.annotators = [rep.annotators.get('GenericModelOutput')]

            def initialize(self, hero, sink):
                self.__init__()            # the registry builds a writer without __init__: no annotators otherwise
                self.hero, self.sink = hero, sink

            def write(self, payload):
                try:
                    calls['write'] += 1
                    for product in payload.get('renderProducts', {}).values():
                        raw = product.get('GenericModelOutput')
                        if isinstance(raw, dict):
                            raw = raw.get('data')
                        if raw is None:
                            calls['no data'] += 1
                            continue
                        data = parse_generic_model_output_data(raw)
                        if not data.numElements:
                            calls['empty'] += 1
                            continue
                        calls['packets'] += 1
                        modes = [str(v).split('.')[-1] for v in (data.elementsCoordsType, data.frameOfReference,
                                                                 data.motionCompensationState)]
                        if modes != ['CARTESIAN', 'WORLD', 'NONCOMPENSATED']:
                            raise RuntimeError('Unexpected RTX coordinate contract ' + repr(modes))
                        self.sink.clear()
                        self.sink.update(timestamp=int(data.timestampNs), scan_complete=int(data.scanComplete),
                                         xyz=np.column_stack((data.x, data.y, data.z)), flags=np.array(data.flags),
                                         offset=np.array(data.timeOffsetNs),
                                         frame_start=int(data.frameStart.timestampNs),
                                         frame_end=int(data.frameEnd.timestampNs))
                except Exception as error:
                    if len(errors) < 8:
                        errors.append(f'{self.hero}: {error!r}')

        Capture.__name__ = 'SensorCalibrationCapture_' + uuid.uuid4().hex[:8]     # the registry is global
        rep.WriterRegistry.register(Capture)
        lengths = {}
        first = step_rows(d, args.start)
        for c, length in zip(first['car'], first['length']):
            lengths[int(c)] = float(length)
        sensors, attributes = {}, {}
        for k, h in enumerate(heroes):
            lidar = Lidar.create(f'/World/Heroes/hero_{k}/Lidar', config='Example_Rotary',
                                 translations=np.array([-lengths[h] / 2., 0., LIDAR_HEIGHT_M]),
                                 aux_output_level='FULL')
            prim = lidar.prims[0]
            for attribute in prim.GetAttributes():
                if attribute.GetName().startswith('omni:sensor:Core:emitterState:s001:'):
                    value = attribute.Get()
                    if hasattr(value, '__len__') and len(value) == 128:
                        attribute.Set(value[:32])
            for name, value in (('numberOfEmitters', 32), ('patternFiringRateHz', 7200.), ('accumulateOutputs', True),
                                ('elementsCoordsType', 'CARTESIAN'), ('outputFrameOfReference', 'WORLD'),
                                ('outputMotionCompensationState', 'NONCOMPENSATED')):
                if not prim.GetAttribute('omni:sensor:Core:' + name).Set(value):
                    raise RuntimeError('Cannot set sensor ' + name)
            sensor = LidarSensor(lidar, annotators=[])
            sensor.attach_writer(Capture.__name__, hero=h, sink=packets[h])
            sensors[h] = sensor
            if not attributes:
                attributes = {a.GetName(): str(a.Get())[:200] for a in prim.GetAttributes()
                              if a.GetName().startswith('omni:sensor') and 'emitterState' not in a.GetName()}
                elevation = prim.GetAttribute('omni:sensor:Core:emitterState:s001:elevationDeg').Get()
                attributes['elevationDeg'] = [round(float(e), 3) for e in elevation] if elevation else None

        timeline = omni.timeline.get_timeline_interface()
        timeline.set_target_framerate(60)
        RenderingManager.set_dt(1 / 30)
        timeline.set_play_every_frame(True)
        timeline.set_end_time(3600)
        timeline.set_looping(False)

        slot_of, free = {}, list(range(capacity - 1, -1, -1))

        def place(before, after, f):
            """The cars at fraction f between two steps (cars present at only one end sit at that end's pose)."""
            index_after = {int(c): i for i, c in enumerate(after['car'])}
            present = set()
            for i, c in enumerate(before['car']):
                c = int(c)
                j = index_after.get(c)
                x, y, z, angle = before['x'][i], before['y'][i], before['z'][i], before['angle'][i]
                if j is not None:
                    turn = ((after['angle'][j] - angle + 180.) % 360.) - 180.
                    x, y, z = (x + f * (after['x'][j] - x), y + f * (after['y'][j] - y), z + f * (after['z'][j] - z))
                    angle += f * turn
                ops = hero_ops.get(c)
                if ops is None:
                    if c not in slot_of:
                        if not free:
                            continue
                        slot_of[c] = free.pop()
                    ops = slots[slot_of[c]]
                    present.add(c)
                ops[0].Set(Gf.Vec3d(float(x), float(y), float(z)))
                ops[1].Set(float(90. - angle))
            for c in [c for c in slot_of if c not in present]:
                slots[slot_of[c]][0].Set(Gf.Vec3d(0., 0., -500.))
                free.append(slot_of.pop(c))

        place(step_rows(d, args.start), step_rows(d, args.start), 0.)
        timeline.play()
        warm = 0
        while warm < args.warm_frames and (warm < 36 or warm % 3 or not all(packets.values())):
            app.update()                                  # the lidars' first scans; a multiple of 3 renders (0.1 s)
            warm += 1
        summary.update(warm_frames=warm, writer_calls=dict(calls), timeline_time=timeline.get_current_time())
        if errors or not all(packets.values()):
            raise RuntimeError(errors[-1] if errors else f'No RTX packet after {warm} warm-up renders')
        sensor_origin = timeline.get_current_time()

        points, starts, scan_step, scan_hero, scan_meta = [], [0], [], [], []
        step_ms, last_stamp = [], {h: None for h in heroes}
        for k in range(args.start, steps - 1):
            before, after = step_rows(d, k), step_rows(d, k + 1)
            tick = time.perf_counter()
            for f in (1 / 3, 2 / 3, 1.):
                place(before, after, f)
                app.update()
            step_ms.append(1e3 * (time.perf_counter() - tick))
            cars_xy = np.concatenate((np.column_stack((before['x'], before['y'])),
                                      np.column_stack((after['x'], after['y']))))
            for h in heroes:
                packet = packets[h]
                if not packet or packet['scan_complete'] != 1 or packet['timestamp'] == last_stamp[h]:
                    continue
                last_stamp[h] = packet['timestamp']
                valid = (packet['flags'] & 64) != 0
                xyz = packet['xyz'][valid]
                xyz = xyz[np.isfinite(xyz).all(1)]
                offsets = packet['offset'][valid] if len(packet['offset']) == len(valid) else np.zeros(0)
                near = np.zeros(len(xyz), bool)
                for a in range(0, len(cars_xy), 64):
                    block = cars_xy[a:a + 64]
                    near |= (np.hypot(xyz[:, None, 0] - block[None, :, 0], xyz[:, None, 1] - block[None, :, 1])
                             <= KEEP_NEAR_CAR_M).any(1)
                points.append(xyz[near].astype(np.float32))
                starts.append(starts[-1] + int(near.sum()))
                scan_step.append(k)
                scan_hero.append(h)
                scan_meta.append((packet['timestamp'], packet['frame_start'], packet['frame_end'], int(valid.sum()),
                                  int(len(valid)), int(offsets.min()) if len(offsets) else 0,
                                  int(offsets.max()) if len(offsets) else 0,
                                  timeline.get_current_time() - sensor_origin))
        if errors:
            raise RuntimeError(errors[-1])
        if args.shot:
            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
            last = step_rows(d, steps - 1)
            i = int(np.where(last['car'] == heroes[0])[0][0])
            near = np.argsort(np.hypot(last['x'] - last['x'][i], last['y'] - last['y'][i]))[:14]
            debug = []
            for j in near:
                c = int(last['car'][j])
                slot = slot_of.get(c)
                drawn = None
                if slot is not None:
                    t = slots[slot][0].Get()
                    drawn = [round(float(t[0]), 2), round(float(t[1]), 2), round(float(t[2]), 2)]
                debug.append(dict(car=c, recorded=[round(float(last[k][j]), 2) for k in ('x', 'y', 'z', 'angle')],
                                  slot=slot, drawn=drawn, hero=c in hero_ops))
            summary['debug_nearest'] = debug
            summary['debug_slots'] = dict(used=len(slot_of), free=len(free), capacity=capacity,
                                          rows_last=int(len(last['car'])))
            camera = UsdGeom.Camera.Define(stage, '/World/TopCamera')
            camera.CreateFocalLengthAttr(24.)
            camera.CreateClippingRangeAttr(Gf.Vec2f(.5, 2000.))
            eye = Gf.Vec3d(float(last['x'][i]), float(last['y'][i]), float(last['z'][i]) + 45.)
            target = Gf.Vec3d(float(last['x'][i]), float(last['y'][i]) + .01, float(last['z'][i]))
            camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
            get_active_viewport().camera_path = '/World/TopCamera'
            for _ in range(20):
                app.update()
            capture_viewport_to_file(get_active_viewport(), str(run / f'top{args.tag}.png'))
            for _ in range(10):
                app.update()
        np.savez_compressed(run / f'scans{args.tag}.npz', xyz=np.concatenate(points) if points else np.zeros((0, 3)),
                            starts=np.array(starts), scan_step=np.array(scan_step), scan_hero=np.array(scan_hero),
                            meta=np.array(scan_meta, float))
        ms = np.array(step_ms)
        summary = dict(summary, passed=True, what='RTX lidar on hero cars, kinematic replay of the SUMO recording, headless',
                       heroes=len(heroes), start=args.start, steps_replayed=steps - 1 - args.start, scans=len(scan_step), full_car=bool(full),
                       cars_drawn_at_most=capacity, lidar=dict(config='Example_Rotary', emitters=32,
                                                               firing_hz=7200, height_m=LIDAR_HEIGHT_M,
                                                               attributes=attributes),
                       step_ms=dict(mean=round(float(ms.mean()), 1), p95=round(float(np.percentile(ms, 95)), 1),
                                    max=round(float(ms.max()), 1)),
                       realtime_factor=round(100. / float(ms.mean()), 3),
                       valid_returns_per_scan_mean=round(float(np.mean([m[3] for m in scan_meta])), 1)
                       if scan_meta else None,
                       rays_per_scan_mean=round(float(np.mean([m[4] for m in scan_meta])), 1) if scan_meta else None,
                       kept_returns=int(starts[-1]))
    except Exception as error:
        summary.update(error=repr(error), errors=errors)
        raise
    finally:
        (run / f'capture{args.tag}.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
        print(json.dumps({k: v for k, v in summary.items() if k != 'lidar'}, indent=1), flush=True)
        app.close()


if __name__ == '__main__':
    main()

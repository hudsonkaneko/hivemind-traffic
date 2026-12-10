"""The released GPUDrive actor on the LA Adams merge corridor: a highway strip and a merge lane, one car, no training.

The user, December 9, 2026: "i need you to do a test that gpudrive can work on our highway merge. convert whatever u
have to in order to make it accept our input. make sure it uses sensors. test it on both a highway strip and a merge
lane."

One frozen actor (traffic/gpudrive_pretrained.py) drives one car. GPUDrive's own bicycle model moves that car and
SUMO places it (traffic/gpudrive_sumo_bridge.py); SUMO drives every other car and they react to it. Kinematic: not
physics. The inputs are built by traffic/gpudrive_la.py: the road pieces as GPUDrive thins them, a goal that moves
ahead of the car along its lane, and nearby cars from the cheap sensor model and tracker (`--inputs sensors`, the
default) or from their true states (`--inputs truth`, for comparison only).

Two scenes on outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp (CA-110 southbound, cut from
the LA model):
- `strip`: the car starts in the middle main lane and drives the corridor's 877 m.
- `merge`: the car starts at the top of the Adams ramp, alone on it, and has to join the right main lane.

**What counts as working** (`PASS`, fixed before the first run). All of: the car reaches the end of the corridor; no
contact (full car outlines); no corner off the road; mean speed at least 15 m/s; the car is wholly inside one lane
for at least 80% of the drive; no SUMO car brakes in an emergency. For the merge also: the car is never on the main
road before the ramp joins it. Reported beside it, not gating: how often the speed limiter acted, jerk, yaw rate, the
smallest gap, and how well the sensor tracks matched the true cars.

The speed limiter (`--limiter on`, the default) holds the car to the lane's limit, at most 60 mph: the actor was
trained to reach a goal with no speed limit in its inputs. Its share of steps is reported, and `--limiter off` shows
the actor alone.

    python experiments/gpudrive_la_test.py --scene strip --out outputs/gpudrive-la/strip-s1 --seed 1
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np

from traffic import gpudrive_la as G
from traffic.gpudrive_sumo_bridge import bicycle_step, center_from_front, corners, front_from_center, overlaps

NETWORK = 'outputs/highway-flow-rl/v12/la-corridors-exact-01/la-110-sb-adams-onramp/network.net.xml'
POLICY = 'outputs/gpudrive-i110/v01/upstream'
CAP = 26.8224                                   # 60 mph, the project's top speed
DT = .1
SCENES = dict(strip=dict(lane='sb1_1', route='sb1 sb2 sb3 sb4 sb5', pos=30., speed=24.),
              merge=dict(lane='mlk_on_0', route='mlk_on sb2 sb3 sb4 sb5', pos=5., speed=18.))
PASS = dict(mean_speed_m_s=15., in_lane_share=.8)
END_MARGIN_M = 30.
CAR = dict(length=4.8, width=1.8)


def lateral_steering(steering, speed, length, per_step_m_s2):
    """The actor's steering read as a sideways acceleration, for speeds its steps are too coarse for.

    The released actor steers in 30 degree steps. In GPUDrive's bicycle model one step at 60 mph turns the car 16.5
    degrees in 0.1 s, about 8 g sideways. Here the direction and the step count stay the actor's, and the size is
    cut: one 30 degree step asks for at most `per_step_m_s2` sideways, two or more for twice that. Below about
    5 m/s a step is already gentler than that and passes unchanged. Returns the wheel angle that gives it."""
    tan_d = math.tan(steering)
    if abs(tan_d) < 1e-3:                          # 0 and +-pi: straight (+-3.142 is pi rounded, a drift of 0.1 deg/s)
        return 0.
    native = speed * speed * tan_d / length        # the sideways acceleration the actor's own step would give
    steps = min(2., abs(tan_d) / math.tan(math.pi / 6.))
    wanted = math.copysign(min(abs(native), per_step_m_s2 * max(1., steps)), tan_d)
    return math.atan(wanted * length / max(1., speed * speed))


def policy_directory():
    here = ROOT / POLICY
    if here.is_dir():
        return here
    common = subprocess.check_output(['git', 'rev-parse', '--path-format=absolute', '--git-common-dir'], cwd=ROOT,
                                     text=True).strip()
    return Path(common).parent / POLICY


def write_routes(path, per_lane_per_hour, ramp_per_hour):
    p = per_lane_per_hour / 3600.
    lines = ['<routes>',
             f'  <vType id="bg" carFollowModel="IDM" length="{CAR["length"]}" width="{CAR["width"]}" minGap="2.5" '
             f'maxSpeed="{CAP}" accel="2.6" decel="4.5" emergencyDecel="9" tau="1.0" '
             'speedFactor="normc(0.93,0.05,0.8,1.0)"/>',
             f'  <vType id="ego" length="{CAR["length"]}" width="{CAR["width"]}" maxSpeed="60"/>',
             '  <route id="main" edges="sb1 sb2 sb3 sb4 sb5"/>',
             '  <route id="ramp" edges="mlk_on sb2 sb3 sb4 sb5"/>']
    for lane in range(3 if per_lane_per_hour else 0):
        lines.append(f'  <flow id="m{lane}" type="bg" route="main" begin="0" end="3600" probability="{p:.5f}" '
                     f'departLane="{lane}" departSpeed="desired" departPos="base"/>')
    if ramp_per_hour:
        lines.append(f'  <flow id="r" type="bg" route="ramp" begin="0" end="3600" '
                     f'probability="{ramp_per_hour / 3600.:.5f}" departLane="0" departSpeed="15" departPos="base"/>')
    Path(path).write_text('\n'.join(lines + ['</routes>']) + '\n', encoding='utf-8')


def states(conn):
    out = []
    for name in sorted(conn.vehicle.getIDList()):
        v = conn.vehicle
        x, y = v.getPosition(name)
        length = v.getLength(name)
        cx, cy, yaw = center_from_front(x, y, v.getAngle(name), length)
        out.append(dict(id=name, x=cx, y=cy, yaw=yaw, speed=v.getSpeed(name), length=length, width=v.getWidth(name),
                        lane_id=v.getLaneID(name)))
    return out


def run(args):
    import torch
    import traci
    from traffic.gpudrive_pretrained import FrozenGPUDrivePolicy, encode_observation
    from traffic.sumo_backend import find_sumo_binary

    out = Path(args.out)
    if out.exists():
        raise SystemExit(f'{out} exists: runs are kept, pick a new folder')
    out.mkdir(parents=True)
    scene = SCENES[args.scene]
    network = ROOT / NETWORK
    corridor = G.CorridorMap(network, dict(max_segment_m=args.max_segment_m, shoulder_m=args.shoulder_m))
    path = G.RoutePath(corridor, corridor.lane_sequence(scene['lane']))
    ramp_end = float(path.s[len(corridor.lanes['mlk_on_0']['points']) - 1]) if args.scene == 'merge' else None
    policy = FrozenGPUDrivePolicy.from_pretrained(policy_directory())
    torch.set_num_threads(1)
    sensed = G.SensedCars(seed=args.seed) if args.inputs == 'sensors' else None
    write_routes(out / 'routes.rou.xml', args.traffic, args.ramp_traffic if args.scene == 'strip' else 0.)
    command = [str(find_sumo_binary()), '-n', str(network), '-r', str(out / 'routes.rou.xml'), '--seed', str(args.seed),
               '--step-length', str(DT), '--collision.action', 'warn', '--time-to-teleport', '-1',
               '--no-step-log', 'true', '--duration-log.disable', 'true', '--log', str(out / 'sumo.log')]
    started = time.monotonic()
    rows, frames, reason = [], [], 'horizon'
    contacts, counts = [], Counter()
    traci.start(command, label=str(out))
    conn = traci.getConnection(str(out))
    try:
        for lane in conn.lane.getIDList():
            conn.lane.setMaxSpeed(lane, min(conn.lane.getMaxSpeed(lane), CAP))
        for _ in range(int(args.warm_s / DT)):
            conn.simulationStep()
        conn.route.add('ego_route', scene['route'].split())
        conn.vehicle.add('agent_0', 'ego_route', typeID='ego', departLane=scene['lane'].rsplit('_', 1)[1],
                         departPos=str(scene['pos']), departSpeed=str(min(scene['speed'], args.cap_m_s)))
        for _ in range(300):
            conn.simulationStep()
            if 'agent_0' in conn.vehicle.getIDList():
                break
        else:
            raise RuntimeError('the car could not be put on the road in 30 s')
        conn.vehicle.setSpeedMode('agent_0', 0)
        conn.vehicle.setLaneChangeMode('agent_0', 0)
        cars = states(conn)
        ego = dict(next(c for c in cars if c['id'] == 'agent_0'))
        t0 = conn.simulation.getTime()
        slow_since = None
        left_lanes_at = None
        while conn.simulation.getTime() - t0 < args.horizon_s:
            now = conn.simulation.getTime()
            others = [c for c in cars if c['id'] != 'agent_0']
            true_near = [c for c in others if math.hypot(c['x'] - ego['x'], c['y'] - ego['y']) <= G.RADIUS_M]
            if sensed is not None:
                partners = sensed.update(now, [dict(c, **({k: ego[k] for k in ('x', 'y', 'yaw', 'speed')}
                                                          if c['id'] == 'agent_0' else {})) for c in cars], 'agent_0')
            else:
                partners = others
            partners = sorted(partners, key=lambda c: (c['x'] - ego['x']) ** 2 + (c['y'] - ego['y']) ** 2)
            goal = path.goal(ego['x'], ego['y'], args.goal_ahead_m)
            observation = encode_observation(ego, partners, corridor.visible(ego['x'], ego['y']), goal)
            raw_accel, steering, index = policy.infer(observation)
            lane_id, offset, lane_yaw = corridor.nearest_lane(ego['x'], ego['y'])
            limit = min(corridor.lanes[lane_id]['speed'], args.cap_m_s)
            accel = raw_accel
            if args.limiter == 'on' and ego['speed'] + accel * DT > limit:
                accel = max(-4., (limit - ego['speed']) / DT)
            applied_steering = steering
            if args.steering == 'lateral':
                applied_steering = lateral_steering(steering, ego['speed'], ego['length'], args.lateral_m_s2)
            nxt = bicycle_step(ego, accel, applied_steering, DT)
            fx, fy, heading = front_from_center(nxt)
            conn.vehicle.setSpeed('agent_0', max(0., nxt['speed']))
            conn.vehicle.moveToXY('agent_0', '', -1, fx, fy, angle=heading, keepRoute=2, matchThreshold=100.)
            s_along, _ = path.project(ego['x'], ego['y'])
            ahead = [c for c in true_near if c['lane_id'] == ego.get('lane_id')
                     and math.cos(ego['yaw']) * (c['x'] - ego['x']) + math.sin(ego['yaw']) * (c['y'] - ego['y']) > 0]
            gap = min((math.hypot(c['x'] - ego['x'], c['y'] - ego['y']) - (c['length'] + ego['length']) / 2.
                       for c in ahead), default=None)
            rows.append(dict(t=round(now - t0, 1), x=ego['x'], y=ego['y'], yaw=ego['yaw'], speed=ego['speed'],
                             action=int(index), raw_accel=raw_accel, steering=steering, accel=accel,
                             applied_steering=applied_steering,
                             limited=abs(accel - raw_accel) > 1e-9, limit=limit, lane=lane_id, offset=offset,
                             heading_error=math.atan2(math.sin(ego['yaw'] - lane_yaw), math.cos(ego['yaw'] - lane_yaw)),
                             s=s_along, goal=list(map(float, goal)), true_near=len(true_near), partners=len(partners),
                             gap_ahead_m=gap,
                             inside_lane=abs(offset) <= corridor.lanes[lane_id]['width'] / 2. - ego['width'] / 2.))
            frames.append(dict(t=round(now - t0, 1), ego=[ego['x'], ego['y'], ego['yaw']],
                               cars=[[round(c['x'], 2), round(c['y'], 2), round(c['yaw'], 3)] for c in others],
                               tracks=[[round(c['x'], 2), round(c['y'], 2)] for c in partners] if sensed else None,
                               goal=[round(goal[0], 2), round(goal[1], 2)]))
            ego = nxt
            conn.simulationStep()
            cars = states(conn)
            actual = next((c for c in cars if c['id'] == 'agent_0'), None)
            if actual is None:
                reason = 'left_the_network'
                break
            if math.hypot(actual['x'] - ego['x'], actual['y'] - ego['y']) > 1e-2:
                counts['pose_moved_by_sumo'] += 1
            ego['lane_id'] = actual['lane_id']
            hit = [c['id'] for c in cars if c['id'] != 'agent_0' and overlaps(ego, c)]
            if hit:
                contacts.append(dict(t=round(conn.simulation.getTime() - t0, 1), cars=hit))
                reason = 'contact'
                break
            if left_lanes_at is None and not corridor.corners_inside(corners(ego)):
                left_lanes_at = round(conn.simulation.getTime() - t0, 1)
            if not corridor.corners_inside(corners(ego), .05 + args.road_margin_m):
                reason = 'off_the_road'
                break
            if path.project(ego['x'], ego['y'])[0] >= path.length - END_MARGIN_M:
                reason = 'end_reached'
                break
            slow_since = (slow_since if slow_since is not None else now) if ego['speed'] < .5 else None
            if slow_since is not None and now - slow_since >= 10.:
                reason = 'stood_still_10_s'
                break
    finally:
        conn.close()
    wall = time.monotonic() - started
    speed = np.array([r['speed'] for r in rows])
    accel = np.array([r['accel'] for r in rows])
    yaw = np.unwrap(np.array([r['yaw'] for r in rows])) if rows else np.zeros(0)
    jerk = np.abs(np.diff(accel)) / DT if len(accel) > 1 else np.zeros(1)
    yaw_rate = np.abs(np.diff(yaw)) / DT if len(yaw) > 1 else np.zeros(1)
    log = (out / 'sumo.log').read_text(encoding='utf-8', errors='replace') if (out / 'sumo.log').exists() else ''
    emergencies = sum('emergency braking' in line and "'agent_0'" not in line for line in log.splitlines())
    gaps = [r['gap_ahead_m'] for r in rows if r['gap_ahead_m'] is not None]
    result = dict(
        scene=args.scene, inputs=args.inputs, seed=args.seed, limiter=args.limiter, goal_ahead_m=args.goal_ahead_m,
        shoulder_m=args.shoulder_m, cap_m_s=args.cap_m_s, steering=args.steering, lateral_m_s2=args.lateral_m_s2 if args.steering == 'lateral' else None,
        max_segment_m=args.max_segment_m, traffic_per_lane_per_hour=args.traffic, training=False,
        motion='GPUDrive bicycle model for the car, SUMO for the others: kinematic, not physics',
        ended=reason, seconds_driven=rows[-1]['t'] if rows else 0., distance_m=rows[-1]['s'] - rows[0]['s'] if rows else 0.,
        mean_speed_m_s=float(speed.mean()) if len(speed) else 0., top_speed_m_s=float(speed.max()) if len(speed) else 0.,
        lowest_speed_m_s=float(speed.min()) if len(speed) else 0.,
        road_margin_m=args.road_margin_m, first_corner_outside_the_lanes_at_s=left_lanes_at,
        contacts=contacts, background_emergency_brakings=emergencies,
        in_lane_share=float(np.mean([r['inside_lane'] for r in rows])) if rows else 0.,
        offset_rms_m=float(np.sqrt(np.mean([r['offset'] ** 2 for r in rows]))) if rows else None,
        limiter_share=float(np.mean([r['limited'] for r in rows])) if rows else 0.,
        raw_full_throttle_share=float(np.mean([r['raw_accel'] >= 3.9 for r in rows])) if rows else 0.,
        jerk_rms_m_s3=float(np.sqrt(np.mean(jerk ** 2))), jerk_p95_m_s3=float(np.percentile(jerk, 95)),
        yaw_rate_rms_deg_s=float(np.degrees(np.sqrt(np.mean(yaw_rate ** 2)))),
        yaw_rate_max_deg_s=float(np.degrees(yaw_rate.max())),
        lateral_accel_max_m_s2=float(np.max(speed[:-1] * yaw_rate)) if len(speed) > 1 else 0.,
        steering_nonzero_share=float(np.mean([abs(r['steering']) > 1e-6 for r in rows])) if rows else 0.,
        actions_used=len({r['action'] for r in rows}),
        smallest_gap_ahead_m=min(gaps) if gaps else None,
        true_cars_near_mean=float(np.mean([r['true_near'] for r in rows])) if rows else 0.,
        sensor=sensed.summary() if sensed else None, pose_moved_by_sumo_steps=counts['pose_moved_by_sumo'],
        wall_seconds=round(wall, 1))
    if args.scene == 'merge':
        early = [r for r in rows if corridor.lanes[r['lane']]['edge'] == 'sb1']
        main = next((r for r in rows if corridor.lanes[r['lane']]['edge'] in ('sb2', 'sb3', 'sb4', 'sb5')), None)
        result.update(on_main_road_before_the_ramp_joins=bool(early), ramp_length_m=ramp_end,
                      joined_main_lane_at_s=main['s'] if main else None, joined_at_t=main['t'] if main else None,
                      speed_when_joined_m_s=main['speed'] if main else None)
    checks = dict(reached_the_end=reason == 'end_reached', no_contact=not contacts,
                  stayed_on_the_road=reason != 'off_the_road' and left_lanes_at is None,
                  mean_speed=result['mean_speed_m_s'] >= PASS['mean_speed_m_s'],
                  inside_one_lane=result['in_lane_share'] >= PASS['in_lane_share'],
                  no_emergency_braking_caused=emergencies == 0)
    if args.scene == 'merge':
        checks['joined_where_the_ramp_joins'] = not result['on_main_road_before_the_ramp_joins']
    result.update(checks=checks, passed=all(checks.values()))
    (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    with gzip.open(out / 'steps.jsonl.gz', 'wt', encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(r) + '\n')
    with gzip.open(out / 'frames.jsonl.gz', 'wt', encoding='utf-8') as f:
        for fr in frames:
            f.write(json.dumps(fr) + '\n')
    if not args.quiet:
        print(json.dumps({k: result[k] for k in ('scene', 'inputs', 'seed', 'ended', 'seconds_driven',
                                                  'mean_speed_m_s', 'top_speed_m_s', 'in_lane_share',
                                                  'limiter_share', 'passed')}))
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--scene', choices=sorted(SCENES), required=True)
    p.add_argument('--out', required=True)
    p.add_argument('--inputs', choices=('sensors', 'truth'), default='sensors')
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--goal-ahead-m', type=float, default=100.)
    p.add_argument('--limiter', choices=('on', 'off'), default='on')
    p.add_argument('--steering', choices=('native', 'lateral'), default='native',
                   help="native: the actor's 30 degree steps as trained; lateral: their size cut to a sideways "
                        'acceleration (see lateral_steering)')
    p.add_argument('--lateral-m-s2', type=float, default=3.)
    p.add_argument('--max-segment-m', type=float, default=G.SETTINGS['max_segment_m'])
    p.add_argument('--shoulder-m', type=float, default=0.,
                   help='the road edge shown to the actor is this far beyond the outer lane side')
    p.add_argument('--road-margin-m', type=float, default=0.,
                   help='diagnostic: the drive goes on until a corner is this far outside the lanes. The pass check '
                        'still needs every corner inside the lanes')
    p.add_argument('--cap-m-s', type=float, default=CAP, help="the limiter's top speed (the lane's limit if lower)")
    p.add_argument('--traffic', type=float, default=900., help='cars an hour in each main lane')
    p.add_argument('--ramp-traffic', type=float, default=0., help='cars an hour on the ramp (strip scene only)')
    p.add_argument('--warm-s', type=float, default=45.)
    p.add_argument('--horizon-s', type=float, default=120.)
    p.add_argument('--quiet', action='store_true')
    run(p.parse_args())


if __name__ == '__main__':
    main()

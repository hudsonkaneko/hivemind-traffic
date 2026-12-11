"""SUMO check of the close-following controller: the same shock scenarios, but SUMO moves the cars.

A single straight lane (4 km, netconvert), 8 cars of one vehicle type with SUMO's own checks switched off
(speed mode 0: the controller alone decides; SUMO only integrates and detects collisions). Every 50 ms each follower
gets a command from traffic/close_follow.py (the plug-in interface) and SUMO is told the resulting speed. The head
car (or a car inside the line) brakes on schedule, as in the JAX simulator; packets have delay and loss drawn here.

SUMO has no actuator lag, so the controller is told its lag is the smallest it was trained with (0.15 s). Brake
limits come from the vehicle type (decel 6.5, so the head car's emergency stops of up to 8 m/s^2 are clipped to 6.5
for every car: a homogeneous line, unlike the JAX sets).

    python experiments/platoon_sumo_check.py --policy outputs/platoon-rl/run04/policy_selected.npz --cases 60
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from traffic.close_follow import CloseFollower, Inputs  # noqa: E402

DT, N, STEPS, LEN = .05, 8, 400, 4.8
DECEL = 6.5
SHIELD = False


def sumo_home():
    import sumo
    return Path(sumo.SUMO_HOME)


def build_net(d: Path):
    net = d / 'line.net.xml'
    (d / 'n.nod.xml').write_text('<nodes><node id="a" x="0" y="0"/><node id="b" x="6000" y="0"/></nodes>')
    (d / 'e.edg.xml').write_text('<edges><edge id="road" from="a" to="b" numLanes="1" speed="40"/></edges>')
    subprocess.run([str(sumo_home() / 'bin' / 'netconvert'), '-n', str(d / 'n.nod.xml'), '-e', str(d / 'e.edg.xml'),
                    '-o', str(net)], check=True, capture_output=True)
    (d / 'line.rou.xml').write_text(f'''<routes>
  <vType id="ours" length="{LEN}" minGap="0" accel="3" decel="{DECEL}" emergencyDecel="{DECEL}" sigma="0" tau="0.1"
         maxSpeed="40" speedFactor="1"/>
</routes>''')
    return net


def scenario(rng):
    brake = rng.random() < .8
    k = int(rng.integers(0, N - 1)) if brake else 0
    emerg = brake and rng.random() < .5
    mag = rng.uniform(5., 8.) if emerg else (rng.uniform(1., 6.) if brake else -rng.uniform(.5, 2.))
    return dict(v0=rng.uniform(18., 30.), h=rng.uniform(.3, .6), loss=float(rng.choice([0., .25, .5])),
                delay=int(rng.integers(1, 3)), k=k, ts=int(rng.uniform(2., 8.) / DT),
                dur=int((rng.uniform(2., 5.) if emerg else rng.uniform(.5, 4.)) / DT), a=-mag)


def run_case(ctl, sc, net, rou, seed, lag=.15):
    import traci
    rng = np.random.default_rng(seed)
    cmd = [str(sumo_home() / 'bin' / 'sumo'), '-n', str(net), '-r', str(rou), '--step-length', str(DT),
           '--collision.action', 'warn', '--collision.check-junctions', 'false', '--no-step-log', 'true',
           '--no-warnings', 'true', '--begin', '0']
    traci.start(cmd, label=f'c{seed}')
    con = traci.getConnection(f'c{seed}')
    try:
        con.route.add('r', ['road'])
        v0, h = sc['v0'], sc['h']
        tgt = Inputs(gap_m=0., speed=v0, accel=0., last_cmd=0., lead_speed=v0, time_gap_s=h, brake_limit=DECEL,
                     lead_brake_limit=DECEL, lag_s=lag)
        from traffic.close_follow import target_gap
        gap0 = float(target_gap(tgt))
        pos = [3000. - i * (gap0 + LEN) for i in range(N)]
        ids = [f'car{i}' for i in range(N)]
        for i, vid in enumerate(ids):
            con.vehicle.add(vid, 'r', typeID='ours', departPos=str(pos[i]), departSpeed=str(v0))
            con.vehicle.setSpeedMode(vid, 0)
            con.vehicle.setLaneChangeMode(vid, 0)
        con.simulationStep()
        hist = [np.zeros(N) for _ in range(3)]
        mem_u, mem_age = np.zeros(N), np.full(N, DT)
        u_last, a_last = np.zeros(N), np.zeros(N)
        v_prev = np.array([con.vehicle.getSpeed(i) for i in ids])
        V, G, A = [], [], []
        collided = False
        for t in range(STEPS):
            x = np.array([con.vehicle.getPosition(i)[0] for i in ids])
            v = np.array([con.vehicle.getSpeed(i) for i in ids])
            a = (v - v_prev) / DT
            gap = np.r_[200., x[:-1] - x[1:] - LEN]
            if (gap[1:] <= 0).any() or con.simulation.getCollidingVehiclesNumber() > 0:
                collided = True
            u = np.zeros(N)
            ins = Inputs(gap_m=gap[1:], speed=v[1:], accel=a[1:], last_cmd=u_last[1:], lead_speed=v[:-1],
                         lead_packet_accel=mem_u[1:], lead_packet_age_s=mem_age[1:], time_gap_s=h,
                         brake_limit=DECEL, lead_brake_limit=DECEL, lag_s=lag, place=np.arange(1, N))
            u[1:] = ctl.command(ins, shield=SHIELD)
            u[0] = np.clip(.5 * (v0 - v[0]), -1, 1)
            shock = sc['ts'] <= t < sc['ts'] + sc['dur']
            if shock:
                u[sc['k']] = sc['a']
            u = np.clip(u, -DECEL, 3.)
            for i, vid in enumerate(ids):
                con.vehicle.setSpeed(vid, max(0., v[i] + u[i] * DT))
            hist = [u.copy()] + hist[:-1]
            arrived = hist[sc['delay'] - 1]
            drop = rng.random(N) < sc['loss']
            mem_u = np.where(drop, mem_u, np.r_[0., arrived[:-1]])
            mem_age = np.where(drop, mem_age + DT, sc['delay'] * DT)
            u_last, v_prev = u, v
            V.append(v); G.append(gap); A.append(a)
            con.simulationStep()
        V, G, A = map(np.array, (V, G, A))
    finally:
        con.close()
    out = dict(collided=collided, min_gap=float(G[:, 1:].min()), rms_jerk=float(np.sqrt(((np.diff(A[:, 1:], axis=0) / DT) ** 2).mean())))
    if sc['a'] < 0 and sc['k'] < N - 2:
        drop_v = V[sc['ts'], :] - V[sc['ts']:, :].min(0)
        d = drop_v[sc['k']:]
        if d[0] > .5:
            g = d[1:] / np.maximum(d[:-1], 1e-3)
            out.update(string_gain=float(g.max()), string_stable=bool((g <= 1.02).all()))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--policy', required=True)
    ap.add_argument('--cases', type=int, default=60)
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    os.environ.setdefault('SUMO_HOME', str(sumo_home()))
    d = Path(tempfile.mkdtemp())
    net = build_net(d)
    rng = np.random.default_rng(20261211)
    cases = [scenario(rng) for _ in range(a.cases)]
    ctls = {'RL': CloseFollower.load(a.policy), 'tuned CACC': CloseFollower.cacc()}
    res = {}
    for name, ctl in ctls.items():
        rows = [run_case(ctl, sc, net, d / 'line.rou.xml', 1000 + j) for j, sc in enumerate(cases)]
        sg = [r['string_gain'] for r in rows if 'string_gain' in r]
        emerg = [r for r, sc in zip(rows, cases) if sc['a'] <= -5]
        res[name] = dict(cases=len(rows), collisions=sum(r['collided'] for r in rows),
                         emergency_cases=len(emerg), emergency_collisions=sum(r['collided'] for r in emerg),
                         min_gap_m=min(r['min_gap'] for r in rows), median_case_min_gap=float(np.median([r['min_gap'] for r in rows])),
                         rms_jerk=float(np.mean([r['rms_jerk'] for r in rows])),
                         string_gain_median=float(np.median(sg)) if sg else None,
                         string_stable_share=float(np.mean([r['string_stable'] for r in rows if 'string_stable' in r])) if sg else None)
        print(name, json.dumps(res[name]), flush=True)
    if a.out:
        Path(a.out).write_text(json.dumps(dict(results=res, cases=cases), indent=1))


if __name__ == '__main__':
    main()

"""One LA sandbox run with hivemind cars and the chain-formation layer on or off (traffic/chain_formation.py).

Every car is one of SUMO's own drivers (la_sandbox, `ours=0`); `--share` of them, drawn with the seed, are the
hivemind cars. With `--chain off` the same cars drive with no layer: the no-chaining baseline. Writes
`summary.json` (ChainMetrics.summary plus the run's settings and timing) to `--out`, and with `--record S` the
positions of every car for S seconds from `--record-from` (`frames.npz`, for experiments/chain_formation_video.py).

    python experiments/chain_formation_run.py --share 30 --chain on --seed 1 --out outputs/chain-formation/try
"""
from __future__ import annotations

import argparse
import json
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def run(share, chain, seed, total, minutes, warmup_s, out, record_from=None, record_s=0., settings=None):
    import numpy as np
    from traffic import la_sandbox as S
    from traffic.chain_formation import ChainLayer, ChainMetrics, SCHEMA
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    started = time.time()
    box = S.Sandbox(out / 'scene', total=total, ours=0, seed=seed, workers=0)
    box.restart(total, 0, seed=seed)
    env = box.env
    cars = sorted(env.states)
    hive = sorted(random.Random(f'hive:{seed}').sample(cars, round(share / 100. * len(cars))))
    layer = ChainLayer(env, hive, box.manifest, None if box.routes is None else box.routes['shares'],
                       enabled=chain, settings=settings, seed=seed)
    metrics = ChainMetrics(env, hive, layer, warmup_s=warmup_s)
    steps = int(round((warmup_s + minutes * 60.) / .1))
    frames, roles_code = [], {'looking': 1, 'approaching': 2, 'in_chain': 3, 'leaving': 4}
    hive_set = set(hive)
    setup_s = time.time() - started
    t0 = time.time()
    for k in range(steps):
        box.step()
        layer.tick()
        metrics.tick()
        if record_s and record_from is not None and record_from <= env.time - env.start_time < record_from + record_s:
            rows = []
            v = env.conn.vehicle
            for vid, st in env.states.items():
                role = roles_code[layer.cars[vid]['role']] if vid in hive_set else 0
                if role == 1 and vid in layer.claimed and layer.cars[layer.claimed[vid]]['role'] == 'in_chain':
                    role = 5                                         # leads a chain
                rows.append((st['x'], st['y'], v.getAngle(vid), st['speed'], role, hash(vid) & 0xffff))
            frames.append(np.array(rows, np.float32))
    run_s = time.time() - t0
    summary = dict(schema=SCHEMA, share=share, chain=chain, seed=seed, total=len(cars), hive=len(hive),
                   minutes=minutes, warmup_s=warmup_s, setup_s=round(setup_s, 1), run_s=round(run_s, 1),
                   ms_per_step=round(1000 * run_s / steps, 1), controller=layer.controller.name,
                   settings={k: v for k, v in layer.s.items()}, layer_counts=dict(layer.counts),
                   sumo_collisions_total=int(env.stats.get('collisions', 0)),
                   teleports=int(env.stats.get('teleports', 0)), timeline=metrics.timeline)
    summary.update(metrics.summary())
    (out / 'summary.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    if frames:
        np.savez_compressed(out / 'frames.npz', *frames)
    box.close()
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--share', type=float, required=True, help='hivemind cars, percent of all cars')
    ap.add_argument('--chain', choices=('on', 'off'), default='on')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--total', type=int, default=2000)
    ap.add_argument('--minutes', type=float, default=10.)
    ap.add_argument('--warmup', type=float, default=120.)
    ap.add_argument('--out', required=True)
    ap.add_argument('--record-from', type=float, default=None, help='seconds after the start')
    ap.add_argument('--record', type=float, default=0., help='seconds of positions to keep')
    ap.add_argument('--set', nargs='*', default=[], help='chain_formation SETTINGS overrides, key=value (numbers)')
    a = ap.parse_args()
    settings = {k: float(v) if '.' in v else int(v) for k, v in (x.split('=', 1) for x in a.set)}
    s = run(a.share, a.chain == 'on', a.seed, a.total, a.minutes, a.warmup, a.out, a.record_from, a.record,
            settings)
    print(json.dumps({k: v for k, v in s.items() if k not in ('timeline', 'settings')}, indent=1))


if __name__ == '__main__':
    main()

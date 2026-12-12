"""Record the live scene at several hivemind shares, for the share replay (scripts/build_share_replay.py).

Hudson, December 11, 2026 ("yes add that to the build"): recorded runs at 0%, 50%, 80% and 100% share become the
variants of one OpenUSD variant set, so the demo can switch between real recorded runs at once, side by side with
no sim running, and at 2,000 cars, which the sim cannot run live.

Each share is one run of traffic/live_sumo_hive.LiveSumoHive (the hivemind stack on SUMO's own driver), stepped as
fast as it goes, not paced to the clock. Every run has the same seed, so the same cars start at the same places and
the hivemind cars of a lower share are among those of a higher one (live_sumo_hive.nested). What the runs share
ends there: traffic is chaotic, so after the first minute the same car is somewhere else in each run.

Writes into --out, per share P (three digits, e.g. 050):
    share-P.frames.jsonl.gz   one JSON frame per line, every --every steps of 0.1 s, as the live server sends
                              them: t, cars [id, x, y, z, angle_deg, speed, role, manoeuvre], coop, safety
    share-P.json              the run: seed, cars, share, behaviour, seconds, collisions, teleports, step times

    python experiments/record_share_runs.py --total 2000 --seconds 300 --shares 0 50 80 100 --out outputs/share-replay/la-2000
"""
from __future__ import annotations

import argparse
import gzip
import json
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

FRAME_KEYS = ('t', 'cars', 'present', 'coop', 'safety')


def record(share, out, total, seconds, seed=1, behaviour=None, every=1, warmup_s=0., log=print):
    from traffic.live_sumo_hive import DEFAULT_BEHAVIOUR, LiveSumoHive
    behaviour = DEFAULT_BEHAVIOUR if behaviour is None else behaviour
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    name = f'share-{round(share):03d}'
    started = time.perf_counter()
    scene = LiveSumoHive(out / 'scenes' / name, total=total, share=share, seed=seed, behaviour=behaviour)
    setup_s = time.perf_counter() - started
    steps, warm = int(round(seconds / .1)), int(round(warmup_s / .1))
    step_ms, frames = [], 0
    try:
        for _ in range(warm):
            scene.step()
        t0 = None
        with gzip.open(out / f'{name}.frames.jsonl.gz', 'wt', encoding='utf-8') as f:
            for k in range(steps):
                tick = time.perf_counter()
                scene.step()
                step_ms.append(1000. * (time.perf_counter() - tick))
                if k % every:
                    continue
                frame = scene.frame()
                t0 = frame['t'] if t0 is None else t0
                row = {key: frame.get(key) for key in FRAME_KEYS}
                row['t'] = round(frame['t'] - t0, 2)            # every run's replay starts at 0
                f.write(json.dumps(row, separators=(',', ':')) + '\n')
                frames += 1
                if k and k % 600 == 0:
                    log(f'{name}: {k / 10.:.0f} of {seconds:.0f} s, {statistics.mean(step_ms[-600:]):.0f} ms a step')
        safety = frame.get('safety', {})
        meta = dict(schema='share_replay_run_v01', share=share, seed=seed, total=total, behaviour=behaviour,
                    hive=len(scene.hive), seconds=seconds, warmup_s=warmup_s, every=every, frames=frames,
                    dt=round(.1 * every, 3), setup_s=round(setup_s, 1), run_s=round(sum(step_ms) / 1000., 1),
                    step_ms_mean=round(statistics.mean(step_ms), 1), realtime_factor=round(100. / statistics.mean(step_ms), 2),
                    collisions=int(safety.get('collisions', 0)), teleports=int(safety.get('teleports', 0)),
                    runner='experiments/record_share_runs.py', scene='la-sumo-hive')
    finally:
        scene.close()
    (out / f'{name}.json').write_text(json.dumps(meta, indent=1) + '\n', encoding='utf-8')
    log(f'{name}: {frames} frames, {meta["collisions"]} collisions, {meta["realtime_factor"]}x real time')
    return meta


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--shares', nargs='+', type=float, default=[0., 50., 80., 100.])
    ap.add_argument('--total', type=int, default=600)
    ap.add_argument('--seconds', type=float, default=300., help='simulated seconds recorded per share')
    ap.add_argument('--warmup', type=float, default=0., help='simulated seconds run before recording starts')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--behaviour', default=None, help='module:Class (default traffic.sumo_hive:IntentAhead) or none')
    ap.add_argument('--every', type=int, default=2,
                    help='keep every n-th 0.1 s step (2: 5 frames a second; the replay interpolates between them)')
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    for share in a.shares:
        record(share, a.out, a.total, a.seconds, a.seed, a.behaviour, a.every, a.warmup)


if __name__ == '__main__':
    main()

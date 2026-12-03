"""Hive-mind MAPPO plan v01, Phase 4: the input of a 3D video of one saved episode.

The 3D video is a **kinematic replay**: scripts/render_i110_merge_replay.py places every car on the 3D road at the
pose SUMO recorded, one frame per 0.1 s. Nothing is driven by physics, and the video must say so.

The benchmark's saved episodes hold no poses, so the episode is run once more with the environment's recording
switched on (experiments/run_highway_flow_rl_v05.episode, record=True), in this process, with the pool's own
episode function. That re-run is not a result and is not charged: it must give the trace the benchmark saved for
the row (`--expect`), and this runner refuses a row set with "held-out" in its name, so no held-out row is run a
second time. It refuses to start while a charged run holds the study's lock.

Usage (with .venv-traffic's Python, from this worktree):
    python experiments/hivemind_video.py --row-set hivemind-p1 --row 3 --driver rule:hivemind-v04 \
        --expect <trace sha from the benchmark step> --name v04-row-3 --out outputs/hivemind-mappo/video-01
It writes <out>/isaac-input/<name>/{recording.json, network.net.xml} and <out>/<name>.json (what was run and
whether the trace matched). The renderer is then run with Isaac Sim's own Python.
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCHEMA = 'hivemind_video_input_v01'


def record(row_set, row, driver, out, expect=None, name=None):
    """Run one episode with recording on and stage it for the renderer; returns the summary it writes."""
    from experiments import hivemind_benchmark as B
    from experiments import hivemind_check as K
    from experiments import hivemind_pool                     # noqa: F401  (registers the drivers and row sets)
    from experiments import v15_pool as P
    if 'held-out' in row_set:
        raise ValueError('A held-out row is not run a second time, for a video or anything else')
    if K.lock_path().exists():
        raise RuntimeError('A charged run holds the study lock; wait for it to end')
    out = Path(out).resolve()
    name = name or f'{driver.split(":")[-1]}-row-{row}'
    (out / 'policies').mkdir(parents=True, exist_ok=True)
    weights = B.policy_file(driver)
    if weights is not None:
        shutil.copyfile(weights, out / 'policies' / weights.name)
    if P.set_priority('below_normal') != 'below_normal':
        raise RuntimeError('This process does not run at below-normal priority')
    started = time.perf_counter()
    P._worker_setup('libsumo', B.ROUND_INDEX, str(out / 'policies'))
    base = P._W['base']
    original = base.episode
    base.episode = lambda *args, **kwargs: original(*args, **dict(kwargs, record=True))
    try:
        result = P._execute(P.Task(row_set, row, driver, run='hivemind-video'), name, out)
    finally:
        base.episode = original
    directory = Path(result['directory'])
    recording = directory / 'recording.json'
    networks = sorted(directory.glob('episode-*/network.net.xml'))
    if not recording.is_file() or len(networks) != 1:
        raise FileNotFoundError(f'{directory} holds no recording, or not exactly one road file')
    staged = out / 'isaac-input' / name
    staged.mkdir(parents=True, exist_ok=True)
    data = json.loads(recording.read_text(encoding='utf-8'))
    data.update(controller=driver, policy_mode='SUMO episode replayed kinematically; no physics')
    (staged / 'recording.json').write_text(json.dumps(data), encoding='utf-8')
    shutil.copyfile(networks[0], staged / 'network.net.xml')
    summary = dict(schema=SCHEMA, row_set=row_set, row=row, driver=driver, case=result['fields']['case'],
                   seed=result['fields']['seed'], trace_sha=result['trace_sha'], expected_trace_sha=expect,
                   same_trace_as_benchmark=None if expect is None else result['trace_sha'] == expect,
                   decisions=result['decisions'], simulated_seconds=result['simulated_seconds'],
                   clock_seconds=round(time.perf_counter() - started, 1), charged=False, staged=str(staged),
                   episode=str(directory), events=result['events'], passed_recorded_gates=result['passed'],
                   failures=result['failures'], frames=len(data.get('frames') or data.get('steps') or []),
                   kind='kinematic replay input (SUMO poses); not physics')
    (out / f'{name}.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    if expect is not None and not summary['same_trace_as_benchmark']:
        raise ValueError(f'The re-run\'s trace {result["trace_sha"]} is not the benchmark\'s {expect}')
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--row-set', required=True)
    parser.add_argument('--row', type=int, required=True)
    parser.add_argument('--driver', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--expect', help='the trace sha the benchmark saved for this row and driver')
    parser.add_argument('--name')
    args = parser.parse_args(argv)
    print(json.dumps(record(args.row_set, args.row, args.driver, args.out, args.expect, args.name), indent=1))


if __name__ == '__main__':
    main()

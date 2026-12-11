"""Do moving stop-and-go waves form in the LA sandbox, and what would make them? (December 11, 2026)

The user: "do waves not generate over time with larger densities?" Every SUMO car in the sandbox is IDM with no
noise (IDM has no dawdling; sigma is 0 anyway), acts every 0.1 s (no reaction time) and accelerates at 2.2 to 3.0
m/s^2 x 0.8-1.2. That is a string-stable driver: a disturbance shrinks as it passes back along a line of cars.

Layers (experiments/goal_legs_run.py --share 0 --behaviour experiments.sumo_wave_probe:<Class>), all metered and all
applied to EVERY car, so they are baseline changes to look at, not hivemind behaviour:
  Plain      nothing changed
  React      every car acts every 0.5 s (SUMO's actionStepLength): a reaction time
  Soft       every car's acceleration halved and its comfortable braking set to 2 m/s^2 (IDM's b)
  ReactSoft  both

`python experiments/sumo_wave_probe.py analyze <run dir> ...` reads samples.csv.gz (every car, every second) and
prints, per run: how much of the road-time is slow, how many slow episodes there are (a 100 m bin of one lane goes
slow and recovers within 2 minutes), and how many of them travel upstream (the bin behind goes slow 5 to 60 s later,
three bins in a row: a moving wave), by 5-minute window.
"""
from __future__ import annotations

import collections
import csv
import gzip
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

SLOW_M_S = 11.           # a bin is slow under this mean speed (about 25 mph) ...
FAST_M_S = 17.           # ... and has recovered over this (about 38 mph)
BIN_M, CELL_S = 100., 5.


def _layer(react=None, soft=False):
    from traffic import sumo_wave as W

    class Probe(W.Off):
        name = f'probe-react{react}-soft{int(soft)}'

        def __init__(self, env, legs, seed):
            super().__init__(env, legs, seed)
            v = env.conn.vehicle
            for car in v.getIDList():
                if react:
                    v.setActionStepLength(car, react, False)
                if soft:
                    v.setAccel(car, .5 * v.getAccel(car))
                    v.setDecel(car, 2.)
    return Probe


Plain, React, Soft, ReactSoft = _layer(), _layer(react=.5), _layer(soft=True), _layer(react=.5, soft=True)


def analyze(path, warmup_s=120.):
    cells = collections.defaultdict(lambda: [0., 0])            # (edge, lane, bin, time cell) -> [speed sum, n]
    with gzip.open(Path(path) / 'samples.csv.gz', 'rt', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            t = float(row['t'])
            if t < warmup_s or row['edge'].startswith(':') or not row['edge']:
                continue
            c = cells[(row['edge'], row['lane'], int(float(row['pos']) // BIN_M), int((t - warmup_s) // CELL_S))]
            c[0] += float(row['speed'])
            c[1] += 1
    series = collections.defaultdict(dict)                      # (edge, lane, bin) -> {time cell: mean speed}
    for (edge, lane, b, k), (total, n) in cells.items():
        series[(edge, lane, b)][k] = total / n
    last = max(k for s in series.values() for k in s)
    # a bin counts only where traffic is normally fast: its median speed is over FAST_M_S (ramps, curves and the
    # standing queues at the fixed bottlenecks are left out)
    episodes = {}                                               # (edge, lane, bin) -> [(start cell, end cell)]
    slow_cells = seen_cells = fixed_slow = 0
    for key, s in series.items():
        speeds = sorted(s.values())
        seen_cells += len(s)
        slow_cells += sum(v < SLOW_M_S for v in speeds)
        if speeds[len(speeds) // 2] < FAST_M_S:
            fixed_slow += sum(v < SLOW_M_S for v in speeds)
            continue
        out, start = [], None
        for k in sorted(s):
            v = s[k]
            if start is None and v < SLOW_M_S:
                start = k
            elif start is not None and v > FAST_M_S:
                if (k - start) * CELL_S <= 120.:
                    out.append((start, k))
                start = None
        if out:
            episodes[key] = out
    windows = collections.Counter()
    moving = collections.Counter()
    for (edge, lane, b), eps in episodes.items():
        for start, _end in eps:
            w = int(start * CELL_S // 300.)
            windows[w] += 1
            # upstream: bins b-1, b-2, b-3 of the same lane each go slow 5 to 60 s after the one ahead of it
            at, ok = start, True
            for back in (1, 2, 3):
                nxt = [s0 for s0, _ in episodes.get((edge, lane, b - back), ()) if 1 <= s0 - at <= 12]
                if not nxt:
                    ok = False
                    break
                at = min(nxt)
            moving[w] += ok
    n_w = int(last * CELL_S // 300.) + 1
    return dict(run=str(path), minutes=round((last + 1) * CELL_S / 60., 1), bin_time_cells=seen_cells,
                slow_share=round(slow_cells / max(seen_cells, 1), 4),
                slow_share_at_fixed_spots=round(fixed_slow / max(seen_cells, 1), 4),
                episodes=sum(windows.values()), moving_wave_fronts=sum(moving.values()),
                episodes_by_5min=[windows.get(w, 0) for w in range(n_w)],
                moving_by_5min=[moving.get(w, 0) for w in range(n_w)])


if __name__ == '__main__':
    if len(sys.argv) > 2 and sys.argv[1] == 'analyze':
        for p in sys.argv[2:]:
            print(json.dumps(analyze(p)))
    else:
        print(__doc__)

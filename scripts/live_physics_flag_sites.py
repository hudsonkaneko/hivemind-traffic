"""Where the live physics cars' realization flags and wheel lifts sit on the Adams corridor (from physics-cars.jsonl).

Reads one run's per-car log (traffic/live_physics.LivePhysicsLoop writes <out>/corridor/physics-cars.jsonl; these are
PhysX cars, every other car SUMO) and places every decision on the corridor by its chassis position: s from J (the
merge way's first vertex) along the mainline's middle lane, or along the on-ramp when the car is nearer the ramp.
Each flag is put at a site: just after a (re)spawn (the first SPAWN_DECISIONS decisions of a car after a gap), near a
slope break of the model as built (a vertex whose grade changes by 1% or more; within SITE_M of it), or elsewhere.
Breaks are read from the original lane graph, so a run on the rounded road is placed at the same sites.

usage (traffic python): python scripts/live_physics_flag_sites.py outputs/live-physics/<run>/corridor/physics-cars.jsonl
"""
from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from traffic import smooth_road as S  # noqa: E402

SPAWN_DECISIONS = 3
SITE_M = 10.
BIN_M = 10.
WINDOW = (-460., 427.)


class Stations:
    def __init__(self, graph):
        main, ramp = S.corridor_profile(graph), S.ramp_profile(graph)
        self.lines = [('main', main['points'][:, :2], main['s']), ('ramp', ramp['points'][:, :2], ramp['s'])]
        self.breaks = [b for b in S.vertex_steps(main['s'], main['points'][:, 2], S.BREAK_PCT)
                       if WINDOW[0] <= b['s'] <= WINDOW[1]]

    def place(self, x, y):
        best = None
        for name, xy, s in self.lines:
            a, d = xy[:-1], xy[1:] - xy[:-1]
            n = np.maximum((d ** 2).sum(1), 1e-12)
            q = np.array([x, y])
            u = np.clip(((q - a) * d).sum(1) / n, 0., 1.)
            dist = np.hypot(*(q - a - u[:, None] * d).T)
            i = int(np.argmin(dist))
            if best is None or dist[i] < best[2] - 1e-9:
                best = (name, float(s[i] + u[i] * (s[i + 1] - s[i])), float(dist[i]))
        return best


def analyse(path, graph=None):
    graph = graph or json.loads((S.MODEL_DIR / 'lanegraph.json').read_text(encoding='utf-8'))
    st = Stations(graph)
    rows = [json.loads(line) for line in Path(path).read_text(encoding='utf-8').splitlines()]
    cars = [r for r in rows if 'agent' in r]
    last, sites, bins, lift_sites, speeds = {}, Counter(), Counter(), Counter(), {}
    lifts, flags = [], 0
    for r in cars:
        agent, t = r['agent'], r['t']
        prev = last.get(agent)
        n = 0 if prev is None or t - prev[0] > .15 else prev[1] + 1
        last[agent] = (t, n)
        if not (r['flag'] or not all(r['on_ground'])):
            continue
        line, s, off = st.place(*r['chassis'][:2])
        near = min(st.breaks, key=lambda b: abs(b['s'] - s)) if st.breaks else None
        if n < SPAWN_DECISIONS:
            site = 'spawn'
        elif near is not None and abs(near['s'] - s) <= SITE_M:
            site = f"break {near['s']:+.1f} m ({near['step_pct']:+.2f}%)"
        else:
            site = 'elsewhere'
        if r['flag']:
            flags += 1
            sites[site] += 1
            b = f'{line} {int(np.floor(s / BIN_M) * BIN_M):+d}'
            bins[b] += 1
            speeds.setdefault(b, []).append(r['speed'])
        if not all(r['on_ground']):
            lift_sites[site] += 1
            lifts.append(dict(t=r['t'], agent=agent, line=line, s=round(s, 1), speed=r['speed'], on_ground=r['on_ground'],
                              flag=r['flag']))
    return dict(log=str(path), decisions=len(cars), flags=flags, flag_share=round(flags / len(cars), 4) if cars else None,
                breaks=[dict(s=round(b['s'], 1), step_pct=round(b['step_pct'], 2)) for b in st.breaks],
                flags_by_site=dict(sites.most_common()),
                flags_by_10m=[dict(bin=k, flags=v, mean_speed=round(float(np.mean(speeds[k])), 1))
                              for k, v in bins.most_common(25)],
                wheel_off_decisions=len(lifts), wheel_off_by_site=dict(lift_sites.most_common()), wheel_off=lifts[:40])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', type=Path, nargs='+')
    parser.add_argument('--json', type=Path, default=None, help='also write the result here')
    args = parser.parse_args(argv)
    out = [analyse(p) for p in args.logs]
    text = json.dumps(out if len(out) > 1 else out[0], indent=1)
    if args.json:
        args.json.write_text(text, encoding='utf-8')
    print(text)


if __name__ == '__main__':
    main()

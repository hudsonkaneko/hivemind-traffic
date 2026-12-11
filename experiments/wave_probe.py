"""Do stop-and-go waves move through a run? Read a run's samples.csv.gz (traffic/goal_legs.py: t, car, edge, lane,
pos, speed) and say, on the model's long roads, how much slow traffic there is and whether it stands at one place
(a queue before a bottleneck) or travels upstream against the traffic (a wave: measured ones travel at about
-15 to -20 km/h).

    python experiments/wave_probe.py outputs/driver-traits/n1400-v2 [--png out.png] [--from-s 120]

Method. On every lane of every road at least `--min-road` m long: mean speed in cells of `--dx` m by one sample
interval. A cell is slow under `--slow` m/s. Slow cells that touch (in time or along the road) are one patch. A patch
that lasts at least `--min-s` seconds gets a line through its centre along the road against time: slope under
-`--move` m/s and at least `--travel` m covered is a moving wave, otherwise it is standing. Also, for every car on
every road: stop-and-go cycles (speed under 5 m/s, then over 15 m/s again). One number does not settle whether a run
"has waves": read the picture too.
"""
from __future__ import annotations

import argparse
import csv
import gzip
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
NETWORK = ROOT / 'outputs/live-loop/la-sandbox-net-01/network.net.xml'


def road_lengths(network=NETWORK):
    import xml.etree.ElementTree as ET
    out = {}
    for edge in ET.parse(network).getroot().iter('edge'):
        if edge.get('function') == 'internal':
            continue
        out[edge.get('id')] = max(float(lane.get('length')) for lane in edge.iter('lane'))
    return out


def probe(run, from_s=120., dx=50., slow=13., min_s=20., move=1., travel=200., min_road=1000., png=None):
    from scipy import ndimage
    run = Path(run)
    lengths = {e: l for e, l in road_lengths().items() if l >= min_road}
    cells = defaultdict(lambda: [0., 0])          # (edge, lane, ti, xi) -> [sum speed, n]
    cars = {}                                     # car -> [state, cycles]
    times, total, slow_n, speed_sum = set(), 0, 0, 0.
    points = defaultdict(list)
    with gzip.open(run / 'samples.csv.gz', 'rt', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            t = float(row['t'])
            if t < from_s:
                continue
            v = float(row['speed'])
            times.add(t)
            total += 1
            speed_sum += v
            slow_n += v < slow
            c = cars.setdefault(row['car'], [0, 0])
            if v < 5.:
                c[0] = 1
            elif v > 15. and c[0]:
                c[0], c[1] = 0, c[1] + 1
            if row['edge'] in lengths:
                cell = cells[(row['edge'], int(row['lane']), t, int(float(row['pos']) // dx))]
                cell[0] += v
                cell[1] += 1
                if png:
                    points[(row['edge'], int(row['lane']))].append((t, float(row['pos']), v))
    ts = sorted(times)
    dt = (ts[-1] - ts[0]) / max(len(ts) - 1, 1)
    index = {t: i for i, t in enumerate(ts)}
    grids = {}
    for (edge, lane, t, xi), (s, n) in cells.items():
        g = grids.get((edge, lane))
        if g is None:
            g = grids[(edge, lane)] = np.full((len(ts), int(lengths[edge] // dx) + 1), np.nan)
        g[index[t], xi] = s / n
    patches = []
    for (edge, lane), g in sorted(grids.items()):
        labels, count = ndimage.label(np.nan_to_num(g, nan=99.) < slow, structure=np.ones((3, 3)))
        for k in range(1, count + 1):
            ti, xi = np.nonzero(labels == k)
            steps = np.unique(ti)
            seconds = (steps[-1] - steps[0] + 1) * dt
            if seconds < min_s or len(ti) < 6:
                continue
            centre = np.array([xi[ti == s].mean() for s in steps]) * dx
            slope = float(np.polyfit(steps * dt, centre, 1)[0]) if len(steps) > 1 else 0.
            covered = abs(slope) * seconds
            patches.append(dict(edge=edge, lane=lane, start_s=round(ts[steps[0]], 1), seconds=round(seconds, 1),
                                cells=int(len(ti)), slope_m_s=round(slope, 2),
                                moving=bool(slope <= -move and covered >= travel)))
    moving = [p for p in patches if p['moving']]
    standing = [p for p in patches if not p['moving']]
    hours = total * dt / 3600.
    out = dict(run=str(run), from_s=from_s, sample_s=round(dt, 2), cars=len(cars), car_hours=round(hours, 1),
               mean_speed_mph=round(speed_sum / max(total, 1) * 2.23694, 1),
               slow_share=round(slow_n / max(total, 1), 4),
               stop_go_cycles_per_car_hour=round(sum(c[1] for c in cars.values()) / max(hours, 1e-9), 2),
               long_roads=sorted(lengths), slow_patches=len(patches), moving_waves=len(moving),
               moving_cells=sum(p['cells'] for p in moving), standing_cells=sum(p['cells'] for p in standing),
               moving_share_of_slow_cells=round(sum(p['cells'] for p in moving) / max(sum(p['cells'] for p in patches), 1), 3),
               wave_speed_km_h_median=round(float(np.median([p['slope_m_s'] for p in moving])) * 3.6, 1) if moving else None,
               wave_seconds_median=round(float(np.median([p['seconds'] for p in moving])), 1) if moving else None,
               patches=sorted(patches, key=lambda p: -p['cells'])[:40])
    if png:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        roads = sorted(lengths, key=lambda e: -lengths[e])[:4]
        fig, axes = plt.subplots(len(roads), 1, figsize=(13, 3.4 * len(roads)), squeeze=False)
        for ax, edge in zip(axes[:, 0], roads):
            lane = max(range(8), key=lambda l: sum(v < slow for _, _, v in points.get((edge, l), ())))
            p = np.array(points.get((edge, lane), [(0, 0, 0)]))
            sc = ax.scatter(p[:, 0] / 60., p[:, 1], c=p[:, 2] * 2.23694, s=1.2, cmap='RdYlGn', vmin=0, vmax=65)
            ax.set_ylabel(f'{edge} lane {lane}\nposition (m)')
            fig.colorbar(sc, ax=ax, label='mph')
        axes[-1, 0].set_xlabel('minutes')
        fig.suptitle(f'{run.name}: every sampled car on the four longest roads (their slowest lane)')
        fig.tight_layout()
        fig.savefig(png, dpi=110)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--from-s', type=float, default=120.)
    ap.add_argument('--dx', type=float, default=50.)
    ap.add_argument('--slow', type=float, default=13.)
    ap.add_argument('--min-s', type=float, default=20.)
    ap.add_argument('--move', type=float, default=1.)
    ap.add_argument('--travel', type=float, default=200.)
    ap.add_argument('--min-road', type=float, default=1000.)
    ap.add_argument('--png', default=None)
    a = ap.parse_args()
    out = probe(a.run, a.from_s, a.dx, a.slow, a.min_s, a.move, a.travel, a.min_road, a.png)
    (Path(a.run) / 'wave_probe.json').write_text(json.dumps(out, indent=1) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in out.items() if k != 'patches'}, indent=1))


if __name__ == '__main__':
    main()

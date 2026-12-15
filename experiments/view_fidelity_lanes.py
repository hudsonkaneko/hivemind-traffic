"""Second part of the view fidelity check: are cars drawn in the model's painted lanes, and do any two drawn car
bodies overlap (also across lanes, during lane changes)?

  lane offset  distance from the drawn car's middle to the nearest centreline of the LA model's lanes
               (highway_usd/la_10_110/lanegraph.json, the lanes the road paint is drawn from), on the same level
  overlap      two cars' footprints (SUMO length, 1.9 m wide, nose at SUMO's position) that intersect in a frame

    python experiments/view_fidelity_lanes.py --total 1000 --seconds 60 --out outputs/view-fidelity-lanes
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.view_fidelity_probe import V5, pct   # noqa: E402

WIDTH = 1.9


class Centrelines:
    def __init__(self, path=ROOT / 'highway_usd/la_10_110/lanegraph.json', step=.5, cell=4.):
        graph = json.loads(Path(path).read_text(encoding='utf-8'))
        pts, ids = [], []
        for lane in graph['lanes']:
            p = np.asarray(lane['pts'], float)
            for a, b in zip(p[:-1], p[1:]):
                n = max(1, int(math.ceil(math.hypot(*(b[:2] - a[:2])) / step)))
                seg = a + (b - a) * (np.arange(n)[:, None] / n)
                pts.append(seg)
                ids += [lane['id']] * n
        self.p, self.ids, self.cell = np.vstack(pts), ids, cell
        self.grid = collections.defaultdict(list)
        for i, (x, y) in enumerate(np.floor(self.p[:, :2] / cell).astype(int)):
            self.grid[(x, y)].append(i)

    def nearest(self, x, y, z, reach=6.):
        gx, gy, best = int(math.floor(x / self.cell)), int(math.floor(y / self.cell)), (None, None)
        r = int(math.ceil(reach / self.cell))
        for i in (j for dx in range(-r, r + 1) for dy in range(-r, r + 1) for j in self.grid.get((gx + dx, gy + dy), ())):
            q = self.p[i]
            if abs(q[2] - z) > 2.5:
                continue
            d = math.hypot(q[0] - x, q[1] - y)
            if d <= reach and (best[0] is None or d < best[0]):
                best = (d, self.ids[i])
        return best


def corners(x, y, ang, length):
    yaw = math.radians(90. - ang)
    d, n = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
    f, b = np.array([x, y]), np.array([x, y]) - d * length
    return np.array([f + n * WIDTH / 2, f - n * WIDTH / 2, b - n * WIDTH / 2, b + n * WIDTH / 2])


def overlap(p, q):
    for poly in (p, q):
        for i in range(4):
            e = poly[(i + 1) % 4] - poly[i]
            axis = np.array([-e[1], e[0]])
            a, b = p @ axis, q @ axis
            if a.max() <= b.min() + 1e-6 or b.max() <= a.min() + 1e-6:
                return False
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--total', type=int, default=1000)
    ap.add_argument('--share', type=float, default=80.)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--warm', type=float, default=60.)
    ap.add_argument('--seconds', type=float, default=60.)
    ap.add_argument('--every', type=int, default=5)
    ap.add_argument('--out', default='outputs/view-fidelity-lanes')
    a = ap.parse_args()
    out = ROOT / a.out
    out.mkdir(parents=True, exist_ok=True)
    from traffic.live_sumo_hive import LiveSumoHive
    lines = Centrelines()
    scene = LiveSumoHive(str(out / 'scene'), total=a.total, share=a.share, seed=a.seed, behaviour=V5)
    v = scene.box.env.conn.vehicle
    for _ in range(int(a.warm / .1)):
        scene.step()
    offs, by_edge, far, hits, checked, pairs = [], collections.defaultdict(list), 0, [], 0, 0
    for k in range(int(a.seconds / .1)):
        scene.step()
        if k % a.every:
            continue
        f = scene.frame()
        cars = f['cars']
        length = {c[0]: v.getLength(c[0]) for c in cars}
        for c in cars:
            yaw = math.radians(90. - c[4])
            mx, my = c[1] - length[c[0]] / 2 * math.cos(yaw), c[2] - length[c[0]] / 2 * math.sin(yaw)
            d, _ = lines.nearest(mx, my, c[3])
            checked += 1
            if d is None:
                far += 1
                continue
            offs.append(d)
            by_edge[v.getRoadID(c[0])].append(d)
        grid = collections.defaultdict(list)
        for c in cars:
            grid[(int(c[1] // 8), int(c[2] // 8))].append(c)
        for c in cars:
            gx, gy = int(c[1] // 8), int(c[2] // 8)
            pc = None
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for o in grid.get((gx + dx, gy + dy), ()):
                        if o[0] <= c[0] or abs(o[3] - c[3]) > 2.5 or math.hypot(o[1] - c[1], o[2] - c[2]) > 7.:
                            continue
                        pairs += 1
                        pc = corners(c[1], c[2], c[4], length[c[0]]) if pc is None else pc
                        if overlap(pc, corners(o[1], o[2], o[4], length[o[0]])):
                            hits.append((f['t'], c[0], o[0], v.getLaneID(c[0]), v.getLaneID(o[0]),
                                         round(v.getLateralLanePosition(c[0]), 2), round(v.getLateralLanePosition(o[0]), 2)))
    offs = np.asarray(offs)
    edges = sorted(((round(float(np.median(d)), 2), e, len(d)) for e, d in by_edge.items() if len(d) >= 20), reverse=True)
    report = dict(checked=checked, no_model_lane_within_6m=far,
                  offset_m=dict(p50=pct(offs, 50), p90=pct(offs, 90), p95=pct(offs, 95), p99=pct(offs, 99),
                                over_1m_share=round(float((offs > 1.).mean()), 4),
                                over_1_5m_share=round(float((offs > 1.5).mean()), 4)),
                  worst_edges_median_offset=edges[:15],
                  overlap=dict(pairs_checked=pairs, overlapping=len(hits),
                               lane_pairs=collections.Counter((h[3], h[4]) for h in hits).most_common(10),
                               examples=hits[:15]),
                  safety=f['safety'])
    (out / 'report.json').write_text(json.dumps(report, indent=1))
    print(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()

"""The LA model's road surface height under a car, for drawing SUMO's cars on the model's decks.

Why: SUMO holds a junction at one height (its node's), so on a long junction such as the Adams ramp merge (a
43 m internal lane at 5.56 m) cars are drawn up to about 1.5 m above or 1.9 m below the model's road, which slopes
there (measured on the live scene, December 4, 2026). The model's lane graph (`highway_usd/la_10_110/lanegraph.json`)
holds every lane's centreline in 3D; this resamples it to points every `STEP_M` and, for any car, returns the
height of the nearest centreline point within `REACH_M` horizontally. Where decks stack, it takes the deck nearest
SUMO's own height for that car, so a car never jumps to another level.

Vectorised: one call places every car of a frame. A car with no lane point within reach keeps SUMO's height.
This changes only what is drawn; SUMO's own state is untouched.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
LANEGRAPH = ROOT / 'highway_usd/la_10_110/lanegraph.json'
STEP_M = .5
CELL_M = 4.
REACH_M = 3.
LEVEL_WEIGHT = 1.      # metres of horizontal distance one metre of height difference counts as


class RoadSurface:
    def __init__(self, path=LANEGRAPH, step_m=STEP_M, cell_m=CELL_M):
        graph = json.loads(Path(path).read_text(encoding='utf-8'))
        chunks = []
        for lane in graph['lanes']:
            p = np.asarray(lane['pts'], float)
            if len(p) < 2:
                continue
            for a, b in zip(p[:-1], p[1:]):
                n = max(1, int(np.ceil(np.hypot(*(b[:2] - a[:2])) / step_m)))
                chunks.append(a + (b - a) * (np.arange(n)[:, None] / n))
            chunks.append(p[-1:])
        pts = np.vstack(chunks)
        self.cell = float(cell_m)
        ij = np.floor(pts[:, :2] / self.cell).astype(np.int64)
        self.offset = ij.min(0) - 1
        ij -= self.offset
        self.shape = ij.max(0) + 2
        key = ij[:, 0] * self.shape[1] + ij[:, 1]
        order = np.argsort(key, kind='stable')
        self.pts, key = pts[order], key[order]
        self.start = np.searchsorted(key, np.arange(self.shape[0] * self.shape[1]))
        self.end = np.searchsorted(key, np.arange(self.shape[0] * self.shape[1]), side='right')
        self.count = len(self.pts)

    def height(self, x, y, z_hint, reach=REACH_M):
        """Arrays in, an array of road heights out (SUMO's `z_hint` where no lane point is within `reach`)."""
        x, y, z_hint = (np.asarray(v, float).reshape(-1) for v in (x, y, z_hint))
        out = z_hint.copy()
        if not len(x):
            return out
        ij = np.floor(np.stack([x, y], 1) / self.cell).astype(np.int64) - self.offset
        best = np.full(len(x), np.inf)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                i, j = ij[:, 0] + di, ij[:, 1] + dj
                ok = (i >= 0) & (j >= 0) & (i < self.shape[0]) & (j < self.shape[1])
                k = np.where(ok, i * self.shape[1] + j, 0)
                s, e = np.where(ok, self.start[k], 0), np.where(ok, self.end[k], 0)
                n = e - s
                if not n.max(initial=0):
                    continue
                cars = np.repeat(np.arange(len(x)), n)
                idx = np.repeat(s - np.cumsum(n) + n, n) + np.arange(int(n.sum()))
                p = self.pts[idx]
                dh = np.hypot(p[:, 0] - x[cars], p[:, 1] - y[cars])
                score = np.where(dh <= reach, dh + LEVEL_WEIGHT * np.abs(p[:, 2] - z_hint[cars]), np.inf)
                # the best candidate per car in this cell
                order = np.lexsort((score, cars))
                first = np.ones(len(order), bool)
                first[1:] = cars[order][1:] != cars[order][:-1]
                c, sc, z = cars[order][first], score[order][first], p[order][first][:, 2]
                better = sc < best[c]
                best[c[better]] = sc[better]
                out[c[better]] = z[better]
        return out

    def pose(self, x, y, z_hint, yaw_rad, half_length=2.25, reach=REACH_M):
        """Height under the car's middle and its pitch from the surface under its front and rear."""
        x, y, z_hint, yaw = (np.asarray(v, float).reshape(-1) for v in (x, y, z_hint, yaw_rad))
        c, s = np.cos(yaw), np.sin(yaw)
        zf = self.height(x + half_length * c, y + half_length * s, z_hint, reach)
        zr = self.height(x - half_length * c, y - half_length * s, z_hint, reach)
        return (zf + zr) / 2, np.arctan2(zf - zr, 2 * half_length)

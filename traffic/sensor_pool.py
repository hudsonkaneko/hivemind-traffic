"""The cheap sensor's sweep (traffic/sensor_model.py `scan`) split over worker processes.

December 4, 2026: with every car on the whole LA model sensing (about 2,000 cars), one process sweeps in about
58 ms per 0.1 s step (sensor_model v02; v01 took about 120 ms). Threads help little: most of the sweep is many
short NumPy operations, and the interpreter lock is held between them. Processes do not share that lock. The cars'
poses are small (seven numbers a car), and so is what comes back (one row per seen pair), so sending them costs
little next to the sweep.

    with SweepPool(4) as pool:
        sweep = pool.scan(x, y, z, yaw, length, width)          # the same answer as sensor_model.scan

The sensing cars are split into contiguous groups in index order, one per worker; `scan` sorts its output by
sensing car and then seen car, so joining the groups gives exactly the one-process answer. The pool keeps its
processes between calls: start it once, not every step. Windows starts a process in about a second.
"""
from __future__ import annotations

import multiprocessing

import numpy as np

from traffic import sensor_model as S


def _group(args):
    x, y, z, yaw, length, width, egos, settings, height, sectors = args
    return S.scan(x, y, z, yaw, length, width, egos=egos, settings=settings, height=height, sectors=sectors)


class SweepPool:
    """`scan` over worker processes. `workers`: how many (the project's rule: at most 8)."""

    def __init__(self, workers=4):
        self.workers = int(workers)
        if not 1 <= self.workers <= 8:
            raise ValueError('workers must be 1 to 8')
        self._pool = multiprocessing.get_context('spawn').Pool(self.workers) if self.workers > 1 else None

    def scan(self, x, y, z, yaw, length, width, egos=None, settings=None, height=None, sectors=None):
        """As sensor_model.scan, with the same answer."""
        n = len(x)
        egos_sorted = np.unique(np.arange(n) if egos is None else np.asarray(egos, int))
        if self._pool is None or len(egos_sorted) < 2 * self.workers:
            return S.scan(x, y, z, yaw, length, width, egos=egos_sorted, settings=settings, height=height,
                          sectors=sectors)
        arrays = tuple(np.asarray(a, float) for a in (x, y, z, yaw, length, width))
        height = None if height is None else np.asarray(height, float)
        jobs = [arrays + (g, settings, height, sectors) for g in np.array_split(egos_sorted, self.workers)]
        parts = self._pool.map(_group, jobs, chunksize=1)
        out = {k: np.concatenate([p[k] for p in parts]) for k in parts[0] if k not in ('rays', 'sector_egos')}
        out['rays'] = int(sum(p['rays'] for p in parts))
        if sectors is not None:
            out['sector_egos'] = egos_sorted
        return out

    def close(self):
        if self._pool is not None:
            self._pool.close()
            self._pool.join()
            self._pool = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

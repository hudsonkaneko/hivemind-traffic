"""The integration stack, live: one share-sweep cell (experiments/share_sweep.Cell) with no end, behind the interface
of experiments/live_traffic_server.py, so the Isaac Sim viewer (scripts/live_isaac_viewer.py) draws it.

    --scene la-integrated

The cell is set up exactly as `share_sweep.py cell` sets one up: the same placement and nested choice of hivemind
cars, the arm (`hive` by default), the route layer and the cooperation layer (share_sweep.COOP), goal legs, the
softer following bound the route layer installs, the safety counts and quiet mode. Only the per-leg burden is left
out (it only reads; `measure=False`). Goal legs go on for ever (each car draws its next goal at the end of a leg).

A frame is the sandbox's (traffic/la_sandbox.Sandbox.frame) with each car's role in place of its 0/1 policy flag:
0 a SUMO car, 1 a hivemind car, 2 a hivemind car asking for a gap, 3 a hivemind car opening a gap for one
(traffic/intent_coop: `layer.jobs` and `layer.helping`). The viewer draws the four in their own colours.

Settings from the window: `share` (percent of all cars), `ours` (a number of hivemind cars, as a share of the
total) and `total` each start a new scene with the same seed, as a new sweep cell would.
"""
from __future__ import annotations

from pathlib import Path

DEFAULT_SHARE = 50.


class LiveCell:
    def __init__(self, out, total=600, ours=None, seed=1, share=None, arm='hive', workers=0):
        self.out, self.seed, self.arm, self.workers = Path(out), int(seed), arm, int(workers)
        self.scene, self.cell = 0, None
        if share is None:
            share = DEFAULT_SHARE if ours is None else 100. * ours / max(int(total), 1)
        self.start(int(total), float(share))

    # -- the scene -------------------------------------------------------------------------------------------------
    def start(self, total, share):
        from experiments import share_sweep as SW
        self.close()
        self.scene += 1
        share = max(0., min(float(share), 100.))
        self.cell = SW.Cell(self.seed, share, self.arm, self.out / f'scene-{self.scene:03d}', total=int(total),
                            legs_per_trip=1, workers=self.workers, measure=False, **SW.COOP)
        self.share = share
        box = self.cell.box
        box.health.update(scene=self.scene, share=round(share, 1), arm=self.arm,
                          stack='route layer + cooperation (share_sweep.COOP)')
        return self

    def restart(self, total, ours, seed=None):
        """The live server's restart (a new scene after a failure, or its own `total`/`ours`): `ours` as a share."""
        if seed is not None:
            self.seed = int(seed)
        total = max(1, int(total))
        return self.start(total, 100. * max(0, int(ours)) / total)

    @property
    def env(self):
        return self.cell.env

    @property
    def health(self):
        return self.cell.box.health

    def command(self, cmd, value, most=None):
        total = self.health['total']
        if cmd == 'total':
            total = max(1, int(value))
            if most is not None:
                total = min(total, max(most, self.health['total']))
            share = self.share
        elif cmd == 'ours':
            share = 100. * max(0, min(int(value), total)) / total
        elif cmd == 'share':
            share = float(value)
        else:
            return None
        self.start(total, share)
        return dict(event='new scene', cmd=cmd, value=value,
                    note=f'{self.health["total"]} cars, {self.health["ours"]} hivemind ({self.share:.0f}%)')

    # -- the clock -------------------------------------------------------------------------------------------------
    def step(self):
        self.cell.step()
        return self.env.states

    def frame(self):
        frame = self.cell.box.frame()
        roles = self.cell.roles()
        for car in frame['cars']:
            car[6] = roles.get(car[0], 0)
        layer = self.cell.layer
        frame['coop'] = dict(asking=sum(1 for c in frame['cars'] if c[6] == 2),
                             helping=sum(1 for c in frame['cars'] if c[6] == 3),
                             counts={k: int(v) for k, v in (getattr(layer, 'counts', {}) or {}).items()})
        safety = self.cell.safety
        if safety is not None and hasattr(safety, 'summary'):
            try:
                frame['safety'] = safety.summary()
            except Exception:                    # a count that is not ready is not a reason to drop the frame
                pass
        return frame

    def close(self):
        if self.cell is not None:
            try:
                self.cell.legs._samples.close()
            except Exception:
                pass
            self.cell.box.close()
            self.cell = None

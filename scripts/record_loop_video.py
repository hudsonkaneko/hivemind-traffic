"""Record one share-sweep cell (whole LA loop) for a video: every car's position each step, which cars are hivemind,
and which hivemind cars are asking for or giving help (traffic/intent_coop). Driving is untouched: the cell runs
exactly as `share_sweep.py cell`, this only reads state after each step.

    python scripts/record_loop_video.py --total 600 --share 50 --minutes 1.5 --out outputs/loop-video/rec
"""
from __future__ import annotations

import argparse
import json
import pickle
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from experiments import goal_legs_run, share_sweep  # noqa: E402
from traffic import sweep_safety  # noqa: E402

CAPTURE = {}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--share', type=int, default=50)
    ap.add_argument('--total', type=int, default=600)
    ap.add_argument('--minutes', type=float, default=1.5)
    ap.add_argument('--every', type=int, default=1, help='record every N steps (0.1 s each)')
    ap.add_argument('--out', default='outputs/loop-video/rec')
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    original_behaviour = goal_legs_run.behaviour_for

    def behaviour_for(*args, **kw):
        layer = original_behaviour(*args, **kw)
        CAPTURE['layer'] = layer
        return layer
    goal_legs_run.behaviour_for = behaviour_for

    frames = []
    Base = sweep_safety.FleetSafety

    class Recording(Base):
        def __init__(self, conn, treated):
            super().__init__(conn, treated)
            CAPTURE['conn'], CAPTURE['treated'] = conn, sorted(treated)
            self.n = 0

        def tick(self, t):
            super().tick(t)
            self.n += 1
            if self.n % a.every:
                return
            v = self.conn.vehicle
            layer = CAPTURE.get('layer')
            cars = {}
            for car in v.getIDList():
                x, y = v.getPosition(car)
                cars[car] = (round(x, 2), round(y, 2), round(v.getAngle(car), 1), round(v.getSpeed(car), 2))
            jobs = {k: dict(rear=j.get('rear'), front=j.get('front')) for k, j in (layer.jobs if layer else {}).items()}
            helping = dict(layer.helping) if layer else {}
            frames.append(dict(t=float(t), cars=cars, jobs=jobs, helping=helping,
                               collisions=list(self.conn.simulation.getCollidingVehiclesIDList())))
    sweep_safety.FleetSafety = Recording

    summary = share_sweep.run_cell(a.seed, a.share, 'hive', out / 'cell', total=a.total, minutes=a.minutes,
                                   behaviour='traffic.intent_coop:IntentCoopPolicy',
                                   driver_hook='traffic.intent_coop:install')
    layer = CAPTURE.get('layer')
    meta = dict(seed=a.seed, share=a.share, total=a.total, minutes=a.minutes, dt=0.1 * a.every,
                treated=CAPTURE['treated'], layer_log=[list(r) for r in (layer.log if layer else [])],
                counts=dict(getattr(layer, 'counts', {}) or {}))
    with open(out / 'frames.pkl', 'wb') as f:
        pickle.dump(dict(meta=meta, frames=frames), f)
    (out / 'meta.json').write_text(json.dumps(dict(meta, layer_log=meta['layer_log'][:200]), indent=1, default=str))
    print('frames', len(frames), 'collisions', summary.get('safety', {}) if isinstance(summary, dict) else '')


if __name__ == '__main__':
    main()

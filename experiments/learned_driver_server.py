"""The simulation app's LA sandbox scene (experiments/live_traffic_server.py, scene la-sandbox: the whole LA loop,
2,000 cars, 80 policy cars) with a fitted network driving the policy cars in place of the rule driver.

    python experiments/learned_driver_server.py --network outputs/learned-driver/nets/d10-wide.npz \
        --out outputs/learned-driver/app/run-01/traffic --seed 873
    C:\\isaacsim\\python.bat scripts/live_isaac_viewer.py --scene la-sandbox --view free --markers 2.5 \
        --out outputs/learned-driver/app/run-01            (no --launch-server: it connects to the server above)

SUMO moves every car (kinematic, not physics). The scene, the environment's guard and the rule driver's cooperative
layer are the app's own, unchanged: the rule driver `rule:hivemind-v20-ramp` is still called first for every policy
car, and the network replaces its acceleration and lane request (traffic/learned_driver.Hook, as in
experiments/learned_driver_run.py's `loop`). The hook is put on again when a slider starts a new scene. The app's
panel shows a line saying that the network drives and how many of the decisions were its own. No file of the app is
edited; no samples are kept.

`--fast NAMES` (off by default) turns on speed-only pieces of traffic/la_sandbox_fast.py, as `--fast` of
experiments/learned_driver_run.py `loop` does: `exact` is every piece that changes no decision; `no-log` leaves out
the per-car log, and the panel's guard counts that come from it then read 0.
"""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from experiments import learned_driver_run as R            # noqa: E402


def main(argv=None):
    from experiments import live_traffic_server as T
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--network', required=True, help='a fitted network (.npz)')
    p.add_argument('--out', required=True)
    p.add_argument('--total', type=int, help='cars in the scene (default: the sandbox level, 2,000)')
    p.add_argument('--ours', type=int, help='policy cars (default: the sandbox level, 80)')
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--rate', type=float, default=1.)
    p.add_argument('--port', type=int, default=T.PORT)
    p.add_argument('--max-total', type=int, default=250)
    p.add_argument('--seconds', type=float, help='stop after this many wall-clock seconds')
    p.add_argument('--exit-with-viewer', action='store_true', help='stop when the viewer disconnects')
    p.add_argument('--fast', metavar='NAMES',
                   help='speed only, off by default (traffic/la_sandbox_fast.py): a comma list of messages, '
                        'merge-distance, own-set, near ("exact" is all four) and no-log')
    args = p.parse_args(argv)
    args.scene, args.physics = 'la-sandbox', 0
    args.total, args.ours = T.defaults(args.scene, args.total, args.ours)
    args.network = str(Path(args.network).resolve())
    os.chdir(ROOT)
    R.low_priority()
    import traffic.la_sandbox as M
    Scene = M.Sandbox
    if getattr(args, 'fast', None):
        from traffic import la_sandbox_fast as F
        Scene = F.scene(F.parse(args.fast))
        print('fast pieces on:', ', '.join(Scene.fast), flush=True)
    name = Path(args.network).stem
    hook_args = argparse.Namespace(network=args.network, cars=None, probability=1., seed=args.seed, no_samples=True,
                                   near=False, road=False, scene=True)

    class Learned(Scene):
        learned = None

        def restart(self, total, ours, seed=None):
            if self.learned is not None:
                self.learned.release()
                self.learned = None
            result = super().restart(total, ours, seed)
            self.learned = R._hook(hook_args, self.driver, lambda agent: self.obs[agent], list(self.env.agents))
            self.health['policy'] = f'learned network {name} over {self.driver_name} (whole model)'
            return result

        def close(self):
            if self.learned is not None:
                print('learned network decisions:', dict(self.learned.count), flush=True)
                self.learned.release()
                self.learned = None
            super().close()

    class Server(T.Server):
        def _publish(self, frame):
            hook = getattr(self.loop, 'learned', None)
            if hook is not None:
                note = dict(note=f'Policy cars are driven by the learned network {name}: '
                                 f'{hook.count["network"]:,} of {hook.count["decisions"]:,} decisions its own')
                frame['events'] = [note] + [e for e in (frame.get('events') or ()) if e][-4:]
            super()._publish(frame)

    M.Sandbox = Learned                    # live_traffic_server.Server looks the class up when it builds the scene
    Server(args).run()


if __name__ == '__main__':
    main()

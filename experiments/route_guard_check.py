"""Do the LA sandbox's policy cars follow a route to their goal? Missed splits and safety, with and without the route
guard (traffic/route_guard.py).

One SUMO run of the sandbox (traffic/la_sandbox.py; kinematic, not physics) in which every policy car keeps a fixed
route (`goals=True`): drawn at each split as SUMO's cars draw theirs, so at about half the splits the car's lane does
not lead the right way. With `--guard` the driver's lane commands go through RouteGuard. Written to `--out`:
`summary.json` (the counts below) and `misses.jsonl` (every missed split: when, which car, where, how many lane
changes it still needed).

- splits: splits a policy car passed (a way whose lanes lead on to more than one circulating way), missed included;
- missed: splits a car was still outside the route's lanes for with under max(40 m, 2 s) to go (it is then sent the
  way its lane leads and given a new route);
- needed: splits the car had to change lane for (missed, or followed after the route asked for a change);
- contacts: SUMO's colliding car count over the run (any two cars); hard braking: car-steps at -4.5 m/s^2 or
  harder (the car log's limit), for policy cars and for SUMO's (a policy car cutting in would show there);
- lane changes started by policy cars, the environment's refusals, and the guard's counts.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

MARK_STEPS = 600


def run(out, total, ours, seed, minutes, guard, workers=None, diagnose=False, view=False):
    import traffic.la_sandbox as M
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    scene = M.Sandbox(out / 'scene', total=total, ours=ours, seed=seed, workers=workers, goals=True,
                      route_guard=guard, route_view=view)
    env = scene.env
    goals = env.route_goals
    if scene.route_guard is not None and diagnose:
        scene.route_guard.diagnose = True
    built = time.time() - t0
    steps = int(round(minutes * MARK_STEPS))
    speed_sum = speed_n = 0.
    sumo_hard, policy = 0, set(env.agents)
    marks = []
    for step in range(1, steps + 1):
        scene.step()
        for a in env.agents:
            s = env.states.get(a)
            if s is not None:
                speed_sum += s['speed']
                speed_n += 1
        for name, s in env.states.items():
            if s['acceleration'] <= -4.5 + 1e-6 and name not in policy:
                sumo_hard += 1
        if step % MARK_STEPS == 0:
            rate = goals.rate()
            mark = dict(minute=step // MARK_STEPS, **goals.stats, missed_share=rate[0], missed_of_needed=rate[1],
                        collisions=scene.health['collisions'], hard_brakes_ours=scene.health['hard_brakes_ours'], hard_brakes_sumo=sumo_hard,
                        policy_mph=round(2.23694 * speed_sum / max(speed_n, 1), 2),
                        wall_s=round(time.time() - t0, 1))
            marks.append(mark)
            print(json.dumps(mark), flush=True)
    ms = env.motion_stats
    rate = goals.rate()
    summary = dict(
        total=total, ours=ours, seed=seed, minutes=minutes, guard=bool(guard), view=bool(view), built_s=round(built, 1),
        wall_s=round(time.time() - t0, 1), routes=dict(goals.stats), missed_share=rate[0], missed_of_needed=rate[1],
        collisions=scene.health['collisions'], teleports=scene.health['teleports'],
        hard_brakes_ours=scene.health['hard_brakes_ours'],
        hard_brake_share=scene.health['hard_brakes_ours'] / max(scene.health['decisions'], 1),
        hard_brakes_sumo=sumo_hard, decisions=scene.health['decisions'], policy_mph=round(2.23694 * speed_sum / max(speed_n, 1), 2),
        lane_changes=dict(started=ms.get('started'), completed=ms.get('completed'),
                          refused=ms.get('native_refused'), interrupted=ms.get('interrupted')),
        guard_stats=None if scene.route_guard is None else dict(scene.route_guard.stats),
        guard_refusals=None if scene.route_guard is None else dict(scene.route_guard.refusals),
        safety_overrides_ours=scene.health.get('safety_overrides_ours'),
        stopped_free_ours=scene.health.get('stopped_free_ours'), marks=marks)
    (out / 'summary.json').write_text(json.dumps(summary, indent=1), encoding='utf-8')
    with open(out / 'misses.jsonl', 'w', encoding='utf-8') as handle:
        for row in goals.misses:
            handle.write(json.dumps(row) + '\n')
    scene.close()
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--out', required=True)
    parser.add_argument('--total', type=int, default=600)
    parser.add_argument('--ours', type=int, default=120)
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--minutes', type=float, default=10.)
    parser.add_argument('--workers', type=int, default=None)
    parser.add_argument('--guard', action='store_true')
    parser.add_argument('--view', action='store_true', help='show each car its route up to its next split')
    parser.add_argument('--diagnose', action='store_true', help="count the environment's reasons for refusing")
    args = parser.parse_args()
    summary = run(args.out, args.total, args.ours, args.seed, args.minutes, args.guard, args.workers, args.diagnose, args.view)
    print(json.dumps({k: v for k, v in summary.items() if k != 'marks'}, indent=1))


if __name__ == '__main__':
    main()

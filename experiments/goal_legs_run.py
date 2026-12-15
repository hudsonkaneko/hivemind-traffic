"""One LA sandbox run with goal points for the hivemind cars, logged for the travel-time-to-goal metric.

The scene is the LA sandbox (traffic/la_sandbox.py: the whole I-10 / I-110 model, its central roads and its four
return loops), every car one of SUMO's own drivers (`ours=0`), as in chain_formation_run.py (branch
archive/chain-formation-v01). `--share` of them, drawn with the seed exactly as the chain-formation runs draw them,
are the hivemind cars. Each hivemind car gets its seeded goal sequence (traffic/goal_legs.py): it is routed by the
fastest way to each goal, SUMO's own lane changing takes it into the lanes the route needs, and on arrival it gets the
next goal. The sandbox's own route choices leave these cars alone (`SandboxEnv.committed`). Every other car drives
as it always does and is logged too.

With `--driver policy` the goal cars are instead the sandbox's policy cars (`ours`, `--share` of the cars), driven by
the sandbox's policy driver (traffic/live_loop.ZIPPER_DRIVER and the close-following setting of la_sandbox). That
driver does not change lane for a route: it changes lane when it chooses to, so at a split it goes where its lane
leads. Its cars' SUMO routes follow their lanes (the environment requires that) and keep to the goal route wherever
the lane leads that way; a car whose lane takes it onto a way off its goal route has missed the split and gets the
fastest way back to the same goal (counted). Until the driver is told which lanes lead to its
goal, the delay of these cars is mostly that.

`--behaviour` is what hivemind cars do beyond that:
  none          nothing: SUMO drives them to their goals (the plan's B0 baseline; also "hivemind off")
  sumo-eager    a plumbing check, NOT hivemind: hivemind cars' SUMO lane-change model plans its route's lane changes
                with lcStrategic 4 (SUMO's default is 1: lane changes for the route looked for earlier) and
                lcCooperative 1. It exists so a paired report has two drivers that actually differ.
  module:Class  a behaviour layer, built as Class(env, legs, seed) after the goals are set up; its tick() is called
                every step after SUMO's. `legs` is the traffic.goal_legs.GoalLegs of the run (goal, route, lanes_ahead,
                reroute, count, listeners). This is where intent negotiation plugs in.

Writes into `--out`: legs.csv, cars.csv, samples.csv.gz, goals.json, run.json (traffic/goal_legs.py).

    python experiments/goal_legs_run.py --share 30 --seed 1 --behaviour none --out outputs/goal-legs/off-s1
"""
from __future__ import annotations

import argparse
import importlib
import json
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

BEHAVIOURS = ('none', 'sumo-eager')


class SumoEager:
    """Plumbing check only (see the module text)."""
    name = 'sumo-eager'

    def __init__(self, env, legs, seed):
        for car in sorted(legs.hive):
            env.conn.vehicle.setParameter(car, 'laneChangeModel.lcStrategic', '4')
            env.conn.vehicle.setParameter(car, 'laneChangeModel.lcCooperative', '1')

    def tick(self):
        pass


def behaviour_for(name, env, legs, seed):
    if name == 'none':
        return None
    if name == 'sumo-eager':
        return SumoEager(env, legs, seed)
    module, _, cls = name.partition(':')
    return getattr(importlib.import_module(module), cls)(env, legs, seed)


def hive_cars(cars, share, seed):
    """The hivemind cars: the same draw as chain_formation_run.py (branch archive/chain-formation-v01)."""
    cars = sorted(cars)
    return sorted(random.Random(f'hive:{seed}').sample(cars, round(share / 100. * len(cars))))


def run(share, seed, total, minutes, warmup_s, out, behaviour='none', min_km=2., max_km=8., sample_s=1.,
        driver='sumo', driver_hook=None, notice=None, drivers=None):
    from traffic import la_sandbox as S
    from traffic import driver_traits
    from traffic.goal_legs import GoalLegs, RoadMap, SCHEMA
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    started = time.time()
    ours = 0 if driver == 'sumo' else round(share / 100. * total)
    # SUMO's drivers (traffic/driver_traits.py): the approved baseline on the SUMO base; the policy scene keeps its own
    drivers = driver_traits.resolve(drivers or (driver_traits.DEFAULT if driver == 'sumo' else 'v2'))
    box = S.Sandbox(out / 'scene', total=total, ours=ours, seed=seed, workers=0, drivers=drivers)
    box.restart(total, ours, seed=seed)
    if driver_hook:
        # e.g. the learned driver (branch d10-wide-policy, traffic/learned_driver.Hook): `module:function`, called as
        # function(box) after the scene is built; it may wrap box.driver.decide
        module, _, fn = driver_hook.partition(':')
        getattr(importlib.import_module(module), fn)(box)
    env = box.env
    # sumo: a seeded share of SUMO's cars; policy: the sandbox's policy cars (the learned driver's)
    hive = hive_cars(env.states, share, seed) if driver == 'sumo' else sorted(box.agents_all)
    env.committed = set(hive) if driver == 'sumo' else set()   # policy cars: replanned by the sandbox, see below
    transitions = None
    if driver == 'policy':
        # policy cars keep to the lanes that go on around the model (SandboxGraph.going_on), so their routes may
        # only step from way to way where such a lane links to such a lane (11 steps of the circulating network
        # are made only by lanes they keep off; routing over them sent a car in the right lane the other way)
        g = env.graph
        on = g.going_on(set(box.manifest['circulating_edges']))
        transitions = {(g.lanes[a]['edge'], g.lanes[b]['edge']) for a in on for b in g.links[a] if b in on}
    roads = RoadMap(env.network, keep=box.manifest['circulating_edges'], transitions=transitions)
    starts = {r['vehicle_id']: (r['edge'], float(r['position'])) for r in env.sandbox_rows}
    lane_router = None
    if driver == 'policy':
        # a policy car's SUMO route follows its lane's links (the environment requires it), keeping to the goal
        # route where the lane leads that way (SandboxGraph.lane_route); the sandbox replans it the same way when
        # the car changes lane
        graph, route_rng = env.graph, random.Random(f'goal-legs-lanes:{seed}')

        def lane_router(car, lane_id, plan):
            lane_id = lane_id or env.states[car]['lane_id']
            return graph.lane_route(lane_id, route_rng, env._keep, planned=plan, edges=max(S.ROUTE_EDGES, len(plan)))[0]
    legs = GoalLegs(env.conn, roads, hive, seed, out, starts=starts, warmup_s=warmup_s, min_m=1000. * min_km,
                    max_m=1000. * max_km, sample_s=sample_s, early=hive if driver == 'policy' else (),
                    lane_router=lane_router,
                    **({} if notice is None else dict(notice=None if notice == 'off' else tuple(notice))))
    if driver == 'policy':
        env.goal_plan = legs.plan_ahead
    layer = behaviour_for(behaviour, env, legs, seed)
    steps = int(round((warmup_s + minutes * 60.) / .1))
    setup_s = time.time() - started
    t0 = time.time()
    for _ in range(steps):
        box.step()
        if layer is not None:
            layer.tick()
        legs.tick(round(env.time - env.start_time, 1), env.states)
    run_s = time.time() - t0
    summary = legs.close(extra=dict(
        runner='experiments/goal_legs_run.py', scene='la-sandbox', driver=driver, drivers=drivers['name'],
        policy=box.driver_name if driver == 'policy' else None, driver_hook=driver_hook, share=share, behaviour=behaviour, total=total,
        placed=len(env.sandbox_rows), minutes=minutes, goal_km=[min_km, max_km], sample_s=sample_s,
        setup_s=round(setup_s, 1), run_s=round(run_s, 1), ms_per_step=round(1000. * run_s / max(steps, 1), 1),
        sumo_collisions_total=int(env.stats.get('collisions', 0)), sumo_teleports=int(env.stats.get('teleports', 0)),
        goal_legs_schema=SCHEMA, goal_ways=len(roads.goal_edges), ways=len(roads.edges),
        driver_hook_stats=dict(getattr(getattr(box, 'route_guard', None), 'stats', {}) or {}) or None))
    box.close()
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--share', type=float, default=30., help='hivemind cars, percent of all cars')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--total', type=int, default=2000)
    # 30 measured minutes count about 65% of the legs that start after the warm-up (10 minutes: about 12%, and only
    # the short legs): documentation/travel-time-to-goal-v01.md, "Coverage"
    ap.add_argument('--minutes', type=float, default=30., help='measured minutes after the warm-up')
    ap.add_argument('--warmup', type=float, default=120., help='seconds')
    ap.add_argument('--behaviour', default='none', help=f"{', '.join(BEHAVIOURS)} or module:Class")
    ap.add_argument('--goal-km', nargs=2, type=float, default=(2., 8.), help='a goal is this far by its route')
    ap.add_argument('--sample-s', type=float, default=1., help='seconds between position samples (every car)')
    ap.add_argument('--drivers', default=None, help="trait set of SUMO's drivers (traffic/driver_traits.py); default: "
                    "baseline-v4 with --driver sumo, v2 with --driver policy")
    ap.add_argument('--driver', choices=('sumo', 'policy'), default='sumo',
                    help="who drives the goal cars: SUMO's own drivers, or the sandbox's policy driver")
    ap.add_argument('--driver-hook', default=None, help='module:function(box) that installs another policy driver, '
                    'e.g. the learned one; with --driver policy')
    ap.add_argument('--goal-notice', nargs='*', default=None,
                    help="BASE_M LANE_M: a goal's first split needs BASE + LANE x lanes to cross of road before it "
                         "(default 100 250, traffic/goal_legs.NOTICE_*); 'off' for none")
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    notice = None if a.goal_notice is None else ('off' if a.goal_notice == ['off'] else [float(x) for x in a.goal_notice])
    s = run(a.share, a.seed, a.total, a.minutes, a.warmup, a.out, a.behaviour, *a.goal_km, a.sample_s, a.driver,
            a.driver_hook, notice, a.drivers)
    print(json.dumps(s, indent=1))


if __name__ == '__main__':
    main()

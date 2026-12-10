"""The learned driver's `curves` input (traffic/learned_driver.py, Hook._curves) for saved runs that did not record it,
worked out offline from the run's own files. No SUMO, no TraCI, nothing simulated.

    python experiments/learned_driver_curves.py RUN [RUN ...]            # compute; compare where samples carry curves
    python experiments/learned_driver_curves.py RUN [RUN ...] --write    # ...and write RUN/curves.npy (never overwrites)

RUN is a run folder under outputs/learned-driver (ramp: adams-*, centre-*, pasadena-*, nwloop-*; loop: loop-*).

What is rebuilt for each sample row (car `agent_<car>`, decision time `t`):
- **lane and position**: the car's row at the same `t` in the scene's policy-car log (`policy-cars.jsonl.gz`, one row
  per policy car per 0.1 s step, lane position to 0.01 m; the sample's speed equals that row's speed). The first
  decision (t = 0.1 s) has no row: the car's row at 0.2 s, moved back by its speed x 0.1 s (SUMO's update), is used.
- **lane graph and shapes**: the episode's own `network.net.xml`, read by the environment's lane graph class
  (traffic/i110_policy_interface.LaneGraph: `allowed` and `distances`, the same code the scenes use) and the lane
  shapes as SUMO's `lane.getShape` gives them (x, y of the network's shape).
- **route**: ramp scenes: the corridor's fixed routes (`ramp`: mlk_on sb2 sb3 sb4 sb5, else sb1 ... sb5; the
  corridor has no other way, so every route a car can have leads to the same lanes ahead). Loop scene: the ways the
  car is seen to drive from its current way on in the same log, up to ROUTE_AHEAD_M past its current way, lengthened
  by the network's only successor way where the log ends (stopped at a split: such rows are counted as `unsure`).
- the curves themselves: the rule driver's own `_curve_points` / `_distances` / `_lane_curves`
  (traffic/v15_rule_expert.RuleExpert) and Hook._curves (traffic/learned_driver.py), called on a stand-in
  environment that holds only the car's state, the graph and the shapes.
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from traffic.i110_policy_interface import LaneGraph          # noqa: E402
from traffic.learned_driver import CURVE_EDGES, CURVE_SIZE, Hook   # noqa: E402
from traffic.v15_rule_expert import SETTINGS, RuleExpert      # noqa: E402

RAMP_ROUTE = ('mlk_on', 'sb2', 'sb3', 'sb4', 'sb5')
MAIN_ROUTE = ('sb1', 'sb2', 'sb3', 'sb4', 'sb5')
ROUTE_AHEAD_M = 400.          # loop: ways kept on the route past the current one (curves are read 150 m ahead)
LOOKAHEAD_M = SETTINGS['curve_lookahead_m']   # the rule driver reads curves this far ahead
TOLERANCE = 1e-3


# ------------------------------------------------------------------------------------------------ the run's files
def scene_files(run):
    """(kind, network path, policy-car log path) of a run folder."""
    run = Path(run)
    for kind, base in (('ramp', run / 'run' / 'corridor'), ('loop', run / 'scene')):
        logs = sorted(base.glob('scene-*/policy-cars.jsonl.gz'))
        if logs:
            if len(logs) != 1:
                raise ValueError(f'{run}: {len(logs)} policy-car logs, expected one')
            nets = sorted(logs[0].parent.glob('episode-*/network.net.xml'))
            if not nets:
                raise ValueError(f'{run}: no network.net.xml')
            digests = {hashlib.sha256(p.read_bytes()).hexdigest() for p in nets}
            if len(digests) != 1:
                raise ValueError(f'{run}: the episodes have different networks')
            return kind, nets[0], logs[0]
    raise ValueError(f'{run}: no policy-car log (run/corridor/scene-*/ or scene/scene-*/)')


def lane_shapes(network):
    """{lane: [(x, y), ...]} as SUMO's lane.getShape gives them (the network's shape, height left out)."""
    out = {}
    for lane in ET.parse(network).getroot().iter('lane'):
        out[lane.get('id')] = [tuple(float(v) for v in p.split(',')[:2]) for p in lane.get('shape').split()]
    return out


def read_log(path):
    """{(car name, step): (lane, edge, position, speed)} from the policy-car log, step = round(t * 10)."""
    rows = {}
    with gzip.open(path, 'rt', encoding='utf-8') as fh:
        for line in fh:
            r = json.loads(line)
            rows[(r['car'], int(round(r['t'] * 10)))] = (r['lane'], r['edge'], float(r['pos_m']), float(r['speed_m_s']))
    return rows


class CachedDistances:
    """`LaneGraph.distances` per (lane, route) at zero shift, the position applied after (as traffic/live_loop's
    cache_lane_graph does in the live scenes; same answers to rounding)."""

    def __init__(self, graph):
        self.graph, self.memo, self.search = graph, {}, graph.distances

    def __call__(self, lid, position, route, *, forward=True, limit=math.inf):
        g = self.graph
        if lid not in g.lanes or not math.isfinite(position) or position < 0:
            raise ValueError('Unknown lane or invalid front-bumper lane position')
        key = (lid, tuple(route), bool(forward))
        base = self.memo.get(key)
        if base is None:
            zero = 0. if forward else g.lanes[lid]['length']
            base = self.memo[key] = tuple(self.search(lid, zero, route, forward=forward).items())
        shift = -position if forward else -(g.lanes[lid]['length'] - position)
        return {t: d + shift for t, d in base if t == lid or d + shift <= limit}


# ------------------------------------------------------------------------------------------------------- routes
def ramp_route(graph, lane):
    edge = graph.lanes[lane]['edge']
    if graph.lanes[lane]['internal']:
        binding = graph.bindings.get(lane)
        edge = graph.lanes[binding[0]]['edge'] if binding else edge
    return RAMP_ROUTE if edge == 'mlk_on' else MAIN_ROUTE


class LoopRoutes:
    """A loop car's route at each step from the ways it is seen to drive from there on."""

    def __init__(self, graph, rows):
        self.graph = graph
        self.edge_m = {}
        self.next_edges = {}
        for lid, lane in graph.lanes.items():
            if lane['internal']:
                continue
            self.edge_m[lane['edge']] = max(self.edge_m.get(lane['edge'], 0.), lane['length'])
        for a, b in graph.bindings.values():
            self.next_edges.setdefault(graph.lanes[a]['edge'], set()).add(graph.lanes[b]['edge'])
        for lid, targets in graph.successors.items():
            if graph.lanes[lid]['internal']:
                continue
            for t in targets:
                if not graph.lanes[t]['internal']:
                    self.next_edges.setdefault(graph.lanes[lid]['edge'], set()).add(graph.lanes[t]['edge'])
        # per car: steps in order, and the visit index (into its way sequence) at each step
        by_car = {}
        for (car, step), (lane, edge, _, _) in rows.items():
            by_car.setdefault(car, []).append((step, lane, edge))
        self.visits = {}
        for car, items in by_car.items():
            items.sort()
            ways, at = [], {}
            for step, lane, edge in items:
                if not graph.lanes[lane]['internal'] and (not ways or ways[-1] != edge):
                    ways.append(edge)
                at[step] = len(ways) - 1
            self.visits[car] = (ways, at)

    def route(self, car, step, lane, position):
        """(route, sure): the ways from the car's current (or last) way on. `sure`: the ways seen (or the only way
        on) reach LOOKAHEAD_M past the car."""
        ways, at = self.visits[car]
        k = at.get(step)
        if k is None:
            k = at.get(step + 1, -1)
        g = self.graph
        if k < 0:                                   # on a junction lane before any way of its own was seen
            binding = g.bindings.get(lane)
            if binding is None:
                return None, False
            route = [g.lanes[binding[0]]['edge']]
            k_next = 0
        else:
            route = [ways[k]]
            k_next = k + 1
        # metres from the car to the end of the route's first way (on a junction lane: what is left of it)
        reach = (g.lanes[lane]['length'] if g.lanes[lane]['internal'] else self.edge_m[route[0]]) - position
        ahead = 0.
        while ahead < ROUTE_AHEAD_M:
            if k_next < len(ways):
                nxt = ways[k_next]
                k_next += 1
            else:
                options = self.next_edges.get(route[-1], set())
                if len(options) != 1:
                    break
                nxt = next(iter(options))
            route.append(nxt)
            ahead += self.edge_m.get(nxt, 0.)
        return tuple(route), reach + ahead >= LOOKAHEAD_M


# -------------------------------------------------------------------------------------------------- the curves
def compute(run, log=print):
    """(curves N x 8 float32 in the samples' row order, info) for one run folder."""
    run = Path(run)
    kind, network, log_path = scene_files(run)
    data = np.load(run / 'samples.npz')
    cars, times, speeds = data['car'], data['t'], data['speed']
    graph = LaneGraph(str(network))
    graph.distances = CachedDistances(graph)
    shapes = lane_shapes(network)
    rows = read_log(log_path)
    routes = LoopRoutes(graph, rows) if kind == 'loop' else None
    expert = RuleExpert(lambda: None, record=False)
    hook = SimpleNamespace(driver=expert)
    env = SimpleNamespace(time=None, states={}, graph=graph,
                          conn=SimpleNamespace(lane=SimpleNamespace(getShape=lambda lid: shapes[lid])))
    out = np.zeros((len(cars), CURVE_SIZE), np.float32)
    missing, backed, unsure, speed_off = [], 0, [], 0
    for i, (car, t, v) in enumerate(zip(cars, times, speeds)):
        name, step = f'agent_{int(car)}', int(round(float(t) * 10))
        row = rows.get((name, step))
        if row is None:
            later = rows.get((name, step + 1))
            if later is None or later[2] - later[3] * .1 < 0.:
                missing.append(i)
                out[i] = Hook._curves(hook, env, name, {})      # what the hook gives without a map: zeros, 2
                continue
            row = (later[0], later[1], later[2] - later[3] * .1, later[3])
            backed += 1
        lane, _, position, speed = row
        speed_off += abs(speed - float(v)) > .01 and row is rows.get((name, step))
        if kind == 'ramp':
            route, sure = ramp_route(graph, lane), True
        else:
            route, sure = routes.route(name, step, lane, position)
            if route is None:
                missing.append(i)
                out[i] = Hook._curves(hook, env, name, {})
                continue
            if not sure:
                unsure.append(i)
        state = dict(lane_id=lane, lane_position=max(0., position), route=route, speed=speed)
        env.time, env.states = float(t), {name: state}
        expert._dist_time = None                             # the driver's per-step cache starts afresh each row
        out[i] = Hook._curves(hook, env, name, state)
    info = dict(run=str(run), kind=kind, rows=int(len(cars)), network=str(network), backed_first_step=backed,
                missing=len(missing), unsure_route=len(unsure), speed_mismatch=int(speed_off))
    return out, info, dict(missing=missing, unsure=unsure)


def compare(live, mine, cars, times, flags):
    close = np.abs(live - mine) <= TOLERANCE
    every = close.all(1)
    report = dict(rows=int(len(live)), all_columns=round(float(every.mean()), 5),
                  per_column=[round(float(c), 5) for c in close.mean(0)])
    bad = np.flatnonzero(~every)
    report['differing'] = int(len(bad))
    unsure = set(flags['unsure'])
    report['differing_unsure_route'] = int(sum(i in unsure for i in bad))
    report['examples'] = [dict(row=int(i), car=int(cars[i]), t=float(times[i]),
                               live=[round(float(x), 4) for x in live[i]], offline=[round(float(x), 4) for x in mine[i]])
                          for i in bad[:8]]
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('runs', nargs='+')
    parser.add_argument('--write', action='store_true', help='write RUN/curves.npy (an existing file is left alone)')
    args = parser.parse_args(argv)
    for run in args.runs:
        run = Path(run)
        curves, info, flags = compute(run)
        data = np.load(run / 'samples.npz')
        if 'curves' in data.files:
            info['check'] = compare(data['curves'], curves, data['car'], data['t'], flags)
        assert curves.shape == (len(data['car']), CURVE_SIZE) and not np.isnan(curves).any()
        info['share_rows_with_a_curve'] = round(float((curves[:, :len(CURVE_EDGES)] > 0).any(1).mean()), 4)
        info['share_rows_curve_cap_below_2'] = round(float((curves[:, -1] < 2.).mean()), 4)
        if args.write:
            target = run / 'curves.npy'
            if target.exists():
                info['written'] = 'exists, left alone'
            else:
                np.save(target, curves.astype(np.float32))
                info['written'] = str(target)
        print(json.dumps(info), flush=True)


if __name__ == '__main__':
    main()

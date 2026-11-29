"""Plan v16: could any controlled car pass the Adams slow leader at all? An exact optimistic check read from the
recorded files of each benchmark step (nothing is simulated, no gate changes).

A pass counts once a controlled car's map y is more than 10 m below the slow leader's while the leader is on the road
(environments/highway_environment_v05.py; the road runs toward -y). The environment holds the leader at its depart
speed (10 m/s) and places it ahead of every other car (environments/highway_population_env.py), so it follows its
lane-0 path, junction lanes included, from its depart spot and leaves at the route's end. A car's map y can fall no
faster than the 26.8224 m/s cap (|dy/dt| <= speed <= cap), starting from its first recorded y at that record's time.
If no car could pass under that bound before the leader leaves, no driver could have passed.

This replaces the quick bound in experiments/v16_trace_checks.py for this question: that one started each car at the
cap from its first record (t = 0.2 s) while starting the leader at t = 0, which flattered the cars by about 0.3 s. Its
count on the study's rows is unchanged (6 of 11 failing rows out of reach); on held-out-5 row 69 it differs.

Usage: python experiments/v16_adams_reach.py [step ...]   (default: every v16 benchmark step with evidence)
Writes documentation/evidence/v16-dataset/adams_reach.json.
"""
from __future__ import annotations

import gzip
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BENCH = ROOT / 'outputs/highway-merge-v16/benchmark'
EVIDENCE = ROOT / 'documentation/evidence/v16-benchmark'
OUT = ROOT / 'documentation/evidence/v16-dataset/adams_reach.json'
CASE = 'v12-val-la-sb-adams-model-passing-4of16-medium'
ROUTE = ('sb1', 'sb2', 'sb3', 'sb4', 'sb5')
CAP = 26.8224
MARGIN_M = 10.
DT = .01


def leader_path(net, lane_id):
    """The points of the leader's path from `lane_id` to the route's end in its lane, junction lanes included."""
    root = ET.parse(net).getroot()
    shapes = {ln.get('id'): [tuple(map(float, p.split(',')[:2])) for p in ln.get('shape').split()]
              for ln in root.iter('lane')}
    via = {}
    for c in root.iter('connection'):
        if c.get('via'):
            via[(c.get('from'), c.get('fromLane'), c.get('to'))] = c.get('via')
    edge, lane = lane_id.rsplit('_', 1)
    seq = [lane_id]
    for a, b in zip(ROUTE[ROUTE.index(edge):], ROUTE[ROUTE.index(edge) + 1:]):
        inner = via.get((a, lane, b))
        while inner:                                         # a junction lane may lead through another
            seq.append(inner)
            edge_id, index = inner.rsplit('_', 1)
            inner = next((v for (f, fl, _), v in via.items() if f == edge_id and fl == index), None)
        seq.append(f'{b}_{lane}')
    points = []
    for ln in seq:
        s = shapes[ln]
        points += s if not points or points[-1] != s[0] else s[1:]
    return seq, points


def _length(points):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def _y_at(points, s):
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if s <= seg:
            return y0 + (y1 - y0) * s / seg if seg else y0
        s -= seg
    return points[-1][1]


def earliest_pass(points, position, speed, cars, cap=CAP, dt=DT):
    """(leave time, earliest possible pass time or None, the car) for a leader at `position` on `points` at `speed`,
    and cars {id: (first record time, first y)} whose y falls at most at `cap`."""
    leave = (_length(points) - position) / speed
    t = 0.
    while t < leave:
        lead_y = _y_at(points, position + speed * t)
        for car, (t0, y0) in sorted(cars.items()):
            if t >= t0 and y0 - cap * (t - t0) < lead_y - MARGIN_M:
                return leave, round(t, 2), car
        t += dt
    return leave, None, None


def episode_reach(directory, report):
    """The check for one recorded Adams passing episode: its 'first' directory and its report."""
    ep = sorted(Path(directory).glob('episode-*'))[0]
    lead = [p for p in report['population_assignment'] if p['slot'] == 'slow_leader'][0]
    seq, points = leader_path(ep / 'network.net.xml', lead['lane_id'])
    cars = {}
    with gzip.open(ep / 'actions.jsonl.gz', 'rt', encoding='utf-8') as h:
        for x in h:
            line = json.loads(x)
            for agent, a in line['agents'].items():
                if agent not in cars:
                    cars[agent] = (float(line['time']), a['v04_reward_audit']['pre_action']['ego_state']['y'])
    leave, when, car = earliest_pass(points, float(lead['position']), float(lead['speed']), cars)
    return dict(leader_lane=lead['lane_id'], leader_position_m=round(lead['position'], 1), leader_path=seq,
                leader_leaves_s=round(leave, 2), earliest_pass_at_cap_s=when, by=car, reachable=when is not None,
                slack_s=None if when is None else round(leave - when, 2))


def rows(step):
    """Every Adams passing row of `step` (the step's own driver and row set, first attempt): its verdict, failures and
    the check's result."""
    evidence = json.loads(gzip.decompress((EVIDENCE / step / 'rows.json.gz').read_bytes()))
    want = {int(k) for k, v in evidence.items() if v['case'] == CASE}
    resolved = json.loads((BENCH / step / 'resolved-config.json').read_text(encoding='utf-8'))
    out = {}
    for line in open(BENCH / step / 'results.jsonl', encoding='utf-8'):
        rec = json.loads(line)
        f = rec['fields']
        if (rec['attempt'] != 'first' or f['driver'] != resolved['driver'] or f['row_set'] != resolved['row_set']
                or f['row'] not in want or f['row'] in out):
            continue
        d = BENCH / step / 'episodes' / rec['key'][:16] / 'first'
        report = json.loads((d / 'report.json').read_text(encoding='utf-8'))
        e = evidence[str(f['row'])]
        out[f['row']] = dict(passed=e['rebaselined'], failures=e['rebaselined_failures'], **episode_reach(d, report))
    return out


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    steps = argv or sorted(p.name for p in BENCH.iterdir()
                           if (p / 'results.jsonl').exists() and (EVIDENCE / p.name / 'rows.json.gz').exists())
    result = dict(note=' '.join(__doc__.split('\n\n')[1].split()), steps={})
    for step in steps:
        found = rows(step)
        result['steps'][step] = dict(
            rows=len(found), failing=sum(not r['passed'] for r in found.values()),
            failing_unreachable=sorted(r for r, v in found.items() if not v['passed'] and not v['reachable']),
            passing_unreachable=sorted(r for r, v in found.items() if v['passed'] and not v['reachable']),
            per_row={str(r): v for r, v in sorted(found.items())})
        s = result['steps'][step]
        print(step, f"{s['rows']} rows, {s['failing']} failing, out of reach: {s['failing_unreachable']}",
              f"(passing rows out of reach: {s['passing_unreachable'] or 'none'})")
    if not argv:
        OUT.write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
        print('wrote', OUT.relative_to(ROOT))
    return result


if __name__ == '__main__':
    main()

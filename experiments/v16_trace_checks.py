"""Plan v16 study: two checks read from the recorded traces (nothing is simulated).

1. Pasadena yield waits: where the environment's gap-plan rear car is (its gap and speed) while a merging car waits,
   and the lane of controlled-car rears.
2. Adams passing: a pass counts when a controlled car's map y is more than 10 m beyond the slow leader's while the
   leader is on the road (environments/highway_environment_v05.py). For every fresh Adams passing row this gives
   - a reachability bound: the leader at its depart speed from its depart spot, each car at the 26.8 m/s cap from
     t=0 (optimistic for the driver), against the time the leader leaves the route and the control end;
   - per controlled car: time spent behind the leader and how much of it a left lane change was permitted.

Writes documentation/evidence/v16-dataset/trace_checks.json. Usage: python experiments/v16_trace_checks.py
"""
from __future__ import annotations

import csv
import gzip
import json
import math
import statistics as st
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'outputs/highway-merge-v16/dataset'
BENCH = ROOT / 'outputs/highway-merge-v16/benchmark'
OUT = ROOT / 'documentation/evidence/v16-dataset/trace_checks.json'
FRESH = ('dev-d-01', 'held-out-3', 'held-out-4', 'study-01')     # v11 on rows it was never tuned on
CAP = 26.8224
ROUTE = ('sb1', 'sb2', 'sb3', 'sb4', 'sb5')


def episodes(step, rows):
    for line in open(BENCH / step / 'results.jsonl', encoding='utf-8'):
        rec = json.loads(line)
        if rec['fields']['row'] in rows:
            d = BENCH / step / 'episodes' / rec['key'][:16] / 'first'
            ep = sorted(d.glob('episode-*'))[0]
            with gzip.open(ep / 'actions.jsonl.gz', 'rt', encoding='utf-8') as h:
                trace = [json.loads(x) for x in h]
            yield rec['fields']['row'], ep, json.loads((d / 'report.json').read_text(encoding='utf-8')), trace


def pre(a):
    return a['v04_reward_audit']['pre_action']


def pasadena():
    cars = defaultdict(dict)
    for m in csv.DictReader(open(DATA / 'merge_cars.csv', encoding='utf-8')):
        if m['step'] in FRESH and m['road'] == 'la_pasadena_nb':
            cars[(m['step'], int(m['row']))][m['agent']] = m['qualified'] == '1'
    rears, lanes = defaultdict(list), defaultdict(int)
    for step in FRESH:
        for row, _, _, trace in episodes(step, {r for s, r in cars if s == step}):
            for agent, qualified in cars[(step, row)].items():
                for line in trace:
                    a = line['agents'].get(agent)
                    if not a:
                        continue
                    p = pre(a)
                    g = p.get('gap_plan') or {}
                    if g.get('slot') != 'between' or not g.get('rear_id') or p['ego_state']['speed'] > 3:
                        continue                           # waiting (at most 3 m/s) with a rear in the plan
                    rear = p['context']['entry'].get('rear') or {}
                    kind = g['rear_id'].split('_')[0]
                    key = ('passing' if qualified else 'failing') + '/' + kind
                    rears[key].append((rear.get('bumper_gap_m'), p['ego_state']['speed'] + rear.get('relative_speed_m_s', 0.)))
                    other = line['agents'].get(g['rear_id'])
                    if other:
                        same = pre(other)['ego_state']['lane_id'] == p['ego_state']['lane_id']
                        lanes[key + ('/our lane' if same else '/other lane')] += 1
    summary = {}
    for key, v in sorted(rears.items()):
        gaps = [x for x, _ in v if x is not None]
        speeds = [y for _, y in v]
        summary[key] = dict(samples=len(v), rear_gap_m_median=round(st.median(gaps), 1), rear_gap_m_max=round(max(gaps), 1),
                            rear_speed_median=round(st.median(speeds), 2), rear_speed_max=round(max(speeds), 2))
    return dict(note='waiting samples (speed <= 3 m/s) whose gap plan slot is between with a rear car, all of them, '
                     'not only the graded window', rear=summary, controlled_rear_lane=dict(lanes))


def _lanes(net):
    return {ln.get('id'): [tuple(map(float, p.split(',')[:2])) for p in ln.get('shape').split()]
            for ln in ET.parse(net).getroot().iter('lane')}


def _length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def _along(pts, s):
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if s <= seg:
            return x0 + (x1 - x0) * s / seg, y0 + (y1 - y0) * s / seg
        s -= seg
    return pts[-1]


def adams():
    eps = {(e['step'], int(e['row'])): e for e in csv.DictReader(open(DATA / 'episodes.csv', encoding='utf-8'))
           if e['step'] in FRESH and e['road'] == 'la_adams_sb' and e['scenario'] == 'passing'}
    rows = []
    for step in FRESH:
        for row, ep, report, trace in episodes(step, {r for s, r in eps if s == step}):
            lanes = _lanes(ep / 'network.net.xml')
            lead = [p for p in report['population_assignment'] if p['slot'] == 'slow_leader'][0]
            k = ROUTE.index(lead['lane_id'].split('_')[0])
            pts = [p for seg in [lanes[lead['lane_id']]] + [lanes[f'{e}_0'] for e in ROUTE[k + 1:]] for p in seg]
            leaves = (_length(pts) - lead['position']) / lead['speed']
            lead_y = _along(pts, lead['position'])[1]
            best, cars = None, {}
            for agent, a in trace[0]['agents'].items():
                need = pre(a)['ego_state']['y'] - (lead_y - 10.)   # the road runs toward -y
                t = need / (CAP - lead['speed'])
                best = t if best is None else min(best, t)
            for line in trace:
                for agent, a in line['agents'].items():
                    p = pre(a)
                    c = cars.setdefault(agent, dict(behind_s=0., left_permitted_behind_s=0.))
                    if ((p['context']['corridors']['own'] or {}).get('front') or {}).get('id') == 'slow_leader':
                        c['behind_s'] = round(c['behind_s'] + .1, 1)
                        if p['maneuver_gap_checks']['left']['permitted']:
                            c['left_permitted_behind_s'] = round(c['left_permitted_behind_s'] + .1, 1)
            e = eps[(step, row)]
            horizon = min(leaves, float(report['control_end_time']))
            rows.append(dict(step=step, row=row, passes=int(e['passes'] or 0), lane_changes=int(e['lane_changes'] or 0),
                             leader_lane=lead['lane_id'], leader_pos_m=round(lead['position'], 1),
                             leader_leaves_s=round(leaves, 1), control_end_s=float(report['control_end_time']),
                             best_pass_at_cap_s=round(best, 1), reachable_at_cap=best <= horizon,
                             cars={k: v for k, v in sorted(cars.items()) if v['behind_s']}))
    rows.sort(key=lambda r: (r['passes'] > 0, r['step'], r['row']))
    tally = {('passed' if p else 'no_pass'): dict(rows=sum(1 for r in rows if (r['passes'] > 0) == p),
                                                  reachable_at_cap=sum(1 for r in rows if (r['passes'] > 0) == p and r['reachable_at_cap']))
             for p in (False, True)}
    return dict(note='reachability is a bound, not a simulation: the leader at its depart speed, each car at the cap '
                     'from t=0; a car that cannot pass under it cannot pass at all', tally=tally, rows=rows)


def main():
    result = dict(pasadena_wait_rears=pasadena(), adams_passing=adams())
    OUT.write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
    print(json.dumps(result['pasadena_wait_rears'], indent=1))
    print(json.dumps(result['adams_passing']['tally']))
    for r in result['adams_passing']['rows']:
        if not r['passes']:
            print(r['step'], r['row'], 'reachable' if r['reachable_at_cap'] else 'NOT reachable',
                  r['best_pass_at_cap_s'], r['leader_leaves_s'], r['cars'])


if __name__ == '__main__':
    main()

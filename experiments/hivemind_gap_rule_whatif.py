"""What if the lane-change gap rule asked 1.0 s instead of 1.5 s? An offline count on saved runs (no simulation).

The user, December 3, 2026: "make the "safe" limit in a merge a bit tighter so the cars can merge more freely", then
"Yes, measure it". This reads a step's saved episodes (frames from the planner's record, v05's decisions from
`expert.jsonl`) and, at every decision where one of our cars must leave its lane (`mandatory`, before its change
starts), recomputes the gap rules on the side it must enter with the environment's own neighbour search
(environments/highway_environment_v05.ContinuousMotionLaneGraph):

- the environment's lane mask (environments/i110_merge_env.py:_mask): 2.5 + max(h f, 0.1 f + f^2/9 - l^2/18) each side;
- the environment's projected check (traffic/highway_flow_rl_v04_rewards.maneuver_gap_evidence): the smaller of the gap
  now and 3.1 s on at constant speeds, against max(2.5 + h f, 2.5 + 0.3 f + f^2/9 - l^2/18);
- expert v12's own test (traffic/v15_rule_expert.lane_change_ok): the new leader's headroom under
  l + 0.5 (gap - 2.5 - h v), and MOBIL's brake of the new follower (its IDM model, limit 1.5 m/s^2, unchanged by h).

With h = 1.5 the recomputed rules are checked against what the environment and v05 recorded at the same decision.
The mask has other layers (a 5 s cool-down, internal lanes, a merge-speed gate); a decision the recorded mask refused
although the recomputed gap rules allow it is counted as "another layer" and is never credited to h = 1.0.

Nothing here changes a rule, a driver or a grade.

    python -m experiments.hivemind_gap_rule_whatif outputs/hivemind-mappo/benchmark/pw-01 [--out FILE]
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import statistics
import xml.etree.ElementTree as ET
from pathlib import Path

from environments.highway_environment_v05 import ContinuousMotionLaneGraph
from traffic import v15_rule_expert as v3

HEADWAYS = (1.5, 1.0)
DURATION = 3.1                      # the projected check's horizon (maneuver_gap_evidence)


def mask_need(f, l, h):
    return 2.5 + max(h * f, f * .1 + f * f / 9. - l * l / 18.)


def projected_need(f, l, h):
    return max(2.5 + h * f, 2.5 + .3 * f + f * f / 9. - l * l / 18.)


def sides(speed, neighbors):
    """(follower, leader, gap now, gap 3.1 s on) for 'front' and 'rear' (the environment's own reading)."""
    out = {}
    for direction in ('front', 'rear'):
        n = neighbors.get(direction)
        if not n:
            out[direction] = None
            continue
        other = max(0., speed + n['relative_speed_m_s'])
        follower, leader = (speed, other) if direction == 'front' else (other, speed)
        relative = n['relative_speed_m_s']
        end = n['bumper_gap_m'] + (relative if direction == 'front' else -relative) * DURATION
        out[direction] = dict(id=n['id'], follower=follower, leader=leader, gap=n['bumper_gap_m'], end=end)
    return out


def env_gaps_ok(speed, neighbors, h):
    for s in sides(speed, neighbors).values():
        if s is None:
            continue
        if s['gap'] < mask_need(s['follower'], s['leader'], h):
            return False
        if min(s['gap'], s['end']) < projected_need(s['follower'], s['leader'], h):
            return False
    return True


def v12_parts(speed, neighbors, h, s=v3.SETTINGS):
    """(headroom and IDM part ok, MOBIL part ok, MOBIL brake m/s^2): lane_change_ok with h in the headroom bound."""
    front, rear = neighbors.get('front'), neighbors.get('rear')
    mobil_ok, response = v3.mobil_safe(speed, rear, s)
    front_ok = True
    if front:
        leader = max(0., speed + front['relative_speed_m_s'])
        bound = max(0., leader + .5 * (front['bumper_gap_m'] - 2.5 - h * speed))
        front_ok = (bound - speed >= s['new_front_margin_m_s']
                    and v3.idm_interaction(speed, leader, front['bumper_gap_m']) >= s['new_front_idm_m_s2'])
    return front_ok, mobil_ok, response


def routes_of(path):
    root = ET.parse(path).getroot()
    named = {r.get('id'): r.get('edges').split() for r in root.iter('route') if r.get('id')}
    out = {}
    for v in root.iter('vehicle'):
        inner = v.find('route')
        out[v.get('id')] = inner.get('edges').split() if inner is not None else named[v.get('route')]
    return out


def episode(folder, graph_cache):
    folder = Path(folder)
    net = folder / 'network.net.xml'
    key = net.read_bytes().__hash__()
    graph = graph_cache.get(key)
    if graph is None:
        graph = graph_cache[key] = ContinuousMotionLaneGraph(net)
    routes = routes_of(folder / 'routes.rou.xml')
    frames = {}
    for line in open(folder / 'planner.jsonl', encoding='utf-8'):
        if '"kind":"frame"' in line or '"kind": "frame"' in line:
            d = json.loads(line)
            frames[round(d['t'], 1)] = d['cars']
    decisions = [json.loads(line) for line in open(folder / 'expert.jsonl', encoding='utf-8')]
    tasks = {}
    for d in decisions:
        if d.get('mandatory') in (1, -1):
            tasks.setdefault(d['agent'], []).append(d)
    found = []
    for agent, rows in sorted(tasks.items()):
        rows.sort(key=lambda d: d['t'])
        start = next((d['t'] for d in rows if d.get('maneuver') or d.get('lane') == d['mandatory']), None)
        window = [d for d in rows if (start is None or d['t'] < start + 1e-6) and not d.get('maneuver')]   # the change's own decision too
        ticks = []
        for d in window:
            cars = frames.get(round(d['t'], 1))
            if not cars or agent not in cars:
                continue
            states = {vid: dict(id=vid, lane_id=c[1], lane_position=c[2], speed=c[3], length=c[4], x=c[5], y=c[6],
                                route=routes.get(vid, []), acceleration=0., distance=0., allowed_speed=c[3])
                      for vid, c in cars.items() if vid in routes}
            ego = states[agent]
            if ego['lane_id'].startswith(':'):
                continue
            target, known = graph.adjacent(ego['lane_id'], d['mandatory'])
            if not target or not known:
                continue
            position = ego['lane_position'] / graph.lanes[ego['lane_id']]['length'] * graph.lanes[target]['length']
            neighbors = {direction: graph.neighbor(ego, states, target, position, forward=direction == 'front')
                         for direction in ('front', 'rear')}
            index = d['mandatory'] + 1
            tick = dict(t=d['t'], speed=ego['speed'], recorded_mask=bool((d.get('mask') or [0, 0, 0])[index]),
                        recorded_safe=(d.get('safety') or {}).get('safe'), recorded_response=(d.get('safety') or {}).get('follower_response'),
                        sides={k: (None if v is None else {kk: (round(vv, 3) if isinstance(vv, float) else vv)
                                                            for kk, vv in v.items()})
                               for k, v in sides(ego['speed'], neighbors).items()})
            for h in HEADWAYS:
                front_ok, mobil_ok, response = v12_parts(ego['speed'], neighbors, h)
                tick[str(h)] = dict(env=env_gaps_ok(ego['speed'], neighbors, h), v12_front=front_ok,
                                    v12_mobil=mobil_ok, mobil_brake=None if response is None else round(response, 3))
            ticks.append(tick)
        if ticks:
            found.append(dict(agent=agent, mandatory=rows[0]['mandatory'], change_start=start, ticks=ticks))
    return found


def first(ticks, test):
    return next((t for t in ticks if test(t)), None)


def summarize(tasks):
    agree = dict(start_allowed_recomputed=0, start_refused_recomputed=0, env_both=0, env_recorded_only=0, env_recomputed_only=0, env_neither=0, v12=0, v12_differ=0)
    rows = []
    for task in tasks:
        everything = task['ticks']
        at_start = [t for t in everything if task['change_start'] is not None and abs(t['t'] - task['change_start']) < 1e-6]
        for t in at_start:                               # the decision the change was made at: the mask allowed it
            agree['start_allowed_recomputed' if t['1.5']['env'] else 'start_refused_recomputed'] += 1
        ticks = [t for t in everything if t not in at_start] or everything
        for t in ticks:
            mine = t['1.5']['env']
            agree['env_both' if mine and t['recorded_mask'] else 'env_recorded_only' if t['recorded_mask'] else
                  'env_recomputed_only' if mine else 'env_neither'] += 1
            if t['recorded_safe'] is not None:
                mine12 = t['1.5']['v12_front'] and t['1.5']['v12_mobil']
                agree['v12' if mine12 == t['recorded_safe'] else 'v12_differ'] += 1
        other = {t['t'] for t in ticks if t['1.5']['env'] and not t['recorded_mask']}       # another layer refused

        def env_ok(t, h):
            return t[h]['env'] and t['t'] not in other and (h == '1.5' or True)

        levels = {
            'now (1.5 s, recorded)': lambda t: t['recorded_mask'] and t['recorded_safe'],
            'environment at 1.0 s, v12 unchanged': lambda t: env_ok(t, '1.0') and t['1.5']['v12_front'] and t['1.5']['v12_mobil'],
            'environment and v12 headroom at 1.0 s, MOBIL kept': lambda t: env_ok(t, '1.0') and t['1.0']['v12_front'] and t['1.0']['v12_mobil'],
            'environment and v12 headroom at 1.0 s, MOBIL dropped': lambda t: env_ok(t, '1.0') and t['1.0']['v12_front'],
        }
        row = dict(agent=task['agent'], v05_change_start=task['change_start'], window=[ticks[0]['t'], ticks[-1]['t']],
                   another_layer_refused=len(other), levels={})
        for name, test in levels.items():
            hit = first(ticks, test)
            if hit is None:
                row['levels'][name] = None
                continue
            near = {}
            for direction in ('front', 'rear'):
                s = hit['sides'][direction]
                near[direction] = None if s is None else dict(id=s['id'], gap_m=s['gap'],
                                                              time_gap_s=round(s['gap'] / max(s['follower'], .1), 2))
            row['levels'][name] = dict(t=hit['t'], earlier_s=None if task['change_start'] is None else
                                       round(task['change_start'] - hit['t'], 1), speed=round(hit['speed'], 2),
                                       allowed_ticks=sum(1 for t in ticks if test(t)), ticks=len(ticks),
                                       rear_brake_m_s2=hit['1.0']['mobil_brake'], **near)
        rows.append(row)
    return agree, rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('step')
    parser.add_argument('--out')
    args = parser.parse_args(argv)
    cache, out = {}, []
    for folder in sorted(Path(args.step).glob('episodes/*/*/episode-*')):
        if not (folder / 'planner.jsonl').exists():
            continue
        tasks = episode(folder, cache)
        if tasks:
            agree, rows = summarize(tasks)
            out.append(dict(episode=folder.relative_to(args.step).as_posix(), agreement=agree, tasks=rows))
    total = {}
    for e in out:
        for k, v in e['agreement'].items():
            total[k] = total.get(k, 0) + v
    print('agreement at 1.5 s with what was recorded:', total)
    names = None
    for e in out:
        for r in e['tasks']:
            names = list(r['levels'])
            line = [f"{e['episode'].split('/')[0][:8]} {r['agent']}: v05 {r['v05_change_start']} s, other layer {r['another_layer_refused']}"]
            for name, v in r['levels'].items():
                line.append(f"   {name}: " + ('never' if v is None else
                            f"{v['t']} s ({v['earlier_s']} s earlier), {v['allowed_ticks']}/{v['ticks']} ticks, "
                            f"front {v['front'] and (v['front']['id'], v['front']['gap_m'], v['front']['time_gap_s'])}, "
                            f"rear {v['rear'] and (v['rear']['id'], v['rear']['gap_m'], v['rear']['time_gap_s'])}, "
                            f"rear brake {v['rear_brake_m_s2']}"))
            print('\n'.join(line))
    if names:
        print('\nsummary (tasks with a change start):')
        for name in names:
            earlier = [r['levels'][name]['earlier_s'] for e in out for r in e['tasks']
                       if r['levels'][name] and r['levels'][name]['earlier_s'] is not None]
            count = sum(1 for e in out for r in e['tasks'] if r['v05_change_start'] is not None)
            print(f"  {name}: allowed before v05's change on {sum(x > 0.05 for x in earlier)} of {count} tasks; "
                  f"median earlier {statistics.median(earlier) if earlier else None} s")
    if args.out:
        Path(args.out).write_text(json.dumps(dict(schema='hivemind_gap_rule_whatif_v01', headways=HEADWAYS,
                                                  agreement=total, episodes=out), indent=1), encoding='utf-8')


if __name__ == '__main__':
    main()

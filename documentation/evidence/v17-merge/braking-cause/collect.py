"""Why the nearby cars brake on the I-110 rows: the evidence the README quotes, offline, from saved runs only.

All SUMO; nothing is simulated and no gate, verdict or recorded result changes. Reads expert v11's study-01 runs
(outputs/highway-merge-v16/benchmark/study-01/) and Phase B's v11 reruns with A1's braking log
(outputs/highway-merge-v17/ceiling/b-search/). Writes braking-cause.json here, and raises if a number the README quotes
differs.

How a braking car is named. The journal keeps, for each of our cars at each 0.1 s decision, the car ahead in its own
lane and in each lane beside it, and the cars ahead and behind in the lane it merges into, each with gap and relative
speed. A seen car's speed is our car's speed plus the relative speed, and its acceleration over a step is the change in
that speed over 0.1 s. The car whose rebuilt acceleration equals a failing sample's value is the braking car. On rows
70 and 84, A1's log names the same cars.

Road positions are approximate: metres along sb1 sb2 sb3 sb4 sb5 (mlk_on ends where sb2 starts), from edge lengths in
the run's network, ignoring junction lanes. A seen car ahead sits at our car's position + gap + 4.8 m; a car behind at
our position - 4.8 m - gap. Lane numbers count from the right: sb1-sb3 by lane index; sb4/sb5 index + 1, because sb3_1
continues as sb4_0.

usage: python documentation/evidence/v17-merge/braking-cause/collect.py
"""
from __future__ import annotations

import gzip
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_regrade as G     # noqa: E402
from experiments import v16_regrade as G16   # noqa: E402
from experiments import v17_ceiling as C     # noqa: E402

HERE = Path(__file__).resolve().parent
ROWS = (70, 84, 266, 294, 392, 406)          # the I-110 rows with a nearby-braking failure (row 112 fails on speed)
CONGESTED_M_S = 60. / 3.6                    # SUMO 1.27.1 MSVehicle::congested(): speed under 60 km/h
DT = .1
EXPECTED = dict(
    samples={70: 2, 84: 4, 266: 7, 294: 2, 392: 1, 406: 2},
    braking={70: 'main_2', 84: 'main_2', 266: 'ramp_0', 294: 'main_2', 392: 'main_3', 406: 'main_10'},
    cause={70: 'no_overtaking_on_the_right', 84: 'no_overtaking_on_the_right', 266: 'merging_behind_our_car',
           294: 'cooperation_below_60', 392: 'no_overtaking_on_the_right', 406: 'no_overtaking_on_the_right'},
    a1_agrees={70: True, 84: True},
    passes_without={70: True, 84: True, 266: False, 294: True, 392: True, 406: True},
    hard_drops={70: 6, 84: 10, 266: 1, 294: 8, 392: 1, 406: 11})


def _episode(directory):
    return sorted(Path(directory).glob('episode-*'))[0]


def road(ep):
    """Edge offsets and lane lengths from the run's network."""
    net = ET.parse(ep / 'network.net.xml').getroot()
    length = {}
    for e in net.findall('edge'):
        if e.get('function') != 'internal':
            length[e.get('id')] = max(float(l.get('length')) for l in e.findall('lane'))
    off = dict(sb1=0.)
    for a, b in (('sb1', 'sb2'), ('sb2', 'sb3'), ('sb3', 'sb4'), ('sb4', 'sb5')):
        off[b] = off[a] + length[a]
    off.update(sb0=-length['sb0'], mlk_on=off['sb2'] - length['mlk_on'], vernon_off=off['sb3'])
    shift = dict(sb0=1, sb1=0, sb2=0, sb3=0, sb4=1, sb5=1, mlk_on=0, vernon_off=-1)
    ending = off['sb3'] + length['sb3']        # sb3_0, the lane the ramp joins, ends here (no onward connection)
    return off, shift, ending


def place(lane_id, pos, off, shift):
    if not lane_id or lane_id.startswith(':'):
        return None, None
    edge, idx = lane_id.rsplit('_', 1)
    return off[edge] + pos, int(idx) + shift[edge]


def journal(ep):
    with gzip.open(ep / 'actions.jsonl.gz', 'rt', encoding='utf-8') as h:
        return [json.loads(x) for x in h]


def views(lines, off, shift):
    """{decision time: {car: state}}; our cars from their own state, others as the first of our cars to see them."""
    out = {}
    for x in lines:
        T = round(x['time'] - DT, 1)
        cars = {}
        for a, info in sorted(x['agents'].items()):
            pre = ((info.get('v04_reward_audit') or {}).get('pre_action') or {})
            ego = pre.get('ego_state') or {}
            if ego.get('speed') is None:
                continue
            c, L = place(ego['lane_id'], ego['lane_position'], off, shift)
            m = info.get('maneuver') or {}
            cars[a] = dict(v=ego['speed'], a=ego.get('acceleration'), x=c, lane=L, lane_id=ego['lane_id'], ours=True,
                           seen_by=a, how='self', request=info.get('lane_request'), moving=bool(m.get('in_progress')))
        for a, info in sorted(x['agents'].items()):
            pre = ((info.get('v04_reward_audit') or {}).get('pre_action') or {})
            ctx, ego = pre.get('context') or {}, pre.get('ego_state') or {}
            me = cars.get(a)
            if not me or me['x'] is None:
                continue
            spots = [((cor or {}).get('front'), (cor or {}).get('lane_id'), me['lane'] + dict(own=0, left=1, right=-1)[k],
                      'ahead', f'{k}-front') for k, cor in sorted((ctx.get('corridors') or {}).items())]
            entry = ctx.get('entry') or {}
            if entry.get('target_lane'):
                tl = place(entry['target_lane'], 0., off, shift)[1]
                spots += [(entry.get('front'), entry['target_lane'], tl, 'ahead', 'entry-front'),
                          (entry.get('rear'), entry['target_lane'], tl, 'behind', 'entry-rear')]
            for n, lane_id, L, side, how in spots:
                if not n or not n.get('id') or n['id'] in cars:
                    continue
                gap = n['bumper_gap_m']
                cars[n['id']] = dict(v=ego['speed'] + n['relative_speed_m_s'], a=None, lane=L, lane_id=lane_id,
                                     x=me['x'] + gap + 4.8 if side == 'ahead' else me['x'] - 4.8 - gap, ours=False,
                                     seen_by=a, how=how, gap_m=gap)
        out[T] = cars
    return out


def acceleration(V, car, T):
    now, before = V.get(T, {}).get(car), V.get(round(T - DT, 1), {}).get(car)
    if now is None:
        return None
    if now['ours']:
        return now['a']
    return None if before is None else (now['v'] - before['v']) / DT


def hard_drops(V, car):
    """The car's braking episodes below -3 m/s^2 over the whole run (consecutive steps joined), with the speed it had
    before each and the lowest step acceleration."""
    drops, current = [], None
    for T in sorted(V):
        a = acceleration(V, car, T)
        if a is not None and a < -3:
            before = V[round(T - DT, 1)][car]['v']
            if current and abs(T - current['last'] - DT) < 1e-6:
                current.update(last=T, steps=current['steps'] + 1, low=min(current['low'], a),
                               after=V[T][car]['v'])
            else:
                current = dict(first=T, last=T, steps=1, low=a, before=before, after=V[T][car]['v'])
                drops.append(current)
        else:
            current = None
    return [dict(t=d['first'], steps=d['steps'], speed_before=round(d['before'], 2), speed_after=round(d['after'], 2),
                 lowest_m_s2=round(d['low'], 2)) for d in drops]


def vtypes(ep):
    routes = ET.parse(ep / 'routes.rou.xml').getroot()
    factor = {vt.get('id'): float(vt.get('speedFactor')) for vt in routes.findall('vType')}
    return {v.get('id'): (v.get('type'), factor[v.get('type')], v.get('route')) for v in routes.findall('vehicle')}


def left_leader(V, T, car, types, legal):
    """The nearest seen car ahead in the lane to the braking car's left, at the decision before the drop, and whether
    SUMO's overtaking check could act on it: deltaV = max(the two cars' top-speed difference, the speed difference)
    > 0 (MSAbstractLaneChangeModel::canOvertakeRight, with top speed = speedFactor x the lane's limit)."""
    view, me = V[round(T - DT, 1)], V[round(T - DT, 1)][car]
    ahead = sorted((c['x'] - me['x'], cid) for cid, c in view.items()
                   if c['lane'] == me['lane'] + 1 and c['x'] is not None and c['x'] > me['x'])
    ours_left = sorted(cid for cid, c in view.items() if c['ours'] and c['lane'] == me['lane'] + 1
                       and c['x'] is not None and 0 < c['x'] - me['x'] < 150)
    if not ahead:
        return dict(car=None, ours_in_that_lane_within_150_m_ahead=ours_left)
    dist, cid = ahead[0]
    top = lambda k: round(types[k][1] * legal, 2)
    delta = max(top(car) - top(cid), me['v'] - view[cid]['v'])
    return dict(car=cid, ours=view[cid]['ours'], ahead_m=round(dist, 1), speed=round(view[cid]['v'], 2),
                top_speed=top(cid), braking_car_top_speed=top(car), delta_v=round(delta, 2),
                could_trigger=bool(delta > 0), ours_in_that_lane_within_150_m_ahead=ours_left)


def changes(ep, times, window=3.):
    return [{k: c.get(k) for k in ('time', 'id', 'from', 'to', 'reason', 'speed', 'leaderGap', 'followerGap',
                                   'followerSpeed')}
            for c in (c.attrib for c in ET.parse(ep / 'lanechanges.xml').getroot())
            if any(abs(float(c['time']) - T) <= window + 1e-6 for T in times)]


def whatif(directory, report, agent):
    """The car re-graded (option 1) on the same trace with its nearby-braking samples left out. Sizing only."""
    car = [dict(s, sample=dict(s['sample'])) for s in G16.episode_steps(directory, report, G16.WIDE_WAIT_M_S)[agent]]
    for s in car:
        if s['sample']['neighbor_acceleration'] is not None and s['sample']['neighbor_acceleration'] < -3:
            s['sample']['neighbor_acceleration'] = None
    alt = G.grade(car, report['quality_merges'][agent], G.RULES)
    history = [car[i]['sample'] for i in G.window(car)]
    return dict(qualified=alt['qualified'], speed_match=round(alt['speed_match_fraction'], 3),
                stop_s=round(alt['stop_seconds'], 2), approach_stop_s=alt['full_approach_stop_seconds'],
                max_abs_jerk_m_s3=round(max(abs(s['jerk']) for s in history if s['jerk'] is not None), 2),
                override_share=round(sum(s['override'] for s in history) / len(history), 3))


def a1_names(row, agent, window):
    """Phase B's v11 rerun of the row with A1's log: the braking cars it names inside the graded window."""
    reruns = C._first(C.out_dir('b-search'), 'rule:expert-v11')
    if ('rule:expert-v11', row) not in reruns:
        return None
    path = _episode(reruns[('rule:expert-v11', row)]['directory']) / 'neighbour-braking.jsonl'
    if not path.exists():
        return None
    return sorted({(round(x['time_s'], 1), x['braking'], round(x['acceleration_m_s2'], 2)) for x in C._jsonl(path)
                   if x['agent'] == agent and window[0] - 1e-6 <= x['time_s'] <= window[1] + 1e-6
                   and x['acceleration_m_s2'] < -3})


def row_evidence(row, record, agent):
    directory = Path(record['directory'])
    ep = _episode(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    steps = G16.episode_steps(directory, report, G16.WIDE_WAIT_M_S)[agent]
    idx = G.window(steps)
    window = [steps[idx[0]]['t'], steps[idx[-1]]['t']]
    samples = [dict(t=round(steps[i]['t'], 1), value=steps[i]['sample']['neighbor_acceleration'])
               for i in idx if steps[i]['sample']['neighbor_acceleration'] is not None
               and steps[i]['sample']['neighbor_acceleration'] < -3]
    off, shift, ending = road(ep)
    lines = journal(ep)
    V = views(lines, off, shift)
    types = vtypes(ep)
    # the main road's limit in this episode (the ramp's lower limit is ignored; every braking car is on the main road)
    legal = max(cor['legal_speed_m_s'] for x in lines for info in x['agents'].values()
                for cor in (((info.get('v04_reward_audit') or {}).get('pre_action') or {}).get('context') or {})
                .get('corridors', {}).values() if cor and cor.get('legal_speed_m_s'))
    named = []
    for s in samples:
        T = s['t']
        cands = [(cid, acceleration(V, cid, T)) for cid in V.get(T, {}) if cid != agent]
        match = sorted(cid for cid, a in cands if a is not None and abs(a - s['value']) < .05)
        if len(match) != 1:
            raise ValueError(f'row {row} t {T}: {len(match)} cars match the sample {s["value"]}')
        cid = match[0]
        before, now, us = V[round(T - DT, 1)][cid], V[T][cid], V[T][agent]
        named.append(dict(t=T, value=round(s['value'], 3), car=cid, ours=now['ours'], type=types[cid][0],
                          route=types[cid][2], lane_id=now['lane_id'], lane=now['lane'],
                          speed_before=round(before['v'], 2), speed_after=round(now['v'], 2),
                          from_our_car_m=None if now['x'] is None or us['x'] is None else round(now['x'] - us['x'], 1),
                          seen_by=f"{now['seen_by']} as {now['how']}",
                          to_lane_end_m=round(ending - now['x'], 1) if now['lane'] == 0 and now['x'] is not None
                          and (now['lane_id'] or '').startswith(('sb2_', 'sb3_')) else None,
                          left_leader=left_leader(V, T, cid, types, legal)))
    cars = sorted({n['car'] for n in named})
    if len(cars) != 1:
        raise ValueError(f'row {row}: more than one braking car {cars}')
    car = cars[0]
    drops = hard_drops(V, car)
    # The cause, by the rules the README states.
    at_60 = all(n['speed_before'] >= CONGESTED_M_S - .01 for n in named)
    if at_60 and all(n['left_leader']['car'] is None or not n['left_leader']['ours'] for n in named) and \
            any(n['left_leader']['car'] is None or n['left_leader']['could_trigger'] or
                not n['left_leader']['ours_in_that_lane_within_150_m_ahead'] for n in named):
        cause = 'no_overtaking_on_the_right'
    elif named[0]['lane'] == 0 and named[0]['to_lane_end_m'] is not None:
        cause = 'merging_behind_our_car'
    elif all(n['speed_before'] < CONGESTED_M_S for n in named):
        cause = 'cooperation_below_60'
    else:
        cause = 'unclassified'
    result = dict(row=row, case=record['fields']['case'], seed=record['fields']['seed'], subject=agent,
                  failures=record['failures'], window_s=window, legal_speed_m_s=legal, samples=named,
                  braking_car=car, cause=cause, hard_drops_whole_run=drops,
                  lane_changes_within_3_s=changes(ep, [n['t'] for n in named]),
                  a1=a1_names(row, agent, window), without_braking_samples=whatif(directory, report, agent),
                  other_graded_cars={a: q['qualified'] for a, q in
                                     G.episode_quality(G16.episode_steps(directory, report, G16.WIDE_WAIT_M_S),
                                                       report, G.RULES).items() if a != agent})
    if cause == 'merging_behind_our_car':
        result['merge'] = merging_detail(V, car, named[0]['t'], ep)
    if cause == 'cooperation_below_60':
        result['cooperation'] = cooperation_detail(V, car, ep, types, legal)
    return result


def merging_detail(V, car, T, ep):
    """Row 266: at the first sample, the nearest car of ours in the lane to the braking car's left, behind or beside
    it: how far its front is from the braking car's rear, its speed; and when the braking car changed lanes."""
    view, me = V[round(T - DT, 1)], V[round(T - DT, 1)][car]
    beside = sorted((me['x'] - 4.8 - c['x'], cid) for cid, c in view.items()
                    if c['ours'] and c['lane'] == me['lane'] + 1 and c['x'] is not None and -4.8 <= me['x'] - c['x'] <= 30)
    passed = next((t for t in sorted(V) if t >= T and beside and V[t].get(beside[0][1], {}).get('x') is not None
                   and V[t].get(car, {}).get('x') is not None and V[t][beside[0][1]]['x'] - 4.8 >= V[t][car]['x']), None)
    own = [c.attrib for c in ET.parse(ep / 'lanechanges.xml').getroot() if c.get('id') == car]
    return dict(car_beside=None if not beside else beside[0][1],
                its_front_behind_braking_rear_m=None if not beside else round(beside[0][0], 1),
                its_speed=None if not beside else round(view[beside[0][1]]['v'], 2),
                braking_car_speed=round(me['v'], 2), our_car_fully_past_at=passed,
                braking_car_lane_changes=[{k: c[k] for k in ('time', 'from', 'to', 'reason', 'leaderGap', 'followerGap')}
                                          for c in own])


def cooperation_detail(V, car, ep, types, legal):
    """Row 294: the SUMO ramp car that later merges in front of the braking car. It isn't seen by our cars while the
    braking happens, so its position then is bounded from where it is seen before and after: once assuming its speed
    stayed within the speeds seen, once only that it stayed between 0 and its top speed on the main road."""
    ramp = [cid for cid, t in types.items() if t[2] == 'ramp' and not cid.startswith('agent_')]
    out = {}
    for cid in ramp:
        seen = sorted(t for t in V if cid in V[t] and V[t][cid]['x'] is not None)
        speeds = [V[t][cid]['v'] for t in seen]
        record = [c.attrib for c in ET.parse(ep / 'lanechanges.xml').getroot() if c.get('id') == cid]
        gaps = [(seen[i], seen[i + 1]) for i in range(len(seen) - 1) if seen[i + 1] - seen[i] > DT + 1e-6]
        out[cid] = dict(type=types[cid][0], seen_before=None, seen_after=None, unseen=None,
                        speed_range=[round(min(speeds), 2), round(max(speeds), 2)] if speeds else None,
                        lane_changes=[{k: c[k] for k in ('time', 'from', 'to', 'reason', 'followerGap', 'followerSpeed')}
                                      for c in record])
        if gaps:
            t0, t1 = max(gaps, key=lambda g: g[1] - g[0])
            out[cid].update(seen_before=dict(t=t0, x=round(V[t0][cid]['x'], 1)),
                            seen_after=dict(t=t1, x=round(V[t1][cid]['x'], 1)), unseen=[round(t0 + DT, 1), round(t1 - DT, 1)])
            first = hard_drops(V, car)
            sustained = next((d for d in first if d['steps'] > 3 and t0 < d['t'] < t1), None)
            if sustained:
                T = round(sustained['t'] - DT, 1)
                ahead = sorted(c['x'] for k, c in V[T].items() if c['lane'] == 0 and c['x'] is not None
                               and c['ours'] and c['x'] > V[t0][cid]['x'])
                cap = ahead[0] - 4.8 if ahead else float('inf')     # one lane: it stays behind our car ahead of it

                def bound(lo_v, hi_v):
                    hi = min(V[t0][cid]['x'] + (T - t0) * hi_v, V[t1][cid]['x'] - (t1 - T) * lo_v, cap)
                    lo = max(V[t0][cid]['x'] + (T - t0) * lo_v, V[t1][cid]['x'] - (t1 - T) * hi_v)
                    front = V[T][car]['x']
                    return dict(x=[round(lo, 1), round(hi, 1)], ahead_of_braking_front_m=[round(lo - front, 1),
                                                                                          round(hi - front, 1)])
                out[cid]['at_sustained_braking'] = dict(
                    t=sustained['t'], braking=sustained, braking_car_front_x=round(V[T][car]['x'], 1),
                    braking_car_lane=V[T][car]['lane'], our_lane0_car_ahead_rear_x=round(cap, 1),
                    bound_seen_speeds=bound(min(speeds), max(speeds)),
                    bound_any_speed=bound(0., types[cid][1] * legal))
    return out


def main():
    study = C.study_records()
    data, subjects = C.baseline()
    rows = {row: row_evidence(row, study[row], subjects[row]) for row in ROWS}
    got = dict(samples={r: len(e['samples']) for r, e in rows.items()},
               braking={r: e['braking_car'] for r, e in rows.items()},
               cause={r: e['cause'] for r, e in rows.items()},
               a1_agrees={r: sorted({(n['t'], n['car'], round(n['value'], 2)) for n in e['samples']}) == e['a1']
                          for r, e in rows.items() if e['a1'] is not None},
               passes_without={r: e['without_braking_samples']['qualified'] for r, e in rows.items()},
               hard_drops={r: len(e['hard_drops_whole_run']) for r, e in rows.items()})
    wrong = {k: (v, got[k]) for k, v in EXPECTED.items() if got[k] != v}
    if wrong:
        raise ValueError(f'The README\'s numbers differ from the runs: {wrong}')
    if any(n['ours'] for e in rows.values() for n in e['samples']):
        raise ValueError('A braking car is one of ours')
    result = dict(schema='highway_merge_v17_braking_cause_v01', simulator='SUMO 1.27.1 (libsumo); no physics',
                  source='outputs/highway-merge-v16/benchmark/study-01 (expert v11), '
                         'outputs/highway-merge-v17/ceiling/b-search (A1 log, rows 70 and 84)',
                  charged_s=0., congested_below_m_s=round(CONGESTED_M_S, 4), counts=got,
                  rows={str(r): e for r, e in rows.items()})
    (HERE / 'braking-cause.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    for r, e in rows.items():
        print(r, e['braking_car'], e['cause'], [(n['t'], n['speed_before'], n['lane_id'], n['from_our_car_m'],
                                                (n['left_leader'] or {}).get('car')) for n in e['samples']])
    print(json.dumps({k: v for k, v in got.items()}, default=str))


if __name__ == '__main__':
    main()

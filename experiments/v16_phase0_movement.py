"""Plan v16 Phase 0c: the movement checks M1-M4 as gates, scored for expert v3 on the 70 development rows.

User decision of November 28, 2026: "Yes, run Phase 0" (decision v16-1). Offline, from saved SUMO records only
(expert v3, v15 Phase 2 run 3); nothing simulated or charged; post hoc (the records were saved before the checks
were proposed as gates).

What is scored:
- **Merging cars:** every controlled car with a stable-merge status at some decision (a ramp car). That is the 31
  yield-line cars `traffic/v15_movement.episode_cars` finds (scored by that function unchanged) and the cars that
  merge by a lane change from an auxiliary lane (the ramp120 and ramp180 cases), scored by the same `car_checks`
  on the same samples (speed, realized acceleration, own-lane leader, up to merge completion). For the lane-change
  merges M3's mainline speed is the median speed of the target lane's front car in the 10 s before the lane-change
  request (the records hold no rear car for that lane): an inferred value, labelled so.
- **Mainline cars** (every other controlled car), over the whole drive: M1 (hard braking with no close leader) and
  M2 (time below 5 m/s with no close leader), to show what a gate on every car would do. M4 is for ramp cars only.
- **Where the road forces it** (exemptions): for the 12 stream cars, the least time below 5 m/s any driver keeping
  v3's gap rule and run-up must spend (`forced_below_5_s` of documentation/evidence/v15-stream-gaps, an upper-bound
  best case), and for every yield-line car the steady deceleration that stops it at the line from its first
  decision, v^2 / 2d: under 2.0 m/s^2, M1 can be met by braking at once.

Usage: python experiments/v16_phase0_movement.py   (writes documentation/evidence/v16-phase0/movement.*)
"""
from __future__ import annotations

import collections
import ctypes
import gzip
import json
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from traffic import v15_movement as M      # noqa: E402

SCHEMA = 'highway_merge_v16_phase0_movement_v01'
RUN, DRIVER = 'outputs/highway-merge-v15/phase-2/run-03', 'rule:expert-v3'
STREAM_GAPS = 'documentation/evidence/v15-stream-gaps/stream_gaps.json.gz'
OUT = 'documentation/evidence/v16-phase0'
LABEL = ('offline reading of saved SUMO records (expert v3, v15 Phase 2 run 3, development rows); nothing simulated; '
         'post hoc')
S = M.SETTINGS


def below_normal():
    if hasattr(ctypes, 'windll'):
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)


def records(root=ROOT):
    rows = {}
    for line in (root / RUN / 'results.jsonl').read_text(encoding='utf-8').splitlines():
        if line.strip():
            r = json.loads(line)
            f = r['fields']
            if (f['driver'] == DRIVER and f['row_set'] == 'v15-development' and f['background'] == 'idm'
                    and r['attempt'] == 'first'):
                rows.setdefault(f['row'], r)
    assert sorted(rows) == list(range(70)), len(rows)
    return rows


def episode_dir(record, root=ROOT):
    found = sorted((root / RUN / 'episodes' / record['key'][:16] / 'first').glob('episode-*'))
    assert len(found) == 1, (record['key'], found)
    return found[0]


def lane_change_car(track):
    """M1-M4 inputs for a car that merges by a lane change: (samples, merged, mainline speed, t0, t_merge)."""
    t0 = track[0][0]
    merge = next(((t, a) for t, a in track if a.get('merge_completed')), None)
    t_end = merge[0] if merge else track[-1][0]
    request = next((t for t, a in track if a.get('lane_request') and t <= t_end), None)
    samples, mainline = [], []
    for t, a in track:
        if t > t_end:
            break
        v = a['v04_reward_audit']['measured_speed_m_s']
        corridors = (a.get('flow_context') or {}).get('corridors') or {}
        samples.append(dict(t=t, v=v, a=a.get('realized_acceleration'), front=(corridors.get('own') or {}).get('front')))
        ref = request if request is not None else t_end
        left = (corridors.get('left') or {}).get('front')
        if left and ref - S['mainline_window_s'] <= t <= ref:
            mainline.append(v + left['relative_speed_m_s'])
    speed = statistics.median(mainline) if mainline else None
    return samples, merge is not None, speed, t0, (merge[0] - t0) if merge else None


def mainline_car(track):
    """M1 and M2 over a mainline car's whole drive (no merge)."""
    run = m1 = crawl = 0
    for _, a in track:
        v = a['v04_reward_audit']['measured_speed_m_s']
        if v is None:                       # no measured speed (the car has left the road)
            continue
        front = (((a.get('flow_context') or {}).get('corridors') or {}).get('own') or {}).get('front')
        near = M.close_leader(front, v)
        acc = a.get('realized_acceleration')
        run = run + 1 if (acc is not None and acc <= -S['m1_brake_m_s2'] and not near) else 0
        m1 = max(m1, run)
        crawl += v < S['m2_speed_m_s'] and not near
    return dict(m1_brake_run=m1, m2_crawl_s=round(crawl * S['dt_s'], 1),
                flags=dict(m1=m1 >= S['m1_decisions'], m2=crawl * S['dt_s'] > S['m2_limit_s']))


def m4_open(samples):
    """M4's reversals counted only where the fall ends with no close leader (a proposed exemption: slowing again
    behind a leader that stops and goes is the leader's doing)."""
    low = high = None
    count = 0
    for x in samples:
        v = x['v']
        if high is None:
            low = v if low is None else min(low, v)
            if v >= low + S['m4_swing_m_s']:
                high = v
        else:
            high = max(high, v)
            if v <= high - S['m4_swing_m_s']:
                count += not M.close_leader(x.get('front'), v)
                low, high = v, None
    return count


def first_stop(track):
    """(speed, distance to the stop line) at a yield-line car's first active entry, else None."""
    for _, a in track:
        e = (a.get('flow_context') or {}).get('entry') or {}
        if e.get('entry_active'):
            return a['v04_reward_audit']['measured_speed_m_s'], e['distance_to_start_m']
    return None


def row_result(job):
    below_normal()
    row, record = job
    episode = episode_dir(record)
    raw = [json.loads(x) for x in gzip.open(episode / 'actions.jsonl.gz', 'rt', encoding='utf-8') if x.strip()]
    tracks = collections.defaultdict(list)
    for r in raw:
        for agent, a in r['agents'].items():
            tracks[agent].append((r['time'], a))
    merging = {agent for agent, tr in tracks.items() if any(a.get('stable_merge_status') for _, a in tr)}
    yield_cars = M.episode_cars(episode)
    cars, mainline = {}, {}
    for agent in sorted(tracks):
        if agent in yield_cars:
            c = yield_cars[agent]
            stop = first_stop(tracks[agent])
            cars[agent] = dict(kind='yield line', t_merge=c['t_merge'], checks=c['checks'], m4_open=m4_open(c['samples']),
                               ramp_leader_stopped_s=c['ramp_leader_stopped_s'], mainline_speed=c['mainline_speed'],
                               situation=M.situation(c, record['fields']['case']),
                               start_speed=round(stop[0], 2), stop_m=round(stop[1], 2),
                               stop_decel_m_s2=round(stop[0] ** 2 / (2. * max(stop[1], .1)), 3))
        elif agent in merging:
            samples, merged, speed, t0, t_merge = lane_change_car(tracks[agent])
            checks = M.car_checks(samples, merged, speed)
            cars[agent] = dict(kind='lane change', t_merge=t_merge, checks=checks, mainline_speed=speed, m4_open=m4_open(samples),
                               situation='lane change', start_speed=round(samples[0]['v'], 2))
        else:
            mainline[agent] = mainline_car(tracks[agent])
    return dict(row=row, case=record['fields']['case'], passed_recorded=record['passed'],
                failures_recorded=record['failures'], cars=cars, mainline=mainline)


def forced_crawl(root=ROOT):
    """{(row, agent): forced_below_5_s} for the stream cars."""
    data = json.loads(gzip.open(root / STREAM_GAPS, 'rt', encoding='utf-8').read())
    return {(e['row'], agent): c['forced_below_5_s'] for e in data for agent, c in e['cars'].items()}


def summarize(results, forced):
    groups = collections.defaultdict(list)
    for e in results:
        for agent, c in e['cars'].items():
            groups[c['situation']].append((e['row'], agent, c))
    table = {}
    for g, cars in sorted(groups.items()):
        ch = [c['checks'] for _, _, c in cars]
        m3 = [x['m3'] for x in ch if x['m3'] is not None]
        table[g] = dict(cars=len(cars), rows=len({r for r, _, _ in cars}), merged=sum(x['merged'] for x in ch),
                        m1=sum(x['flags']['m1'] for x in ch), m2=sum(x['flags']['m2'] for x in ch),
                        m4=sum(x['flags']['m4'] for x in ch), fails=sum(x['fails'] for x in ch),
                        m3_flags=sum(not x['passed'] for x in m3), m3_applies=len(m3))
    # exemptions where the road forces the movement
    exempt = []
    for e in results:
        for agent, c in e['cars'].items():
            f = forced.get((e['row'], agent))
            x = c['checks']
            exempt.append(dict(row=e['row'], agent=agent, situation=c['situation'], kind=c['kind'],
                               m1_run=x['m1_brake_run'], m2_crawl_s=x['m2_crawl_s'], m4=x['m4_reversals'],
                               m4_open=c['m4_open'],
                               forced_below_5_s=f, stop_decel_m_s2=c.get('stop_decel_m_s2'),
                               m2_over_forced_s=None if f is None else round(x['m2_crawl_s'] - f, 1),
                               merge_speed=x['merge_speed'], mainline_speed=c['mainline_speed'],
                               t_merge=c['t_merge']))
    mains = [(e['row'], a, m) for e in results for a, m in e['mainline'].items()]
    main_table = dict(cars=len(mains), rows=len({r for r, _, _ in mains}),
                      m1=sum(m['flags']['m1'] for _, _, m in mains), m2=sum(m['flags']['m2'] for _, _, m in mains),
                      m1_rows=sorted({r for r, _, m in mains if m['flags']['m1']}),
                      m2_rows=sorted({r for r, _, m in mains if m['flags']['m2']}))
    rows_with_merging = sorted({e['row'] for e in results if e['cars']})
    rows_failing_any = sorted({e['row'] for e in results for c in e['cars'].values() if c['checks']['fails']})
    return dict(by_situation=table, mainline=main_table, cars=exempt, rows_with_merging_cars=rows_with_merging,
                rows_failing_any=rows_failing_any)


def main(root=ROOT):
    below_normal()
    recs = records(root)
    with ProcessPoolExecutor(max_workers=8) as pool:
        results = list(pool.map(row_result, sorted(recs.items())))
    summary = summarize(results, forced_crawl(root))
    out = root / OUT
    out.mkdir(parents=True, exist_ok=True)
    with gzip.open(out / 'movement.json.gz', 'wt', encoding='utf-8') as handle:
        json.dump(dict(schema=SCHEMA, label=LABEL, settings=S, rows=results), handle, sort_keys=True)
    (out / 'movement.summary.json').write_text(json.dumps(dict(schema=SCHEMA, label=LABEL, **summary), indent=1,
                                                          sort_keys=True) + '\n', encoding='utf-8', newline='\n')
    return summary


if __name__ == '__main__':
    s = main()
    print(json.dumps(s['by_situation'], indent=1))
    print(json.dumps(s['mainline']))
    print('rows with merging cars', len(s['rows_with_merging_cars']), 'rows failing any', len(s['rows_failing_any']))

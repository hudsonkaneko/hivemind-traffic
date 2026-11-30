"""Hive-mind MAPPO plan v01, Phase 0: what opening a gap would have cost. Offline, from saved SUMO records only.

User decision of November 29, 2026: "Yes, start Phase 0". Nothing is simulated in SUMO or charged; post hoc; open loop
except the simple follower model named below.

The count (experiments/hivemind_phase0.py) lists the ramp cars that waited at a yield line while a mainline car of
OURS was among the cars their driver let pass. For each such car this asks plan v16 Phase 0b's question with the same
tools: could that car of ours have eased off early and gently so the ramp car crossed in front of it, how much sooner
would the ramp car have crossed, and what would it have cost our car and the cars behind it?

Method (plan v16's, unchanged: experiments/v15_stream_gaps.py and experiments/v16_phase0_gaps.py):
- **The stream** at the ramp's stop point is rebuilt from the ramp cars' records (each mainline car's passing time and
  speed, experiments/v15_expert_v4_replay.observe).
- **The gap test** is the rule driver's own (the car behind the gap may brake at most 2.0 m/s^2 by its IDM, the car
  ahead must have passed 1 s before), judged at the best case: the earliest crossing each gap allows and the highest
  line speed the ramp car could have then, with the curve cap at the line. If a car is ahead on the ramp, no crossing
  is tried before that car's own recorded crossing plus 1 s.
- **Helping:** from the call, the helper (a mainline car of ours, the car behind a gap that fails the test and comes
  before the first gap that passes) brakes at 1.0 m/s^2 by dv, then holds. The least dv (0.1 m/s steps, never below
  5 m/s) and, for it, the earliest crossing that passes the test. Two call times: the ramp car's first decision at the
  entry (`first`), and the first instant from then on with the helper within 150 m in a straight line (`in_range`,
  the message range).
- **The cost:** the helper and the stream behind it follow by IDM with their own SUMO parameters (our cars by the
  'controlled' type's numbers, a proxy: they are driven by the rule driver, not by IDM), with and without the
  slowdown and the merge. Per car: hardest braking, and how far behind the no-help run it is 20 s after the merge.

What this is not: a simulation. SUMO's cars would react; the ramp car's own driver would have to take the gap; and the
merge gate's speed band would follow the new stream. It sizes the room, it does not predict a pass.

Usage: python experiments/hivemind_phase0_cost.py --records <benchmark folder>
       (reads documentation/evidence/hivemind-phase0/episodes.json.gz, writes cost.* beside it)
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import hivemind_phase0 as H               # noqa: E402
from experiments import v15_expert_v4_replay as X          # noqa: E402
from experiments import v15_stream_gaps as SG              # noqa: E402
from experiments import v16_phase0_gaps as G               # noqa: E402
from traffic import v15_rule_expert as v3                  # noqa: E402

SCHEMA = 'hivemind_phase0_cost_v01'
LABEL = ('offline reading of saved SUMO records and of the stream plan v16\'s stream-gap tool rebuilds from them; open '
         'loop except an IDM follower model; nothing simulated in SUMO; post hoc')
DT = .1
SAFE = v3.SETTINGS['entry_safe_m_s2']
HEADWAY = v3.SETTINGS['yield_headway_s']
APPROACH = {'gentle_1.9': 1.9, 'best_case_4.5': SG.BRAKE}
CALLS = ('first', 'in_range')


def plain_ids(data):
    """Strip the environment's lane-change tag from neighbour ids in place (a NUL and 'occupied:<lane>' after the
    vehicle id while that car is part-way through a lane change): the car is the same one, and the stream tools look
    cars up by their plain id."""
    for agents in data['actions'].values():
        for a in agents.values():
            fc = a.get('flow_context') or {}
            found = [(fc.get('entry') or {}).get(k) for k in ('front', 'rear')]
            found += [(c or {}).get('front') for c in (fc.get('corridors') or {}).values()]
            for neighbour in found:
                if neighbour and '\x00' in str(neighbour['id']):
                    neighbour['id'] = str(neighbour['id']).split('\x00')[0]
    return data


def positions(data, agent):
    """{t: (x, y, lane)} of a controlled car at each decision's own time."""
    out = {}
    for t, agents in data['actions'].items():
        a = agents.get(agent)
        es = (((a or {}).get('v04_reward_audit') or {}).get('pre_action') or {}).get('ego_state')
        if es:
            out[X._t(t - DT)] = (es['x'], es['y'], es['lane_id'])
    return out


def crossed(where, source):
    """The first decision time at which a car that was on `source` is on another lane, or None."""
    seen = False
    for t in sorted(where):
        lane = where[t][2]
        if lane == source:
            seen = True
        elif seen:
            return t
    return None


def ramp_leader(data, agent, approach, t0, ramps):
    """(id, crossing time or None) of the car ahead of `agent` on the ramp at its first decision at the entry, or
    (None, None). Ours: its own recorded crossing. A SUMO car: the first decision at which it is no longer the car
    ahead."""
    a = data['actions'].get(X._t(t0 + DT), {}).get(agent) or {}
    front = (((a.get('flow_context') or {}).get('corridors') or {}).get('own') or {}).get('front')
    if not front:
        return None, None
    leader = str(front['id']).split('\x00')[0]
    if not (leader in ramps or leader.startswith('ramp')):
        return None, None
    if leader in data['expert']:
        return leader, crossed(positions(data, leader), approach[0])
    for t in sorted(data['actions']):
        tau = X._t(t - DT)
        if tau <= t0:
            continue
        a = data['actions'][t].get(agent)
        if not a:
            break
        f = (((a.get('flow_context') or {}).get('corridors') or {}).get('own') or {}).get('front')
        if not f or str(f['id']).split('\x00')[0] != leader:
            return leader, tau
    return leader, None


def car_plans(job):
    """Every gap a helper of ours could open for one ramp car, sized as the module text says."""
    H.below_normal()
    step, row, case, episode, agent, helpers, failing = job
    out = dict(step=step, row=row, case=case, agent=agent, failing=failing, helpers=helpers, plans=[])
    try:
        data = plain_ids(X.load(episode))
        approach = X.approach_of(data, agent)
        if approach is None:
            return dict(out, skipped='no active yield entry')
        params = dict(data['params'])
        params['controlled'] = next(p for vid, p in data['params'].items() if vid.startswith('agent'))
        ramps = set(X.ramp_agents(data, approach))
        tracks = X.Tracks(X.observe(data, approach))
        stream = []
        for vid in tracks.cars():
            p, v, _ = SG.passing(tracks, vid)
            stream.append((p, v, vid))
        stream.sort()
        recs = data['expert'][agent]
        t0 = min(t for t, r in recs.items() if r.get('junction'))
        v0, stop0 = recs[t0]['v'], recs[t0]['junction']['stop_line']
        cap = v3.RuleExpert._free_road(dict(allowed_speed=X._allowed(data, agent, t0)))
        go_s, _ = v3.run_up(v0, stop0, cap)
        at_line = X.line_caps(data, agent)
        length = data['lengths'].get(agent, 4.8)
        mine = positions(data, agent)
        recorded = crossed(mine, approach[0])
        leader, leader_crossed = ramp_leader(data, agent, approach, t0, ramps)
        earliest = t0 + go_s
        if leader is not None:
            earliest = max(earliest, (math.inf if leader_crossed is None else leader_crossed) + HEADWAY)

        def best(T, b):
            got = G.approach(v0, stop0, T - t0, cap, b)
            return None if got is None else (min(got[0], at_line),) + got[1:]

        def capped(T):
            u = SG.line_speed_max(v0, stop0, T - t0, cap)
            return None if u is None else min(u, at_line)
        judged = SG.gaps(stream, earliest, length, dict(curve_capped=capped), data['params'])
        first, first_rear = SG.first_open(judged, 'entry_safe', 'curve_capped')
        out.update(t0=t0, start_speed=round(v0, 2), stop_m=round(stop0, 1), recorded_cross_t=recorded,
                   first_open_t=first, first_open_rear=first_rear, ramp_leader=leader, ramp_leader_crossed_t=leader_crossed,
                   earliest_t=None if math.isinf(earliest) else round(earliest, 2),
                   stream=[dict(id=vid, passing_s=p, speed_m_s=v, driver='ours' if vid in data['expert'] else 'SUMO')
                           for p, v, vid in stream])
        if first is None or math.isinf(earliest):
            return dict(out, skipped='no crossing to compare with')
        cross_rec = recorded if recorded is not None else first
        after = X._allowed(data, agent, round(cross_rec + 4., 1))
        cap_after = v3.RuleExpert._free_road(dict(allowed_speed=after)) if after else cap
        for g in judged:
            rear = g['rear']
            if rear is None or g['T'] >= first - 1e-9 or rear not in helpers:
                continue
            rp, rv = next((p, v) for p, v, vid in stream if vid == rear)
            theirs = positions(data, rear)
            near = next((t for t in sorted(mine) if t >= t0 - 1e-9 and t in theirs
                         and math.hypot(theirs[t][0] - mine[t][0], theirs[t][1] - mine[t][1]) <= H.RANGE_M), None)
            plan = dict(rear=rear, ahead=g['ahead'], gap_T=g['T'], rear_speed=rv, rear_passing=rp,
                        call_t=dict(first=t0, in_range=near), by={})
            for call in CALLS:
                ts = plan['call_t'][call]
                for name, b in APPROACH.items():
                    key = f'{call}/{name}'
                    if ts is None:
                        plan['by'][key] = None
                        continue
                    found, dv = None, 0.
                    while found is None and rv - dv >= G.M2_SPEED + 1e-9:
                        T = max(g['T'], round(ts + DT, 2))
                        while True:
                            d, w = G.slowed(rv, rp, T, ts, dv)
                            behind = d - length
                            if behind <= 0.:
                                break
                            u = best(T, b)
                            if u is not None:
                                need = SG.needed_speed(w, behind, params.get(rear), SAFE)
                                if need is not None and need <= u[0] + 1e-9:
                                    found = dict(dv=round(dv, 1), T=round(T, 2), line_speed=u[0],
                                                 approach_min_speed=u[1], stopped_s=u[2], behind_m=round(behind, 2),
                                                 rear_speed_then=round(w, 2))
                                    break
                            T = round(T + DT, 2)
                        dv = round(dv + .1, 1)
                    if found is None:
                        plan['by'][key] = None
                        continue
                    t_end = found['T'] + G.AFTER_S
                    merge = dict(T=found['T'], u=found['line_speed'], cap=cap_after, length=length)
                    ref = G.follow(stream, data['lengths'], params, rear, ts, 0., None, t_end)
                    run = G.follow(stream, data['lengths'], params, rear, ts, found['dv'], merge, t_end)
                    cars = {}
                    for vid in run:
                        lag = ref[vid]['end_x'] - run[vid]['end_x']
                        v_ref = ref[vid]['series'][-1][1]
                        m = G.movement(run[vid]['series'])
                        cars[vid] = dict(driver='ours' if vid in data['expert'] else 'SUMO',
                                         hardest_brake=m['hardest_brake'], below_5_s=m['below_5_s'],
                                         baseline_hardest=G.movement(ref[vid]['series'])['hardest_brake'],
                                         lag_s=round(lag / max(v_ref, .1), 2))
                    at_first = best(first, b)
                    found.update(sooner_than_first_open_s=round(first - found['T'], 1),
                                 sooner_than_recorded_s=None if recorded is None else round(recorded - found['T'], 1),
                                 line_speed_at_first_open=None if at_first is None else at_first[0], cars=cars)
                    plan['by'][key] = found
            out['plans'].append(plan)
        return out
    except Exception as error:                                # one bad episode must not hide the rest
        return dict(out, error=f'{type(error).__name__}: {error}')


def candidates(episodes, records):
    """[(step, row, case, episode folder, ramp car, its mainline helpers, failing?)] from the count's results."""
    folders = {}
    for step, driver in H.STEPS:
        if step in H.MERGE_STEPS:
            folders[step] = {row: episode for row, _, episode in H.step_rows(Path(records) / step, driver)}
    jobs = []
    for e in episodes:
        for c in e['merge_cars']:
            helpers = [x['car'] for x in c['stream_ours_detail'] if x['origin'] == 'mainline']
            if c['yield']['wait_s'] >= H.WAITED_S and helpers:
                jobs.append((e['step'], e['row'], e['case'], str(folders[e['step']][e['row']]), c['agent'], helpers,
                             c['agent'] in e['failing_cars']))
    return jobs


def _q(xs):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    return dict(n=len(xs), min=round(xs[0], 2), median=round(statistics.median(xs), 2), max=round(xs[-1], 2))


def summarize(results):
    """By case and plan kind: cars with a plan, what the ramp car gains and what the helper and followers give up."""
    out = {}
    for case in sorted({r['case'] for r in results}):
        rows = [r for r in results if r['case'] == case]
        line = dict(cars=len(rows), errors=sum('error' in r for r in rows), skipped=sum('skipped' in r for r in rows),
                    first_open_before_recorded_s=_q([r['recorded_cross_t'] - r['first_open_t'] for r in rows
                                                     if r.get('first_open_t') is not None
                                                     and r.get('recorded_cross_t') is not None]),
                    cars_with_a_gap_to_open=sum(bool(r['plans']) for r in rows), kinds={})
        for call in CALLS:
            for name in APPROACH:
                key = f'{call}/{name}'
                best, fall_back, lead = [], [], []
                for r in rows:
                    found = [(p['by'][key], p['rear'], p) for p in r['plans'] if p['by'].get(key)]
                    if found:                                   # the plan that crosses soonest
                        f, rear, p = min(found, key=lambda x: x[0]['T'])
                        best.append((r, f, rear))
                        ts = p['call_t'][call]
                        slowed = G.slowed(p['rear_speed'], p['rear_passing'], f['T'], ts, f['dv'])[0]
                        fall_back.append(slowed - p['rear_speed'] * (p['rear_passing'] - f['T']))
                        lead.append(f['T'] - ts)
                helper = [f['cars'][rear] for _, f, rear in best]
                behind = [c for _, f, rear in best for vid, c in f['cars'].items() if vid != rear]
                lost = [sum(c['lag_s'] for c in f['cars'].values()) for _, f, _ in best]
                net = [f['sooner_than_first_open_s'] - x for (_, f, _), x in zip(best, lost)]
                line['kinds'][key] = dict(
                    cars=len(best), failing_cars=sum(r['failing'] for r, _, _ in best),
                    dv_m_s=_q([f['dv'] for _, f, _ in best]),
                    fall_back_m=_q(fall_back), lead_s=_q(lead),
                    sooner_than_first_open_s=_q([f['sooner_than_first_open_s'] for _, f, _ in best]),
                    sooner_than_recorded_s=_q([f['sooner_than_recorded_s'] for _, f, _ in best]),
                    line_speed_m_s=_q([f['line_speed'] for _, f, _ in best]),
                    line_speed_at_first_open_m_s=_q([f['line_speed_at_first_open'] for _, f, _ in best]),
                    helper_lag_s=_q([c['lag_s'] for c in helper]),
                    stream_lost_s=_q(lost), gain_less_loss_s=_q(net), plans_gaining_more=sum(x > 0. for x in net),
                    helper_hardest_brake=_q([c['hardest_brake'] for c in helper]),
                    cars_behind=len(behind), behind_sumo=sum(c['driver'] == 'SUMO' for c in behind),
                    behind_lag_s=_q([c['lag_s'] for c in behind]),
                    behind_hardest_brake=_q([c['hardest_brake'] for c in behind]),
                    behind_braking_past_2=sum(c['hardest_brake'] <= -2. for c in behind),
                    behind_braking_past_3=sum(c['hardest_brake'] <= -3. for c in behind))
        out[case] = line
    return out


def main(argv=None):
    H.below_normal()
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--records', default=str(ROOT / H.BENCHMARK))
    parser.add_argument('--out', default=str(ROOT / H.OUT))
    parser.add_argument('--workers', type=int, default=8)
    args = parser.parse_args(argv)
    if not 1 <= args.workers <= 16:
        raise SystemExit('workers: 1 to 16 (the user\'s CPU limit)')
    out = Path(args.out)
    with gzip.open(out / 'episodes.json.gz', 'rt', encoding='utf-8') as handle:
        episodes = json.load(handle)['episodes']
    jobs = candidates(episodes, args.records)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(car_plans, jobs, chunksize=2))
    summary = dict(schema=SCHEMA, label=LABEL, settings=dict(
        slow_m_s2=G.SLOW_M_S2, approach_m_s2=APPROACH, safe_m_s2=SAFE, headway_s=HEADWAY, after_s=G.AFTER_S,
        range_m=H.RANGE_M), code_sha256=H.digest(__file__), candidates=len(jobs), by_case=summarize(results))
    with gzip.open(out / 'cost.json.gz', 'wt', encoding='utf-8') as handle:
        json.dump(dict(schema=SCHEMA, label=LABEL, cars=results), handle, sort_keys=True)
    (out / 'cost.summary.json').write_text(json.dumps(summary, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                           newline='\n')
    return summary, results


if __name__ == '__main__':
    s, _ = main()
    print(json.dumps(s['by_case'], indent=1))

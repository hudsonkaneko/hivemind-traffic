"""Plan v16 study data: ML-ready tables from every v16 benchmark step (reads recorded outputs only; no simulation).

Asked after held-out-4 (November 28, 2026): "raise budget to get more data to study. then parse through all the data,
organize it as if you are prepping for machine learning analysis. then analyze the data for anything or any metrics
that can be used to infer places we can specifically improve at." The analysis is experiments/v16_dataset_analysis.py.
Each re-baselined verdict is rebuilt with experiments/v15_regrade.py and checked against its step report (build.json).

Tables (outputs/highway-merge-v16/dataset/):
  episodes.csv       one row per (step, row): case features, re-baselined verdict, failure kinds, events, metrics
  route_cars.csv     one row per controlled car per episode: the per-car route gate checks and their inputs
  merge_cars.csv     one row per graded merging car: merge quality, why it failed, band misses, movement, expert state
  decisions.csv.gz   one row per 0.1 s decision of every graded merging car (time series)
  dictionary.json    column descriptions;  build.json  provenance (sources, counts, parity)
Usage: python experiments/v16_dataset.py [workers]   (at most 16 workers, below-normal priority)
"""
import csv
import gzip
import hashlib
import json
import math
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
BENCH = ROOT / 'outputs/highway-merge-v16/benchmark'
OUT = ROOT / 'outputs/highway-merge-v16/dataset'
FAIL_KINDS = ('rolling_merge_quality', 'passing', 'per_car_route_comfort_or_control', 'raw_request_jerk',
              'stable_merge', 'safety_events_or_missing_counts', 'native_emergency_or_missing_accounting',
              'incomplete_primary_horizon', 'optional_ending_lane_detour_or_missing_audit')
EVENTS = ('collisions', 'controlled_emergencies', 'cut_ins', 'emergencies', 'free_road_stops', 'override_episodes',
          'stops')
ROUTE_CHECKS = ('measured', 'completed_route', 'peak_jerk', 'interventions', 'headway_ttc_coverage', 'headway', 'ttc',
                'cruise_speed', 'clear_cruise_coverage', 'clear_cruise_speed', 'avoidable_braking')
TOL = 2.


def num(x, nd=4):
    if isinstance(x, bool):
        return int(x)
    if isinstance(x, (int, float)) and math.isfinite(x):
        return round(x, nd) if isinstance(x, float) else x
    return ''


def case_features(case):
    road = ('i110' if 'i110' in case else 'la_pasadena_nb' if 'pasadena' in case else 'la_adams_sb' if 'adams' in case
            else 'ramp' if case.startswith('ramp') else 'synthetic')
    lanes = 4 if '4-lane' in case else 2 if '2-lane' in case else ''
    ramp_m = 180 if 'ramp180' in case else 120 if 'ramp120' in case else ''
    controlled_of_16 = 1 if '1of16' in case else 4 if '4of16' in case else 8 if '8of16' in case else ''
    return dict(road=road, scenario=('merge' if '-merge' in case else 'passing' if 'passing' in case else
                                     'following' if 'following' in case else 'cruise' if 'cruise' in case else 'merge'
                                     if case.startswith('ramp') else ''),
                focused=int('focused' in case), lanes=lanes, ramp_m=ramp_m, controlled_of_16=controlled_of_16,
                density_label='dense' if case.endswith('dense') else 'medium' if case.endswith('medium') else '')


def split_of(row_set):
    return 'held_out' if 'held-out' in row_set else 'study' if row_set == 'v16-study' else 'development'


def first(xs, pred):
    return next((x for x in xs if pred(x)), None)


def run_lengths(flags):
    best = cur = 0
    for f in flags:
        cur = cur + 1 if f else 0
        best = max(best, cur)
    return best


def _init():
    from experiments import v15_pool as P
    P.set_priority('below_normal')


def work(item):
    from experiments import v15_regrade as G
    step, driver, row_set, rec = item
    f = rec['fields']
    d = BENCH / step / 'episodes' / rec['key'][:16] / 'first'
    report = json.loads((d / 'report.json').read_text(encoding='utf-8'))
    traces = sorted(d.glob('episode-*/actions.jsonl.gz'))
    with gzip.open(traces[0], 'rt', encoding='utf-8') as h:
        lines = [json.loads(line) for line in h]
    recorded_q = report.get('quality_merges') or {}
    steps = G.read_steps(lines, recorded_q) if recorded_q else {}
    quality = G.episode_quality(steps, report, G.RULES)
    verdict = G.verdict(report, quality)
    ident = dict(step=step, driver=driver, driver_version=int(driver.rsplit('-v', 1)[1]), row_set=row_set,
                 split=split_of(row_set), row=f['row'], case=f['case'], seed=f['seed'])
    cf = case_features(f['case'])
    stable = (report.get('stable_merge') or {}).get('per_agent') or {}
    expert_path = sorted(d.glob('episode-*/expert.jsonl'))
    expert = {}
    if expert_path:
        for line in expert_path[0].read_text(encoding='utf-8').splitlines():
            if line.strip():
                e = json.loads(line)
                if e.get('agent') in recorded_q:
                    expert.setdefault(e['agent'], {})[round(e['t'], 1)] = e
    raw_jerk = ((verdict.get('raw_request_jerk') or {}).get('per_car') or {})
    avoid = report.get('avoidable_braking') or {}

    # ---- route cars
    route_rows = []
    for agent, car in (verdict.get('per_car') or {}).items():
        ab = avoid.get(agent) or {}
        clear = ab.get('clear_cruise_decisions') or 0
        route_rows.append(dict(ident, agent=agent, is_merge_car=int(agent in recorded_q), task=report.get('task'),
                               **cf, route_passed=int(car['passed']),
                               **{f'check_{k}': ('' if k not in car['checks'] else int(bool(car['checks'][k])))
                                  for k in ROUTE_CHECKS},
                               decisions=car.get('decisions'),
                               peak_abs_jerk=num(car.get('peak_abs_jerk_m_s3')),
                               peak_raw_requested_jerk=num((raw_jerk.get(agent) or {}).get('peak_raw_requested_jerk_m_s3')),
                               intervention_fraction=num(car.get('intervention_fraction')),
                               min_headway_s=num(car.get('minimum_headway_s')),
                               min_ttc_s=num(car.get('minimum_ttc_s')),
                               legal_speed_fraction=num(car.get('mean_legal_speed_fraction')),
                               avoidable_braking_events=num(ab.get('events')),
                               reaccelerations=num(ab.get('reaccelerations')),
                               clear_cruise_decisions=clear,
                               clear_cruise_speed_fraction=num(ab.get('clear_cruise_speed_fraction_sum', 0.) / clear)
                               if clear else ''))

    # ---- merge cars and decisions
    extra = {a: {} for a in recorded_q}
    for line in lines:
        for agent in recorded_q:
            entry = (line.get('agents') or {}).get(agent)
            if not entry:
                continue
            audit = entry.get('v04_reward_audit') or {}
            sample = audit.get('quality_sample')
            if not sample:
                continue
            pre = audit.get('pre_action') or {}
            ego = pre.get('ego_state') or {}
            extra[agent][sample['time_s']] = dict(applied=entry.get('applied_acceleration'),
                                                  requested=entry.get('requested_acceleration'),
                                                  causes=';'.join(sorted(entry.get('override_causes') or [])),
                                                  lane=ego.get('lane_id'), allowed=ego.get('allowed_speed'),
                                                  distance=ego.get('distance'), pre_t=pre.get('time_s'),
                                                  gap=(pre.get('gap_plan') or {}))
    merge_rows, decision_rows = [], []
    for agent, q in quality.items():
        car = steps[agent]
        idx = G.window(car)
        bands = G.bands(car, G.RULES, first=idx[0])
        in_win = set(idx)
        end_t = car[idx[-1]]['t']
        st = stable.get(agent) or {}
        entry_t = st.get('entry_time_s')
        done_t = first(car, lambda s: s['completed'])
        done_t = done_t['t'] if done_t else None
        anchor = done_t if done_t is not None else end_t       # the merge completion the window is built around
        ex = expert.get(agent, {})
        ex_rows = [ex[k] for k in sorted(ex)]

        def exp_at(s):
            return ex.get(round(s['pre_time'], 1)) or ex.get(round(s['t'], 1))

        below, above, inel, misses = [], [], 0, []
        for i in idx:
            s, band = car[i], bands[i]
            if not s['eligible']:
                inel += 1
                continue
            lo, hi = band if band is not None else (s['target'], s['target'])
            if s['speed'] is None or lo is None:
                continue
            if s['speed'] < lo - TOL:
                below.append(lo - TOL - s['speed'])
                misses.append((s['t'], 'below', s))
            elif s['speed'] > hi + TOL:
                above.append(s['speed'] - hi - TOL)
                misses.append((s['t'], 'above', s))
        win = [car[i]['sample'] for i in idx]
        nb = [(car[i]['t'], car[i]['sample']['neighbor_acceleration']) for i in idx
              if car[i]['sample']['neighbor_acceleration'] is not None]
        nb_min = min(nb, key=lambda x: x[1]) if nb else None
        jerks = [abs(w['jerk']) for w in win if w['jerk'] is not None]
        pre_entry = [s for s in car if entry_t is None or s['t'] <= entry_t]
        sp = [s['speed'] for s in pre_entry if s['speed'] is not None]
        first_x = extra[agent].get(car[0]['t'], {})
        # expert state before entry
        pre_ex = [e for e in ex_rows if entry_t is None or e['t'] <= entry_t]
        phase = [((e.get('wait') or {}).get('phase')) for e in pre_ex]
        hold = [e for e, p in zip(pre_ex, phase) if p == 'hold']
        jn = [(e['t'], e['junction']) for e in pre_ex if e.get('junction')]
        committed = [bool(j.get('committed')) for _, j in jn]
        flips = sum(1 for a, b in zip(committed, committed[1:]) if a != b)
        uncommits = sum(1 for a, b in zip(committed, committed[1:]) if a and not b)
        first_commit = first(jn, lambda x: x[1].get('committed'))
        proj = [e['projected']['gap'] for e in pre_ex if isinstance(e.get('projected'), dict)
                and isinstance(e['projected'].get('gap'), (int, float))]
        waited = {w for _, j in jn for w in (j.get('waited_for') or [])}
        sources = Counter(e.get('source') for e in pre_ex)
        reasons = Counter(e.get('reason') for e in pre_ex if e.get('reason'))
        follow = any(s['follow'] for s in car)
        yield_misses = sum(1 for _, _, s in misses if (s['follow'] or {}).get('yield_entry'))
        fails = dict(fail_band=int(q['speed_match_fraction'] < .9),
                     fail_stop=int(q['stop_seconds'] > 1. + 1e-8),
                     fail_approach_stop=int(q['full_approach_stop_seconds'] > 1. + 1e-8),
                     fail_jerk=int(not all(w['jerk'] is not None and abs(w['jerk']) <= 5. for w in win)),
                     fail_override=int(sum(w['override'] for w in win) / len(win) > .05),
                     fail_neighbor_brake=int(any(a < -3. for _, a in nb)),
                     fail_coverage=int(not (q['counted_samples'] and q['counted_samples'] * 2 >= q['samples'])))
        merge_rows.append(dict(
            ident, agent=agent, **cf, controlled_count=report.get('controlled_count'),
            episode_rebaselined_pass=int(bool(verdict['passed'])),
            qualified=int(q['qualified']), speed_match=num(q['speed_match_fraction']), samples=q['samples'],
            counted_samples=q['counted_samples'], eligible_samples=q['eligible_samples'],
            stop_s=num(q['stop_seconds'], 2), approach_stop_s=num(q['full_approach_stop_seconds'], 2), **fails,
            band_kind='yield_follow' if follow else 'every_merge',
            n_below=len(below), n_above=len(above), n_ineligible=inel,
            below_deficit_mean=num(sum(below) / len(below)) if below else '',
            below_deficit_max=num(max(below)) if below else '',
            above_excess_mean=num(sum(above) / len(above)) if above else '',
            above_excess_max=num(max(above)) if above else '',
            first_miss_rel_merge_s=num(misses[0][0] - anchor, 2) if misses else '',
            last_miss_rel_merge_s=num(misses[-1][0] - anchor, 2) if misses else '',
            misses_before_merge=sum(1 for t, _, _ in misses if t < anchor),
            misses_in_yield_entry=yield_misses,
            window_s=num(end_t - car[idx[0]]['t'] + .1, 2), window_end_t=num(end_t, 2),
            window_start_speed=num(car[idx[0]]['speed']), window_end_speed=num(car[idx[-1]]['speed']),
            window_min_speed=num(min((car[i]['speed'] for i in idx if car[i]['speed'] is not None), default=None)),
            neighbor_min=num(nb_min[1]) if nb_min else '',
            neighbor_min_rel_merge_s=num(nb_min[0] - anchor, 2) if nb_min else '',
            neighbor_below_3=sum(1 for _, a in nb if a < -3.),
            window_jerk_max=num(max(jerks)) if jerks else '', window_override_samples=sum(w['override'] for w in win),
            entry_time_s=num(entry_t, 2), merge_completed_t=num(done_t, 2), finish_reason=st.get('finish_reason') or '',
            stable_failure_reasons=';'.join(st.get('failure_reasons') or []),
            start_t=num(car[0]['t'], 2), start_speed=num(car[0]['speed']), start_lane=first_x.get('lane') or '',
            start_allowed_speed=num(first_x.get('allowed')), start_distance=num(first_x.get('distance')),
            pre_entry_min_speed=num(min(sp)) if sp else '', pre_entry_mean_speed=num(sum(sp) / len(sp)) if sp else '',
            pre_entry_below_1_s=num(sum(.1 for v in sp if v < 1.), 1),
            pre_entry_below_0p1_s=num(sum(.1 for v in sp if v < .1), 1),
            pre_entry_below_1_longest_s=num(run_lengths([v < 1. for v in sp]) * .1, 1),
            speed_at_entry=num(pre_entry[-1]['speed']) if pre_entry else '',
            exp_rows=len(pre_ex), exp_hold_s=num(len(hold) * .1, 1),
            exp_run_up_s=num(sum(1 for p in phase if p == 'run_up') * .1, 1),
            exp_hold_longest_s=num(run_lengths([p == 'hold' for p in phase]) * .1, 1),
            exp_first_hold_t=num(hold[0]['t'], 2) if hold else '',
            exp_hold_speed_mean=num(sum(e['wait']['hold_m_s'] for e in hold) / len(hold)) if hold else '',
            exp_hold_speed_min=num(min(e['wait']['hold_m_s'] for e in hold)) if hold else '',
            exp_hold_crawl_s=num(sum(.1 for e in hold if e['v'] < 1.), 1),
            exp_junction_rows=len(jn), exp_commit_flips=flips, exp_uncommits=uncommits,
            exp_first_commit_t=num(first_commit[0], 2) if first_commit else '',
            exp_go_s_at_commit=num(first_commit[1].get('go_s')) if first_commit else '',
            exp_arrive_s_at_commit=num(first_commit[1].get('arrive_s')) if first_commit else '',
            exp_entry_m_s_at_commit=num(first_commit[1].get('entry_m_s')) if first_commit else '',
            exp_gap_at_entry_at_commit=num(first_commit[1].get('gap_at_entry')) if first_commit else '',
            exp_first_arrive_s=num(jn[0][1].get('arrive_s')) if jn else '',
            exp_first_go_s=num(jn[0][1].get('go_s')) if jn else '',
            exp_stop_need_max=num(max((j.get('stop_need') or 0.) for _, j in jn)) if jn else '',
            exp_dilemma_s=num(sum(.1 for _, j in jn if j.get('dilemma')), 1),
            exp_dilemma_commit_n=sum(1 for e in pre_ex if e.get('dilemma_commit')),
            exp_waited_for_n=len(waited), exp_lane_end_stop_n=sum(1 for e in pre_ex if e.get('lane_end_stop')),
            exp_pull_away_n=sum(1 for e in pre_ex if e.get('pull_away')),
            exp_safety_n=sum(1 for e in pre_ex if e.get('safety')),
            exp_maneuver_n=sum(1 for e in pre_ex if e.get('maneuver')),
            exp_projected_gap_min=num(min(proj)) if proj else '',
            exp_request_min=num(min((e['request'] for e in pre_ex if isinstance(e.get('request'), (int, float))),
                                    default=None)),
            exp_source_top=sources.most_common(1)[0][0] if sources else '',
            exp_reason_top=reasons.most_common(1)[0][0] if reasons else ''))
        for i, s in enumerate(car):
            e = exp_at(s) or {}
            j = e.get('junction') or {}
            w = e.get('wait') or {}
            x = extra[agent].get(s['t'], {})
            band = bands[i]
            smp = s['sample']
            decision_rows.append(dict(
                step=step, driver_version=ident['driver_version'], split=ident['split'], row=f['row'], agent=agent,
                t=num(s['t'], 2), rel_merge_s=num(s['t'] - anchor, 2), in_window=int(i in in_win),
                speed=num(s['speed']), eligible=int(s['eligible']), target=num(s['target']),
                band_lo=num(band[0]) if band else '', band_hi=num(band[1]) if band else '',
                speed_match_rebaselined=int(G.speed_match(s, band)) if i in in_win else '',
                yield_entry=int(bool((s['follow'] or {}).get('yield_entry'))) if s['follow'] else '',
                status=s['status'] or '', completed=int(s['completed']), applied_acc=num(x.get('applied')),
                requested_acc=num(x.get('requested')), override_causes=x.get('causes', ''), lane=x.get('lane') or '',
                distance=num(x.get('distance')), jerk=num(smp.get('jerk')), override=num(smp.get('override')),
                env_gap_slot=(x.get('gap') or {}).get('slot') or '',
                env_gap_rear=((x.get('gap') or {}).get('rear_id') or 'none').split('_')[0] if x.get('gap') else '',
                env_gap_target=num((x.get('gap') or {}).get('target_m_s')),
                neighbor_acc=num(smp.get('neighbor_acceleration')), stopped=num(smp.get('stopped')),
                exp_source=e.get('source') or '', exp_reason=e.get('reason') or '', exp_request=num(e.get('request')),
                exp_wait_phase=w.get('phase') or '', exp_hold_m_s=num(w.get('hold_m_s')),
                exp_committed=int(bool(j.get('committed'))) if j else '', exp_dilemma=int(bool(j.get('dilemma'))) if j else '',
                exp_go_s=num(j.get('go_s')), exp_arrive_s=num(j.get('arrive_s')), exp_stop_need=num(j.get('stop_need'))))

    # ---- episode
    failures = list(verdict['failures'])
    sm = report.get('stable_merge') or {}
    ep = dict(ident, key=rec['key'], task=report.get('task'), **cf, controlled_count=report.get('controlled_count'),
              merge_target_count=num(report.get('merge_target_count')), density=report.get('density') or '',
              difficulty=num(report.get('difficulty')), rebaselined_pass=int(bool(verdict['passed'])),
              recorded_pass=int(bool(rec['passed'])), n_failures=len(failures),
              **{f'fail_{k}': int(k in failures) for k in FAIL_KINDS},
              fail_other=';'.join(x for x in failures if x not in FAIL_KINDS),
              **{f'events_{k}': rec['events'].get(k, 0) for k in EVENTS},
              decisions=rec['decisions'], simulated_s=num(rec.get('simulated_seconds')), wall_s=num(rec.get('seconds'), 2),
              intervention_fraction=num(rec.get('intervention_fraction')),
              mean_abs_jerk=num(report.get('mean_abs_jerk')), peak_abs_jerk=num(report.get('peak_abs_jerk')),
              mean_abs_acceleration=num(report.get('mean_abs_acceleration')),
              minimum_headway_s=num(report.get('minimum_headway_s')), minimum_ttc_s=num(report.get('minimum_ttc_s')),
              mean_fraction_of_speed_limit=num(report.get('mean_fraction_of_speed_limit')),
              passes=num(report.get('passes')), lane_changes=num(report.get('lane_changes')), completed_trips=num(report.get('completed_trips')),
              stable_targets=num(sm.get('targets')), stable_merged=num(sm.get('stable')),
              graded_merge_cars=len(quality), qualified_merge_cars=sum(q['qualified'] for q in quality.values()),
              min_speed_match=num(min((q['speed_match_fraction'] for q in quality.values()), default=None)),
              route_cars=len(route_rows), route_cars_failing=sum(1 - r['route_passed'] for r in route_rows),
              route_failed_checks=';'.join(sorted({k[6:] for r in route_rows for k in r if k.startswith('check_')
                                                   and r[k] == 0})))
    return ep, route_rows, merge_rows, decision_rows


# --------------------------------------------------------------------------- the data dictionary
COMMON = {
    'step': 'benchmark step name (outputs/highway-merge-v16/benchmark/<step>)',
    'driver': 'driver id, e.g. rule:expert-v11',
    'driver_version': 'expert rule driver version number (5-11)',
    'row_set': 'row set the step ran (v15-development, v16-development-b/c/d, v16-held-out[-2/-3/-4], v16-study)',
    'split': 'development (tuned on), held_out (run once) or study (new seeds, not held out)',
    'row': 'row index within the row set',
    'case': 'scenario case id (14 cases)',
    'seed': 'SUMO seed of the row',
    'key': 'episode key (episodes/<key[:16]>/first)',
    'agent': 'controlled car id within the episode',
    'road': 'road family: i110, la_pasadena_nb, la_adams_sb, ramp, synthetic (from the case id)',
    'scenario': 'merge, passing, following or cruise (from the case id)',
    'task': "the episode's graded task from its report (merge, passing, cruise, following)",
    'focused': '1 for the focused 1-of-16 LA merge cases',
    'lanes': 'mainline lanes for the ramp cases (2 or 4)',
    'ramp_m': 'ramp length for the ramp cases (120 or 180 m)',
    'controlled_of_16': 'controlled cars of 16 in the LA cases (1, 4 or 8)',
    'density_label': 'density word in the case id (medium, dense)',
    'controlled_count': 'controlled cars in the episode',
}
EPISODES = {
    'merge_target_count': 'merging cars the episode targets',
    'density': 'traffic density from the report', 'difficulty': 'case difficulty level from the report',
    'rebaselined_pass': 'LABEL: 1 if the episode passes the re-baselined gates (the goal metric)',
    'recorded_pass': '1 if it passes the gates recorded at run time (before re-baselining)',
    'n_failures': 'number of failed gate kinds (re-baselined)',
    'fail_rolling_merge_quality': 'a graded merging car fails merge quality (band, stops, jerk, overrides, neighbour braking)',
    'fail_passing': 'a passing-task episode with no completed pass',
    'fail_per_car_route_comfort_or_control': 'a controlled car fails a route check (jerk, interventions, headway, TTC, cruise speed, avoidable braking)',
    'fail_raw_request_jerk': 'a raw requested jerk above 5 m/s3 after the insertion lag',
    'fail_stable_merge': 'fewer than 90% of merge targets reach a stable merge',
    'fail_other': 'any other failed gate kind, semicolon-separated',
    'fail_safety_events_or_missing_counts': 'a collision, teleport, overspeed step or emergency braking (or a missing count)',
    'fail_native_emergency_or_missing_accounting': 'a SUMO-native emergency (or missing accounting)',
    'fail_incomplete_primary_horizon': 'the primary control horizon did not complete',
    'fail_optional_ending_lane_detour_or_missing_audit': 'a detour motion event in an optional ending lane',
    'decisions': 'controlled-car decisions in the episode', 'simulated_s': 'simulated seconds',
    'wall_s': 'wall seconds the episode took', 'intervention_fraction': 'fraction of decisions with a safety override',
    'mean_abs_jerk': 'mean |jerk| over controlled cars (m/s3)', 'peak_abs_jerk': 'peak |jerk| (m/s3)',
    'mean_abs_acceleration': 'mean |acceleration| (m/s2)', 'minimum_headway_s': 'smallest time headway (s)',
    'minimum_ttc_s': 'smallest time to collision (s; blank when never closing)',
    'mean_fraction_of_speed_limit': 'mean speed as a fraction of the legal limit',
    'passes': 'completed passes (passing task)', 'lane_changes': 'lane changes by controlled cars', 'completed_trips': 'cars that finished their route',
    'stable_targets': 'merge targets', 'stable_merged': 'merge targets reaching a stable merge',
    'graded_merge_cars': 'merging cars graded on merge quality', 'qualified_merge_cars': 'graded cars that qualify',
    'min_speed_match': 'lowest re-baselined speed-match fraction over graded cars',
    'route_cars': 'controlled cars with route checks', 'route_cars_failing': 'controlled cars failing a route check',
    'route_failed_checks': 'route checks failed by any car, semicolon-separated',
}
ROUTE = {
    'is_merge_car': '1 if the car is also graded on merge quality',
    'route_passed': 'LABEL: 1 if every route check passes',
    'peak_abs_jerk': 'peak realized |jerk| (m/s3; check <= 5)',
    'peak_raw_requested_jerk': 'peak raw requested |jerk| after the insertion lag (m/s3; check <= 5)',
    'intervention_fraction': 'decisions with an intervention / decisions (check <= 0.05)',
    'min_headway_s': 'smallest headway on the route (check >= 1.5 s)', 'min_ttc_s': 'smallest TTC (check >= 3 s)',
    'legal_speed_fraction': 'mean speed / legal speed (cruise check >= 0.9)',
    'avoidable_braking_events': 'avoidable braking events (cruise check == 0)',
    'reaccelerations': 'reaccelerations after a braking event',
    'clear_cruise_decisions': 'decisions on a clear road (cruise)',
    'clear_cruise_speed_fraction': 'mean speed fraction on a clear road (cruise check >= 0.9)',
    'decisions': 'decisions of the car',
}
MERGE = {
    'episode_rebaselined_pass': '1 if the whole episode passes (re-baselined)',
    'qualified': 'LABEL: 1 if this car qualifies on re-baselined merge quality',
    'speed_match': 'fraction of counted window samples inside the band +/- 2 m/s (check >= 0.9)',
    'samples': 'samples in the graded window', 'counted_samples': 'eligible samples counted',
    'eligible_samples': 'samples with an eligible target',
    'stop_s': 'seconds stopped (< 0.1 m/s) in the window (check <= 1)',
    'approach_stop_s': 'seconds stopped on the full approach (check <= 1)',
    'fail_band': 'speed_match < 0.9', 'fail_stop': 'stop_s > 1', 'fail_approach_stop': 'approach_stop_s > 1',
    'fail_jerk': 'a window |jerk| > 5', 'fail_override': 'window overrides > 5%',
    'fail_neighbor_brake': 'a neighbour accelerates below -3 m/s2 in the window',
    'fail_coverage': 'counted samples under half the window',
    'band_kind': 'yield_follow (the yield-entry follow band) or every_merge (band from the window start)',
    'n_below': 'eligible window samples below band - 2 m/s (too slow)',
    'n_above': 'eligible window samples above band + 2 m/s (too fast)',
    'n_ineligible': 'window samples without an eligible target',
    'below_deficit_mean': 'mean m/s below (band lower - 2) over too-slow samples',
    'below_deficit_max': 'largest m/s below (band lower - 2)',
    'above_excess_mean': 'mean m/s above (band upper + 2) over too-fast samples',
    'above_excess_max': 'largest m/s above (band upper + 2)',
    'first_miss_rel_merge_s': 'time of the first band miss relative to merge completion (s; negative = before)',
    'last_miss_rel_merge_s': 'time of the last band miss relative to merge completion (s)',
    'misses_before_merge': 'band misses before merge completion',
    'misses_in_yield_entry': 'band misses while the follow audit says the car is in its yield entry',
    'window_s': 'graded window length (s)', 'window_end_t': 'time of the window end (stable merge decision)',
    'window_start_speed': 'speed at the window start (m/s)', 'window_end_speed': 'speed at the window end (m/s)',
    'window_min_speed': 'lowest speed in the window (m/s)',
    'neighbor_min': 'most negative neighbour acceleration in the window (m/s2; check >= -3)',
    'neighbor_min_rel_merge_s': 'time of neighbor_min relative to merge completion (s)',
    'neighbor_below_3': 'window samples with a neighbour below -3 m/s2',
    'window_jerk_max': 'largest |jerk| in the window', 'window_override_samples': 'override samples in the window',
    'entry_time_s': 'stable-merge entry event time (s)', 'merge_completed_t': 'first decision with merge_completed (s)',
    'finish_reason': "the stable-merge record's finish reason", 'stable_failure_reasons': 'stable-merge failure reasons',
    'start_t': 'first graded decision time', 'start_speed': 'speed at the first decision (m/s)',
    'start_lane': 'lane id at the first decision', 'start_allowed_speed': 'legal speed at the first decision (m/s)',
    'start_distance': "ego_state distance at the first decision",
    'pre_entry_min_speed': 'lowest speed before entry (m/s)', 'pre_entry_mean_speed': 'mean speed before entry (m/s)',
    'pre_entry_below_1_s': 'seconds below 1 m/s before entry (a crawl)',
    'pre_entry_below_0p1_s': 'seconds below 0.1 m/s before entry (stopped)',
    'pre_entry_below_1_longest_s': 'longest continuous stretch below 1 m/s before entry (s)',
    'speed_at_entry': 'speed at the entry event (m/s)',
    'exp_rows': 'expert log rows before entry',
    'exp_hold_s': "seconds in the expert's yield 'hold' phase before entry",
    'exp_run_up_s': "seconds in the expert's 'run_up' phase before entry",
    'exp_hold_longest_s': 'longest continuous hold (s)', 'exp_first_hold_t': 'time the first hold starts',
    'exp_hold_speed_mean': 'mean hold speed the expert plans (hold_m_s, m/s)',
    'exp_hold_speed_min': 'lowest planned hold speed (m/s)',
    'exp_hold_crawl_s': 'seconds in hold below 1 m/s',
    'exp_junction_rows': 'rows with a junction (yield) plan',
    'exp_commit_flips': 'changes of the junction commit flag', 'exp_uncommits': 'commit -> not committed changes',
    'exp_first_commit_t': 'time of the first commit to the junction',
    'exp_go_s_at_commit': 'planned go time at the first commit (s)',
    'exp_arrive_s_at_commit': 'planned arrival time at the first commit (s)',
    'exp_entry_m_s_at_commit': 'planned entry speed at the first commit (m/s)',
    'exp_gap_at_entry_at_commit': 'planned gap at entry at the first commit (m)',
    'exp_first_arrive_s': 'planned arrival time at the first junction row (s)',
    'exp_first_go_s': 'planned go time at the first junction row (s)',
    'exp_stop_need_max': 'largest stop-need (m/s2) in the junction plan',
    'exp_dilemma_s': 'seconds flagged as a dilemma zone', 'exp_dilemma_commit_n': 'dilemma commits',
    'exp_waited_for_n': 'distinct mainline cars the expert waited for',
    'exp_lane_end_stop_n': 'rows with a lane-end stop constraint', 'exp_pull_away_n': 'pull-away rows',
    'exp_safety_n': 'rows with a safety constraint', 'exp_maneuver_n': 'rows with a lane-change manoeuvre',
    'exp_projected_gap_min': 'smallest projected gap to a mainline car at the shared point (m)',
    'exp_request_min': 'most negative requested acceleration (m/s2)',
    'exp_source_top': "most common expert target source", 'exp_reason_top': 'most common expert lane-change reason',
}
DECISIONS = {
    't': 'decision sample time (s)', 'rel_merge_s': 'time relative to merge completion (s)',
    'in_window': '1 inside the graded window', 'speed': 'measured speed (m/s)',
    'eligible': '1 with an eligible target', 'target': 'reward target speed (m/s)',
    'band_lo': 're-baselined band lower edge (m/s; graded with -2 m/s)',
    'band_hi': 're-baselined band upper edge (m/s; graded with +2 m/s)',
    'speed_match_rebaselined': 'inside band +/- 2 (window samples only)',
    'yield_entry': 'follow audit: in yield entry', 'status': 'stable merge status', 'completed': 'merge completed',
    'applied_acc': 'applied acceleration (m/s2)', 'requested_acc': 'requested acceleration (m/s2)',
    'override_causes': 'override causes', 'lane': 'lane id', 'distance': 'ego_state distance',
    'jerk': 'jerk sample (m/s3)', 'override': 'override sample', 'neighbor_acc': 'neighbour acceleration (m/s2)',
    'stopped': 'stopped sample', 'exp_source': 'expert target source', 'exp_reason': 'expert lane-change reason',
    'env_gap_slot': "the environment's gap plan slot (between, behind_rear, ...), which sets the gate's road target",
    'env_gap_rear': "kind of the plan's rear car: main (mainline), ramp (a ramp car), agent (controlled), none",
    'env_gap_target': "the gap plan's target speed (m/s)",
    'exp_request': 'expert requested acceleration', 'exp_wait_phase': 'hold / run_up / blank',
    'exp_hold_m_s': 'planned hold speed', 'exp_committed': 'junction committed', 'exp_dilemma': 'dilemma flag',
    'exp_go_s': 'planned go time', 'exp_arrive_s': 'planned arrival time', 'exp_stop_need': 'stop need (m/s2)',
}


def describe(table, cols):
    own = dict(episodes=EPISODES, route_cars=ROUTE, merge_cars=MERGE, decisions=DECISIONS)[table]
    out = {}
    for c in cols:
        if c in own:
            out[c] = own[c]
        elif c in COMMON:
            out[c] = COMMON[c]
        elif c.startswith('events_'):
            out[c] = f'count of {c[7:]} events in the episode'
        elif c.startswith('check_'):
            out[c] = f'route check {c[6:]} passed (1/0; blank when not applied)'
        else:
            out[c] = 'UNDESCRIBED'
    return out


def write_csv(path, rows, opener=open):
    cols = []
    for r in rows:
        for k in r:
            if k not in cols:
                cols.append(k)
    with opener(path, 'wt', newline='', encoding='utf-8') as h:
        w = csv.DictWriter(h, fieldnames=cols, restval='')
        w.writeheader()
        w.writerows(rows)
    return cols


def main():
    workers = min(16, int(sys.argv[1]) if len(sys.argv) > 1 else 12)
    OUT.mkdir(parents=True, exist_ok=True)
    items, sources, parity = [], [], []
    for step_dir in sorted(BENCH.iterdir()):
        resolved_p, report_p = step_dir / 'resolved-config.json', step_dir / 'report.json'
        if not (resolved_p.exists() and report_p.exists()):
            continue
        resolved = json.loads(resolved_p.read_text(encoding='utf-8'))
        step_report = json.loads(report_p.read_text(encoding='utf-8'))
        found = {}
        for line in (step_dir / 'results.jsonl').read_text(encoding='utf-8').splitlines():
            if line.strip():
                r = json.loads(line)
                if (r['attempt'] == 'first' and r['fields']['driver'] == resolved['driver']
                        and r['fields']['row_set'] == resolved['row_set']):
                    found.setdefault(r['fields']['row'], r)
        chosen = [r['row'] for r in resolved['rows']]
        assert sorted(found) == sorted(chosen), step_dir.name
        sources.append(dict(step=step_dir.name, driver=resolved['driver'], row_set=resolved['row_set'], rows=len(found),
                            rebaselined=step_report['rebaselined'],
                            results_sha256=hashlib.sha256((step_dir / 'results.jsonl').read_bytes()).hexdigest()))
        items += [(step_dir.name, resolved['driver'], resolved['row_set'], found[r]) for r in sorted(found)]
        parity.append((step_dir.name, {int(k) for k in step_report['failing']}))
    t0 = time.time()
    episodes, route, merge, decisions = [], [], [], []
    with ProcessPoolExecutor(workers, initializer=_init) as pool:
        for ep, rr, mr, dr in pool.map(work, items, chunksize=4):
            episodes.append(ep)
            route += rr
            merge += mr
            decisions += dr
    # parity: the rebuilt verdicts must equal each step report's failing rows
    mismatch = []
    for step, failing in parity:
        mine = {e['row'] for e in episodes if e['step'] == step and not e['rebaselined_pass']}
        if mine != failing:
            mismatch.append(dict(step=step, report=sorted(failing), rebuilt=sorted(mine)))
    cols = dict(episodes=write_csv(OUT / 'episodes.csv', episodes),
                route_cars=write_csv(OUT / 'route_cars.csv', route),
                merge_cars=write_csv(OUT / 'merge_cars.csv', merge),
                decisions=write_csv(OUT / 'decisions.csv.gz', decisions, opener=gzip.open))
    (OUT / 'dictionary.json').write_text(json.dumps({t: describe(t, c) for t, c in cols.items()}, indent=1),
                                         encoding='utf-8')
    (OUT / 'build.json').write_text(json.dumps(dict(
        built='2026-11-28', seconds=round(time.time() - t0, 1), sources=sources, parity_mismatches=mismatch,
        counts=dict(episodes=len(episodes), route_cars=len(route), merge_cars=len(merge), decisions=len(decisions)),
        columns=cols), indent=1), encoding='utf-8')
    print(json.dumps(dict(seconds=round(time.time() - t0, 1), episodes=len(episodes), route_cars=len(route),
                          merge_cars=len(merge), decisions=len(decisions), mismatches=mismatch)))


if __name__ == '__main__':
    main()

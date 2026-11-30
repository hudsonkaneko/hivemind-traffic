"""Hive-mind MAPPO plan v01, Phase 0: the report. Reads the count's and the cost estimate's saved results
(documentation/evidence/hivemind-phase0/) and writes report.md and report.json beside them. Nothing is simulated.

Usage: python experiments/hivemind_phase0_report.py
"""
from __future__ import annotations

import collections
import gzip
import json
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import hivemind_phase0 as H               # noqa: E402

NAMES = {
    'v05-validation-i110-merge': 'I-110 merge',
    'v12-val-la-nb-pasadena-model-merge-8of16-medium': 'Pasadena merge',
    'v12-val-la-sb-adams-model-merge-8of16-medium': 'Adams merge',
    'v12-val-la-nb-pasadena-model-merge-focused-1of16-medium': 'Pasadena merge, focused',
    'v12-val-la-sb-adams-model-merge-focused-1of16-medium': 'Adams merge, focused',
    'ramp-eval-train-2-lane-ramp120-ramp-started': 'Ramp 120 m, 2 lanes',
    'ramp-eval-validation-2-lane-ramp180-ramp-started': 'Ramp 180 m, 2 lanes',
    'ramp-eval-validation-4-lane-ramp180-ramp-started': 'Ramp 180 m, 4 lanes',
    'v05-validation-i110-following': 'I-110 following',
    'v12-val-la-nb-pasadena-model-following-8of16-dense': 'Pasadena dense following',
    'v02-development-60mph-cruise': '60 mph cruise (v02 road)',
    'v05-val-0-cruise': 'Cruise (v05 road)',
    'v05-val-0-passing': 'Passing (v05 road)',
    'v12-val-la-sb-adams-model-passing-4of16-medium': 'Adams passing',
}
MULTI_MERGE = ('v05-validation-i110-merge', 'v12-val-la-nb-pasadena-model-merge-8of16-medium',
               'v12-val-la-sb-adams-model-merge-8of16-medium')
YIELD = MULTI_MERGE[1:]


def pct(n, d):
    return '—' if not d else f'{100. * n / d:.0f}%'


def med(xs, nd=1):
    xs = [x for x in xs if x is not None]
    return '—' if not xs else f'{statistics.median(xs):.{nd}f}'


def span(q, nd=1, unit=''):
    return '—' if not q else f'{q["median"]:.{nd}f}{unit} ({q["min"]:.{nd}f} to {q["max"]:.{nd}f})'


def merges(episodes, steps):
    """Per multi-car merge case over `steps`: the ramp cars' waits and who they waited for."""
    out = collections.OrderedDict()
    for case in MULTI_MERGE:
        s = dict(rows=0, failed_rows=0, cars=0, waited=0, waited_mainline=0, waited_ramp_only=0, slow=0,
                 slow_mainline=0, failing=0, failing_mainline=0, failing_rows_reached=0, decisions=0,
                 decisions_mainline=0, helpers=0, helpers_in_range=0, helpers_nearest=0, distance=[], waited_s=[],
                 below_5_s=[], speed_ratio=[], braked=0, braked_ours=0, beside=0, beside_wait=[], beside_short=[],
                 beside_cost=[])
        for e in episodes:
            if e['case'] != case or e['step'] not in steps:
                continue
            s['rows'] += 1
            s['failed_rows'] += bool(e['failed'])
            failing_here = [c for c in e['merge_cars'] if c['agent'] in e['failing_cars']]
            s['failing_rows_reached'] += bool(failing_here) and all(c['stream_ours_mainline'] for c in failing_here)
            for c in e['merge_cars']:
                failing = c['agent'] in e['failing_cars']
                mainline = bool(c['stream_ours_mainline'])
                waited, slow = c['waited_s'] >= H.WAITED_S, c['below_5_s'] >= H.WAITED_S
                s['cars'] += 1
                s['waited'] += waited
                s['waited_mainline'] += waited and mainline
                s['waited_ramp_only'] += waited and not mainline and bool(c['stream_ours'])
                s['slow'] += slow
                s['slow_mainline'] += slow and mainline
                s['failing'] += failing
                s['failing_mainline'] += failing and mainline
                for table in (c['yield']['best_car_by_decision'], c['lane_change']['gap_cars_by_decision']):
                    s['decisions'] += sum(table.values())
                    s['decisions_mainline'] += table.get('ours mainline', 0)
                for x in c['stream_ours_detail']:
                    if x['origin'] == 'mainline' and x['distance_m'] is not None:
                        s['helpers'] += 1
                        s['helpers_in_range'] += x['distance_m'] <= H.RANGE_M
                        s['helpers_nearest'] += x['distance_m'] <= H.RANGE_M and x['rank'] <= H.NEAREST
                        s['distance'].append(x['distance_m'])
                if waited:
                    s['waited_s'].append(c['waited_s'])
                    s['below_5_s'].append(c['below_5_s'])
                if c.get('merge_speed') is not None and c.get('merge_legal_speed'):
                    s['speed_ratio'].append(c['merge_speed'] / c['merge_legal_speed'])
                s['braked'] += bool(c['neighbor_brakes'])
                s['braked_ours'] += bool(c['braking_ours'])
                beside = c['lane_change'].get('beside_ours')
                if beside:
                    s['beside'] += 1
                    s['beside_wait'].append(beside['wait_s'])
                    s['beside_short'].append(beside['short_median_m'])
                    s['beside_cost'].append(beside['short_median_m'] / max(beside['rear_speed_first']
                                                                         or beside['speed_first'], 1.))
        out[case] = s
    return out


def passing(episodes):
    out = collections.OrderedDict()
    for step in H.PASSING_STEPS:
        rows = [e for e in episodes if e['step'] == step and e['passing'] is not None and e['controlled'] >= 2]
        failed = [e for e in rows if e['failed'] and 'passing' in e['failed']]

        def seconds(e, kinds):
            return round(sum(v for c in e['passing'].values() for k, v in c['refused_by'].items() if k in kinds), 1)

        def reachable(e):
            return round(sum(c['reachable_s'] for c in e['passing'].values()), 1)
        out[step] = dict(
            rows=len(rows), failed=len(failed),
            failed_never_reachable=sorted(e['row'] for e in failed if reachable(e) == 0.),
            failed_background_only=sorted(e['row'] for e in failed if reachable(e) > 0.
                                          and seconds(e, ('ours', 'both')) == 0.),
            failed_ours_among=[dict(row=e['row'], ours_s=seconds(e, ('ours',)), both_s=seconds(e, ('both',)),
                                    background_s=seconds(e, ('background',)), reachable_s=reachable(e))
                               for e in failed if seconds(e, ('ours', 'both')) > 0.],
            passed_ours_among=[dict(row=e['row'], ours_s=seconds(e, ('ours',)), both_s=seconds(e, ('both',)),
                                    background_s=seconds(e, ('background',)), reachable_s=reachable(e))
                               for e in rows if e not in failed and seconds(e, ('ours', 'both')) > 0.])
    return out


def build(summary, cost, episodes):
    doc = dict(schema='hivemind_phase0_report_v01', label=summary['label'], steps=summary['steps'],
               merges_all=merges(episodes, H.MERGE_STEPS), merges_held_out_7=merges(episodes, ('held-out-7',)),
               passing=passing(episodes), following=summary['following'], cost=cost['by_case'],
               cost_candidates=cost['candidates'])
    single = [e for e in episodes if e['step'] in H.MERGE_STEPS and e['controlled'] == 1]
    doc['single_car'] = dict(episodes=len(single), ramp_cars=sum(len(e['merge_cars']) for e in single),
                             with_ours_in_stream=sum(bool(c['stream_ours']) for e in single for c in e['merge_cars']))
    return doc


def text(doc):
    L = ['# Hive-mind MAPPO plan v01, Phase 0: counting the room', '',
         f'Label: {doc["label"]}.', '',
         '"Ours" is a car the benchmark controls. A "background car" is one SUMO drives: the benchmark\'s stand-in '
         'for a human driver. A "mainline car of ours" started on the mainline, so it could open a gap; a "ramp car of '
         'ours" started on a ramp, so it is a partner in the queue.', '',
         '## What was read', '', '| Step | Driver | Rows read | Rows its own grading failed |', '|---|---|---|---|']
    for step, s in doc['steps'].items():
        L.append(f'| {step} | {s["driver"].split(":")[1]} | {s["rows_read"]} | {s["rows"] - s["rebaselined"]} |')
    L += ['', 'Expert v12 runs v11\'s decisions on every task but passing, so merges, following and cruise are read '
          'from all three of held-out-7, study-01 and dev-06 (700 episodes), and passing from v12\'s own two.', '']
    for title, key in (('held-out-7, study-01 and dev-06 together (50 rows a case)', 'merges_all'),
                       ('held-out-7 alone (expert v12, 15 rows a case)', 'merges_held_out_7')):
        L += [f'## A. Merging cars: {title}', '',
              '| Case | Ramp cars | Waited 1 s or more | of those, a mainline car of ours among the cars waited for '
              '| only a ramp car of ours | Waiting decisions with a mainline car of ours | Failing ramp cars '
              '| of those, with a mainline car of ours | Failing rows where every failing car had one |',
              '|---|---|---|---|---|---|---|---|---|']
        for case, s in doc[key].items():
            L.append(f'| {NAMES[case]} | {s["cars"]} in {s["rows"]} rows | {s["waited"]} | {s["waited_mainline"]} '
                     f'({pct(s["waited_mainline"], s["waited"])}) | {s["waited_ramp_only"]} '
                     f'| {s["decisions_mainline"]:,} of {s["decisions"]:,} ({pct(s["decisions_mainline"], s["decisions"])}) '
                     f'| {s["failing"]} | {s["failing_mainline"]} | {s["failing_rows_reached"]} of {s["failed_rows"]} |')
        L += ['', '| Case | Wait of the cars that waited, median | Seconds below 5 m/s, median | Speed at merge '
              'completion over the legal speed, median | Ramp cars with a neighbour braking past 3 m/s² near the merge '
              '| of those, the braking car was ours |', '|---|---|---|---|---|---|']
        for case, s in doc[key].items():
            L.append(f'| {NAMES[case]} | {med(s["waited_s"])} s | {med(s["below_5_s"])} s | {med(s["speed_ratio"], 2)} '
                     f'| {s["braked"]} | {s["braked_ours"]} |')
        L.append('')
    L += ['## A. How far the helper was when it first mattered (all three steps)', '',
          'Each mainline car of ours that a ramp car waited for, at the first decision it was waited for: the '
          'straight-line distance between the two cars, and its rank by distance among our other cars.', '',
          '| Case | Mainline cars of ours waited for | Within 150 m then | Within 150 m and among the 5 nearest of ours '
          '| Distance, median |', '|---|---|---|---|---|']
    for case, s in doc['merges_all'].items():
        L.append(f'| {NAMES[case]} | {s["helpers"]} | {s["helpers_in_range"]} ({pct(s["helpers_in_range"], s["helpers"])}) '
                 f'| {s["helpers_nearest"]} | {med(s["distance"])} m |')
    L += ['', f'Controls: the {doc["single_car"]["episodes"]} episodes with one car of ours have '
          f'{doc["single_car"]["ramp_cars"]} ramp cars, and {doc["single_car"]["with_ours_in_stream"]} of them had a car '
          'of ours in the stream, as they must.', '',
          '## A. What opening a gap would cost: the yield merges (Pasadena and Adams)', '',
          f'{doc["cost_candidates"]} ramp cars waited at a yield line with a mainline car of ours among the cars '
          'waited for. Plan v16\'s gap-opening model on each: the helper brakes at 1.0 m/s² by the least speed that '
          'makes the gap in front of it pass the rule driver\'s own gap test, and the ramp car crosses at its best '
          'case. "Call at first decision": the helper starts when the ramp car first decides at the entry. "Call at '
          '150 m": it starts when the two cars are first within 150 m. Medians, with the range in brackets.', '',
          '| Case | Call | Ramp cars with a gap one of ours could open | Plans found (failing cars) | Helper slows by '
          '| Helper falls back by | Time from the call to the crossing '
          '| Ramp car crosses sooner than its first passing gap | Line speed, helped against unhelped '
          '| Helper ends behind by | Cars behind it (SUMO) end behind by | Helper and cars behind lose in all '
          '| Plans where the ramp car gains more than they lose | Hardest braking: helper, cars behind |',
          '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for case in YIELD:
        c = doc['cost'][case]
        for call, label in (('first', 'at first decision'), ('in_range', 'at 150 m')):
            k = c['kinds'][f'{call}/best_case_4.5']
            L.append(f'| {NAMES[case]} | {label} | {c["cars_with_a_gap_to_open"]} of {c["cars"]} '
                     f'| {k["cars"]} ({k["failing_cars"]}) | {span(k["dv_m_s"], 1, " m/s")} '
                     f'| {span(k["fall_back_m"], 0, " m")} | {span(k["lead_s"], 1, " s")} '
                     f'| {span(k["sooner_than_first_open_s"], 1, " s")} '
                     f'| {med([(k["line_speed_m_s"] or {}).get("median")])} against '
                     f'{med([(k["line_speed_at_first_open_m_s"] or {}).get("median")])} m/s '
                     f'| {span(k["helper_lag_s"], 1, " s")} '
                     f'| {k["cars_behind"]} ({k["behind_sumo"]}): {span(k["behind_lag_s"], 1, " s")} '
                     f'| {span(k["stream_lost_s"], 1, " s")} | {k["plans_gaining_more"]} of {k["cars"]} '
                     f'| {(k["helper_hardest_brake"] or {}).get("min", "—")}, '
                     f'{(k["behind_hardest_brake"] or {}).get("min", "—")} m/s² |')
    L += ['', 'With the ramp car held to a gentle approach (braking at most 1.9 m/s²) instead of its best case:', '',
          '| Case | Call | Plans found (failing cars) | Helper slows by | Ramp car crosses sooner | Helper ends behind by |',
          '|---|---|---|---|---|---|']
    for case in YIELD:
        c = doc['cost'][case]
        for call, label in (('first', 'at first decision'), ('in_range', 'at 150 m')):
            k = c['kinds'][f'{call}/gentle_1.9']
            L.append(f'| {NAMES[case]} | {label} | {k["cars"]} ({k["failing_cars"]}) | {span(k["dv_m_s"], 1, " m/s")} '
                     f'| {span(k["sooner_than_first_open_s"], 1, " s")} | {span(k["helper_lag_s"], 1, " s")} |')
    L += ['', 'The model\'s own check: the rule driver\'s recorded crossing less the model\'s first passing gap is a '
          'median of ' + ', '.join(f'{doc["cost"][c]["first_open_before_recorded_s"]["median"]:.1f} s ({NAMES[c]})'
                                   for c in YIELD)
          + ', so the model\'s "first passing gap" is close to what the driver did on the typical car. The spread is '
          'wide (' + ', '.join(f'{doc["cost"][c]["first_open_before_recorded_s"]["min"]:.1f} to '
                               f'{doc["cost"][c]["first_open_before_recorded_s"]["max"]:.1f} s' for c in YIELD)
          + '), so single cars can be far off.', '',
          '## A. The room beside a car of ours: the I-110 lane change', '',
          'On I-110 the ramp lane ends and the car must change into the next lane. While a mainline car of ours was one '
          'of the two cars forming the gap beside it and the change was refused, the gap was short of the '
          'environment\'s own check (required gap less the smaller of the current and the projected gap, front plus '
          'rear) by the metres below. "Helper\'s cost" is those metres over the helper\'s speed: the time it loses by '
          'falling back that far.', '',
          '| Steps | Ramp cars that waited beside a mainline car of ours | Their wait beside it, median '
          '| Metres short, median of each car\'s median | Helper\'s cost, median |', '|---|---|---|---|---|']
    for title, key in (('all three', 'merges_all'), ('held-out-7', 'merges_held_out_7')):
        s = doc[key]['v05-validation-i110-merge']
        L.append(f'| {title} | {s["beside"]} of {s["waited"]} that waited | {med(s["beside_wait"])} s '
                 f'| {med(s["beside_short"])} m | {med(s["beside_cost"])} s |')
    L += ['', '## B. Passing (Adams, 4 of our cars in 16; expert v12)', '',
          '| Step | Rows | Failed the passing gate | Never within reach of the pass | Left lane refused by background '
          'cars only | A car of ours among the cars that refused it |', '|---|---|---|---|---|---|']
    for step, p in doc['passing'].items():
        among = '; '.join(f'row {x["row"]}: ours alone {x["ours_s"]} s, ours and a background car {x["both_s"]} s, '
                          f'background alone {x["background_s"]} s' for x in p['failed_ours_among']) or 'none'
        L.append(f'| {step} | {p["rows"]} | {p["failed"]} | {len(p["failed_never_reachable"])} (rows '
                 f'{", ".join(map(str, p["failed_never_reachable"])) or "—"}) | {len(p["failed_background_only"])} (rows '
                 f'{", ".join(map(str, p["failed_background_only"])) or "—"}) | {among} |')
    L += ['', 'Rows that passed although a car of ours refused the left lane for a time: '
          + '; '.join(f'{step} row {x["row"]} ({round(x["ours_s"] + x["both_s"], 1)} s)'
                      for step, p in doc['passing'].items() for x in p['passed_ours_among']) + '.', '',
          '## C. Following: how often one of ours is behind one of ours (all three steps)', '',
          'Every controlled car and decision above 5 m/s. "Behind" means within 3 s of the car ahead in its lane.', '',
          '| Case | Our cars | Moving car-seconds | Behind one of ours | Behind a background car | Further than 3 s '
          '| Time gap behind ours, mean | Seconds under 2 s behind ours | Road a 0.6 s gap would free, mean per car |',
          '|---|---|---|---|---|---|---|---|---|']
    for f in doc['following']:
        cars = '/'.join(sorted(f['controlled']))
        under = sum(v for k, v in f['bins_behind_ours'].items() if k != '<3.0')
        gap, spare = f['mean_gap_behind_ours_s'], f['mean_spare_m_at_0p6_s']
        gap = '—' if gap is None else f'{gap:.2f} s'
        spare = '—' if spare is None else f'{spare:.0f} m'
        L.append(f'| {NAMES[f["case"]]} | {cars} | {f["moving_s"]:,.0f} | {pct(f["share_behind_ours"] or 0, 1)} '
                 f'| {pct(f["share_behind_background"] or 0, 1)} | {pct(f["share_free"] or 0, 1)} '
                 f'| {gap} | {under:,.0f} | {spare} |')
    L += ['', '## What this cannot say', '',
          '- **It is not a simulation.** SUMO\'s cars would react to a helper that slows, the ramp car\'s driver would '
          'have to take the opened gap, and the merge gate\'s speed band follows the stream. Nothing here predicts a '
          'row passing.',
          '- **The cost model is plan v16\'s**, with its limits: the stream is rebuilt from the ramp cars\' records at '
          'constant speeds, our cars behind the helper follow by SUMO\'s IDM as a proxy, and the ramp car is given its '
          'best-case approach.',
          '- **A rear car in the left lane is identified by position** on the passing rows (within 1.5 m of the '
          'recorded gap), because the records give its gap and not its id. Front cars are identified by id.',
          '- **A braking neighbour is identified by its acceleration**: it is ours if one of our cars\' own records '
          'shows the same value at the same instant. A car of ours that had already left the controlled stretch '
          'would be missed.',
          '- **Who is behind a car is not recorded**, so "a human driver close behind" could not be counted.',
          '- **Expert v11 stands in for v12** on study-01 and dev-06 (the same decisions off passing tasks).', '']
    return '\n'.join(L)


def main():
    out = ROOT / H.OUT
    summary = json.loads((out / 'summary.json').read_text(encoding='utf-8'))
    cost = json.loads((out / 'cost.summary.json').read_text(encoding='utf-8'))
    with gzip.open(out / 'episodes.json.gz', 'rt', encoding='utf-8') as handle:
        episodes = json.load(handle)['episodes']
    doc = build(summary, cost, episodes)
    (out / 'report.json').write_text(json.dumps(doc, indent=1, sort_keys=True, default=list) + '\n', encoding='utf-8',
                                     newline='\n')
    (out / 'report.md').write_text(text(doc), encoding='utf-8', newline='\n')
    return doc


if __name__ == '__main__':
    main()
    print((ROOT / H.OUT / 'report.md').read_text(encoding='utf-8'))

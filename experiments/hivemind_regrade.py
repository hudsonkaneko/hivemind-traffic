"""Hive-mind plan v02, decision H-25: what the merge gate's grading of an early merge is worth, sized offline.

The user, December 1, 2026: "Yes, size it", in answer to "Size the gate question offline from saved runs (no new
runs)?" (documentation/hivemind-mappo-analysis-v02.md, decision H-25; the question itself is decision H-21).

**What this is.** Saved episodes graded again, with nothing simulated. It changes no gate: the gate is the main
session's, and whether to change it is the user's decision. Every number it gives is a what-if on rows that have
all been seen, so none is a result.

**The question.** When every car is ours, a ramp car that merges early through a helper's gap fails the gate's
speed match (plan v02, Phase 2, finding 4). How many rows does that decide, for each driver?

**How the gate grades today** (experiments/v15_regrade.py and v16_regrade.py; "option 1"). A merging car's speed
must be within 2 m/s of the span between a reference and the planner's road target in 90% of the samples from 8 s
before its merge completes to its stable merge. At a yield entry the reference starts at the car's speed, rises at
no more than 1.5 m/s^2 toward the road target, and restarts from the car's speed at the stop line.

**What two rows showed, read decision by decision before anything here was fixed** (development rows 4 and 31
under `rule:hivemind-v06`):
- the reference climbs toward the road target while the car is still waiting for its place, so the car is far
  under it when its own run-up starts (row 31: 7 to 13 m/s under for the 5 s before its stop line);
- a run-up timed to arrive behind the car ahead of its place is slower than the reference's 1.5 m/s^2 (row 4).

**The four alternative gradings, fixed before any was run over the rows.** Each is option 1 with one change, and
each keeps every other check of the gate (stops, jerk, overrides, a neighbour's braking, the approach stops) and
the guard that at least half of the window's samples are counted.
- `restart_at_commit`: the reference also restarts from the car's speed at the car's final commit, as it does
  at the stop line. The commit is read from the driver's own decision records: the first decision of the last
  unbroken run of "committed" before its junction plan ends.
- `from_commit`: that, and the samples at the yield entry before the final commit are not counted in the speed
  match. This is the alternative named to the user ("the early merge's 8 s counted from the commit").
- `agreed_request`: the samples at the yield entry while the car's own request for room is agreed are not
  counted, so such a car's speed is judged from its stop line on. It reads the benchmark's record of the calls,
  never the driver's plan.
- `from_stop_line`: no sample at a yield entry is counted, for any car of any driver. It is the most that moving
  the window could give, and it would excuse a slow approach by a car that had agreed nothing.
The first two read the driver's own state, which the main session's rule for the gate does not allow
(experiments/v16_regrade.py: "never the driver's own state"). They are here because the first is the simplest
form of the idea and the second is what was named.

**The rows and drivers.** Every saved row of this track's row sets in these steps:
- the development rows of Phase 2 (`d2-02`, `d2-04`, `d2-05`) and of the time-limit test (`tl-01`);
- the fresh rows of Phase 3 (`d3-01`);
- the new I-110 rows of the confirmation (`tc-01`);
- the first held-out set of plan v01 (`p4-01`), which holds expert v12 as well.

**What is reported.** For each driver on each set, under today's grading and under each alternative: rows passing,
rows passing with all 16 cars ours, the rows that change in each direction, and patterns against v05 under the
same grading. Rows that newly pass are set beside their movement (merge times and seconds on the road against
v05), since a merge that passes a gate is not thereby a good merge.

**The check.** With no change the regrade must give the verdict the benchmark saved for every row. If one differs
the run stops.

    python -m experiments.hivemind_regrade run          # regrade every listed step; writes the evidence
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCHEMA = 'hivemind_regrade_v01'
EVIDENCE = ROOT / 'documentation/evidence/hivemind-regrade'
TODAY = 'today'
VARIANTS = ('restart_at_commit', 'from_commit', 'agreed_request', 'from_stop_line')
STEPS = ('d2-02', 'd2-04', 'd2-05', 'tl-01', 'd3-01', 'tc-01', 'p4-01')
SETS = (('hivemind-train', 'Development rows (Phase 2)'), ('hivemind-val2', 'Fresh rows (Phase 3)'),
        ('hivemind-confirm-i110', 'New I-110 rows (the confirmation)'),
        ('hivemind-held-out', 'First held-out set (plan v01)'))
BASELINE = 'rule:hivemind-v05'
TOLERANCE_S = 1e-6


# --------------------------------------------------------------------------- what an episode says beside its trace

def commit_time(records):
    """A car's final commit from its decision records in time order (each a dict with `t` and `junction`): the time
    of the first record of the last unbroken run of committed junction plans. None if its last junction plan is not
    committed, or it never had one."""
    plans = [r for r in records if r.get('junction')]
    if not plans or not plans[-1]['junction'].get('committed'):
        return None
    first = plans[-1]
    for record in reversed(plans):
        if not record['junction'].get('committed'):
            break
        first = record
    return round(first['t'], 3)


def commit_times(directory, agents):
    """{agent: its final commit or None}, from the episode's decision records (expert.jsonl)."""
    found = {a: [] for a in agents}
    paths = sorted(Path(directory).glob('episode-*/expert.jsonl'))
    if not paths:
        return {a: None for a in agents}
    with open(paths[0], encoding='utf-8') as handle:
        for line in handle:
            record = json.loads(line)
            if record['agent'] in found:
                found[record['agent']].append(record)
    return {a: commit_time(sorted(records, key=lambda r: r['t'])) for a, records in found.items()}


def agreed(report):
    """{asker: [(from, to or None), ...]}: when each car's own request stood agreed and acknowledged, from the
    benchmark's record of the calls (traffic/hivemind_metrics: a call is measured from its acknowledgement)."""
    found = {}
    for call in (report.get('hivemind') or {}).get('calls') or []:
        found.setdefault(call['asker'], []).append((call['start_t'], call.get('end_t')))
    return found


def held(spans, t):
    return any(start - TOLERANCE_S <= t and (end is None or t < end - TOLERANCE_S) for start, end in spans)


# --------------------------------------------------------------------------- one car under an alternative

def at_entry(step):
    return bool((step.get('follow') or {}).get('yield_entry'))


def change(car, variant, commit=None, spans=()):
    """(the car's steps under an alternative, the indices where the reference restarts). Only steps at a yield
    entry are touched, and a step is only ever made ineligible."""
    if variant == TODAY:
        return car, frozenset()
    if variant not in VARIANTS:
        raise ValueError(f'Unknown alternative {variant!r}')
    restart, out = set(), []
    for i, step in enumerate(car):
        drop = False
        if at_entry(step):
            before = commit is not None and step['pre_time'] < commit - TOLERANCE_S
            if variant in ('restart_at_commit', 'from_commit') and commit is not None \
                    and abs(step['pre_time'] - commit) <= TOLERANCE_S:
                restart.add(i)
            drop = ((variant == 'from_commit' and before) or (variant == 'agreed_request' and held(spans, step['pre_time']))
                    or variant == 'from_stop_line')
        out.append(dict(step, eligible=False, regrade_dropped=True) if drop and step['eligible'] else step)
    return out, frozenset(restart)


def bands(car, first, restart=frozenset()):
    """experiments/v15_regrade.bands under its three rules, with the reference also restarting at the steps in
    `restart`. With none it is that function itself."""
    from experiments import v15_regrade as G
    from traffic import highway_flow_rl_v14_follow_gate as F
    if not restart or not any(s['follow'] for s in car):
        return G.bands(car, G.RULES, first=first)
    out, reference, previous = [None] * len(car), None, None
    for i, s in enumerate(car):
        audit = s['follow']
        if audit is None:
            continue
        road, ceiling, rise = audit['road_target_m_s'], audit['ceiling_m_s'], audit['rise_m_s2']
        crossed = previous is not None and previous['yield_entry'] and not audit['yield_entry']
        if audit['started'] or reference is None or crossed or i in restart:
            reference = F.start(s['pre_speed'], s['pre_acceleration'], ceiling, rise, s['pre_time'])
        else:
            reference, _ = F.advance(reference, road, ceiling, rise, s['pre_speed'], s['pre_acceleration'],
                                     s['pre_time'])
        out[i] = F.band(reference['value'], road)
        previous = audit
        if audit['ended']:
            reference, previous = None, None
    return out


def grade(car, recorded, restart=frozenset()):
    """experiments/v15_regrade.grade under its three rules, with the reference restarting at `restart` as well.
    With none it is that function itself; the rest is its arithmetic, unchanged."""
    from experiments import v15_regrade as G
    if not restart:
        return G.grade(car, recorded, G.RULES)
    indices = G.window(car)
    if indices is None:
        raise G.ParityMismatch('A graded car has no stable merge in its trace')
    graded = bands(car, indices[0], restart)
    history = [car[i]['sample'] for i in indices]
    matches = [G.speed_match(car[i], graded[i]) for i in indices]
    counted = [m for i, m in zip(indices, matches) if car[i]['eligible']]
    fraction = sum(counted) / len(counted) if counted else 0.
    approach = recorded['full_approach_stop_seconds']
    others = (sum(s['stopped'] for s in history) * .1 <= 1. + 1e-8
              and all(s['jerk'] is not None and abs(s['jerk']) <= 5. for s in history)
              and sum(s['override'] for s in history) / len(history) <= .05
              and all(s['neighbor_acceleration'] is None or s['neighbor_acceleration'] >= -3. for s in history))
    enough = bool(counted) and len(counted) * 2 >= len(history)
    qualified = bool(approach <= 1. + 1e-8 and others and enough and fraction >= .9)
    return dict(qualified=qualified, samples=len(history), counted_samples=len(counted),
                eligible_samples=sum(1 for i in indices if car[i]['eligible']), speed_match_fraction=fraction,
                stop_seconds=sum(s['stopped'] for s in history) * .1, full_approach_stop_seconds=approach,
                rules=list(G.RULES), recorded_speed_matches=sum(s['speed_match'] for s in history),
                scope='Re-graded from the recorded trace (experiments/hivemind_regrade.py)')


# --------------------------------------------------------------------------- one episode

def episode(directory, case):
    """{grading: dict(passed, failures, cars)} of one saved episode: today's grading and each alternative. `cars`
    holds each graded car's speed match, counted samples and whether it qualifies."""
    from experiments import v15_regrade as G
    from experiments import v16_regrade as G16
    directory = Path(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    steps = G16.episode_steps(directory, report, G16.WIDE_WAIT_M_S)
    recorded = report.get('quality_merges') or {}
    commits = commit_times(directory, recorded) if recorded else {}
    spans = agreed(report)
    out = {}
    for variant in (TODAY,) + VARIANTS:
        quality = {}
        for agent, saved in recorded.items():
            car, restart = change(steps[agent], variant, commits.get(agent), spans.get(agent, ()))
            quality[agent] = grade(car, saved, restart)
        verdict = G.verdict(report, quality)
        verdict, _ = G16.waive_unreachable_pass(verdict, case, directory, report)
        out[variant] = dict(passed=bool(verdict['passed']), failures=list(verdict['failures']),
                            cars={a: dict(speed_match=round(q['speed_match_fraction'], 3), counted=q['counted_samples'],
                                          samples=q['samples'], qualified=bool(q['qualified']))
                                  for a, q in quality.items()})
    out['commits'] = commits
    return out


def _job(job):
    slot, directory, case = job
    return slot, episode(directory, case)


def regrade(steps=STEPS, processes=None):
    """{(driver, row set, row): `episode`'s gradings, with the row's road, seed, share and step} for every saved
    row of this track's row sets in the steps. Stops if today's grading differs from the verdict the benchmark
    saved for a row."""
    from concurrent.futures import ProcessPoolExecutor
    from experiments import hivemind_benchmark as B
    from experiments import hivemind_phase2 as P2
    from experiments import v15_runner as R
    built = B._built_rows()
    processes = B.REPORT_PROCESSES if processes is None else processes
    found = {}
    for step in steps:
        out = B.out_dir(step)
        saved = R.read_results(B.EVIDENCE / step / 'rows.summary.json')
        named = {name for name, _ in SETS}                # not a step's code-check rows on other row sets
        records = {slot: record for slot, record in B._records(out).items() if slot[1] in named}
        jobs = [(slot, str(B._episode(out, record)), record['fields']['case']) for slot, record in records.items()]
        if processes <= 1:
            done = list(map(_job, jobs))
        else:
            with ProcessPoolExecutor(max_workers=processes, initializer=B._report_start,
                                     initargs=(B.PRIORITY,)) as pool:
                done = list(pool.map(_job, jobs, chunksize=4))
        for slot, graded in done:
            driver, row_set, row = slot
            before = saved[f'{driver}|{row_set}|{row}']
            if graded[TODAY]['passed'] != bool(before['gates']['option_1']):
                raise ValueError(f'{step} {slot}: today\'s grading is not reproduced')
            if slot in found:
                raise ValueError(f'{slot} is in two of the steps')
            info = built[row_set][row]
            found[slot] = dict(graded, step=step, seed=info['seed'], share=info['controlled_count'],
                               road=P2.road(info['case']['id']), fault=bool(info.get('hivemind')),
                               on_road_all_s=None, movement=before.get('movement'))
    return found


# --------------------------------------------------------------------------- the tables

def count(rows, grading, select=None):
    chosen = [r for r in rows.values() if select is None or select(r)]
    return dict(rows=len(chosen), passing=sum(r[grading]['passed'] for r in chosen))


def flips(rows, grading):
    """The rows whose verdict an alternative changes, each way."""
    gained = sorted(k for k, r in rows.items() if r[grading]['passed'] and not r[TODAY]['passed'])
    lost = sorted(k for k, r in rows.items() if not r[grading]['passed'] and r[TODAY]['passed'])
    return dict(gained=gained, lost=lost)


def patterns(mine, base, grading):
    """Patterns (a road and a seed) passing under one grading, and the exact sign test against the baseline on the
    patterns whose counts of passing rows differ."""
    from experiments import hivemind_phase2 as P2
    tally = {}
    for k in sorted(set(mine) & set(base)):
        entry = tally.setdefault((mine[k]['road'], mine[k]['seed']), dict(rows=0, mine=0, base=0))
        entry['rows'] += 1
        entry['mine'] += mine[k][grading]['passed']
        entry['base'] += base[k][grading]['passed']
    better = sum(c['mine'] > c['base'] for c in tally.values())
    worse = sum(c['mine'] < c['base'] for c in tally.values())
    return dict(patterns=len(tally), patterns_passing=sum(c['mine'] == c['rows'] for c in tally.values()),
                v05_patterns_passing=sum(c['base'] == c['rows'] for c in tally.values()), better=better, worse=worse,
                sign_test_p=round(P2.sign_test(better, worse), 4))


def merge_gain(mine, base, keys):
    """On the rows named: how much sooner the merging cars finish their merges than under the baseline (positive is
    sooner), from the movement the benchmark saved."""
    sooner = []
    for k in keys:
        if k not in base or not mine[k].get('movement') or not base[k].get('movement'):
            continue
        for car, a in mine[k]['movement'].items():
            b = base[k]['movement'].get(car)
            if b and a['merge_completed_t'] is not None and b['merge_completed_t'] is not None:
                sooner.append(b['merge_completed_t'] - a['merge_completed_t'])
    return dict(rows=len(keys), cars=len(sooner), sooner_sum_s=round(sum(sooner), 1),
                sooner_s=round(sum(sooner) / len(sooner), 2) if sooner else None)


def tables(found):
    """Per row set and driver: the counts under today's grading and each alternative, the rows that change, and the
    comparison with v05 under the same grading."""
    out = {}
    for row_set, title in SETS:
        drivers = sorted({k[0] for k in found if k[1] == row_set})
        if not drivers:
            continue
        by = {d: {k[1:]: r for k, r in found.items() if k[0] == d and k[1] == row_set and not r['fault']}
              for d in drivers}
        base = by.get(BASELINE, {})
        entry = dict(title=title, drivers={})
        for d in drivers:
            rows = by[d]
            per = {}
            for grading in (TODAY,) + VARIANTS:
                changed = flips(rows, grading)
                same = {k: base[k] for k in rows if k in base}
                per[grading] = dict(
                    all=count(rows, grading), all_ours=count(rows, grading, lambda r: r['share'] == 16),
                    by_road={road: count(rows, grading, lambda r, road=road: r['road'] == road)
                             for road in sorted({r['road'] for r in rows.values()})},
                    gained=[k[1] for k in changed['gained']], lost=[k[1] for k in changed['lost']],
                    against_v05=None if d == BASELINE or not same else dict(
                        rows=len(same), v05_passing=sum(r[grading]['passed'] for r in same.values()),
                        passing=sum(rows[k][grading]['passed'] for k in same), **patterns(rows, base, grading)),
                    gained_merges=merge_gain(rows, base, changed['gained']) if d != BASELINE else None)
            entry['drivers'][d] = per
        out[row_set] = entry
    return out


def _markdown(result):
    lines = ['# Hive-mind plan v02, decision H-25: the gate question, sized offline', '',
             'Saved episodes graded again; nothing was simulated and no gate was changed. "Today" is option 1, the '
             'grading the fresh rows are reported with. Every number under an alternative is a what-if on rows that '
             'have been seen. Rows with a radio fault are left out.', '',
             f'- **Check:** today\'s grading reproduced the saved verdict on all {result["rows"]} rows.', '']
    for row_set, entry in result['tables'].items():
        lines += [f'## {entry["title"]}', '',
                  '| Driver | Rows | Today | ' + ' | '.join(VARIANTS) + ' |', '|---|---|---|' + '---|' * len(VARIANTS)]
        for d, per in entry['drivers'].items():
            cells = [f'{per[g]["all"]["passing"]}' + (f' (+{len(per[g]["gained"])}, -{len(per[g]["lost"])})'
                                                       if g != TODAY else '') for g in (TODAY,) + VARIANTS]
            lines.append(f'| `{d}` | {per[TODAY]["all"]["rows"]} | ' + ' | '.join(cells) + ' |')
        lines += ['', '**With all 16 cars ours**', '',
                  '| Driver | Rows | Today | ' + ' | '.join(VARIANTS) + ' |', '|---|---|---|' + '---|' * len(VARIANTS)]
        for d, per in entry['drivers'].items():
            lines.append(f'| `{d}` | {per[TODAY]["all_ours"]["rows"]} | '
                         + ' | '.join(str(per[g]['all_ours']['passing']) for g in (TODAY,) + VARIANTS) + ' |')
        lines += ['', '**Against v05 under the same grading** (rows passing to v05\'s on the rows both ran; patterns '
                  'better and worse; sign test p)', '',
                  '| Driver | Today | ' + ' | '.join(VARIANTS) + ' |', '|---|---|' + '---|' * len(VARIANTS)]
        for d, per in entry['drivers'].items():
            if per[TODAY]['against_v05'] is None:
                continue
            cells = []
            for g in (TODAY,) + VARIANTS:
                a = per[g]['against_v05']
                cells.append(f'{a["passing"]} to {a["v05_passing"]}; {a["better"]} and {a["worse"]}; p = {a["sign_test_p"]}')
            lines.append(f'| `{d}` | ' + ' | '.join(cells) + ' |')
        lines += ['', '**Rows that newly pass, and their merges against v05** (rows; merging cars; seconds sooner '
                  'each)', '']
        for d, per in entry['drivers'].items():
            if d == BASELINE:
                continue
            for g in VARIANTS:
                m = per[g]['gained_merges']
                if m and m['rows']:
                    lines.append(f'- `{d}`, {g}: rows {per[g]["gained"]}; {m["cars"]} merging cars, '
                                 f'{m["sooner_s"]} s sooner each ({m["sooner_sum_s"]:+} s in all).')
        lines.append('')
    return '\n'.join(lines) + '\n'


def run(steps=STEPS, processes=None):
    found = regrade(steps, processes)
    result = dict(schema=SCHEMA, steps=list(steps), variants=list(VARIANTS), rows=len(found), tables=tables(found))
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    flat = {'|'.join(str(p) for p in k): {g: r[g] for g in (TODAY,) + VARIANTS} | dict(
        step=r['step'], seed=r['seed'], share=r['share'], road=r['road'], fault=r['fault'], commits=r['commits'])
        for k, r in found.items()}
    from experiments import v15_runner as R
    R.write_results(EVIDENCE, 'regrade.rows', flat, summary=dict(steps=list(steps), variants=list(VARIANTS)))
    (EVIDENCE / 'regrade.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                           newline='\n')
    (EVIDENCE / 'regrade.md').write_text(_markdown(result), encoding='utf-8', newline='\n')
    return result, found


# --------------------------------------------------------------------------- added after the run
# Two more cuts of the saved regrade, written after its tables were read (so they were not fixed beforehand): the
# two yield ramps apart from I-110, since no alternative touches an I-110 row; and the seconds on the road of the
# rows that newly pass. Both read saved evidence only.

ROAD_TIME = ('hivemind-phase2/d2-02+d2-04.rows.summary.json',
             'hivemind-phase2/d2-02+d2-04+d2-05.first-8-seeds.rows.summary.json',
             'hivemind-phase3/d3-01.rows.summary.json', 'hivemind-time-limit/tl-01.rows.summary.json',
             'hivemind-confirm/tc-01.rows.summary.json')


def _split(flat):
    """{(driver, row set, row): row} of the saved regrade's rows, without the rows with a radio fault."""
    out = {}
    for key, row in flat.items():
        driver, row_set, number = key.split('|')
        if not row['fault']:
            out[(driver, row_set, int(number))] = row
    return out


def roads(flat):
    """{row set: {'ramps' or 'i110': {driver: {grading: rows passing, v05's on the same rows, patterns better and
    worse, sign test p}}}} from the saved regrade's rows."""
    rows, out = _split(flat), {}
    for row_set, _ in SETS:
        drivers = sorted({k[0] for k in rows if k[1] == row_set})
        for group in ('ramps', 'i110'):
            def chosen(driver):
                return {k[1:]: r for k, r in rows.items() if k[0] == driver and k[1] == row_set
                        and (r['road'] == 'i110') == (group == 'i110')}
            base = chosen(BASELINE)
            for d in drivers:
                mine = chosen(d)
                same = {k: base[k] for k in mine if k in base}
                if not mine:
                    continue
                per = {}
                for grading in (TODAY,) + VARIANTS:
                    entry = dict(rows=len(mine), passing=sum(r[grading]['passed'] for r in mine.values()))
                    if d != BASELINE and same:
                        p = patterns({k: mine[k] for k in same}, same, grading)
                        entry.update(compared=len(same), on_those=sum(mine[k][grading]['passed'] for k in same),
                                     v05_on_those=sum(r[grading]['passed'] for r in same.values()),
                                     better=p['better'], worse=p['worse'], sign_test_p=p['sign_test_p'])
                    per[grading] = entry
                out.setdefault(row_set, {}).setdefault(group, {})[d] = per
    return out


def road_time(flat, seconds):
    """{row set: {driver: {grading: the rows that newly pass, and all 16 vehicles' seconds on the road on them
    against v05 (negative is less time), and how many of them take longer}}}. `seconds` is
    {'driver|row set|row': seconds on the road} from the saved comparisons; rows without it are left out."""
    rows, out = _split(flat), {}
    for (driver, row_set, row), r in rows.items():
        mine, base = seconds.get(f'{driver}|{row_set}|{row}'), seconds.get(f'{BASELINE}|{row_set}|{row}')
        if driver == BASELINE or mine is None or base is None:
            continue
        for grading in VARIANTS:
            entry = out.setdefault(row_set, {}).setdefault(driver, {}).setdefault(
                grading, dict(newly_passing=0, seconds=0., slower=0, all_rows=0, all_seconds=0.))
            entry['all_rows'] += 1
            entry['all_seconds'] += mine - base
            if r[grading]['passed'] and not r[TODAY]['passed']:
                entry['newly_passing'] += 1
                entry['seconds'] += mine - base
                entry['slower'] += mine - base > .05
    for drivers in out.values():
        for per in drivers.values():
            for entry in per.values():
                entry['seconds'], entry['all_seconds'] = round(entry['seconds'], 1), round(entry['all_seconds'], 1)
    return out


def _extras_markdown(result):
    titles = dict(SETS)
    lines = ['# The offline regrade, two more cuts (added after its tables were read)', '',
             'From the saved regrade and the saved comparisons; nothing was simulated or graded again.', '',
             '## By road: rows passing, and each driver against v05 under the same grading', '',
             'A cell is rows passing; for a driver other than v05, "a to b" is its rows to v05\'s on the rows both '
             'ran, then the patterns better and worse and the sign test p. No alternative touches an I-110 row.', '']
    for row_set, groups in result['roads'].items():
        for group, drivers in groups.items():
            lines += [f'**{titles[row_set]}: {"the two yield ramps" if group == "ramps" else "the I-110 lane end"}**', '',
                      '| Driver | Rows | Today | ' + ' | '.join(VARIANTS) + ' |', '|---|---|---|' + '---|' * len(VARIANTS)]
            for d, per in drivers.items():
                cells = []
                for g in (TODAY,) + VARIANTS:
                    e = per[g]
                    cells.append(f'{e["passing"]}' if 'better' not in e else
                                 f'{e["on_those"]} to {e["v05_on_those"]} ({e["better"]} and {e["worse"]}, p = '
                                 f'{e["sign_test_p"]})')
                lines.append(f'| `{d}` | {per[TODAY]["rows"]} | ' + ' | '.join(cells) + ' |')
            lines.append('')
    lines += ['## The rows that newly pass: seconds on the road against v05', '',
              'All 16 vehicles, summed over the rows that pass under the alternative and not today; negative is less '
              'time than v05 on the same rows. The first held-out set has no saved seconds on the road.', '',
              '| Rows | Driver | Alternative | Newly passing | Seconds on them | Of them slower | All rows |',
              '|---|---|---|---|---|---|---|']
    for row_set, drivers in result['road_time'].items():
        for d, per in drivers.items():
            for g, e in per.items():
                lines.append(f'| {titles[row_set]} | `{d}` | {g} | {e["newly_passing"]} | {e["seconds"]:+} | '
                             f'{e["slower"]} | {e["all_seconds"]:+} over {e["all_rows"]} |')
    return '\n'.join(lines) + '\n'


def extras():
    """Write the two added cuts beside the regrade's own evidence. Reads saved evidence only."""
    from experiments import v15_runner as R
    flat = R.read_results(EVIDENCE / 'regrade.rows.summary.json')
    seconds = {}
    for path in ROAD_TIME:
        for key, item in R.read_results(EVIDENCE.parent / path).items():
            seconds[key] = item['on_road_all_s']
    result = dict(schema=SCHEMA, roads=roads(flat), road_time=road_time(flat, seconds))
    (EVIDENCE / 'regrade.extras.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n',
                                                  encoding='utf-8', newline='\n')
    (EVIDENCE / 'regrade.extras.md').write_text(_extras_markdown(result), encoding='utf-8', newline='\n')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('run', 'extras'))
    parser.add_argument('--processes', type=int)
    args = parser.parse_args(argv)
    if args.command == 'extras':
        print(_extras_markdown(extras()))
        return
    result, _ = run(processes=args.processes)
    print(_markdown(result))


if __name__ == '__main__':
    main()

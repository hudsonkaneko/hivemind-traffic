"""Hive-mind plan v02, decision H-23: the call's time limit, confirmed or not on new I-110 rows.

The user, December 1, 2026: "Yes, confirm it", in answer to "Confirm the 30-second limit on new I-110 rows (up to
300 s): "Yes, confirm it" or "Stop and write up"?" (documentation/hivemind-mappo-plan-v02.md, decision H-23).

**The claim under test.** At the I-110 lane end, driver v05 passes more rows when an agreed call may last 30 s than
when its asker cancels it after 15 s. The claim comes from two looks that were not planned beforehand:
- on Phase 3's fresh rows, `rule:hivemind-v06-first`, which at I-110 drives as v05 with the longer limit does on
  every row where the two could be compared, was better than v05 in 6 of 10 traffic patterns and worse in none;
- on the development rows the longer limit by itself was better in 1 of 12 patterns and worse in none (step tl-01).

Everything below was fixed before the step was run.

**The rows.** `hivemind-confirm-i110`: the I-110 lane end at seeds 7,405,001 to 7,405,020, with 8 and with 16 of the
16 cars ours. 40 rows, 20 traffic patterns (a pattern is a seed: its two rows are the same traffic). No driver has
been run or shaped on them. They run once, in this step only (step prefix `tc`, ledger phase `hivemind-9`, 300 s).

**The drivers.** `rule:hivemind-v05` and `rule:hivemind-v05-30s` (v05 with an agreed call allowed 30 s and nothing
else changed), each once on all 40 rows. The step's configuration pins their code.

**Why I-110 only.** At the two yield ramps no call of v05's reached the 15 s limit in 176 rows (96 development and
80 fresh), and a row where no call reaches the limit is driven exactly as v05 drives it.

**The rule.** A row passes under the grading the fresh rows are reported with (decision v16-7 option 1). A pattern
is better under the new driver when more of its two rows pass than under v05, and worse when fewer do.
- **Confirmed:** more patterns are better than worse, the exact two-sided sign test on the patterns that differ
  gives p < 0.05, and safety is no worse than v05's: no collision, no more emergency braking, no more cut-ins.
- **Harmful:** more patterns are worse than better at p < 0.05.
- **Not confirmed:** anything else.
With 20 patterns, "confirmed" needs at least 6 better with none worse, 8 with one worse, or 10 with two worse.

**What to expect, written beforehand.** At the fresh rows' rate (6 of 10 better) about 12 of the 20 patterns would
be better, and the rule is met easily. At the development rows' rate (1 of 12) about 2 would be, and it is not. So
"not confirmed" can mean that the limit does not help, or that these seeds, like the development ones, give it
little to fix. The report lists v05's failing rows and their kinds so the two can be told apart.

**Also reported, and not part of the rule:** rows passing in all and at 8 and at 16 of 16; v05's failing rows by
kind, and which of them the new driver fixes and which passing rows it breaks; the agreed calls and how each
ended; how much sooner the merging cars finish their merges; and the seconds all 16 vehicles spend on the road
(on the development rows that rose by 15 s; on the fresh rows under `-first` it fell by 51 s).

**The code checks.**
- On every row where no call of v05's timed out, the new driver must give v05's exact trace: the limit is read
  only when a call reaches it. If one differs, something other than the limit differs and the comparison is void.
- Both drivers run here under the same code, so v05 is not re-run on rows with saved traces. In its place, the
  files that decide how the two drive must be byte for byte the ones step tl-01 pinned, where v05 gave its saved
  traces. The three files changed for this step hold the new rows and their guards.

**What it cannot show.** Anything at the two ramps (argued above, not run here); roads other than I-110; expert
v12, which is not run; physics.

    python -m experiments.hivemind_confirm blocks          # the step's blocks, for hivemind_benchmark resolve
    python -m experiments.hivemind_confirm report tc-01
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import hivemind_phase2 as P2          # noqa: E402
from experiments import hivemind_time_limit as T       # noqa: E402

SCHEMA = 'hivemind_confirm_v01'
EVIDENCE = ROOT / 'documentation/evidence/hivemind-confirm'
BASELINE, DRIVER = T.BASELINE, T.DRIVER
ROW_SET, SEEDS = 'hivemind-confirm-i110', 20
# The rows at 16 of 16 first. Every row has the same horizon, so the pool runs tasks in this order, and the
# longer episodes (16 of 16) start first: the last tasks to finish are then the short ones
ALL_OURS, HALF_OURS = '20-39', '0-19'
ALPHA = .05
G = P2.GRADING
EARLIER = 'tl-01'                      # the step where v05 last gave its saved traces
# the files this step changes (the new rows and their guards); every other pinned file must be step tl-01's
CHANGED = ('traffic/hivemind_scenarios.py', 'experiments/hivemind_check.py', 'experiments/hivemind_benchmark.py')
WORDS = dict(phase='decision H-23, the call\'s time limit on new I-110 rows',
             rows_are='New rows (`hivemind-confirm-i110`), run once',
             rule_is='Phase 2\'s rule (not this step\'s rule: its first line is about the yield ramps, which '
                     'these rows do not have)')


def blocks():
    """The step's blocks: both drivers on all 40 rows, the rows at 16 of 16 first."""
    return [f'{driver}@{ROW_SET}@{rows}' for rows in (ALL_OURS, HALF_OURS) for driver in (BASELINE, DRIVER)]


def pick(rows, driver):
    """{(row set, row): the row} of one driver on the confirmation rows."""
    return {k[1:]: r for k, r in rows.items() if k[0] == driver and k[1] == ROW_SET}


def driver_files(step, earlier=EARLIER):
    """The second code check: the pinned files of this step against those of the step where v05 gave its saved
    traces. Every file but the three this step changes must be the same."""
    from experiments import hivemind_benchmark as B
    from experiments import v15_runner as R
    now = R.read_slim(B.config_path(step))['settings']['sources']
    then = R.read_slim(B.config_path(earlier))['settings']['sources']
    watched = sorted(p for p in now if p not in CHANGED)
    return dict(earlier=earlier, compared=len(watched), changed_for_this_step=list(CHANGED),
                different=[p for p in watched if now[p] != then.get(p)])


def kind(row):
    """Why a failing row fails, in a few words: the merging car's speed match, a neighbour's hard braking, or the
    gate's own names for anything else."""
    cars = row.get('failing_cars') or {}
    slow = any(c.get('speed_match') is not None and c['speed_match'] < .9 for c in cars.values())
    hard = any((c.get('neighbor_below_3') or 0) > 0 for c in cars.values())
    if slow or hard:
        return ' and '.join(name for name, on in (('speed match', slow), ('a neighbour braking hard', hard)) if on)
    return ' / '.join(row['failures'][G]) or 'none'


def failing(mine, base):
    """v05's failing rows and the new driver's: fixed, still failing, and broken, each with its kind."""
    keys = sorted(set(mine) & set(base))
    ok = lambda r: bool(r['gates'][G])                   # noqa: E731
    fixed = [k for k in keys if not ok(base[k]) and ok(mine[k])]
    still = [k for k in keys if not ok(base[k]) and not ok(mine[k])]
    broken = [k for k in keys if ok(base[k]) and not ok(mine[k])]
    kinds = {}
    for k in keys:
        if not ok(base[k]):
            entry = kinds.setdefault(kind(base[k]), dict(rows=0, fixed=0))
            entry['rows'] += 1
            entry['fixed'] += ok(mine[k])
    return dict(baseline_failing=len(fixed) + len(still), baseline_passing=len(keys) - len(fixed) - len(still),
                fixed=[dict(row=k[1], was=kind(base[k])) for k in fixed],
                still=[dict(row=k[1], was=kind(base[k]), now=kind(mine[k])) for k in still],
                broken=[dict(row=k[1], now=kind(mine[k])) for k in broken], by_kind=kinds)


def table(mine, base):
    """The rows one by one: v05 and the new driver side by side."""
    out = []
    for k in sorted(set(mine) & set(base)):
        a, b = mine[k], base[k]
        out.append(dict(row=k[1], seed=a['seed'], share=a['share'], v05=bool(b['gates'][G]), v05_30s=bool(a['gates'][G]),
                        v05_timed_out=T.timed_out(b), timed_out=T.timed_out(a), as_v05=a['trace_sha'] == b['trace_sha'],
                        on_road_s=round(a['on_road_all_s'] - b['on_road_all_s'], 1),
                        v05_kind=None if b['gates'][G] else kind(b), kind=None if a['gates'][G] else kind(a)))
    return out


def verdict(found, same, files):
    """The rule (this module's text), from Phase 2's comparison of the new driver with v05 and the code checks."""
    p, e, b = found['patterns'], found['events'], found['baseline_events']
    better, worse = len(p['better']), len(p['worse'])
    safety = dict(no_collision=e['collisions'] == 0,
                  no_more_emergency_braking=(e['emergencies'] <= b['emergencies']
                                             and e['controlled_emergencies'] <= b['controlled_emergencies']),
                  no_more_cut_ins=e['cut_ins'] <= b['cut_ins'])
    void = bool(same['different']) or bool(files['different'])
    helps = better > worse and p['sign_test_p'] < ALPHA
    harms = worse > better and p['sign_test_p'] < ALPHA
    reading = ('void' if void else 'confirmed' if helps and all(safety.values()) else 'harmful' if harms
               else 'not confirmed')
    return dict(reading=reading, confirmed=reading == 'confirmed', void=void, patterns=p['patterns'], better=better,
                worse=worse, sign_test_p=p['sign_test_p'], alpha=ALPHA, more_better_than_worse=better > worse,
                **safety)


def _rows_line(name, part):
    g, b, o = part['gates'], part['baseline_gates'], part['on_road']
    events = ', '.join(f'{k} {v}' for k, v in part['events'].items() if v) or 'none'
    theirs = ', '.join(f'{k} {v}' for k, v in part['baseline_events'].items() if v) or 'none'
    return (f'- **{name}:** rows passing {g[G]} of {g["rows"]} (v05 {b[G]}); as recorded {g["recorded"]} (v05 '
            f'{b["recorded"]}); safety events {events} (v05: {theirs}); seconds on the road, all 16 vehicles '
            f'{o["all_s"]:+} (our cars {o["ours_s"]:+}, human drivers {o["humans_s"]:+}; worst row {o["worst_row_s"]:+}).')


def markdown(added):
    v, same, files, f, m, late = (added['verdict'], added['code_check'], added['driver_files'], added['failing'],
                                  added['merges'], added['late'])
    said = {'confirmed': '**Confirmed.**', 'not confirmed': '**Not confirmed.**', 'harmful': '**Harmful.**',
            'void': '**Void:** a code check failed.'}[v['reading']]
    lines = [f'# Hive-mind plan v02, decision H-23: step {added["step"]}, the call\'s time limit on new I-110 rows', '',
             f'`{DRIVER}` (v05 with an agreed call allowed 30 s in place of 15 s) against `{BASELINE}` on the '
             f'{added["rows"]} rows of `{ROW_SET}`, each driver run once. SUMO only, no physics.', '',
             '## The rule fixed beforehand', '',
             f'- {said} Better in {v["better"]} of the {v["patterns"]} patterns and worse in {v["worse"]}; exact '
             f'two-sided sign test p = {v["sign_test_p"]} (the bar is {v["alpha"]}).',
             '- Safety against v05: ' + '; '.join(f'{k.replace("_", " ")}: {"yes" if v[k] else "NO"}' for k in
                                                   ('no_collision', 'no_more_emergency_braking', 'no_more_cut_ins'))
             + '.', '',
             '## The code checks', '',
             f'- On the {same["no_call_timed_out"]} rows where no call of v05\'s timed out, the new driver gave v05\'s '
             f'exact trace on {same["same_trace"]}. It drove {same["driven_differently"]} of the {same["rows"]} rows '
             'differently from v05.',
             f'- Of the {files["compared"]} pinned files that decide how the drivers drive, '
             f'{len(files["different"])} differ from step {files["earlier"]}\'s'
             + (f': {files["different"]}' if files['different'] else '') + '.', '',
             '## The numbers', '']
    lines += [_rows_line('All rows', added['all'])]
    lines += [_rows_line(f'{share} of 16 ours', part) for share, part in added['by_share'].items()]
    pat = added['patterns']
    lines += [f'- **Patterns:** {pat["passing"]} of {pat["patterns"]} pass (v05 {pat["baseline_passing"]}); better '
              f'{[p[1] for p in pat["better"]]}, worse {[p[1] for p in pat["worse"]]} (seeds).',
              f'- **Merging cars ({m["cars"]}):** merges finished {m["sooner_s"]} s sooner each ({m["cars_sooner"]} '
              f'sooner, {m["cars_later"]} later; {m["sooner_sum_s"]:+} s in all); {m["below_5_s"]:+} s below 5 m/s '
              f'before merging; merged under v05 only {m["merged_under_baseline_only"]}, under the new driver only '
              f'{m["merged_under_this_driver_only"]}.',
              f'- **Our cars\' last decisions:** {late["sum_s"]:+} s in all over {late["cars"]} cars; {late["later"]} '
              f'more than {T.LATE_S:.0f} s later (the worst {late["worst_s"]} s), {late["sooner"]} more than '
              f'{T.LATE_S:.0f} s sooner.']
    lines += [T._calls_line(name, added['calls'][d]) for name, d in (('v05', BASELINE), ('the new driver', DRIVER))]
    lines += ['', '## v05\'s failing rows', '',
              f'- v05 fails {f["baseline_failing"]} of the {added["rows"]} rows and passes {f["baseline_passing"]}.',
              '- By kind: ' + ('; '.join(f'{name}: {c["rows"]} rows, {c["fixed"]} fixed'
                                         for name, c in sorted(f['by_kind'].items())) or 'none') + '.',
              f'- Fixed by the new driver ({len(f["fixed"])}): '
              + (', '.join(f'row {x["row"]} ({x["was"]})' for x in f['fixed']) or 'none') + '.',
              f'- Still failing ({len(f["still"])}): '
              + (', '.join(f'row {x["row"]} ({x["was"]}; now {x["now"]})' for x in f['still']) or 'none') + '.',
              f'- Passing rows it breaks ({len(f["broken"])}): '
              + (', '.join(f'row {x["row"]} ({x["now"]})' for x in f['broken']) or 'none') + '.', '',
              '## The rows one by one', '',
              '| Row | Seed | Ours | v05 | 30 s | Timed out: v05 | 30 s | Trace as v05 | Road time vs v05 | v05 fails on | 30 s fails on |',
              '|---|---|---|---|---|---|---|---|---|---|---|']
    for r in added['table']:
        lines.append(f'| {r["row"]} | {r["seed"]} | {r["share"]} | {"pass" if r["v05"] else "fail"} | '
                     f'{"pass" if r["v05_30s"] else "fail"} | {r["v05_timed_out"]} | {r["timed_out"]} | '
                     f'{"yes" if r["as_v05"] else "no"} | {r["on_road_s"]:+} s | {r["v05_kind"] or ""} | '
                     f'{r["kind"] or ""} |')
    return '\n'.join(lines) + '\n'


def report(step, processes=None):
    """The step's comparison, written to documentation/evidence/hivemind-confirm: the rule's verdict, the code
    checks and the numbers beside it; and Phase 2's own report of the same rows."""
    rows = P2.read([step], processes)
    new = {k: r for k, r in rows.items() if k[1] == ROW_SET and k[0] in (BASELINE, DRIVER)}
    result = P2.report([step], evidence=EVIDENCE, words=WORDS, rows=new)
    found = result['drivers'][DRIVER]
    mine, base = pick(new, DRIVER), pick(new, BASELINE)
    same, files = T.unchanged(mine, base), driver_files(step)
    part = lambda f: {k: f[k] for k in ('gates', 'baseline_gates', 'events', 'baseline_events', 'on_road')}   # noqa: E731
    added = dict(schema=SCHEMA, step=step, driver=DRIVER, baseline=BASELINE, rows=len(mine), code_check=same,
                 driver_files=files, verdict=verdict(found, same, files), patterns=found['patterns'],
                 all=part(found), by_share={share: part(p) for share, p in found['by_share'].items()},
                 calls={BASELINE: T.calls(base), DRIVER: T.calls(mine)}, merges=T.merges(mine, base),
                 late=T.late(mine, base), failing=failing(mine, base), table=table(mine, base))
    (EVIDENCE / f'{step}.confirm.json').write_text(json.dumps(added, indent=1, sort_keys=True) + '\n',
                                                   encoding='utf-8', newline='\n')
    (EVIDENCE / f'{step}.confirm.md').write_text(markdown(added), encoding='utf-8', newline='\n')
    return result, added


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('blocks', 'report'))
    parser.add_argument('step', nargs='?')
    args = parser.parse_args(argv)
    if args.command == 'blocks':
        print(' '.join(f'--block {b}' for b in blocks()))
    else:
        result, added = report(args.step)
        print(markdown(added))
        print(P2._markdown(result))


if __name__ == '__main__':
    main()

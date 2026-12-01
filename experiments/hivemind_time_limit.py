"""Hive-mind plan v02, decision H-22: the time limit on an agreed call, tested by itself on development rows.

The user, December 1, 2026: "Yes, test it", in answer to "Test v05 with 30-second requests on the development rows
(about 210 s): "Yes, test it" or "Stop and write up"?" (documentation/hivemind-mappo-plan-v02.md, decision H-22).

**Why.** On Phase 3's fresh rows the v06 drivers' whole gain over driver v05 was at the I-110 lane end (v05 passed 9
of the 20 rows there, `rule:hivemind-v06-first` 15, `rule:hivemind-v06-near` 16), and no car there ran up on a
commitment, which is what plan v02 built. What does differ there is how long an agreed call may last before its
asker cancels it: 30 s for every call of a v06 driver, 15 s for v05's. Under v05, 24 of the 53 agreed calls on those
rows timed out. That split was made after the run, so it is a lead and not a result. This step tests it.

Everything below was fixed before the step was run.

**The driver.** `rule:hivemind-v05-30s`: driver v05 with an agreed call allowed 30 s (the hive setting
`call_timeout_s`) and nothing else of v06.

**The rows.** Phase 2's 120 development rows (experiments/hivemind_phase2.py: `hivemind-train`'s ten fault-free
scenarios at its first 12 seeds; 36 traffic patterns). v05's own rows there are step d2-02's, and so are
`rule:hivemind-v06`'s. One charged step on its own ledger phase, `hivemind-8` (step prefix `tl`).

**Known before the run, from the saved steps.** At the I-110 lane end v05 passes 18 of the 24 development rows, and
every v06 driver that ran all 24 passes 20 (`-first` ran 16 of them and passes 13 to v05's 13). So the room on these
rows is two rows, where on the fresh rows it was six or seven of 20. The count of rows cannot settle much by itself;
the checks and the calls below say more.

**What is read.**
1. *Two code checks.* `rule:hivemind-v05` also runs three rows of `hivemind-val` whose traces an earlier step saved
   (rows 2, 8 and 56); each must give its saved trace. And the limit is read only when a call reaches it, so on
   every development row where no call of v05's timed out the new driver must give v05's exact trace. If either
   fails, something other than the limit has changed and the comparison is void.
2. *The I-110 lane end (24 rows, 12 patterns).* The limit "accounts for" the v06 drivers' development gain there if
   the new driver passes at least as many of those rows as `rule:hivemind-v06` did; it "does not" if it passes no
   more than v05; otherwise "in part". Beside it: the agreed calls and how each ended, how much sooner each merging
   car finished its merge than under v05, and on how many rows the new driver gives v06's verdict and v06's trace.
3. *The two yield ramps (96 rows, 24 patterns).* The longer limit "costs nothing" there if, against v05, no fewer
   rows and no fewer patterns pass, there is no collision and no more emergency braking or cut-ins, and all 16
   vehicles together spend no more seconds on the road.
4. *Phase 2's five-line rule* on all 120 rows, as for every other driver (experiments/hivemind_phase2.py).

**What it cannot show.** These are development rows, and v05 already passes most of them at I-110. Whether the limit
explains the gain on the fresh rows can only be shown on fresh rows, which have one use left. Nothing here is run
under expert v12.

    python -m experiments.hivemind_time_limit blocks          # the step's blocks, for hivemind_benchmark resolve
    python -m experiments.hivemind_time_limit report tl-01
"""
from __future__ import annotations

import argparse
import json
import statistics
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import hivemind_phase2 as P2     # noqa: E402

SCHEMA = 'hivemind_time_limit_v01'
EVIDENCE = ROOT / 'documentation/evidence/hivemind-time-limit'
BASELINE, V06, DRIVER = P2.BASELINE, 'rule:hivemind-v06', 'rule:hivemind-v05-30s'
ROW_SET, SAVED = P2.TRAIN, 'd2-02'             # the step that holds v05's and v06's runs of the same 120 rows
CHECK_SET, CHECK_ROWS = P2.VAL, (2, 8, 56)     # every car ours, on each road; traces saved by step p2-06
LIMIT_S, OLD_LIMIT_S, LATE_S = 30., 15., 5.
G = P2.GRADING
PHRASE = {'accounts for it': 'accounts for', 'in part': 'accounts in part for', 'does not': 'does not account for'}
WORDS = dict(phase='decision H-22, the call\'s time limit by itself',
             rows_are='Development rows (the rows of `rule:hivemind-v05` and `rule:hivemind-v06` are step d2-02\'s)',
             rule_is='Phase 2\'s rule')


def blocks():
    """The step's blocks: the new driver on the 120 development rows, and v05 on the three rows with saved traces."""
    return [f'{DRIVER}@{ROW_SET}@{P2.development_rows()}',
            f'{BASELINE}@{CHECK_SET}@{",".join(str(r) for r in CHECK_ROWS)}']


def of(rows, driver, select=None):
    """{(row set, row): the row} of one driver on the development rows, with `select` on the row."""
    return {k[1:]: r for k, r in rows.items() if k[0] == driver and k[1] == ROW_SET and (select is None or select(r))}


def timed_out(row):
    return ((row.get('hivemind') or {}).get('tally') or {}).get('timed_out', 0)


def unchanged(mine, base):
    """The second code check: the rows where no call of the baseline's timed out, and those among them the new
    driver drove differently (there should be none)."""
    keys = sorted(set(mine) & set(base))
    quiet = [k for k in keys if not timed_out(base[k])]
    different = [list(k) for k in quiet if mine[k]['trace_sha'] != base[k]['trace_sha']]
    return dict(rows=len(keys), no_call_timed_out=len(quiet), same_trace=len(quiet) - len(different),
                different=different,
                driven_differently=sum(mine[k]['trace_sha'] != base[k]['trace_sha'] for k in keys))


def calls(rows):
    """The calls of a driver's rows: asked and how each ended (every car's own count), and how long the agreed and
    acknowledged ones lasted."""
    tally, lengths, ended = Counter(), [], Counter()
    for r in rows.values():
        hive = r.get('hivemind') or {}
        tally.update(hive.get('tally') or {})
        for call in hive.get('calls') or []:
            ended[call['outcome']] += 1
            if call.get('seconds') is not None:
                lengths.append(call['seconds'])
    return dict(tally={k: tally.get(k, 0) for k in ('calls', 'confirmed', 'done', 'declined', 'timed_out',
                                                     'cancelled', 'helper_cannot', 'silent', 'not_worth', 'open')},
                measured=sum(ended.values()), measured_by_outcome=dict(sorted(ended.items())),
                longer_than_old_limit=sum(x > OLD_LIMIT_S + .05 for x in lengths),
                longest_s=max(lengths) if lengths else None,
                mean_s=round(statistics.fmean(lengths), 2) if lengths else None)


def merges(mine, base):
    """The cars that finish a merge under both drivers, car by car: how much sooner under `mine` (positive is
    sooner), and their seconds below 5 m/s before it."""
    sooner, slow, never, only = [], 0., 0, 0
    for k in sorted(set(mine) & set(base)):
        for car, b in base[k]['movement'].items():
            a = mine[k]['movement'].get(car)
            if a is None:
                continue
            if b['merge_completed_t'] is None or a['merge_completed_t'] is None:
                never += b['merge_completed_t'] is not None and a['merge_completed_t'] is None
                only += b['merge_completed_t'] is None and a['merge_completed_t'] is not None
                continue
            sooner.append(b['merge_completed_t'] - a['merge_completed_t'])
            slow += a['below_5_s'] - b['below_5_s']
    return dict(cars=len(sooner), sooner_s=round(statistics.fmean(sooner), 2) if sooner else None,
                sooner_sum_s=round(sum(sooner), 1), below_5_s=round(slow, 1),
                cars_sooner=sum(x > .05 for x in sooner), cars_later=sum(x < -.05 for x in sooner),
                merged_under_baseline_only=never, merged_under_this_driver_only=only)


def late(mine, base):
    """Our cars that make their last decision more than `LATE_S` later than under the baseline."""
    found = [a['last_t'] - base[k]['movement'][car]['last_t'] for k in sorted(set(mine) & set(base))
             for car, a in mine[k]['movement'].items() if car in base[k]['movement']]
    return dict(cars=len(found), later=sum(x > LATE_S for x in found), sooner=sum(x < -LATE_S for x in found),
                worst_s=round(max(found), 1) if found else None, sum_s=round(sum(found), 1))


def agreement(mine, other):
    """Row by row against another driver: the same verdict, and the same trace."""
    keys = sorted(set(mine) & set(other))
    return dict(rows=len(keys), same_verdict=sum(bool(mine[k]['gates'][G]) == bool(other[k]['gates'][G]) for k in keys),
                same_trace=sum(mine[k]['trace_sha'] == other[k]['trace_sha'] for k in keys))


def part(rows, select):
    """One group of roads: the new driver and v06, each against v05 (Phase 2's comparison), with the calls."""
    chosen = {k: r for k, r in rows.items() if k[1] == ROW_SET and select(r)}
    mine, base, other = of(chosen, DRIVER), of(chosen, BASELINE), of(chosen, V06)
    found = dict(rows=len(mine), drivers={d: P2.compare(chosen, d) for d in (DRIVER, V06)},
                 calls={d: calls(of(chosen, d)) for d in (BASELINE, DRIVER, V06)},
                 merges={DRIVER: merges(mine, base), V06: merges(other, base)},
                 late={DRIVER: late(mine, base), V06: late(other, base)},
                 against_v06=agreement(mine, other))
    return found


def reading(i110, ramps, check, same):
    """What the step shows, by the lines fixed beforehand (this module's text)."""
    mine = i110['drivers'][DRIVER]['gates'][G]
    base = i110['drivers'][DRIVER]['baseline_gates'][G]
    other = i110['drivers'][V06]['gates'][G]
    lane_end = ('nothing to account for' if other <= base else 'accounts for it' if mine >= other
                else 'does not' if mine <= base else 'in part')
    r = ramps['drivers'][DRIVER]
    e, b = r['events'], r['baseline_events']
    cost = dict(no_fewer_rows_pass=r['gates'][G] >= r['baseline_gates'][G],
                no_fewer_patterns_pass=r['patterns']['passing'] >= r['patterns']['baseline_passing'],
                no_collision=e['collisions'] == 0,
                no_more_emergency_braking_or_cut_ins=(e['emergencies'] <= b['emergencies']
                                                      and e['controlled_emergencies'] <= b['controlled_emergencies']
                                                      and e['cut_ins'] <= b['cut_ins']),
                no_more_seconds_on_the_road=r['on_road']['all_s'] <= 0.)
    void = bool(check['different']) or check['compared'] != len(CHECK_ROWS) or bool(same['different'])
    return dict(void=void, i110=lane_end, i110_rows=dict(v05=base, v05_30s=mine, v06=other),
                ramps=dict(cost, costs_nothing=all(cost.values())))


def table(rows, select):
    """The chosen rows one by one: v05, the new driver and v06 side by side."""
    mine, base, other = of(rows, DRIVER, select), of(rows, BASELINE, select), of(rows, V06, select)
    out = []
    for k in sorted(set(mine) & set(base)):
        a, b, c = mine[k], base[k], other.get(k)
        out.append(dict(row=k[1], seed=a['seed'], share=a['share'], road=a['road'],
                        v05=bool(b['gates'][G]), v05_30s=bool(a['gates'][G]),
                        v06=None if c is None else bool(c['gates'][G]),
                        v05_timed_out=timed_out(b), timed_out=timed_out(a),
                        v06_timed_out=None if c is None else timed_out(c),
                        as_v05=a['trace_sha'] == b['trace_sha'],
                        as_v06=None if c is None else a['trace_sha'] == c['trace_sha'],
                        on_road_s=round(a['on_road_all_s'] - b['on_road_all_s'], 1),
                        failures=a['failures'][G], v05_failures=b['failures'][G]))
    return out


def _calls_line(name, c):
    t = c['tally']
    return (f'- Calls under {name}: {t["calls"]} asked, {t["confirmed"]} agreed, {t["done"]} done, {t["timed_out"]} '
            f'timed out, {t["cancelled"]} cancelled, {t["helper_cannot"]} ended by the helper, {t["declined"]} '
            f'declined. Of the {c["measured"]} agreed and acknowledged, {c["longer_than_old_limit"]} lasted more than '
            f'{OLD_LIMIT_S:.0f} s (the longest {c["longest_s"]} s; mean {c["mean_s"]} s).')


def _part_lines(title, p):
    lines = [f'## {title} ({p["rows"]} rows)', '']
    for d in (DRIVER, V06):
        f, m, l = p['drivers'][d], p['merges'][d], p['late'][d]
        g, b, pat, o = f['gates'], f['baseline_gates'], f['patterns'], f['on_road']
        events = ', '.join(f'{k} {v}' for k, v in f['events'].items() if v) or 'none'
        theirs = ', '.join(f'{k} {v}' for k, v in f['baseline_events'].items() if v) or 'none'
        lines += [f'**{d} against v05**', '',
                  f'- Rows passing: {g[G]} of {g["rows"]} (v05 {b[G]}); patterns {pat["passing"]} of {pat["patterns"]} '
                  f'(v05 {pat["baseline_passing"]}); better in {len(pat["better"])} patterns, worse in '
                  f'{len(pat["worse"])}, sign test p = {pat["sign_test_p"]}. Rows driven differently from v05: '
                  f'{f["different_traces"]}.',
                  f'- Safety events: {events} (v05: {theirs}).',
                  f'- Merging cars ({m["cars"]}): merges finished {m["sooner_s"]} s sooner each ({m["cars_sooner"]} '
                  f'sooner, {m["cars_later"]} later; {m["sooner_sum_s"]:+} s in all), {m["below_5_s"]:+} s below 5 m/s '
                  f'before merging; merged under v05 only {m["merged_under_baseline_only"]}, under this driver only '
                  f'{m["merged_under_this_driver_only"]}.',
                  f'- Seconds on the road, all 16 vehicles: {o["all_s"]:+} (our cars {o["ours_s"]:+}, human drivers '
                  f'{o["humans_s"]:+}; worst row {o["worst_row_s"]:+}; {o["unfinished_rows"]} rows with an unfinished '
                  f'trip left out).',
                  f'- Our cars\' last decisions: {l["sum_s"]:+} s in all over {l["cars"]} cars; {l["later"]} more than '
                  f'{LATE_S:.0f} s later (the worst {l["worst_s"]} s), {l["sooner"]} more than {LATE_S:.0f} s sooner.', '']
    lines += [_calls_line(name, p['calls'][d]) for name, d in (('v05', BASELINE), ('the new driver', DRIVER),
                                                               ('v06', V06))]
    a = p['against_v06']
    lines += [f'- Against v06 row by row: the same verdict on {a["same_verdict"]} of {a["rows"]} rows, the same trace '
              f'on {a["same_trace"]}.', '']
    return lines


def markdown(added):
    check, same, read = added['code_check'], added['unchanged'], added['reading']
    c = read['ramps']
    lines = [f'# Hive-mind plan v02, decision H-22: step {added["step"]}, the call\'s time limit by itself', '',
             f'`{DRIVER}` is driver v05 with an agreed call allowed {LIMIT_S:.0f} s in place of {OLD_LIMIT_S:.0f} s. '
             f'Development rows, SUMO only, no physics. The rows of v05 and v06 are step {SAVED}\'s (Phase 2).', '',
             '## The code checks', '',
             f'- v05 gave its saved trace on {check["same"]} of the {check["compared"]} rows of `{CHECK_SET}` it ran.',
             f'- On the {same["no_call_timed_out"]} development rows where no call of v05\'s timed out, the new driver '
             f'gave v05\'s exact trace on {same["same_trace"]}. It drove {same["driven_differently"]} of the '
             f'{same["rows"]} rows differently from v05.',
             '- **The comparison is void.**' if read['void'] else '- Both hold.', '',
             '## The reading fixed beforehand', '',
             f'- **I-110 lane end:** the limit {PHRASE[read["i110"]]} the v06 driver\'s development gain: rows '
             f'passing v05 {read["i110_rows"]["v05"]}, the new driver {read["i110_rows"]["v05_30s"]}, v06 '
             f'{read["i110_rows"]["v06"]}.'
             if read['i110'] != 'nothing to account for' else
             '- **I-110 lane end:** v06 passes no more rows than v05 here, so there is no gain to account for.',
             f'- **The two yield ramps:** the longer limit {"costs nothing" if c["costs_nothing"] else "has a cost"}. '
             + '; '.join(f'{k.replace("_", " ")}: {"yes" if v else "NO"}' for k, v in c.items() if k != 'costs_nothing')
             + '.',
             f'- **Phase 2\'s rule on all rows:** {"met" if added["rule"]["passed"] else "not met"}. '
             + '; '.join(f'{k.replace("_", " ")}: {"yes" if v else "NO"}' for k, v in added['rule'].items()
                         if k != 'passed') + '.', '']
    lines += _part_lines('The I-110 lane end', added['i110']) + _part_lines('The two yield ramps', added['ramps'])
    lines += ['## The I-110 rows one by one', '',
              '| Row | Seed | Ours | v05 | 30 s | v06 | Timed out: v05 | 30 s | v06 | Trace as v05 | as v06 | Road time vs v05 |',
              '|---|---|---|---|---|---|---|---|---|---|---|---|']

    def yes(value):
        return '–' if value is None else 'pass' if value else 'fail'
    for r in added['i110_table']:
        lines.append(f'| {r["row"]} | {r["seed"]} | {r["share"]} | {yes(r["v05"])} | {yes(r["v05_30s"])} | '
                     f'{yes(r["v06"])} | {r["v05_timed_out"]} | {r["timed_out"]} | {r["v06_timed_out"]} | '
                     f'{"yes" if r["as_v05"] else "no"} | {"yes" if r["as_v06"] else "no"} | {r["on_road_s"]:+} s |')
    changed = [r for r in added['ramp_table'] if r['v05'] != r['v05_30s']]
    lines += ['', '## The ramp rows whose verdict changed', '']
    if not changed:
        lines.append('None.')
    for r in changed:
        lines.append(f'- Row {r["row"]} ({r["road"]}, seed {r["seed"]}, {r["share"]} of 16 ours): v05 {yes(r["v05"])}, '
                     f'the new driver {yes(r["v05_30s"])}'
                     + (f' ({"; ".join(r["failures"])})' if r['failures'] else '')
                     + (f'; v05 failed on: {"; ".join(r["v05_failures"])}' if r['v05_failures'] else '')
                     + f'; v05 had {r["v05_timed_out"]} calls time out; road time {r["on_road_s"]:+} s.')
    return '\n'.join(lines) + '\n'


def report(step, processes=None):
    """The step's comparison, written to documentation/evidence/hivemind-time-limit: Phase 2's report of the new
    driver and v06 against v05 on the 120 rows, the two code checks, and the reading fixed beforehand."""
    check = P2.traces(step)
    rows = P2.read([SAVED, step], processes)
    dev = {k: r for k, r in rows.items() if k[1] == ROW_SET and k[0] in (BASELINE, DRIVER, V06)}
    result = P2.report([step], evidence=EVIDENCE, words=WORDS, rows=dev)
    i110 = part(dev, lambda r: r['road'] == 'i110')
    ramps = part(dev, lambda r: r['road'] != 'i110')
    same = unchanged(of(dev, DRIVER), of(dev, BASELINE))
    added = dict(schema=SCHEMA, step=step, saved=SAVED, driver=DRIVER, code_check=check, unchanged=same,
                 reading=reading(i110, ramps, check, same), rule=result['drivers'][DRIVER]['rule'],
                 i110=i110, ramps=ramps, i110_table=table(dev, lambda r: r['road'] == 'i110'),
                 ramp_table=table(dev, lambda r: r['road'] != 'i110'))
    (EVIDENCE / f'{step}.time-limit.json').write_text(json.dumps(added, indent=1, sort_keys=True) + '\n',
                                                      encoding='utf-8', newline='\n')
    (EVIDENCE / f'{step}.time-limit.md').write_text(markdown(added), encoding='utf-8', newline='\n')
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

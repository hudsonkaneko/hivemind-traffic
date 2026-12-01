"""Hive-mind plan v02, Phase 3: the two drivers Phase 2 left standing, against driver v05 on fresh rows.

The user, December 1, 2026: "Yes, start Phase 3", in answer to "Start Phase 3 on fresh rows (up to 600 s) with the
two best variants against v05?" (documentation/hivemind-mappo-plan-v02.md, decision H-20).

Everything below was fixed before the step was run.

**The rows.** `hivemind-val2`: the ten fault-free scenarios at seeds 7,403,001 to 7,403,010. 100 rows, 30 traffic
patterns (a road and a seed). No driver of this track has been run on them or shaped on them. They run in this
phase's steps only (step prefix `d3`, ledger phase `hivemind-7`, 600 s) and are used at most twice: the plan allows
one more use if a flaw found here is fixed.

**The drivers.** Unchanged from Phase 2, whose code they are pinned to by the step's configuration:
- `rule:hivemind-v05`, the baseline;
- `rule:hivemind-v06-first`: only the first car in a ramp line cooperates, and only while it could still cross its
  line at 11 m/s or more. It met Phase 2's rule on the 80 development rows it ran;
- `rule:hivemind-v06-near`: every ramp car gets a place and keeps within 1.5 m/s of the environment's own target
  on its approach. It passed the most development rows and did not meet the rule.

**The rule.** Phase 2's five lines (experiments/hivemind_phase2.py), each driver against v05 on all 100 rows:
1. the later ramp cars move better (their merges finish sooner on average, car by car, and they spend no more
   seconds under 2 m/s before their stop line);
2. no collision;
3. no more emergency braking and no more cut-ins;
4. no fewer patterns pass the gates (a pattern passes when all its rows pass, under the grading the fresh rows are
   reported with);
5. all 16 vehicles together spend no more seconds on the road.
A driver that meets all five on these rows is a candidate for Phase 4. One that does not is not, whatever else it
shows; the plan's one further use of these rows is for a flaw that is found and fixed, not for a second try at the
same driver.

**Also reported, and not part of the rule:** rows passing in all and by share of our cars and by road, with the
exact sign test by pattern; all ramp cars' seconds under 2 m/s and their speed at the stop line; the other cars that
finish more than 5 s later; and the two drivers set against each other.

**The code check inside the step.** `rule:hivemind-v05` also runs three rows of `hivemind-val` whose traces an
earlier step saved (rows 2, 8 and 56: every car ours, on each road). If one differs, v05 itself has changed and the
comparison is void.

    python -m experiments.hivemind_phase3 blocks          # the step's blocks, for hivemind_benchmark resolve
    python -m experiments.hivemind_phase3 report d3-01
"""
from __future__ import annotations

import argparse
import json
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import hivemind_phase2 as P2     # noqa: E402

SCHEMA = 'hivemind_phase3_v01'
EVIDENCE = ROOT / 'documentation/evidence/hivemind-phase3'
ROW_SET, CHECK_SET, CHECK_ROWS = 'hivemind-val2', 'hivemind-val', (2, 8, 56)
BASELINE = P2.BASELINE
FIRST, NEAR = 'rule:hivemind-v06-first', 'rule:hivemind-v06-near'
DRIVERS = (BASELINE, FIRST, NEAR)
LATE_S = 5.
WORDS = dict(phase='Phase 3', rows_are='Fresh validation rows (`hivemind-val2`)',
             rule_is='The rule, on fresh rows')


def blocks():
    """The step's blocks: the three drivers on every fresh row, and v05 on the three rows with saved traces."""
    found = [f'{driver}@{ROW_SET}@all' for driver in DRIVERS]
    return found + [f'{BASELINE}@{CHECK_SET}@{",".join(str(r) for r in CHECK_ROWS)}']


def fresh(rows):
    """`P2.read`'s rows on the fresh set only."""
    return {k: r for k, r in rows.items() if k[1] == ROW_SET}


def extras(step, rows, driver, baseline=BASELINE):
    """What Phase 2's report leaves out, for one driver against another on the fresh rows: all ramp cars' seconds
    under 2 m/s and their speed at the stop line, how much sooner all ramp cars finish their merges, and the other
    cars that finish more than `LATE_S` later (from the benchmark's own evidence of each car's last decision)."""
    from experiments import hivemind_benchmark as B
    from experiments import v15_runner as R
    moved = R.read_results(B.EVIDENCE / step / 'rows.summary.json')
    mine = {k[1:]: r for k, r in rows.items() if k[0] == driver and k[1] == ROW_SET}
    base = {k[1:]: r for k, r in rows.items() if k[0] == baseline and k[1] == ROW_SET}
    keys = sorted(set(mine) & set(base))
    ramps = [(k, car, c) for k in keys if mine[k]['road'] != 'i110' for car, c in sorted(mine[k]['ramp'].items())]
    theirs = [c for k in keys if base[k]['road'] != 'i110' for c in base[k]['ramp'].values()]
    sooner, late, worst = [], 0, 0.
    for k in keys:
        if mine[k]['road'] == 'i110':
            continue
        a = moved[f'{driver}|{k[0]}|{k[1]}']['movement']
        b = moved[f'{baseline}|{k[0]}|{k[1]}']['movement']
        for car in mine[k]['ramp']:
            if (a.get(car) or {}).get('merge_completed_t') is not None \
                    and (b.get(car) or {}).get('merge_completed_t') is not None:
                sooner.append(b[car]['merge_completed_t'] - a[car]['merge_completed_t'])
        others = [a[c]['last_t'] - b[c]['last_t'] for c in a if c in b and c not in mine[k]['ramp']]
        late += sum(x > LATE_S for x in others)
        worst = max([worst] + others)

    def crawl(cars):
        return round(sum(c['crawl_s'] for c in cars), 1)
    cars = [c for _, _, c in ramps]
    return dict(driver=driver, baseline=baseline, rows=len(keys), ramp_cars=len(cars),
                crawl_s=crawl(cars), baseline_crawl_s=crawl(theirs),
                entry_m_s=round(statistics.fmean(c['entry_m_s'] for c in cars), 2) if cars else None,
                baseline_entry_m_s=round(statistics.fmean(c['entry_m_s'] for c in theirs), 2) if theirs else None,
                slow_entries=sum(c['entry_m_s'] < P2.SLOW_M_S for c in cars),
                baseline_slow_entries=sum(c['entry_m_s'] < P2.SLOW_M_S for c in theirs),
                merge_sooner_s=round(statistics.fmean(sooner), 2) if sooner else None, compared=len(sooner),
                others_late=late, worst_other_s=round(worst, 1))


def head_to_head(rows, a=FIRST, b=NEAR):
    """The two v06 drivers against each other on the fresh rows: `a` with `b` as its baseline."""
    found = P2.compare(fresh(rows), a, baseline=b)
    return {k: found[k] for k in ('driver', 'baseline', 'rows', 'gates', 'baseline_gates', 'patterns', 'events',
                                  'baseline_events', 'on_road')}


def _extra_lines(e):
    return [f'- All ramp cars ({e["ramp_cars"]}): under 2 m/s for {e["crawl_s"]} s (v05 {e["baseline_crawl_s"]} s); mean '
            f'speed at the stop line {e["entry_m_s"]} m/s (v05 {e["baseline_entry_m_s"]}); under 10 m/s '
            f'{e["slow_entries"]} (v05 {e["baseline_slow_entries"]}); merges finished {e["merge_sooner_s"]} s sooner each '
            f'over {e["compared"]} cars.',
            f'- Other cars that finish more than {LATE_S:.0f} s later than under v05: {e["others_late"]} (the worst '
            f'{e["worst_other_s"]} s).']


def report(step, processes=None):
    """The step's comparison, written to documentation/evidence/hivemind-phase3: the code check, Phase 2's report
    on the fresh rows with the rule, and what this phase adds."""
    check = P2.traces(step)
    rows = P2.read([step], processes)
    result = P2.report([step], evidence=EVIDENCE, words=WORDS, rows=fresh(rows))
    added = dict(schema=SCHEMA, step=step, code_check=check,
                 void=bool(check['different']) or check['compared'] != len(CHECK_ROWS),
                 extras={d: extras(step, rows, d) for d in DRIVERS[1:]},
                 head_to_head=head_to_head(rows),
                 rule={d: result['drivers'][d]['rule'] for d in DRIVERS[1:]})
    (EVIDENCE / f'{step}.phase3.json').write_text(json.dumps(added, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                                  newline='\n')
    h = added['head_to_head']
    lines = [f'# Hive-mind plan v02, Phase 3: step {step}, what this phase adds', '',
             f'- **Code check:** v05 gave its saved trace on {check["same"]} of the {check["compared"]} rows of '
             f'`{CHECK_SET}` it ran' + ('.' if not added['void'] else ': **the comparison is void**.'), '']
    for d in DRIVERS[1:]:
        r = added['rule'][d]
        lines += [f'## {d}', '', f'- **The rule:** {"met" if r["passed"] else "not met"}. '
                  + '; '.join(f'{k.replace("_", " ")}: {"yes" if v else "NO"}' for k, v in r.items() if k != 'passed')
                  + '.'] + _extra_lines(added['extras'][d]) + ['']
    lines += [f'## {FIRST} against {NEAR}', '',
              f'- Rows passing: {h["gates"]["option_1"]} to {h["baseline_gates"]["option_1"]} of {h["rows"]}; patterns '
              f'passing {h["patterns"]["passing"]} to {h["patterns"]["baseline_passing"]} of {h["patterns"]["patterns"]} '
              f'(better in {len(h["patterns"]["better"])}, worse in {len(h["patterns"]["worse"])}, sign test p = '
              f'{h["patterns"]["sign_test_p"]}).',
              f'- Seconds on the road, all 16 vehicles: {h["on_road"]["all_s"]:+} (human drivers '
              f'{h["on_road"]["humans_s"]:+}).', '']
    (EVIDENCE / f'{step}.phase3.md').write_text('\n'.join(lines) + '\n', encoding='utf-8', newline='\n')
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
        print((EVIDENCE / f'{args.step}.phase3.md').read_text(encoding='utf-8'))
        print(P2._markdown(result))


if __name__ == '__main__':
    main()

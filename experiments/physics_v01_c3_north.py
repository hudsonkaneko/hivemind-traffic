"""Physics plan v01, after decision P-4 (C3 is the physics default): expert v12 with controller C3 in Isaac Sim PhysX
on the four northbound rows not yet driven with C3 (10, 38, 52 and 66; 52 and 66 never driven in physics), unrendered,
one drive at a time, with the per-tick log. The user's "yes, run C3 on the northbound rows" (December 2, 2026). Every
other car is SUMO; nothing here is a kinematic replay.

- **Charge:** ledger phase 'physics-3', at most CAP_S = 250 s, no raise (357.0 s of study time were left). Each drive
  is budgeted at 62.5 s, the longest C3 drive of decision P-3 (row 11, with Isaac Sim's start-up), so 4 drives fit.
- **Reading, fixed before the drives:** with C3 on all 10 physics-drivable rows (southbound 11, 25, 39, 53, 67 and
  northbound 24 from decision P-3's drives; northbound 10, 38, 52 and 66 from here), physics_v01.reading's rule: a row
  matches when its physics drive has the same verdict as its SUMO reference under each gate set (recorded and
  re-baselined) and no collision. Headline: "with C3, physics matches SUMO on k of 10 rows", southbound and northbound
  apart. Each physics-only failure gets a cause: "road" if at least half its stable-merge window flags fall in decisions
  where the road slope changes by more than 0.005, otherwise "driver or controller". C2's reading (Step 1, 8 rows) is
  given beside it. No gate, verdict or recorded result changes.

Usage: python experiments/physics_v01_c3_north.py resolve | run | report
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import physics_v01 as PV                 # noqa: E402
from experiments import physics_v01_c3 as C               # noqa: E402
from experiments import physics_v01_flags as FL           # noqa: E402

R, S5P, B, P3 = PV.R, PV.S5P, PV.B, PV.P3
SCHEMA = 'highway_physics_v01_c3_northbound'
PHASE = 'physics-3'
CONTROLLER = C.CONTROLLER
ROWS = (10, 38, 52, 66)
CAP_S = 250.
DRIVE_ESTIMATE_S = 62.5                          # the longest C3 drive of decision P-3 (row 11, with start-up)
DECISION_ALLOWANCE = C.DECISION_ALLOWANCE
OUT = PV.OUT / 'c3-northbound'
CONFIG = B.CONFIG_DIR / 'physics-v01-c3-northbound.json'
EVIDENCE = ROOT / 'documentation/evidence/physics-v01/c3-all-rows.json'
SOURCES = C.SOURCES + ('experiments/physics_v01_c3_north.py',)
AUTHORIZATION = ('Physics plan v01, after decision P-4: the user\'s "yes, run C3 on the northbound rows" (December 2, '
                 '2026). Expert v12 with controller C3 and the per-tick log in PhysX on development rows 10, 38, 52 and '
                 '66, unrendered, at most 250 s in ledger phase physics-3, no raise. Not authorized: rendering, any road '
                 'or 3D-model change, held-out rows, training, gate changes, other drivers, SUMO alongside physics, '
                 'merging to main.')
STOP_RULE = ('Before each drive: the lock is free, no SUMO run, no Isaac Sim this run did not start (stop and ask, '
             'never close it), and the larger of 62.5 s and the longest drive so far fits what is left of the 250 s cap '
             '(never trimmed). The run stops at a collision in physics, a drive that ends without a result, or a server '
             'that does not report C3 with its frozen gains. Never held-out rows.')
READING = ('With C3 on all 10 physics-drivable rows (P-3\'s six drives and these four), a row matches when its physics '
           'drive has the same verdict as its SUMO reference under each gate set (recorded and re-baselined) and no '
           'collision. Headline: "with C3, physics matches SUMO on k of 10 rows", southbound and northbound apart. Each '
           'physics-only failure gets a cause: "road" if at least half its stable-merge window flags fall in decisions '
           'where the road slope changes by more than 0.005, otherwise "driver or controller". C2\'s Step 1 reading is '
           'given beside it. No gate, verdict or recorded result changes.')


def _sources():
    from traffic import highway_flow_contract as Fc
    return {p: Fc.file_digest(ROOT / p) for p in SOURCES}


def resolve():
    if B.STUDY_RAISE_S != C.EARLIER_RAISES_S + C.RAISE_S:
        raise ValueError('The study total changed since decision P-3; this step has no raise of its own')
    money = C.budget(PHASE, CAP_S)
    rows = PV.dev_rows()
    reference = PV.sumo_reference()
    sumo = {str(r): dict(key=reference[r]['key'], decisions=reference[r]['decisions'], seed=rows[r]['seed'],
                         report_sha=reference[r]['report_sha'], trace_sha=reference[r]['trace_sha'])
            for r in ROWS}
    expected = sum(sumo[str(r)]['decisions'] for r in ROWS)
    charge = dict(money, expected_decisions=expected, projected_decisions=expected, expected_episodes=len(ROWS),
                  expected_clock_seconds=round(len(ROWS) * DRIVE_ESTIMATE_S, 1), reserve_seconds=money['seconds_left'],
                  per_drive_estimate_seconds=DRIVE_ESTIMATE_S,
                  estimate_source='the longest C3 drive of decision P-3 (62.5 s, row 11 with start-up), per drive')
    return dict(schema=SCHEMA, step='c3-northbound', phase=PHASE, driver=PV.DRIVER, rows=list(ROWS), order=list(ROWS),
                round_index=P3.ROUND_INDEX, backend=P3.BACKEND, background=P3.BACKGROUND, priority=P3.PRIORITY,
                workers=1, render_hz=0, tick_log=True, controller=CONTROLLER,
                controllers=dict(c3=C._controller(CONTROLLER)), cases=PV.CASES, sources=_sources(),
                authorization=AUTHORIZATION, stop_rule=STOP_RULE, reading=READING, motion=PV.MOTION,
                road_model='highway_usd/la_10_110/la_10_110_flat.usdc (unchanged)',
                held_out='none: development rows 10, 38, 52 and 66 only', sumo=sumo, charge=charge)


def run():
    resolved = json.loads(json.dumps(resolve()))
    sha = R.pin(CONFIG, resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    PV._committed(SOURCES)
    if (OUT / 'charge.json').exists():
        raise ValueError(f'The northbound C3 drives have already run ({OUT})')
    PV._check_no_isaac()
    S5P._set_priority()
    R.write_resolved(OUT, resolved)
    stopped = C.drive_rows(resolved, sha, OUT, phase=PHASE, estimate=DRIVE_ESTIMATE_S, allowance=DECISION_ALLOWANCE,
                           step='c3-northbound')
    return dict(stopped=stopped, charge=json.loads((OUT / 'charge.json').read_text()), report=report())


def _summaries(folder, rows):
    found = {}
    for row in rows:
        path = Path(folder) / f'row{row:02d}' / 'summary.json'
        if path.is_file():
            found[row] = json.loads(path.read_text(encoding='utf-8'))
    return found


def residual_force(folder, row):
    """After the run, offline, from the per-tick log: the force (N) acting on the car beyond what its wheel torques and
    the road grade give, (dv/dt - (drive*2/r - brake*4/r - m g grade) / (m + wheel inertia)) * (m + wheel inertia),
    as means over each second, with the mean wheel brake and drive force. Rolling resistance and air drag are in it."""
    folder = Path(folder) / f'row{row:02d}'
    report_path, tick_path = folder / 'isaac/physics-report.json', folder / 'isaac/physics-ticks.json'
    if not report_path.is_file() or not tick_path.is_file():
        return None
    spec = json.loads(report_path.read_text(encoding='utf-8'))['vehicle']['spec']['vehicle']
    m, r = float(spec['mass_kg']), float(spec['wheel_radius_m'])
    mff = m + spec['wheels'] * spec['wheel_moi_kg_m2'] / r ** 2
    ticks = json.loads(tick_path.read_text(encoding='utf-8'))['ticks']
    bins = {}
    for a, b in zip(ticks, ticks[1:]):
        if a['hold']:
            continue
        brake, drive = a['brake_nm'] * spec['braked_wheels'] / r, a['drive_nm'] * spec['driven_wheels'] / r
        extra = ((b['speed'] - a['speed']) * 120. - (drive - brake - m * C.GRAVITY * a['grade_used']) / mff) * mff
        bins.setdefault(int(a['time']), []).append((extra, brake, drive, a['speed']))
    seconds = {str(s): dict(extra_force_n=round(sum(x[0] for x in v) / len(v)), brake_force_n=round(sum(x[1] for x in v) / len(v)),
                            drive_force_n=round(sum(x[2] for x in v) / len(v)), speed_m_s=round(sum(x[3] for x in v) / len(v), 2))
               for s, v in sorted(bins.items())}
    worst = min(seconds.values(), key=lambda x: x['extra_force_n'])
    return dict(per_second=seconds, most_negative_second_n=worst['extra_force_n'],
                seconds_beyond_1000_n=[int(s) for s, x in seconds.items() if abs(x['extra_force_n']) > 1000])


def flag_times(folder, row):
    """The decisions (end time, s) whose realization was flagged, over the whole route."""
    path = Path(folder) / f'row{row:02d}'
    if not path.is_dir():
        return None
    return [x['t'] for x in FL.load(row, path.parent)['decisions'] if x['flag']]


def report():
    reference = json.loads((PV.out_dir('sumo') / 'reference.json').read_text(encoding='utf-8'))['rows']
    sumo = {int(r): dict(recorded=t['recorded']['passed'], rebaselined=t['rebaselined']['passed'])
            for r, t in reference.items()}
    c3 = {**_summaries(C.OUT, C.ROWS), **_summaries(OUT, ROWS)}          # keyed by int row
    c2 = PV.drive_results()
    reading = {k: v for k, v in PV.reading(sumo, c3).items() if k not in ('next_step',)}
    reading['headline'] = 'with C3, ' + reading['headline']
    c2_reading = {k: v for k, v in PV.reading(sumo, c2).items() if k in ('per_row', 'matches', 'headline')}
    lines = {str(r): C.drive_line(c3[r], r, C.OUT if r in C.ROWS else OUT) for r in sorted(c3)}
    charge = json.loads((OUT / 'charge.json').read_text()) if (OUT / 'charge.json').is_file() else None
    result = dict(schema=SCHEMA + '_report', motion=PV.MOTION, driver=PV.DRIVER, controller=CONTROLLER,
                  reading_rule=READING, reading=reading, c2_reading=c2_reading, drives=lines,
                  sumo={str(r): sumo[r] for r in sorted(sumo)},
                  ticks=dict(rule='as in experiments/physics_v01_c3.py report',
                             rows=dict(C.tick_check(C.OUT, C.ROWS), **C.tick_check(OUT, ROWS))),
                  diagnostics=dict(rule='after the run, offline, not part of the reading: residual_force and flag_times',
                                   rows={str(r): dict(extra_force=residual_force(OUT, r), flag_times=flag_times(OUT, r))
                                         for r in ROWS}),
                  charge=charge, phase=PHASE, cap_seconds=CAP_S, held_out='none')
    if OUT.is_dir():
        S5P._write(OUT, 'report.json', result)
    EVIDENCE.write_text(json.dumps(result, indent=1, default=str) + '\n', encoding='utf-8')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('resolve', 'run', 'report'))
    args = parser.parse_args(argv)
    if args.command == 'resolve':
        resolved = resolve()
        R.check_limits(resolved)
        form = R.write_slim(CONFIG, resolved)
        print(json.dumps(dict(config=CONFIG.relative_to(ROOT).as_posix(), resolved_sha256=form['resolved_sha256'],
                              charge=resolved['charge']), indent=1, default=str))
    elif args.command == 'run':
        print(json.dumps(run(), indent=1, default=str))
    else:
        result = report()
        print(json.dumps(dict(reading={k: result['reading'][k] for k in ('headline', 'matches', 'physics_only_rows',
                                                                          'road_rows')},
                              c2=result['c2_reading']['headline'], charge=result['charge']), indent=1, default=str))
    return 0


if __name__ == '__main__':
    sys.exit(main())

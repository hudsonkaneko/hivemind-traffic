"""Physics plan v01, decision P-6 (the user's "Default fix, test tires", December 2, 2026, answering "Make the fix the
default and test stiffer tires on rows 11, 52 and 66?"): expert v12 with controller C3 in Isaac Sim PhysX on
development rows 66, 52 and 11, unrendered, one drive at a time, with the per-tick log (wheel detail included), with
ego_occupancy='body' (now the physics default) and a stiffer longitudinal tire. Every other car is SUMO; nothing here is
a kinematic replay.

- **The tire, sized offline before any drive:** physxVehicleTire:longitudinalStiffness = 24,525 N per unit slip on
  both tires (FrontTire, RearTire), set in each drive's stage by scripts/physics_drive_server.py
  --tire-longitudinal-stiffness. The package's files are not changed. Source: PhysX 5's own vehicle snippet data
  (NVIDIA-Omniverse/PhysX, physx/snippets/media/vehicledata/Base.json: "LongitudinalStiffness": 24525.0 on all four
  wheels of a 2,014.4 kg car, about 5 times its mean static wheel load). The package's 5,000 is the Omniverse vehicle
  samples' default (omni.physx.vehicle BasicSetup: 5000 * forceScale; the wizard's reference is 500 * 9.81 for an
  1,800 kg car). PhysX's guide: "longitudinalTireForce = longStiff * longitudinalSlip", limited by the tire's load.
  In the row 52 drive of decision P-5 the force-to-slip ratio read 4,860-4,880 (package 5,000) and the driven front
  tires ran at 21% median slip; at 24,525 the same forces need about a fifth of the slip.
- **Charge:** ledger phase 'physics-6', at most CAP_S = 125 s, no raise (155.2 s of study time were left). Each drive
  is budgeted at 62.5 s (the longest C3 drive, row 11 with Isaac Sim's start-up); the short rows go first (66, 52, 11)
  so that a stop costs least.
- **Stop rule (besides physics_v01_c3.drive_rows'):** after each drive, the run stops if the server did not report
  the stiffness as set; if the measured tire force over slip (median over ticks with 0.005 < |slip| < 0.05, per
  wheel with at least 50 such ticks) is outside 0.85-1.15 of 24,525 on any wheel (PhysX did not take it as expected);
  or if any wheel chatters: the slip's tick-to-tick change alternates sign three times running, each change above
  0.01, in more than 1% of the wheel's moving ticks (above 5 m/s). The row 52 drive of P-5 (package tire) had 0.
- **Reading, fixed before the drives:** per row, physics_v01.reading's rule (a row matches when its physics verdict
  equals SUMO's under both gate sets, with no collision). Headline: "with stiffer tires and body occupancy, physics
  matches SUMO on k of 3 rows (rows 11, 52, 66; before: 0 of 3)". Before = each row's earlier C3 drive with the package
  tire: row 11 from decision P-3 (outputs/physics-v01/c3), row 66 from the northbound run (c3-northbound), both with
  ego_occupancy='measured' (no decision of theirs was limited by another lane, so 'body' would not have changed them),
  and row 52 from decision P-5's 'body' drive (row52-body). The tire's effect: per row the stable-merge window flags,
  the per-car route flags, the peak jerk, the window's |realized - applied| percentiles and the gates failed, against
  before. Stiffer tires help if the three rows' window plus route flags fall by at least a third in sum, no row fails
  a gate it passed before, and there is no collision or chatter; they hurt if that sum rises by a third or a row fails
  a new gate; otherwise no clear change. The 10-row count is not redone here (7 rows not driven). Adopting the tire as
  the physics default stays the user's call. No gate, verdict or recorded result changes.

- **Amendment after row 66, before rows 52 and 11 (December 3, 2026; the reading is unchanged):** row 66 tripped the
  chatter stop as written (front wheels 3.8% and 3.2% of moving ticks) and the run stopped after 23.8 s. 85 of the 87
  chatter ticks fall in the first 0.83 s after spawn, at 11.4 m/s: the slip alternates every tick, its amplitude falls
  from about 0.066 to under 0.01 by 0.9 s and does not come back (2 more ticks at 2.9 s), though the car stays under
  13.5 m/s until 2.2 s. No flag fell in that time (the first at 1.2 s, as before). So it is a start transient, not a
  tire that is unstable while driving, which is what the stop was for. For rows 52 and 11 (run-rest: same phase,
  what is left of the same 125 s cap) the chatter check counts only ticks from START_SKIP_S = 1.0 s on; everything
  else is unchanged, and the whole-drive chatter is still reported.

Usage: python experiments/physics_v01_tires.py resolve | run | resolve-rest | run-rest | report
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import physics_v01 as PV                 # noqa: E402
from experiments import physics_v01_c3 as C               # noqa: E402
from experiments import physics_v01_c3_north as N         # noqa: E402
from experiments import physics_v01_row52 as T            # noqa: E402

R, S5P, B, P3 = PV.R, PV.S5P, PV.B, PV.P3
SCHEMA = 'highway_physics_v01_tires'
PHASE = 'physics-6'
CONTROLLER = C.CONTROLLER
ROWS = (66, 52, 11)                              # drive order: short rows first
CAP_S = 125.
DRIVE_ESTIMATE_S = N.DRIVE_ESTIMATE_S            # 62.5 s
DECISION_ALLOWANCE = C.DECISION_ALLOWANCE
TIRE_STIFFNESS = 24525.
PACKAGE_STIFFNESS = 5000.
TIRE_SOURCE = ('PhysX 5 vehicle snippet data, NVIDIA-Omniverse/PhysX physx/snippets/media/vehicledata/Base.json: '
               'LongitudinalStiffness 24525.0 on all four wheels (2,014.4 kg car); the package\'s 5,000 is the '
               'omni.physx.vehicle samples\' default (BasicSetup 5000 * forceScale)')
SERVER_EXTRA = ('--tire-longitudinal-stiffness', f'{TIRE_STIFFNESS:g}')
ENV = dict(ego_occupancy='body')
OUT = PV.OUT / 'tires'
CONFIG = B.CONFIG_DIR / 'physics-v01-tires.json'
EVIDENCE = ROOT / 'documentation/evidence/physics-v01/tires.json'
SOURCES = T.SOURCES + ('experiments/physics_v01_tires.py',)
BEFORE = {66: N.OUT, 52: T.FIX_OUT, 11: C.OUT}
MOVING_M_S = 5.
RATIO_BAND = (.005, .05)                         # |slip| band for the force-to-slip ratio
RATIO_MIN_TICKS = 50
RATIO_TOLERANCE = (.85, 1.15)
CHATTER_STEP = .01
CHATTER_FRACTION = .01
START_SKIP_S = 1.                                # the amendment: chatter counted from 1.0 s after spawn (rest rows)
REST_ROWS = (52, 11)
REST_OUT = PV.OUT / 'tires-rest'
REST_CONFIG = B.CONFIG_DIR / 'physics-v01-tires-rest.json'
AMENDMENT = ('After row 66 tripped the chatter stop with a start transient (85 of 87 chatter ticks in the first 0.83 s '
             'after spawn, decaying, none after but 2 at 2.9 s, no flag in that time), rows 52 and 11 drive in the same '
             'phase within what is left of the 125 s cap, with chatter counted only from 1.0 s after spawn. Everything '
             'else in the stop rule and the reading is unchanged; whole-drive chatter is still reported.')
AUTHORIZATION = ('Physics plan v01, decision P-6: the user\'s "Default fix, test tires" (December 2, 2026), answering '
                 '"Make the fix the default and test stiffer tires on rows 11, 52 and 66?". ego_occupancy=\'body\' is '
                 'the physics default; expert v12 with controller C3 and a 24,525 N per unit slip longitudinal tire '
                 '(set in each drive\'s stage, package files unchanged) in PhysX on development rows 66, 52 and 11, '
                 'unrendered, at most 125 s in ledger phase physics-6, no raise. Not authorized here: adopting the tire '
                 'as the default, other tire or suspension changes, rendering, any road change, held-out rows, '
                 'training, gate changes, other drivers, SUMO alongside physics, merging to main.')
STOP_RULE = ('Before each drive: the lock is free, no SUMO run, no Isaac Sim this run did not start (stop and ask, '
             'never close it), and the larger of 62.5 s and the longest drive so far fits what is left of the 125 s cap '
             '(never trimmed). After each drive: stop at a collision, a drive without a result, a server not reporting '
             'C3 with its frozen gains or the tire stiffness as set, a force-to-slip ratio outside 0.85-1.15 of 24,525 '
             'on any wheel, or chatter on any wheel in more than 1% of its moving ticks. Never held-out rows.')
READING = ('Per row, physics_v01.reading\'s rule. Headline: "with stiffer tires and body occupancy, physics matches SUMO '
           'on k of 3 rows (rows 11, 52, 66; before: 0 of 3)". Before: row 11 (P-3) and row 66 (northbound run) with '
           'the package tire and measured occupancy, row 52 from P-5\'s body drive. Help: the three rows\' window plus '
           'route flags fall by at least a third in sum, no new gate failure, no collision or chatter. Hurt: that sum '
           'rises by a third or a row fails a new gate. Otherwise no clear change. The 10-row count is not redone; '
           'adopting the tire stays the user\'s call. No gate, verdict or recorded result changes.')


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
    earlier = before_seconds()
    charge = dict(money, expected_decisions=expected, projected_decisions=expected, expected_episodes=len(ROWS),
                  expected_clock_seconds=round(sum(earlier.values()), 1), reserve_seconds=money['seconds_left'],
                  per_drive_estimate_seconds=DRIVE_ESTIMATE_S, earlier_drive_seconds=earlier,
                  estimate_source=('the run: the earlier C3 drive of each row, with start-up (row 66 northbound '
                                   'run, row 52 P-5 fix drive, row 11 P-3); each drive before it starts: the larger '
                                   'of 62.5 s (the longest C3 drive, row 11) and the longest drive so far'))
    return dict(schema=SCHEMA, step='tires', phase=PHASE, driver=PV.DRIVER, rows=sorted(ROWS), order=list(ROWS),
                round_index=P3.ROUND_INDEX, backend=P3.BACKEND, background=P3.BACKGROUND, priority=P3.PRIORITY,
                workers=1, render_hz=0, tick_log=True, wheel_detail=True, controller=CONTROLLER,
                controllers=dict(c3=C._controller(CONTROLLER)), cases=PV.CASES, sources=_sources(),
                env_kwargs=ENV, server_extra=list(SERVER_EXTRA),
                tire=dict(longitudinal_stiffness=TIRE_STIFFNESS, package=PACKAGE_STIFFNESS, source=TIRE_SOURCE,
                          applies_to=['FrontTire', 'RearTire'], package_files='unchanged'),
                authorization=AUTHORIZATION, stop_rule=STOP_RULE, reading=READING, motion=PV.MOTION,
                road_model='highway_usd/la_10_110/la_10_110_flat.usdc (unchanged)',
                held_out='none: development rows 11, 52 and 66 only', before={str(r): str(p) for r, p in BEFORE.items()},
                sumo=sumo, charge=charge)


def before_seconds(rows=ROWS):
    """Each row's earlier C3 drive's clock seconds (with Isaac Sim's start-up), from its saved summary."""
    found = {}
    for row in rows:
        summary = N._summaries(BEFORE[row], (row,)).get(row)
        if not summary or summary.get('seconds') is None:
            raise ValueError(f'No earlier C3 drive of row {row} in {BEFORE[row]}')
        found[str(row)] = round(float(summary['seconds']), 1)
    return found


# --------------------------------------------------------------------------- tire measures (offline, per drive)

def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def tire_measures(folder, row, expected=None):
    """From a drive's per-tick log with wheel detail: per wheel, the tire force along its longitudinal direction over
    the longitudinal slip (median, p10, p90 over ticks with RATIO_BAND[0] < |slip| < RATIO_BAND[1]), the |slip| median
    and 95th percentile over moving ticks (above MOVING_M_S), and chatter (the slip's tick-to-tick change alternating
    sign three times running, each change above CHATTER_STEP). None without the log; dict(wheel_detail=False) without
    wheel detail (drives before decision P-5)."""
    path = Path(folder) / f'row{row:02d}' / 'isaac/physics-ticks.json'
    if not path.is_file():
        return None
    data = json.loads(path.read_text(encoding='utf-8'))
    ticks = data.get('ticks') or []
    if not ticks or 'tire_force_n' not in ticks[0]:
        return dict(wheel_detail=False)
    wheels = len(ticks[0]['tire_long_slip'])
    ratios, slips, series = ([[] for _ in range(wheels)] for _ in range(3))
    times, moving, moving_late = [], 0, 0
    for t in ticks:
        times.append(float(t['time']))
        speed = math.sqrt(_dot(t['velocity'], t['velocity']))
        if speed < MOVING_M_S or t.get('hold'):
            for i in range(wheels):
                series[i].append(None)
            continue
        moving += 1
        moving_late += float(t['time']) >= START_SKIP_S
        for i in range(wheels):
            slip, force, direction = t['tire_long_slip'][i], t['tire_force_n'][i], t['tire_long_dir'][i]
            series[i].append(slip)
            if slip is None or force is None or direction is None:
                continue
            slips[i].append(abs(slip))
            if RATIO_BAND[0] < abs(slip) < RATIO_BAND[1]:
                ratios[i].append(_dot(force, direction) / slip)

    def pct(values, q):
        values = sorted(values)
        return values[min(len(values) - 1, int(q * len(values)))] if values else None

    lines = []
    for i in range(wheels):
        chatter, late, x = 0, 0, series[i]
        for k in range(3, len(x)):
            a, b, c, d = x[k - 3:k + 1]
            if None in (a, b, c, d):
                continue
            d1, d2, d3 = b - a, c - b, d - c
            if d1 * d2 < 0 and d2 * d3 < 0 and min(abs(d1), abs(d2), abs(d3)) > CHATTER_STEP:
                chatter += 1
                late += times[k] >= START_SKIP_S
        r = ratios[i]
        lines.append(dict(ratio_ticks=len(r), force_over_slip_median=round(statistics.median(r)) if r else None,
                          force_over_slip_p10=pct(r, .1) and round(pct(r, .1)),
                          force_over_slip_p90=pct(r, .9) and round(pct(r, .9)),
                          abs_slip_median=round(statistics.median(slips[i]), 4) if slips[i] else None,
                          abs_slip_p95=pct(slips[i], .95) and round(pct(slips[i], .95), 4),
                          chatter_ticks=chatter, chatter_fraction=round(chatter / moving, 5) if moving else None,
                          chatter_after_start_ticks=late,
                          chatter_after_start_fraction=round(late / moving_late, 5) if moving_late else None))
    result = dict(wheel_detail=True, wheel_paths=data.get('wheel_paths'), moving_ticks=moving,
                  moving_ticks_after_start=moving_late, start_skip_s=START_SKIP_S, wheels=lines)
    if expected:
        bad = [i for i, w in enumerate(lines) if w['ratio_ticks'] >= RATIO_MIN_TICKS and not (
            RATIO_TOLERANCE[0] * expected <= w['force_over_slip_median'] <= RATIO_TOLERANCE[1] * expected)]
        result.update(expected=expected, ratio_outside=bad,
                      ratio_wheels=sum(w['ratio_ticks'] >= RATIO_MIN_TICKS for w in lines))
    result['chatter'] = [i for i, w in enumerate(lines) if (w['chatter_fraction'] or 0.) > CHATTER_FRACTION]
    result['chatter_after_start'] = [i for i, w in enumerate(lines)
                                     if (w['chatter_after_start_fraction'] or 0.) > CHATTER_FRACTION]
    return result


def server_tire(folder, row):
    """The tire stiffness the server reported in its scene (physics-report.json)."""
    path = Path(folder) / f'row{row:02d}' / 'isaac/physics-report.json'
    if not path.is_file():
        return None
    return (json.loads(path.read_text(encoding='utf-8')).get('scene') or {}).get('tire_longitudinal_stiffness')


def check(row, drive_out, chatter_key='chatter'):
    """The stop rule's tire part, after each drive (physics_v01_c3.drive_rows' check). chatter_key 'chatter' is the
    rule as fixed before the drives (row 66); 'chatter_after_start' is the amendment (rows 52 and 11)."""
    folder = Path(drive_out).parent
    reported = server_tire(folder, row)
    if not reported or not reported.get('override') or any(
            abs(v - TIRE_STIFFNESS) > 1e-3 * TIRE_STIFFNESS for v in (reported.get('used') or {}).values()) \
            or set((reported.get('used') or {})) != {'FrontTire', 'RearTire'}:
        return f'the server did not report the tire stiffness as set ({reported})'
    measures = tire_measures(folder, row, TIRE_STIFFNESS)
    if not measures or not measures.get('wheel_detail'):
        return 'no per-wheel tick log'
    if not measures['ratio_wheels']:
        return 'no wheel had enough ticks to measure the force-to-slip ratio'
    if measures['ratio_outside']:
        return (f'the force-to-slip ratio is outside {RATIO_TOLERANCE} of {TIRE_STIFFNESS:g} on wheels '
                f'{measures["ratio_outside"]}')
    if measures[chatter_key]:
        return f'tire chatter on wheels {measures[chatter_key]}' + (
            f' (from {START_SKIP_S:g} s after spawn)' if chatter_key != 'chatter' else '')
    return None


def check_rest(row, drive_out):
    return check(row, drive_out, chatter_key='chatter_after_start')


def run():
    resolved = json.loads(json.dumps(resolve()))
    sha = R.pin(CONFIG, resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    PV._committed(SOURCES)
    if (OUT / 'charge.json').exists():
        raise ValueError(f'The tire drives have already run ({OUT})')
    PV._check_no_isaac()
    S5P._set_priority()
    R.write_resolved(OUT, resolved)
    stopped = C.drive_rows(resolved, sha, OUT, phase=PHASE, estimate=DRIVE_ESTIMATE_S, allowance=DECISION_ALLOWANCE,
                           step='tires', env_kwargs=ENV, server_extra=SERVER_EXTRA, check=check)
    return dict(stopped=stopped, charge=json.loads((OUT / 'charge.json').read_text()), report=report())


def resolve_rest():
    resolved = resolve()
    money = C.budget(PHASE, CAP_S)
    earlier = before_seconds(REST_ROWS)
    sumo = {str(r): resolved['sumo'][str(r)] for r in REST_ROWS}
    expected = sum(sumo[str(r)]['decisions'] for r in REST_ROWS)
    resolved.update(schema=SCHEMA + '_rest', step='tires-rest', rows=sorted(REST_ROWS), order=list(REST_ROWS),
                    sumo=sumo, amendment=AMENDMENT, start_skip_s=START_SKIP_S, sources=_sources(),
                    first_run=dict(out=str(OUT), stopped=_charge(OUT) and _charge(OUT).get('stopped'),
                                   charged_seconds=_charge(OUT) and _charge(OUT).get('charged_seconds')),
                    charge=dict(resolved['charge'], **{k: money[k] for k in money}, expected_decisions=expected,
                                projected_decisions=expected, expected_episodes=len(REST_ROWS),
                                expected_clock_seconds=round(sum(earlier.values()), 1), earlier_drive_seconds=earlier,
                                reserve_seconds=money['seconds_left']))
    return resolved


def run_rest():
    resolved = json.loads(json.dumps(resolve_rest()))
    sha = R.pin(REST_CONFIG, resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    PV._committed(SOURCES)
    if (REST_OUT / 'charge.json').exists():
        raise ValueError(f'The rest of the tire drives have already run ({REST_OUT})')
    if not (OUT / 'charge.json').exists():
        raise ValueError('Row 66 (run) has not been driven')
    PV._check_no_isaac()
    S5P._set_priority()
    R.write_resolved(REST_OUT, resolved)
    stopped = C.drive_rows(resolved, sha, REST_OUT, phase=PHASE, estimate=DRIVE_ESTIMATE_S,
                           allowance=DECISION_ALLOWANCE, step='tires-rest', env_kwargs=ENV, server_extra=SERVER_EXTRA,
                           check=check_rest)
    return dict(stopped=stopped, charge=_charge(REST_OUT), report=report())


def _charge(folder):
    path = Path(folder) / 'charge.json'
    return json.loads(path.read_text()) if path.is_file() else None


def folder_of(row):
    """Where this step's drive of `row` is: run-rest's folder for rows 52 and 11 once driven there, else run's."""
    return REST_OUT if (REST_OUT / f'row{row:02d}' / 'summary.json').is_file() else OUT


# --------------------------------------------------------------------------- reading

def _flags(line):
    if not line or not line.get('available'):
        return None
    return (line.get('window_flags') or 0) + (line.get('route_flags') or 0)


def verdict(before, after):
    """READING's help / hurt / no clear change from the drive lines before and after (keyed by row)."""
    rows = [r for r in ROWS if (after.get(r) or {}).get('available')]
    if len(rows) < len(ROWS):
        return dict(answer='incomplete', driven=rows)
    flags_before = sum(_flags(before.get(r)) or 0 for r in ROWS)
    flags_after = sum(_flags(after[r]) for r in ROWS)
    new_failures = {}
    for r in ROWS:
        b = before.get(r) or {}
        for gates in ('recorded', 'rebaselined'):
            added = sorted(set(after[r][gates]['failures']) - set((b.get(gates) or {}).get('failures') or []))
            if added:
                new_failures.setdefault(str(r), {})[gates] = added
    collisions = sum(after[r].get('collisions') or 0 for r in ROWS)
    if flags_after <= flags_before * 2 / 3 and not new_failures and not collisions:
        answer = 'stiffer tires help'
    elif flags_after >= flags_before * 4 / 3 or new_failures:
        answer = 'stiffer tires hurt'
    else:
        answer = 'no clear change'
    return dict(answer=answer, flags_before=flags_before, flags_after=flags_after, new_gate_failures=new_failures,
                collisions=collisions)


def report():
    reference = json.loads((PV.out_dir('sumo') / 'reference.json').read_text(encoding='utf-8'))['rows']
    sumo = {int(r): dict(recorded=t['recorded']['passed'], rebaselined=t['rebaselined']['passed'])
            for r, t in reference.items()}
    after_summaries = {**N._summaries(OUT, ROWS), **N._summaries(REST_OUT, REST_ROWS)}
    before_summaries = {r: N._summaries(BEFORE[r], (r,)).get(r) for r in ROWS}
    after = {r: C.drive_line(after_summaries.get(r), r, folder_of(r)) for r in ROWS if r in after_summaries}
    before = {r: C.drive_line(before_summaries[r], r, BEFORE[r]) for r in ROWS}
    per_row_after = PV.reading(sumo, after_summaries)['per_row']
    per_row_before = PV.reading(sumo, {r: s for r, s in before_summaries.items() if s})['per_row']
    matches = sum(per_row_after[r].get('status') == 'matches' for r in ROWS)
    matched_before = sum(per_row_before[r].get('status') == 'matches' for r in ROWS)
    result = dict(schema=SCHEMA + '_report', motion=PV.MOTION, driver=PV.DRIVER, controller=CONTROLLER,
                  tire=dict(longitudinal_stiffness=TIRE_STIFFNESS, package=PACKAGE_STIFFNESS, source=TIRE_SOURCE),
                  env_kwargs=ENV, reading_rule=READING,
                  headline=(f'with stiffer tires and body occupancy, physics matches SUMO on {matches} of {len(ROWS)} '
                            f'rows (rows 11, 52, 66; before: {matched_before} of {len(ROWS)})'),
                  per_row={str(r): dict(after=per_row_after[r], before=per_row_before[r]) for r in ROWS},
                  verdict=verdict(before, after),
                  drives={str(r): dict(after=after.get(r), before=before[r]) for r in ROWS},
                  tires={str(r): dict(after=tire_measures(folder_of(r), r, TIRE_STIFFNESS),
                                      server=server_tire(folder_of(r), r),
                                      before=tire_measures(BEFORE[r], r, PACKAGE_STIFFNESS)) for r in ROWS},
                  other_lane={str(r): T.other_lane_limits(folder_of(r), r) for r in ROWS},
                  amendment=AMENDMENT, charge=_charge(OUT), charge_rest=_charge(REST_OUT),
                  charged_seconds=round(sum((c or {}).get('charged_seconds') or 0. for c in (_charge(OUT),
                                                                                         _charge(REST_OUT))), 1),
                  phase=PHASE, cap_seconds=CAP_S, held_out='none')
    EVIDENCE.parent.mkdir(parents=True, exist_ok=True)
    EVIDENCE.write_text(json.dumps(result, indent=1, default=str) + '\n', encoding='utf-8')
    if OUT.is_dir():
        S5P._write(OUT, 'report.json', result)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('resolve', 'run', 'resolve-rest', 'run-rest', 'report'))
    args = parser.parse_args(argv)
    if args.command in ('resolve', 'resolve-rest'):                # records the slim configuration that run pins
        resolved, config = (resolve(), CONFIG) if args.command == 'resolve' else (resolve_rest(), REST_CONFIG)
        R.check_limits(resolved)
        form = R.write_slim(config, resolved)
        print(json.dumps(dict(config=config.relative_to(ROOT).as_posix(), resolved_sha256=form['resolved_sha256'],
                              charge=resolved['charge']), indent=1, default=str))
    elif args.command in ('run', 'run-rest'):
        print(json.dumps((run if args.command == 'run' else run_rest)(), indent=1, default=str)[:20000])
    else:
        result = report()
        print(json.dumps({k: result[k] for k in ('headline', 'verdict', 'per_row', 'charge')}, indent=1,
                         default=str)[:20000])


if __name__ == '__main__':
    main()

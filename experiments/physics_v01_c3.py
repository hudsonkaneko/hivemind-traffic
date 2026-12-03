"""Physics plan v01, decision P-3 (the user's "Yes, test C3", December 2, 2026): expert v12 with controller C3 (C2
with speed gain 20) in Isaac Sim PhysX on the 5 southbound rows and northbound row 24, unrendered, one drive at a time,
with the server's per-tick log. Every other car is SUMO; nothing here is a kinematic replay.

- **Charge:** ledger phase 'physics-2', at most CAP_S = 600 s: a 571.7 s raise of the study total (28.3 s were left).
  Each drive is budgeted at the longest C2 drive of Step 1 (99.6 s), so 6 drives fit 600 s.
- **Reading, fixed before any drive** (documentation/physics-controller-findings-v01.md, decision P-3): C3 helps if at
  least 3 of the 5 southbound stable-merge windows pass (0 pass with C2), with no new jerk-gate failure (a peak above
  5 m/s^3 where C2's drive of the row stayed under it), no collision, and row 24's window still passing. Per row it
  reports the window's flags against C2's and the window's |realized - applied| percentiles. Making C3 the physics
  default stays the user's call.

Usage: python experiments/physics_v01_c3.py resolve | run | report
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import physics_v01 as PV                 # noqa: E402
from experiments import physics_v01_flags as FL           # noqa: E402

R, S5P, B, P3 = PV.R, PV.S5P, PV.B, PV.P3
SCHEMA = 'highway_physics_v01_c3'
PHASE = 'physics-2'
CONTROLLER, BASELINE = 'c3', 'c2'
SOUTHBOUND = PV.SOUTHBOUND
ROWS = SOUTHBOUND + (24,)
RAISE_S = 571.7                                  # decision P-3: the 600 s cap less the 28.3 s left
EARLIER_RAISES_S = 800. + 300. + 50. + 571. + 5.5 + 15.
CAP_S = 600.
DRIVE_ESTIMATE_S = 99.6                          # the longest C2 drive of Step 1 (row 11, the first drive)
DECISION_ALLOWANCE = 5_000                       # the 6 rows ran 289-461 decisions each under C2
MIN_SOUTHBOUND_PASSES = 3
JERK_LIMIT = PV.JERK_LIMIT
OUT = PV.OUT / 'c3'
BASELINE_DRIVES = PV.OUT / 'drives'
CONFIG = B.CONFIG_DIR / 'physics-v01-c3.json'
EVIDENCE = ROOT / 'documentation/evidence/physics-v01/c3.json'   # PV.EVIDENCE ends as drives.json
SOURCES = PV.SOURCES + ('experiments/physics_v01_c3.py', 'experiments/physics_v01_flags.py')
AUTHORIZATION = ('Physics plan v01, decision P-3: the user\'s "Yes, test C3" (December 2, 2026). A 571.7 s raise of '
                 'the study total; expert v12 with controller C3 (C2 with speed gain 20) and the per-tick log in PhysX '
                 'on development rows 11, 25, 39, 53, 67 and 24, unrendered, at most 600 s in ledger phase physics-2. '
                 'Not authorized: making C3 the default, any road or 3D-model change, held-out rows, training, gate '
                 'changes, other drivers, SUMO alongside physics, merging to main.')
STOP_RULE = ('Before each drive: the lock is free, no SUMO run, no Isaac Sim this run did not start (stop and ask, '
             'never close it), and the larger of 99.6 s and the longest drive so far fits what is left of the 600 s '
             'cap (never trimmed). The run stops at a collision in physics, a drive that ends without a result, or a '
             'server that does not report C3 with its frozen gains. Never held-out rows.')
READING = ('C3 helps if at least 3 of the 5 southbound stable-merge windows pass (0 pass with C2), with no new '
           'jerk-gate failure (a peak above 5 m/s^3 on a row whose C2 drive stayed under it), no collision, and row '
           '24\'s window still passing. Per row: the window\'s flags against C2\'s and its |realized - applied| '
           'percentiles. Making C3 the physics default stays the user\'s call.')


class StopAndAsk(PV.StopAndAsk):
    """A stop rule was met: the run stops and the user is told."""


def budget(phase=None, cap=None):
    """The study's and the phase's time left, with decision P-3's raise in experiments/v16_benchmark.STUDY_RAISE_S."""
    phase, cap = phase or PHASE, cap or CAP_S
    from traffic import highway_flow_rl_v14_contract as contract
    from experiments import v15_ledger as L
    if B.STUDY_RAISE_S < EARLIER_RAISES_S + RAISE_S - 1e-9:
        raise ValueError('Decision P-3\'s raise is not in experiments/v16_benchmark.STUDY_RAISE_S')
    cfg = contract.build_config(P3.ROUND_INDEX)
    ledger = json.loads((L.study_directory() / 'cost-ledger.json').read_text())
    totals = L.totals(ledger)
    hivemind = sum(v['seconds'] for k, v in totals['v15'].items() if str(k).startswith('hivemind-'))
    total_wall = cfg['budget']['total_wall_seconds'] + B.STUDY_RAISE_S + hivemind
    used = totals['v15'].get(phase, dict(segments=0, decisions=0, seconds=0.))
    study_left = total_wall - totals['total']
    return dict(total_wall_seconds=total_wall, study_seconds_left=round(study_left, 3),
                phase_used=dict(segments=used['segments'], decisions=used['decisions'], seconds=round(used['seconds'], 3)),
                seconds_left=round(min(study_left, cap - used['seconds']), 3),
                decisions_left=DECISION_ALLOWANCE - used['decisions'], cap_seconds=cap, phase_cap_seconds=cap)


def _controller(name):
    from dataclasses import asdict
    from traffic.physical_controller import CONTROLLERS
    from experiments.v15_phase1 import _json_sha
    return dict(gains=asdict(CONTROLLERS[name]), sha256=_json_sha(asdict(CONTROLLERS[name])))


def _sources():
    from traffic import highway_flow_contract as Fc
    return {p: Fc.file_digest(ROOT / p) for p in SOURCES}


def window_errors(row, drives):
    """|realized - applied| over the row's stable-merge window (m/s^2), as percentiles."""
    w = [abs(x['e']) for x in FL.load(row, drives)['decisions'] if x['window']]
    if not w:
        return None
    return {str(q): round(float(v), 4) for q, v in zip((50, 90, 95, 99, 100), np.percentile(w, [50, 90, 95, 99, 100]))}


def drive_line(summary, row, drives):
    """One drive's numbers for the reading (a C2 drive of Step 1 or a C3 drive here)."""
    if not summary or summary.get('failure') or 'sides' not in summary:
        return dict(row=row, available=False, failure=(summary or {}).get('failure'))
    physics = summary['sides']['physics']
    window = (summary['metrics'].get('stable_merge_window') or {}).get('agent_0') or {}
    return dict(row=row, available=True, window_passes=bool(window.get('succeeded')),
                window_flags=window.get('flags'), window_decisions=window.get('decisions'),
                route_flags=summary['metrics'].get('flags'), peak_abs_jerk=physics.get('peak_abs_jerk'),
                collisions=physics.get('collisions') or 0,
                recorded=dict(passed=physics['recorded']['passed'], failures=physics['recorded']['failures']),
                rebaselined=dict(passed=physics['rebaselined']['passed'], failures=physics['rebaselined']['failures']),
                window_abs_error=window_errors(row, drives), seconds=summary.get('seconds'))


def baseline():
    out = {}
    for row in ROWS:
        path = BASELINE_DRIVES / f'row{row:02d}' / 'summary.json'
        summary = json.loads(path.read_text(encoding='utf-8')) if path.is_file() else None
        if not summary or summary.get('controller') != BASELINE:
            raise ValueError(f'Step 1 has no C2 drive of row {row}')
        out[str(row)] = drive_line(summary, row, BASELINE_DRIVES)
    return out


def verdict(c3, c2):
    """The fixed reading over per-row drive lines (str(row) -> drive_line); pure, for the tests."""
    missing = [r for r in ROWS if not (c3.get(str(r)) or {}).get('available')]
    south = sum(1 for r in SOUTHBOUND if (c3.get(str(r)) or {}).get('window_passes'))
    new_jerk = [r for r in ROWS if (c3.get(str(r)) or {}).get('available')
                and (c3[str(r)]['peak_abs_jerk'] or 0.) > JERK_LIMIT and (c2[str(r)]['peak_abs_jerk'] or 0.) <= JERK_LIMIT]
    collisions = [r for r in ROWS if (c3.get(str(r)) or {}).get('collisions')]
    row24 = bool((c3.get('24') or {}).get('window_passes'))
    new_gates = {str(r): sorted(set(c3[str(r)][g]['failures']) - set(c2[str(r)][g]['failures']))
                 for r in ROWS if (c3.get(str(r)) or {}).get('available') for g in ('recorded',)
                 if set(c3[str(r)][g]['failures']) - set(c2[str(r)][g]['failures'])}
    helps = south >= MIN_SOUTHBOUND_PASSES and not new_jerk and not collisions and row24
    if missing and not helps:
        answer = 'incomplete'                 # a drive is missing and the drives run don't already meet the reading
    else:
        answer = 'C3 helps' if helps else 'C3 does not help enough'
    return dict(answer=answer, southbound_windows_passing=south, of=len(SOUTHBOUND),
                c2_southbound_windows_passing=sum(1 for r in SOUTHBOUND if c2[str(r)]['window_passes']),
                new_jerk_failures=new_jerk, collisions=collisions, row24_window_passes=row24,
                new_recorded_gate_failures=new_gates, missing_rows=missing,
                window_flags={str(r): dict(c3=(c3.get(str(r)) or {}).get('window_flags'), c2=c2[str(r)]['window_flags'])
                              for r in ROWS})


def resolve():
    money = budget()
    rows = PV.dev_rows()
    reference = PV.sumo_reference()
    sumo = {str(r): dict(key=reference[r]['key'], decisions=reference[r]['decisions'], seed=rows[r]['seed'],
                         report_sha=reference[r]['report_sha'], trace_sha=reference[r]['trace_sha'])
            for r in ROWS}
    expected = sum(sumo[str(r)]['decisions'] for r in ROWS)
    charge = dict(money, expected_decisions=expected, projected_decisions=expected, expected_episodes=len(ROWS),
                  expected_clock_seconds=round(len(ROWS) * DRIVE_ESTIMATE_S, 1), reserve_seconds=money['seconds_left'],
                  per_drive_estimate_seconds=DRIVE_ESTIMATE_S,
                  estimate_source='the longest C2 drive of physics plan v01 Step 1 (99.6 s), per drive')
    return dict(schema=SCHEMA, step='drives', phase=PHASE, driver=PV.DRIVER, rows=list(ROWS), order=list(ROWS),
                round_index=P3.ROUND_INDEX, backend=P3.BACKEND, background=P3.BACKGROUND, priority=P3.PRIORITY,
                workers=1, render_hz=0, tick_log=True, controller=CONTROLLER, baseline_controller=BASELINE,
                controllers=dict(c3=_controller(CONTROLLER), c2=_controller(BASELINE)), cases=PV.CASES,
                sources=_sources(), authorization=AUTHORIZATION, stop_rule=STOP_RULE, reading=READING,
                motion=PV.MOTION, road_model='highway_usd/la_10_110/la_10_110_flat.usdc (unchanged)',
                held_out='none: development rows 11, 25, 39, 53, 67 and 24 only', sumo=sumo, baseline=baseline(),
                charge=charge)


def _remote(row, out, server_extra=()):
    from traffic.physics_link import RemoteDriver, server_command
    network = ROOT / PV.dev_rows()[row]['case']['network']
    manifest = network.parent / 'corridor-manifest.json'
    command = server_command(Path(out) / 'isaac', network=network, manifest=manifest, render_hz=0,
                             extra=('--controller', CONTROLLER, '--tick-log', *server_extra))
    return RemoteDriver(command, log_path=Path(out) / 'isaac-server.log', cwd=ROOT)


def _check_server(server):
    from dataclasses import asdict
    from traffic.physical_controller import CONTROLLERS
    report = (server or {}).get('report') or {}
    gains = (((report.get('vehicle') or {}).get('spec') or {}).get('gains'))
    if report.get('controller') != CONTROLLER or gains != asdict(CONTROLLERS[CONTROLLER]):
        raise StopAndAsk(f'The physics server did not report controller {CONTROLLER!r} with its frozen gains')
    return dict(controller=CONTROLLER, bias_paused_decisions=report.get('bias_paused_decisions'))


def drive_rows(resolved, sha, out, *, phase, estimate, allowance, step, env_kwargs=None, server_extra=(), check=None):
    """One unrendered C3 drive per row of resolved['order'] under one ledger segment, by the stop rule; writes each
    drive's summary.json and the step's charge.json in `out`. Returns the stop reason (None: all rows driven).
    env_kwargs go to the physical environment (decision P-5; since P-6 its default is ego_occupancy='body').
    server_extra are more physics-server options (decision P-6: the tire stiffness); none keeps every earlier drive's.
    check(row, drive_out), when given, runs after each drive with a result and returns a stop reason or None."""
    out = Path(out)
    reference = PV.sumo_reference()
    results, longest, most, stopped = {}, None, 0, None
    with R.session(resolved, sha, out, phase=phase, decision_allowance=allowance) as session:
        session.segment.update(physics_step=step, v15_work=['evaluation', 'physics'], training_episodes=0, render_hz=0)
        for row in resolved['order']:
            sumo_decisions = resolved['sumo'][str(row)]['decisions']
            PV._fits(session, max(estimate, longest or 0.), max(sumo_decisions, most))
            PV._check_no_isaac()
            name = f'row{row:02d}'
            drive_out = out / name
            drive_out.mkdir(parents=True)
            started = time.monotonic()
            physical = server = record = failure = None
            try:
                physical = _remote(row, drive_out, server_extra)
                record = PV.drive(row, drive_out, physical, run_name=f'physics-v01-{step}-{name}', env_kwargs=env_kwargs)
            except Exception as error:          # a link or physics failure ends that drive; it is reported
                failure = f'{type(error).__name__}: {error}'[:1000]
            if physical is not None:
                try:
                    server = physical.close()   # stops only the server this run started
                except Exception as error:
                    failure = failure or f'closing the physics server: {type(error).__name__}: {error}'[:1000]
            seconds = time.monotonic() - started
            longest = max(longest or 0., seconds)
            physics = S5P._physics_summary(server, drive_out / 'isaac/physics-log.json')
            if record is None:
                session.charge_estimate(sumo_decisions, f'{name}: the drive failed before reporting ({failure})')
                results[row] = dict(row=row, direction=PV.direction(row), driver=PV.DRIVER, failure=failure,
                                    seconds=seconds, physics=physics)
            else:
                most = max(most, int(record['decisions']))
                session.add_batch(SimpleNamespace(charged_decisions=record['decisions'], canary_decisions=0,
                                                  simulated_tasks=1, canary=None, worker_seconds=seconds,
                                                  simulated_seconds=record['simulated_seconds']))
                results[row] = dict(PV.compare(row, drive_out, record, physics, reference), seconds=seconds,
                                    failure=failure)
            summary = dict(results[row], schema=SCHEMA + '_drive', motion=PV.MOTION, charged=True, render_hz=0,
                           controller=CONTROLLER, env_kwargs=env_kwargs or {}, server_extra=list(server_extra))
            S5P._write(drive_out, 'summary.json', summary)
            try:
                results[row]['server'] = _check_server(server) if server else None
            except StopAndAsk as error:
                stopped = f'{name}: {error}'
            S5P._write(drive_out, 'summary.json', dict(summary, server=results[row].get('server')))
            if stopped:
                break
            if failure or record is None:
                stopped = f'{name}: the drive ended without a result or with a failure ({failure}); the run stops'
                break
            if PV.collided(results[row]):
                stopped = f'{name}: a collision in physics; the run stops'
                break
            if check is not None:
                reason = check(row, drive_out)
                if reason:
                    stopped = f'{name}: {reason}; the run stops'
                    break
        session.segment.update(stopped=stopped)
    segment = session.segment
    S5P._write(out, 'charge.json', {k: segment.get(k) for k in (
        'status', 'charged_seconds', 'clock_seconds', 'decisions', 'evaluation_episodes', 'worker_seconds',
        'simulated_seconds', 'expected_decisions', 'started_at_unix', 'config_sha256', 'estimated_charges', 'stopped')})
    return stopped


def run():
    resolved = json.loads(json.dumps(resolve()))
    sha = R.pin(CONFIG, resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    PV._committed(SOURCES)
    if (OUT / 'charge.json').exists():
        raise ValueError(f'The C3 drives have already run ({OUT})')
    PV._check_no_isaac()
    S5P._set_priority()
    R.write_resolved(OUT, resolved)
    stopped = drive_rows(resolved, sha, OUT, phase=PHASE, estimate=DRIVE_ESTIMATE_S, allowance=DECISION_ALLOWANCE,
                         step='c3')
    return dict(stopped=stopped, charge=json.loads((OUT / 'charge.json').read_text()), report=report())


GRAVITY = 9.80665
JOLT_M_S2 = .2           # a tick whose acceleration departs from what the force should give by more than this
SLOPE_TICK = .001        # a tick where the feedforward road grade moves by more than this (0.12 per second)
NEAR_S = .5


def tick_check(out=None, rows=None):
    """After the run, from the per-tick log (no simulation): per tick, the car's acceleration against what the
    controller's force should give, (force - m g grade - bias) / (m + wheel inertia); and whether each window flag lies
    within NEAR_S of a tick where the road slope changes, and holds a tick off by more than JOLT_M_S2."""
    folder, found = Path(out or OUT), {}
    for row in rows or ROWS:
        path = folder / f'row{row:02d}' / 'isaac/physics-ticks.json'
        report_path = folder / f'row{row:02d}' / 'isaac/physics-report.json'
        if not path.is_file() or not report_path.is_file():
            continue
        spec = json.loads(report_path.read_text(encoding='utf-8'))['vehicle']['spec']['vehicle']
        mass = float(spec['mass_kg'])
        mff = mass + spec['wheels'] * spec['wheel_moi_kg_m2'] / spec['wheel_radius_m'] ** 2
        ticks = json.loads(path.read_text(encoding='utf-8'))['ticks']
        tm = np.array([t['time'] for t in ticks])
        speed = np.array([t['speed'] for t in ticks])
        grade = np.array([t['grade_used'] for t in ticks])
        off = np.zeros(len(ticks))
        for i, t in enumerate(ticks[:-1]):
            if not (t['saturated'] or t['hold']):
                off[i] = (speed[i + 1] - speed[i]) * 120. - (t['force_n'] - mass * GRAVITY * t['grade_used']
                                                              - t['bias_n']) / mff
        slope_times = tm[np.abs(np.diff(grade, prepend=grade[0])) > SLOPE_TICK]
        flags = [x for x in FL.load(row, folder)['decisions'] if x['flag'] and x['window']]
        near = sum(bool(np.any(np.abs(slope_times - (x['t'] - .05)) < NEAR_S + .05)) for x in flags)
        jolt = sum(bool(np.any(np.abs(off[(tm >= x['t'] - .1 - 1e-6) & (tm < x['t'] - 1e-6)]) > JOLT_M_S2))
                   for x in flags)
        found[str(row)] = dict(window_flags=len(flags), near_slope_change=near, with_a_jolt=jolt, ticks=len(ticks),
                             jolt_ticks=int(np.sum(np.abs(off) > JOLT_M_S2)), off_std=round(float(off.std()), 4))
    return found


def report():
    c2 = baseline()
    c3 = {}
    for row in ROWS:
        path = OUT / f'row{row:02d}' / 'summary.json'
        if path.is_file():
            c3[str(row)] = drive_line(json.loads(path.read_text(encoding='utf-8')), row, OUT)
    charge = json.loads((OUT / 'charge.json').read_text()) if (OUT / 'charge.json').is_file() else None
    result = dict(schema=SCHEMA + '_report', motion=PV.MOTION, driver=PV.DRIVER, controller=CONTROLLER,
                  baseline_controller=BASELINE, reading_rule=READING, reading=verdict(c3, c2), c3=c3, c2=c2,
                  ticks=dict(rule=f'a jolt: a tick whose acceleration departs from (force - m g grade - bias) / '
                                  f'(m + wheel inertia) by more than {JOLT_M_S2} m/s^2; near: within {NEAR_S} s of a '
                                  f'tick where the feedforward road grade moves by more than {SLOPE_TICK}; after the '
                                  f'run, offline', rows=tick_check()),
                  charge=charge, phase=PHASE, cap_seconds=CAP_S, held_out='none')
    S5P._write(OUT, 'report.json', result)
    EVIDENCE.parent.mkdir(parents=True, exist_ok=True)
    EVIDENCE.write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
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
                              charge=resolved['charge'], baseline=resolved['baseline']), indent=1, default=str))
    elif args.command == 'run':
        print(json.dumps(run(), indent=1, default=str))
    else:
        result = report()
        print(json.dumps(dict(reading=result['reading'], charge=result['charge']), indent=1, default=str))
    return 0


if __name__ == '__main__':
    sys.exit(main())

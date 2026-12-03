"""Physics plan v01, decision P-5: trace row 52's braking drag. Expert v12 with controller C3 in Isaac Sim PhysX on
development row 52 once more, unrendered, with the per-tick log, which now also carries per-wheel spin speed,
longitudinal slip, tire force and suspension force (scripts/physics_drive_server.wheel_detail). Every other car is SUMO;
nothing here is a kinematic replay.

- **Approved:** the user's "Split it" (December 2, 2026), answering "Should I split it (start the road session, and
  trace row 52 here, chaining steps within the 215.8 s), or keep everything in this one session?".
- **Charge:** ledger phase 'physics-4', at most CAP_S = 90 s, no raise (215.8 s of study time were left). One drive,
  budgeted at 62.5 s, the longest C3 drive so far (row 11, with Isaac Sim's start-up).
- **Reading, fixed before the drive:** from the force balance per tick (force_balance), over each second of the drive:
  what the four tires push along the car's travel, what the brake and drive torques ask of them, and what is left
  once the tires, the suspensions and gravity are counted (`unexplained_n`; anything touching the car besides its
  tires, or a reporting gap). The drag is the tires' if, in the seconds where C3's drive (cfe1f18) showed it, the tires
  push back by about the drag beyond the brake torque and `unexplained_n` stays small; then the per-wheel spin and
  slip say which wheel. It is outside the tires if `unexplained_n` carries it. If the drive does not reproduce the
  drag (no second with more than 1,000 N of drag beyond brake and slope), that is the finding. No gate, verdict or
  recorded result changes, and the drive is not counted in the 10-row reading.

Usage: python experiments/physics_v01_row52.py resolve | run | report
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import physics_v01 as PV                 # noqa: E402
from experiments import physics_v01_c3 as C               # noqa: E402
from experiments import physics_v01_c3_north as N         # noqa: E402

R, S5P, B, P3 = PV.R, PV.S5P, PV.B, PV.P3
SCHEMA = 'highway_physics_v01_row52_trace'
PHASE = 'physics-4'
CONTROLLER = C.CONTROLLER
ROWS = (52,)
CAP_S = 90.
DRIVE_ESTIMATE_S = N.DRIVE_ESTIMATE_S
DECISION_ALLOWANCE = C.DECISION_ALLOWANCE
OUT = PV.OUT / 'row52-trace'
CONFIG = B.CONFIG_DIR / 'physics-v01-row52-trace.json'
EVIDENCE = ROOT / 'documentation/evidence/physics-v01/row52-trace.json'
SOURCES = N.SOURCES + ('experiments/physics_v01_row52.py',)
GRAVITY = C.GRAVITY
LOCKED_SURFACE_M_S = .5          # a wheel whose rim moves slower than this while the car moves faster than MOVING_M_S
MOVING_M_S = 3.
AUTHORIZATION = ('Physics plan v01, decision P-5: the user\'s "Split it" (December 2, 2026). Expert v12 with controller '
                 'C3 and the per-tick log (now with per-wheel spin, slip, tire and suspension forces) in PhysX on '
                 'development row 52 once, unrendered, at most 90 s in ledger phase physics-4, no raise. Not authorized '
                 'here: rendering, any road or 3D-model change, held-out rows, training, gate changes, other drivers, '
                 'SUMO alongside physics, merging to main.')
STOP_RULE = ('Before the drive: the lock is free, no SUMO run, no Isaac Sim this run did not start (stop and ask, never '
             'close it), and 62.5 s fits what is left of the 90 s cap (never trimmed). Never held-out rows.')
READING = ('Per second of the drive: the tires\' push along the car\'s travel, the brake and drive torques\' ask, and '
           'unexplained_n (mass times acceleration less tires, suspensions and gravity). The drag is the tires\' if, '
           'in seconds with more than 1,000 N of drag beyond brake and slope, the tires carry it and unexplained_n '
           'stays under a third of it; outside the tires if unexplained_n carries at least two thirds; not reproduced '
           'if no second has more than 1,000 N of drag. The per-wheel spin and slip name the wheel. No gate, verdict or '
           'recorded result changes.')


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
                  estimate_source='the longest C3 drive so far (62.5 s, row 11 with start-up), per drive')
    return dict(schema=SCHEMA, step='row52-trace', phase=PHASE, driver=PV.DRIVER, rows=list(ROWS), order=list(ROWS),
                round_index=P3.ROUND_INDEX, backend=P3.BACKEND, background=P3.BACKGROUND, priority=P3.PRIORITY,
                workers=1, render_hz=0, tick_log=True, wheel_detail=True, controller=CONTROLLER,
                controllers=dict(c3=C._controller(CONTROLLER)), cases=PV.CASES, sources=_sources(),
                authorization=AUTHORIZATION, stop_rule=STOP_RULE, reading=READING, motion=PV.MOTION,
                road_model='highway_usd/la_10_110/la_10_110_flat.usdc (unchanged)',
                held_out='none: development row 52 only', sumo=sumo, charge=charge)


def run():
    resolved = json.loads(json.dumps(resolve()))
    sha = R.pin(CONFIG, resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    PV._committed(SOURCES)
    if (OUT / 'charge.json').exists():
        raise ValueError(f'The row 52 trace has already run ({OUT})')
    PV._check_no_isaac()
    S5P._set_priority()
    R.write_resolved(OUT, resolved)
    stopped = C.drive_rows(resolved, sha, OUT, phase=PHASE, estimate=DRIVE_ESTIMATE_S, allowance=DECISION_ALLOWANCE,
                           step='row52-trace')
    return dict(stopped=stopped, charge=json.loads((OUT / 'charge.json').read_text()), report=report())


# --- the fix the trace points to (same approval: "fix what the trace points to, re-drive only the rows it affects") ---
FIX_PHASE = 'physics-5'
FIX_CAP_S = 90.
FIX_OUT = PV.OUT / 'row52-body'
FIX_CONFIG = B.CONFIG_DIR / 'physics-v01-row52-body.json'
FIX_ENV = dict(ego_occupancy='body')
FIX_READING = ('Row 52 once more with ego_occupancy="body" (environments/highway_flow_rl_v14_physical_env.'
               'PhysicalEgoLaneGraph; selectable, not the default). The fix works if no decision of the drive is limited '
               'by a lane other than the car\'s own while it is not changing lanes; then row 52\'s physics verdict is set '
               'beside SUMO\'s under both gate sets (match or not, by physics_v01.reading\'s rule). The other 9 rows are '
               'not re-driven: in their C3 drives no decision was limited by another lane. Making it the default stays '
               'the user\'s call.')


def other_lane_limits(folder, row):
    """From a drive's step records: decisions whose limiting occupied lane was not the car's own, and how many decisions
    put the car in two lanes."""
    import glob
    import gzip
    paths = glob.glob(str(Path(folder) / f'row{row:02d}' / 'episodes/*/first/*/actions.jsonl.gz'))
    if not paths:
        return None
    limited, two, decisions = [], 0, 0
    with gzip.open(paths[0], 'rt', encoding='utf-8') as handle:
        for line in handle:
            step = json.loads(line)
            agent = (step.get('agents') or {}).get('agent_0')
            if not agent:
                continue
            context = agent.get('flow_context') or {}
            own = ((context.get('corridors') or {}).get('own') or {}).get('lane_id')
            decisions += 1
            two += len(context.get('occupied_lanes') or []) > 1
            if own and context.get('limiting_occupied_lane') not in (None, own):
                limited.append(round(step['time'], 1))
    return dict(decisions=decisions, two_lane_decisions=two, limited_by_other_lane=limited)


def resolve_fix():
    resolved = resolve()
    money = C.budget(FIX_PHASE, FIX_CAP_S)
    resolved.update(schema=SCHEMA + '_fix', step='row52-body', phase=FIX_PHASE, env_kwargs=FIX_ENV, reading=FIX_READING,
                    wheel_detail=True, sources=_sources(),
                    charge=dict(resolved['charge'], **{k: money[k] for k in money},
                                reserve_seconds=money['seconds_left']))
    return resolved


def run_fix():
    resolved = json.loads(json.dumps(resolve_fix()))
    sha = R.pin(FIX_CONFIG, resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    PV._committed(SOURCES)
    if (FIX_OUT / 'charge.json').exists():
        raise ValueError(f'The row 52 fix drive has already run ({FIX_OUT})')
    PV._check_no_isaac()
    S5P._set_priority()
    R.write_resolved(FIX_OUT, resolved)
    stopped = C.drive_rows(resolved, sha, FIX_OUT, phase=FIX_PHASE, estimate=DRIVE_ESTIMATE_S,
                           allowance=DECISION_ALLOWANCE, step='row52-body', env_kwargs=FIX_ENV)
    return dict(stopped=stopped, charge=json.loads((FIX_OUT / 'charge.json').read_text()), report=report())


def _add(a, b):
    return [x + y for x, y in zip(a, b)]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def force_balance(folder, row):
    """Offline, from the per-tick log with wheel detail: per second, means of
    - tires_along_n: the four tire forces' sum along the car's travel (unit velocity);
    - tires_longitudinal_n: the sum of each tire force along its own longitudinal direction;
    - brake_ask_n, drive_ask_n: brake torque * braked wheels / r and drive torque * driven wheels / r;
    - gravity_along_n: m g along the travel; unexplained_n: (m a - tires - suspensions - m g) along the travel;
    - drag_beyond_brake_n: (m + wheel inertia) a - drive + brake - gravity along, as N.residual_force;
    - per wheel: rim speed (spin * r) over the car's speed, and the longitudinal slip;
    and the ticks where a wheel looks locked (rim under LOCKED_SURFACE_M_S while the car moves above MOVING_M_S).
    A tick row's wheel forces are those of the step that ended at it, so they pair with the speed change into it."""
    folder = Path(folder) / f'row{row:02d}'
    report_path, tick_path = folder / 'isaac/physics-report.json', folder / 'isaac/physics-ticks.json'
    if not report_path.is_file() or not tick_path.is_file():
        return None
    spec = json.loads(report_path.read_text(encoding='utf-8'))['vehicle']['spec']['vehicle']
    m, r = float(spec['mass_kg']), float(spec['wheel_radius_m'])
    mff = m + spec['wheels'] * spec['wheel_moi_kg_m2'] / r ** 2
    data = json.loads(tick_path.read_text(encoding='utf-8'))
    ticks = data['ticks']
    if not ticks or 'tire_force_n' not in ticks[0]:
        return dict(wheel_detail=False)
    bins, locked = {}, []
    for a, b in zip(ticks, ticks[1:]):
        speed = math.sqrt(_dot(b['velocity'], b['velocity']))
        if speed < .5 or a['hold']:
            continue
        along = [v / speed for v in b['velocity']]
        accel = [(y - x) * 120. for x, y in zip(a['velocity'], b['velocity'])]
        tires, suspensions, longitudinal = [0.] * 3, [0.] * 3, 0.
        for force, direction, suspension in zip(b['tire_force_n'], b['tire_long_dir'], b['suspension_force_n']):
            if force is not None:
                tires = _add(tires, force)
                if direction is not None:
                    longitudinal += _dot(force, direction)
            if suspension is not None:
                suspensions = _add(suspensions, suspension)
        weight = [0., 0., -m * GRAVITY]
        unexplained = _dot([m * x - t - s - w for x, t, s, w in zip(accel, tires, suspensions, weight)], along)
        brake, drive = a['brake_nm'] * spec['braked_wheels'] / r, a['drive_nm'] * spec['driven_wheels'] / r
        gravity_along = _dot(weight, along)
        drag = mff * _dot(accel, along) - drive + brake - gravity_along
        rims = [None if w is None else w * r / speed for w in b['wheel_spin_rad_s']]
        if speed > MOVING_M_S and any(x is not None and abs(x * speed) < LOCKED_SURFACE_M_S for x in rims):
            locked.append(round(b['time'], 4))
        bins.setdefault(int(b['time']), []).append(dict(
            speed_m_s=speed, tires_along_n=_dot(tires, along), tires_longitudinal_n=longitudinal, brake_ask_n=brake,
            drive_ask_n=drive, gravity_along_n=gravity_along, unexplained_n=unexplained, drag_beyond_brake_n=drag,
            rim_over_speed=rims, slip=b['tire_long_slip']))

    def mean(values):
        values = [v for v in values if v is not None]
        return sum(values) / len(values) if values else None

    seconds = {}
    for s, items in sorted(bins.items()):
        line = {k: round(mean([x[k] for x in items]), 2 if k == 'speed_m_s' else 0) for k in (
            'speed_m_s', 'tires_along_n', 'tires_longitudinal_n', 'brake_ask_n', 'drive_ask_n', 'gravity_along_n',
            'unexplained_n', 'drag_beyond_brake_n')}
        for name in ('rim_over_speed', 'slip'):
            line[name] = [None if mean([x[name][i] for x in items]) is None else round(mean([x[name][i] for x in items]), 3)
                          for i in range(len(items[0][name]))]
        seconds[str(s)] = line
    dragged = [s for s, x in seconds.items() if x['drag_beyond_brake_n'] < -1000.]
    if not dragged:
        verdict = 'not reproduced'
    else:
        drag = sum(seconds[s]['drag_beyond_brake_n'] for s in dragged)
        outside = sum(seconds[s]['unexplained_n'] for s in dragged)
        verdict = ('outside the tires' if outside <= 2 / 3 * drag else
                   'the tires' if abs(outside) < abs(drag) / 3 else 'mixed')
    return dict(wheel_detail=True, wheel_paths=data.get('wheel_paths'), per_second=seconds, dragged_seconds=dragged,
                locked_wheel_ticks=len(locked), first_locked=locked[:5], verdict=verdict)


def _charge(folder):
    path = Path(folder) / 'charge.json'
    return json.loads(path.read_text()) if path.is_file() else None


def report():
    summaries = N._summaries(OUT, ROWS)
    earlier = N.residual_force(N.OUT, 52)
    fixed = N._summaries(FIX_OUT, ROWS)
    reference = json.loads((PV.out_dir('sumo') / 'reference.json').read_text(encoding='utf-8'))['rows']
    sumo = {int(r): dict(recorded=t['recorded']['passed'], rebaselined=t['rebaselined']['passed'])
            for r, t in reference.items()}
    result = dict(schema=SCHEMA + '_report', motion=PV.MOTION, driver=PV.DRIVER, controller=CONTROLLER,
                  reading_rule=READING, drives={str(k): v for k, v in summaries.items()},
                  balance=force_balance(OUT, 52), residual_now=N.residual_force(OUT, 52),
                  residual_c3_drive=earlier and dict(most_negative_second_n=earlier['most_negative_second_n'],
                                                     seconds_beyond_1000_n=earlier['seconds_beyond_1000_n']),
                  other_lane=dict(c3_drive=other_lane_limits(N.OUT, 52), trace=other_lane_limits(OUT, 52),
                                  fix=other_lane_limits(FIX_OUT, 52)),
                  charge=_charge(OUT),
                  fix=dict(reading_rule=FIX_READING, env_kwargs=FIX_ENV, drives={str(k): v for k, v in fixed.items()},
                           reading=PV.reading(sumo, fixed)['per_row'].get(52) if fixed else None,
                           balance=force_balance(FIX_OUT, 52), residual=N.residual_force(FIX_OUT, 52),
                           charge=_charge(FIX_OUT)))
    EVIDENCE.parent.mkdir(parents=True, exist_ok=True)
    EVIDENCE.write_text(json.dumps(result, indent=1), encoding='utf-8')
    if OUT.is_dir():
        S5P._write(OUT, 'report.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('resolve', 'run', 'resolve-fix', 'run-fix', 'report'))
    action = parser.parse_args().action
    if action in ('resolve', 'resolve-fix'):                      # records the slim configuration that run pins
        resolved = resolve() if action == 'resolve' else resolve_fix()
        R.check_limits(resolved)
        form = R.write_slim(CONFIG if action == 'resolve' else FIX_CONFIG, resolved)
        result = dict(resolved_sha256=form['resolved_sha256'], charge=resolved['charge'])
    else:
        result = {'run': run, 'run-fix': run_fix, 'report': report}[action]()
    print(json.dumps(result, indent=1, default=str)[:20000])


if __name__ == '__main__':
    main()

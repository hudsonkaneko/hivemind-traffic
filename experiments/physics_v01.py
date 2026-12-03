"""Physics plan v01 (documentation/highway-physics-plan-v01.md): expert v12 drives the PhysX car on the 10
physics-drivable development rows. Physics, not a replay.

The user's decision P-1, December 2, 2026: "Yes, run Steps 0–2". That is Steps 0 to 2 of the plan, with a 571 s raise
of the study total (RAISE_S, added to experiments/v16_benchmark.STUDY_RAISE_S). Standing direction: "stop fucking
pinging just do what you think".

- **Step 0 (uncharged, no Isaac Sim):** `ideal ROW` is the physical environment with traffic's IdealDriver (exact
  kinematics, not physics), on any of the 10 rows. It shows that expert v12's requests pass through the physical
  environment. Once the SUMO reference exists, `resolve drives` requires each row's newest ideal check to match it
  (both gate sets and the events), as v15's physics gap required.
- **Step 1 (charged, ledger phase 'physics-1', at most PHASE_CAP s):**
  - **'sumo':** expert v12 on the 10 rows in SUMO (the pool, below-normal priority), plus expert v3's parity row. This
    is the record each physics drive is compared with (the same task key, seeds and gates).
  - **'drives':** expert v12 with the physics car under controller C2, unrendered, one drive at a time. The
    southbound rows go first, then the northbound ones.
  - **'render':** one drive at 10 Hz, on the row picked by RENDER_RULE from the 'drives' results.
- **`film`:** composes the rendered drive's film with scripts/compose_highway_flow_3d_graph.py (no simulation).
- **`report`:** applies READING, fixed in the plan before any drive.

Each drive is the worker pool's own episode (experiments/v15_physics_gap.drive's method), with the controlled car
handed to scripts/physics_drive_server.py. The other cars are SUMO's, drawn at their SUMO poses.

**Not authorized:**
- a change to the road or 3D model (decision P-2, after Step 2);
- held-out rows;
- training;
- gate changes;
- other drivers;
- SUMO alongside physics;
- merging to main.

usage (from the checkout root, with .venv-traffic's Python):
  python experiments/physics_v01.py ideal ROW
  python experiments/physics_v01.py resolve sumo|drives|render
  python experiments/physics_v01.py run sumo|drives|render
  python experiments/physics_v01.py film
  python experiments/physics_v01.py report
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_phase3 as P3                  # noqa: E402
from experiments import v15_physics_gap as G              # noqa: E402
from experiments import v15_runner as R                   # noqa: E402
from experiments import v15_stage5_physics as S5P         # noqa: E402
from experiments import v16_benchmark as B                # noqa: E402
from experiments import v16_pool as V                     # noqa: E402  (registers expert v12 in the pool)

P = V.P
SCHEMA = 'highway_physics_v01'
PHASE = 'physics-1'
DRIVER = V.V12
SOUTHBOUND = (11, 25, 39, 53, 67)               # LA SB Adams focused merge, seeds 6952001-6952005
NORTHBOUND = (10, 24, 38, 52, 66)               # LA NB Pasadena focused merge, the same seeds; never driven in physics
ROWS = SOUTHBOUND + NORTHBOUND
CASES = dict(southbound='v12-val-la-sb-adams-model-merge-focused-1of16-medium',
             northbound='v12-val-la-nb-pasadena-model-merge-focused-1of16-medium')
CONTROLLER = 'c2'
RAISE_S = 571.                                   # decision P-1: the plan's cap (590 s) less the 19.0 s left
CAPS = dict(sumo=35., drives=410., render=145.)  # the plan's per-step caps
PHASE_CAP = sum(CAPS.values())                   # 590 s
DRIVE_ESTIMATE_S = 33.8                          # the longest unrendered C2 drive of plan v15's physics gap
RENDER_ESTIMATE_S = 121.4                        # the longest rendered drive of plan v15's physics gap
RENDER_HZ = 10
DECISION_ALLOWANCE = 20_000                      # the phase's decisions (the 10 rows run 191-461 decisions each)
SLOPE_CHANGE = .005                              # plan v15's measure: the road slope's change within one decision
WINDOW_S = 8.                                    # the stable-merge window after the lateral merge
SPAWN_SPEED_TOLERANCE = .002                     # m/s; decision 22 removed a 0.013 m/s step on the Adams ramp
JERK_LIMIT = 5.                                  # m/s^3, the per-car check's peak jerk limit (plan v15)
OUT = ROOT / 'outputs/physics-v01'
TEST_ROOT = S5P.TEST_ROOT
EVIDENCE = ROOT / 'documentation/evidence/physics-v01'
STEPS = ('sumo', 'drives', 'render')
MOTION = S5P.MOTION
SOURCES = ('experiments/physics_v01.py', 'experiments/v15_physics_gap.py', 'experiments/v15_stage5_physics.py',
           'experiments/v15_pool.py', 'experiments/v16_pool.py', 'traffic/v16_rule_expert_v12.py',
           'environments/highway_flow_rl_v14_physical_env.py', 'scripts/physics_drive_server.py',
           'traffic/physics_link.py', 'traffic/physical_controller.py', 'experiments/v15_regrade.py')
AUTHORIZATION = ('Physics plan v01, decision P-1: the user\'s "Yes, run Steps 0–2" (December 2, 2026). Steps 0 to 2 '
                 'with a 571 s raise of the study total: expert v12 with controller C2 in PhysX on development rows '
                 '11, 25, 39, 53, 67, 10, 24, 38, 52 and 66, a SUMO reference and one rendered drive, at most 590 s in '
                 'ledger phase physics-1; Step 2 offline. Not authorized: any road or 3D-model change (decision P-2), '
                 'held-out rows, training, gate changes, other drivers, SUMO alongside physics, merging to main.')
STOP_RULE = ('Before each drive: the lock is free, no SUMO run, no Isaac Sim this run did not start (stop and ask, '
             'never close it), and the larger of the drive\'s estimate and the longest drive so far fits what is left '
             'of the step\'s cap (never trimmed). The run stops at a collision in physics, a drive that ends without a '
             'result (a link or physics failure, or the car placed off the model road), or a server that does not '
             'report C2 with its frozen gains. The northbound rows come after the southbound ones, so a failure on '
             'the first northbound drive skips the rest. Never held-out rows.')
RENDER_RULE = ('the row whose unrendered physics drive failed the fewest gates over both gate sets (recorded and '
               're-baselined); then the fewest realization flags; then southbound before northbound; then the lowest '
               'row. A drive without a result is never picked.')
READING = ('A row matches when its physics drive has the same verdict as its SUMO reference under each gate set '
           '(recorded and re-baselined) and no collision. Headline: "physics matches SUMO on k of 10 rows", southbound '
           'and northbound apart. A row that passes a gate set in SUMO and fails it in physics fails only in physics; '
           'its cause is "road" if at least half the realization flags in its stable-merge window fall in decisions '
           'where the road slope changes by more than 0.005, and "driver or controller" otherwise (no flags: '
           '"driver or controller"). Next step: if more than half of the physics-only rows are "road", Step 2 runs and '
           'its result decides P-2; otherwise Steps 2 and 3 are dropped and controller work is proposed. Spawn fix '
           '(decision 22): confirmed if every drive\'s body starts at SUMO\'s horizontal speed (within 0.002 m/s) and '
           'rows 53 and 67 stay under the 5 m/s^3 peak jerk.')


class StopAndAsk(S5P.StopAndAsk):
    """A stop rule was met: the run stops and the user is told."""


# --------------------------------------------------------------------------- rows and drives

def dev_rows():
    from traffic import highway_flow_rl_v14_contract as contract
    from traffic import v15_benchmark
    rows = v15_benchmark.development_rows(contract.build_config(P3.ROUND_INDEX))
    for row in ROWS:
        want = CASES['southbound' if row in SOUTHBOUND else 'northbound']
        if rows[row]['case']['id'] != want:
            raise ValueError(f'Development row {row} is {rows[row]["case"]["id"]}, not {want}')
    return rows


def direction(row):
    return 'southbound' if row in SOUTHBOUND else 'northbound'


def drive(row, out, physical, *, run_name, record=True, env_kwargs=None):
    """One episode of expert v12 on a development row with the controlled car handed to `physical`
    (experiments/v15_physics_gap.drive with this plan's driver; a rule driver needs no published weights).
    env_kwargs go to the physical environment. Since decision P-6 its default is ego_occupancy='body'; drives before
    P-6 ran ego_occupancy='measured' (pass it to repeat them)."""
    from environments.highway_flow_rl_v14_physical_env import HighwayFlowRLV14PhysicalEnv
    from experiments import run_highway_flow_rl_v14 as runner14
    if row not in ROWS:
        raise ValueError(f'Row {row} is not one of the 10 physics-drivable development rows')
    out = Path(out)
    (out / 'policies').mkdir(parents=True, exist_ok=True)
    P._worker_setup(P3.BACKEND, P3.ROUND_INDEX, out / 'policies')
    P._W['worker'] = 'physics'
    base = P._W['base']
    original, original_episode = base.env_for, base.episode
    base.env_for = lambda cfg_, row_, directory: runner14.env_for(cfg_, row_, directory,
                                                                    env_class=HighwayFlowRLV14PhysicalEnv, driver=physical,
                                                                    **(env_kwargs or {}))
    if record:
        base.episode = lambda *args, **kwargs: original_episode(*args, **dict(kwargs, record=True))
    try:
        return P._execute(P.Task(P3.DEV, row, DRIVER, run=run_name), 'first', out)
    finally:
        base.env_for, base.episode = original, original_episode


def side(directory, record):
    """One episode's verdicts under both gate sets, events and stable-merge times (S5P.compare's fields)."""
    directory = Path(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    stable = (report.get('stable_merge') or {}).get('per_agent') or {}
    return dict(recorded=dict(passed=bool(record['passed']), failures=list(record['failures'])),
                rebaselined=S5P._regrade(directory, report), decisions=record['decisions'],
                events={k: v for k, v in record['events'].items() if v}, collisions=report.get('collisions'),
                peak_abs_jerk=report.get('peak_abs_jerk'), intervention_fraction=report.get('intervention_fraction'),
                stable_merge={a: dict(succeeded=s.get('stable_merge_succeeded'), entry_time_s=s.get('entry_time_s'),
                                      lateral_merge_complete_time_s=s.get('lateral_merge_complete_time_s'))
                              for a, s in stable.items() if s.get('entry_event')},
                directory=directory.relative_to(ROOT).as_posix())


def sumo_reference():
    """{row: expert v12's first SUMO record on that row, with its episode folder}, from step 'sumo'."""
    found = {}
    for r in P.read_results(out_dir('sumo') / 'results.jsonl'):
        f = r['fields']
        if (f['driver'] == DRIVER and f['row_set'] == P3.DEV and f['background'] == P3.BACKGROUND
                and r['attempt'] == 'first' and f['row'] in ROWS):
            found.setdefault(f['row'], dict(r, directory=str(out_dir('sumo') / 'episodes' / r['key'][:16] / 'first')))
    if sorted(found) != sorted(ROWS):
        raise ValueError(f'Step sumo has no first record of {DRIVER} on every row ({sorted(found)})')
    return found


def flags_at_breaks(directory, physics_log, agent='agent_0'):
    """The realization flags in the stable-merge window and on the whole route, split by whether the road slope changed
    by more than SLOPE_CHANGE within that decision (plan v15's options analysis, breaks_window.py)."""
    directory = Path(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    start = (((report.get('stable_merge') or {}).get('per_agent') or {}).get(agent) or {}).get(
        'lateral_merge_complete_time_s')
    rows = json.loads(Path(physics_log).read_text(encoding='utf-8'))['rows']
    span = {round(r['time'], 1): abs(r['grade_used_range'][1] - r['grade_used_range'][0]) for r in rows}
    out = dict(window_start_s=start, window_flags=0, window_flags_at_slope_change=0, route_flags=0,
               route_flags_at_slope_change=0)
    for trace in sorted(directory.glob('episode-*/actions.jsonl.gz')):
        with gzip.open(trace, 'rt', encoding='utf-8') as handle:
            for line in handle:
                e = (json.loads(line).get('agents') or {}).get(agent)
                if not e or not e.get('native_realization_changed'):
                    continue
                t = e['v04_reward_audit']['quality_sample']['time_s']
                s = span.get(round(t, 1), span.get(round(t - .1, 1)))
                at_break = s is not None and s > SLOPE_CHANGE
                out['route_flags'] += 1
                out['route_flags_at_slope_change'] += at_break
                if start is not None and start - 1e-9 <= t <= start + WINDOW_S + 1e-9:
                    out['window_flags'] += 1
                    out['window_flags_at_slope_change'] += at_break
    return out


def spawn_check(report_path):
    """Decision 22: the body's horizontal forward speed right after spawn against SUMO's handoff speed."""
    path = Path(report_path)
    if not path.is_file():
        return None
    spawn = json.loads(path.read_text(encoding='utf-8')).get('spawn') or {}
    try:
        sumo, body = float(spawn['requested']['speed']), float(spawn['after_start']['speed'])
    except (KeyError, TypeError, ValueError):
        return dict(available=False)
    return dict(available=True, sumo_speed=round(sumo, 5), body_horizontal_speed=round(body, 5),
                difference=round(body - sumo, 5), within=abs(body - sumo) <= SPAWN_SPEED_TOLERANCE,
                pitch_rad=spawn.get('pitch_rad'), convention=spawn.get('speed_convention'))


def compare(row, out, record, physics=None, reference=None):
    """Expert v12's SUMO reference against one drive on a row: both gate sets, events and the per-row numbers."""
    reference = reference or sumo_reference()
    sumo = reference[row]
    if record['key'] != sumo['key']:
        raise ValueError(f'The drive\'s task key differs from the SUMO record\'s ({record["key"][:16]}, '
                         f'{sumo["key"][:16]})')
    physics_dir = S5P._episode_dir(out, record)
    result = dict(driver=DRIVER, row=row, direction=direction(row), key=record['key'],
                  sides=dict(sumo=side(sumo['directory'], sumo), physics=side(physics_dir, record)),
                  metrics=G.episode_metrics(physics_dir), sumo_metrics=G.episode_metrics(sumo['directory']),
                  physics=physics)
    log = Path(out) / 'isaac/physics-log.json'
    if log.is_file():
        result['flags_at_breaks'] = flags_at_breaks(physics_dir, log)
        result['spawn'] = spawn_check(Path(out) / 'isaac/physics-report.json')
    return result


# --------------------------------------------------------------------------- Step 0: the ideal-driver check

def ideal(row):
    """Uncharged code check: the physical environment with the ideal driver (no physics, no Isaac Sim)."""
    from environments.highway_flow_rl_v14_physical_env import IdealDriver
    dev_rows()
    S5P._set_priority()
    out = S5P._fresh_test_dir(f'physics-v01-ideal-row{row:02d}')
    started = time.monotonic()
    record = drive(row, out, IdealDriver(), run_name=f'physics-v01-ideal-row{row:02d}')
    result = dict(schema=SCHEMA + '_ideal', charged=False, driver=DRIVER, row=row, direction=direction(row),
                  key=record['key'], simulator='SUMO (libsumo) with the ideal driver: exact acceleration and '
                  'path-following kinematics for the controlled car; not physics',
                  elapsed_seconds=time.monotonic() - started, physics=side(S5P._episode_dir(out, record), record))
    S5P._write(out, 'summary.json', result)
    return out, result


def ideal_checks(reference):
    """Each row's newest ideal check must match the SUMO reference's verdicts (both gate sets) and events; its
    decisions are recorded, not required equal (v15's physics gap)."""
    checks = {}
    for row in ROWS:
        found = sorted(TEST_ROOT.glob(f'physics-v01-ideal-row{row:02d}-*/summary.json'))
        if not found:
            raise ValueError(f'Run the ideal-driver check on row {row} first (python experiments/physics_v01.py ideal '
                             f'{row})')
        summary = json.loads(found[-1].read_text(encoding='utf-8'))
        sumo = side(reference[row]['directory'], reference[row])
        ideal_side = summary['physics']
        if summary['key'] != reference[row]['key']:
            raise ValueError(f'The ideal check on row {row} ran another task ({found[-1]})')
        same = all(sumo[k] == ideal_side[k] for k in ('recorded', 'rebaselined', 'events'))
        if not same:
            raise StopAndAsk(f'The ideal-driver check on row {row} differs from the SUMO reference ({found[-1]}): '
                             f'{ {k: (sumo[k], ideal_side[k]) for k in ("recorded", "rebaselined", "events")} }')
        checks[str(row)] = dict(summary=found[-1].relative_to(ROOT).as_posix(), file_sha256=G._text_sha(found[-1]),
                                matches_sumo=same, decisions=ideal_side['decisions'], sumo_decisions=sumo['decisions'],
                                elapsed_seconds=round(summary['elapsed_seconds'], 1))
    return checks


# --------------------------------------------------------------------------- budget

def budget(step):
    """The study's and the phase's time left, with the raise in experiments/v16_benchmark.STUDY_RAISE_S."""
    from traffic import highway_flow_rl_v14_contract as contract
    from experiments import v15_ledger as L
    if B.STUDY_RAISE_S < 800. + 300. + 50. + RAISE_S:
        raise ValueError('Decision P-1\'s raise is not in experiments/v16_benchmark.STUDY_RAISE_S')
    cfg = contract.build_config(P3.ROUND_INDEX)
    ledger = json.loads((L.study_directory() / 'cost-ledger.json').read_text())
    totals = L.totals(ledger)
    hivemind = sum(v['seconds'] for k, v in totals['v15'].items() if str(k).startswith('hivemind-'))
    total_wall = cfg['budget']['total_wall_seconds'] + B.STUDY_RAISE_S + hivemind
    used = totals['v15'].get(PHASE, dict(segments=0, decisions=0, seconds=0.))
    study_left = total_wall - totals['total']
    seconds_left = min(study_left, PHASE_CAP - used['seconds'], CAPS[step])
    return dict(total_wall_seconds=total_wall, study_seconds_left=round(study_left, 3),
                phase_used=dict(segments=used['segments'], decisions=used['decisions'], seconds=round(used['seconds'], 3)),
                seconds_left=round(seconds_left, 3), decisions_left=DECISION_ALLOWANCE - used['decisions'],
                cap_seconds=CAPS[step], phase_cap_seconds=PHASE_CAP)


def out_dir(step):
    return OUT / step


def config_path(step):
    return B.CONFIG_DIR / f'physics-v01-{step}.json'


def _committed(paths):
    status = subprocess.run(['git', 'status', '--porcelain', '--', *paths], cwd=ROOT, capture_output=True, text=True,
                            check=True).stdout.strip()
    if status:
        raise ValueError(f'Commit the sources before running: {status}')


def _sources():
    from traffic import highway_flow_contract as Fc
    return {p: Fc.file_digest(ROOT / p) for p in SOURCES}


def _dev06():
    """Expert v11's first dev-06 records on the 10 rows: the estimate's episode seconds and decisions."""
    found = {}
    for r in P.read_results(ROOT / 'outputs/highway-merge-v16/benchmark/dev-06/results.jsonl'):
        f = r['fields']
        if f['driver'] == V.V11 and f['row'] in ROWS and r['attempt'] == 'first' and f['row_set'] == P3.DEV:
            found.setdefault(f['row'], r)
    if sorted(found) != sorted(ROWS):
        raise ValueError('dev-06 has no first record of expert v11 on every row')
    return found


def _common(step):
    return dict(schema=SCHEMA, step=step, phase=PHASE, driver=DRIVER, rows=list(ROWS), round_index=P3.ROUND_INDEX,
                backend=P3.BACKEND, background=P3.BACKGROUND, priority=P3.PRIORITY, controller=CONTROLLER,
                cases=CASES, sources=_sources(), authorization=AUTHORIZATION, stop_rule=STOP_RULE, reading=READING,
                render_rule=RENDER_RULE, motion=MOTION,
                road_model='highway_usd/la_10_110/la_10_110_flat.usdc (unchanged)',
                held_out='none: development rows 10, 11, 24, 25, 38, 39, 52, 53, 66 and 67 only')


def resolve(step):
    from experiments import v17_overtake_right as OR
    rows = dev_rows()
    money = budget(step)
    if step == 'sumo':
        estimate = _dev06()
        baseline_v3 = B._baseline_records()
        # the shortest row first: the rows share one horizon, so the first task is the canary (run twice)
        order = sorted(ROWS, key=lambda r: (estimate[r]['seconds'], r))
        batch = [dict(row_set=P3.DEV, row=r, driver=DRIVER) for r in order]
        batch.append(dict(row_set=B.DEV, row=B.PARITY_ROW, driver=B.EXPERT_V3, parity='Phase 2 run 3'))
        decisions = [baseline_v3[B.PARITY_ROW]['decisions'] if t.get('parity') else estimate[t['row']]['decisions']
                     for t in batch]
        horizons = [rows[t['row']]['horizon_steps'] for t in batch]
        canary = min(range(len(batch)), key=lambda i: (horizons[i], i))
        durations = [baseline_v3[B.PARITY_ROW]['seconds'] if t.get('parity') else estimate[t['row']]['seconds']
                     for t in batch]
        schedule = OR.schedule_seconds(durations, canary, B.WORKERS)
        measured = OR.overheads()
        likely = schedule + max(measured.values())
        expected = sum(decisions) + decisions[canary]
        charge = dict(money, expected_decisions=expected, projected_decisions=round(R.projected(expected)),
                      expected_episodes=len(batch) + 1, expected_clock_seconds=round(likely, 1),
                      reserve_seconds=money['seconds_left'],
                      estimate_source=dict(per_row='expert v11\'s first records in dev-06 (the same rows and pool); '
                                                   'expert v3\'s Phase 2 run 3 record for the parity row',
                                           schedule_seconds=round(schedule, 1), overheads=measured,
                                           canary=dict(task=canary, row=batch[canary]['row'],
                                                       driver=batch[canary]['driver'])))
        return dict(_common(step), workers=B.WORKERS, mode='validate', simulator='SUMO (libsumo); no physics',
                    batches=[dict(tasks=batch, expected_decisions=expected)],
                    parity=dict(driver=B.EXPERT_V3, row=B.PARITY_ROW, report_sha=baseline_v3[B.PARITY_ROW]['report_sha'],
                                trace_sha=baseline_v3[B.PARITY_ROW]['trace_sha'], source=B.BASELINE), charge=charge)
    reference = sumo_reference()
    sumo = {str(r): dict(key=rec['key'], decisions=rec['decisions'], seed=rows[r]['seed'], report_sha=rec['report_sha'],
                         trace_sha=rec['trace_sha'], recorded=bool(rec['passed']),
                         rebaselined=side(rec['directory'], rec)['rebaselined']['passed'])
            for r, rec in reference.items()}
    if step == 'drives':
        if (out_dir('drives') / 'charge.json').exists():
            raise ValueError('Step drives has already run')
        order = list(ROWS)
        expected = sum(sumo[str(r)]['decisions'] for r in order)
        seconds = round(len(order) * DRIVE_ESTIMATE_S, 1)
        charge = dict(money, expected_decisions=expected, projected_decisions=expected, expected_episodes=len(order),
                      expected_clock_seconds=seconds, reserve_seconds=money['seconds_left'],
                      per_drive_estimate_seconds=DRIVE_ESTIMATE_S,
                      estimate_source='the longest unrendered C2 drive of plan v15\'s physics gap (33.8 s), per drive')
        return dict(_common(step), workers=1, render_hz=0, order=order, sumo=sumo, ideal_checks=ideal_checks(reference),
                    controllers=dict(c2=_controller()), charge=charge)
    if step == 'render':
        drives = drive_results()
        row = render_pick(drives)
        expected = sumo[str(row)]['decisions']
        charge = dict(money, expected_decisions=expected, projected_decisions=expected, expected_episodes=1,
                      expected_clock_seconds=RENDER_ESTIMATE_S, reserve_seconds=money['seconds_left'],
                      estimate_source='the longest rendered drive of plan v15\'s physics gap (121.4 s)')
        return dict(_common(step), workers=1, render_hz=RENDER_HZ, row=row, sumo={str(row): sumo[str(row)]},
                    picked_from={str(r): _rank(d) for r, d in drives.items()}, controllers=dict(c2=_controller()),
                    charge=charge)
    raise ValueError(f'Unknown step {step!r}')


def _controller():
    from dataclasses import asdict
    from traffic.physical_controller import CONTROLLERS
    from experiments.v15_phase1 import _json_sha
    return dict(gains=asdict(CONTROLLERS[CONTROLLER]), sha256=_json_sha(asdict(CONTROLLERS[CONTROLLER])))


# --------------------------------------------------------------------------- the rendered drive's pick

def failed_gates(result):
    if not result or result.get('failure') or 'sides' not in result:
        return None
    physics = result['sides']['physics']
    return len(physics['recorded']['failures']) + len(physics['rebaselined']['failures'])


def _rank(result):
    gates = failed_gates(result)
    if gates is None:
        return None
    return dict(failed_gates=gates, flags=int(result['metrics']['flags'] or 0))


def render_pick(drives):
    """RENDER_RULE over {row: drive result}."""
    ranked = []
    for row, result in drives.items():
        rank = _rank(result)
        if rank is not None:
            ranked.append(((rank['failed_gates'], rank['flags'], 0 if row in SOUTHBOUND else 1, row), row))
    if not ranked:
        raise StopAndAsk('No physics drive has a result: nothing to render')
    return min(ranked)[1]


def drive_results():
    found = {}
    for row in ROWS:
        path = out_dir('drives') / f'row{row:02d}' / 'summary.json'
        if path.is_file():
            found[row] = json.loads(path.read_text(encoding='utf-8'))
    return found


# --------------------------------------------------------------------------- the reading

def _verdict(result, gates):
    if not result or result.get('failure') or 'sides' not in result:
        return False
    return bool(result['sides']['physics'][gates]['passed'])


def collided(result):
    return bool(result and 'sides' in result and (result['sides']['physics'].get('collisions') or 0) > 0)


def reading(sumo, drives):
    """READING. sumo: {row: {'recorded': bool, 'rebaselined': bool}}; drives: {row: drive result}."""
    per_row, physics_only = {}, []
    for row in ROWS:
        result = drives.get(row)
        if result is None:
            per_row[row] = dict(status='not driven')
            continue
        if result.get('failure') or 'sides' not in result:
            per_row[row] = dict(status='no result', failure=result.get('failure'))
            continue
        verdicts = {g: dict(sumo=bool(sumo[row][g]), physics=_verdict(result, g)) for g in ('recorded', 'rebaselined')}
        matches = all(v['sumo'] == v['physics'] for v in verdicts.values()) and not collided(result)
        only = [g for g, v in verdicts.items() if v['sumo'] and not v['physics']]
        item = dict(status='matches' if matches else 'differs', verdicts=verdicts, collision=collided(result),
                    physics_only_failures=only)
        if only:
            flags = result.get('flags_at_breaks') or {}
            window, at_break = flags.get('window_flags', 0), flags.get('window_flags_at_slope_change', 0)
            item['cause'] = 'road' if window and 2 * at_break >= window else 'driver or controller'
            item['window_flags'], item['window_flags_at_slope_change'] = window, at_break
            physics_only.append(row)
        per_row[row] = item
    matched = {d: sum(per_row[r].get('status') == 'matches' for r in rows)
               for d, rows in (('southbound', SOUTHBOUND), ('northbound', NORTHBOUND))}
    road = sum(per_row[r]['cause'] == 'road' for r in physics_only)
    if not physics_only:
        next_step = 'no physics-only failure: Step 2 is not needed for these rows'
    elif 2 * road > len(physics_only):
        next_step = 'road: Step 2 runs, and its result decides P-2'
    else:
        next_step = 'not the road: Steps 2 and 3 are dropped; propose controller work'
    spawn = {r: (drives.get(r) or {}).get('spawn') for r in ROWS if (drives.get(r) or {}).get('spawn')}
    jerk = {r: ((drives.get(r) or {}).get('metrics') or {}).get('peak_abs_jerk') for r in (53, 67)}
    spawn_fix = (bool(spawn) and all(s.get('within') for s in spawn.values())
                 and all(j is not None and j < JERK_LIMIT for j in jerk.values()))
    return dict(per_row=per_row, matches=matched, headline=f'physics matches SUMO on {sum(matched.values())} of 10 rows '
                f'(southbound {matched["southbound"]} of 5, northbound {matched["northbound"]} of 5)',
                physics_only_rows=physics_only, road_rows=road, next_step=next_step,
                spawn_fix=dict(confirmed=spawn_fix, spawn={r: s for r, s in spawn.items()}, peak_jerk_rows_53_67=jerk))


# --------------------------------------------------------------------------- the charged steps

def _check_no_isaac():
    running = S5P.isaac_processes()
    if running:
        raise StopAndAsk(f'An Isaac Sim this run did not start is open ({running}): stop and ask; never close it')


def _check_server(server):
    from dataclasses import asdict
    from traffic.physical_controller import CONTROLLERS
    report = (server or {}).get('report') or {}
    gains = (((report.get('vehicle') or {}).get('spec') or {}).get('gains'))
    if report.get('controller') != CONTROLLER or gains != asdict(CONTROLLERS[CONTROLLER]):
        raise StopAndAsk(f'The physics server did not report controller {CONTROLLER!r} with its frozen gains')
    return dict(controller=CONTROLLER, bias_paused_decisions=report.get('bias_paused_decisions'))


def _remote(row, out, render_hz):
    from traffic.physics_link import RemoteDriver, server_command
    network = ROOT / dev_rows()[row]['case']['network']
    manifest = network.parent / 'corridor-manifest.json'
    command = server_command(Path(out) / 'isaac', network=network, manifest=manifest, render_hz=render_hz,
                             extra=('--controller', CONTROLLER))
    return RemoteDriver(command, log_path=Path(out) / 'isaac-server.log', cwd=ROOT)


def _fits(session, estimate, decisions):
    if session.elapsed() + estimate > session.allowed_seconds:
        raise StopAndAsk(f'The next drive is estimated at {estimate:.1f} s with '
                         f'{session.allowed_seconds - session.elapsed():.1f} s of the step\'s '
                         f'{session.allowed_seconds:.0f} s left: stop, never trim')
    if decisions > session.decisions_left:
        raise StopAndAsk(f'The next drive expects {decisions:,} decisions with {session.decisions_left:,} left')


def run_sumo():
    resolved = json.loads(json.dumps(resolve('sumo')))
    sha = R.pin(config_path('sumo'), resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    _committed(SOURCES)
    out = out_dir('sumo')
    if (out / 'results.jsonl').exists():
        raise ValueError(f'{out} already holds results: the step runs once')
    _check_no_isaac()
    R.write_resolved(out, resolved)
    log = R.Log(out / 'sumo-log.jsonl')
    batch = resolved['batches'][0]
    if P.set_priority(P3.PRIORITY) != P3.PRIORITY:
        raise RuntimeError(f'The learner does not run at {P3.PRIORITY} priority')
    with R.session(resolved, sha, out, phase=PHASE, decision_allowance=DECISION_ALLOWANCE) as session:
        session.segment['physics_step'] = 'sumo'
        with P.WorkerPool(B.WORKERS, out, backend=P3.BACKEND, round_index=P3.ROUND_INDEX, priority=P3.PRIORITY) as pool:
            session.segment['worker_priorities'] = sorted(set(pool.worker_priorities.values()))
            pool.charged_by = f'cost-ledger phase {PHASE} step sumo'
            result, _ = R.dispatch(session, pool, batch['tasks'], index=0, run='physics-v01-sumo',
                                   background=P3.BACKGROUND, projected=R.projected(batch['expected_decisions']))
            log(dict(step='sumo', clock_seconds=result.clock_seconds, decisions=result.charged_decisions,
                     simulated_tasks=result.simulated_tasks, canary=result.canary))
            R.check_canary(result, 0)
            parity = next(r for r, t in zip(result.records, batch['tasks']) if t.get('parity'))
            want = resolved['parity']
            if (parity['report_sha'], parity['trace_sha']) != (want['report_sha'], want['trace_sha']):
                raise B.ParityMismatch(f'Expert v3 on row {B.PARITY_ROW} differs from {B.BASELINE}')
    R.write_charge(out, session)
    reference = sumo_reference()
    table = {r: dict(side(rec['directory'], rec), seconds=round(rec['seconds'], 2)) for r, rec in reference.items()}
    S5P._write(out, 'reference.json', dict(schema=SCHEMA + '_sumo_reference', driver=DRIVER, rows=table))
    return dict(step='sumo', charge=json.loads((out / 'charge.json').read_text()),
                rows={r: dict(recorded=t['recorded']['passed'], rebaselined=t['rebaselined']['passed'],
                              decisions=t['decisions'], events=t['events']) for r, t in table.items()})


def _physics_steps(step):
    """'drives' (the 10 rows, unrendered) or 'render' (one row at 10 Hz), one drive at a time under one segment."""
    from experiments import v15_ledger as L
    from types import SimpleNamespace
    resolved = json.loads(json.dumps(resolve(step)))
    sha = R.pin(config_path(step), resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    _committed(SOURCES)
    out = out_dir(step)
    if (out / 'charge.json').exists():
        raise ValueError(f'Step {step} has already run ({out})')
    _check_no_isaac()
    S5P._set_priority()
    R.write_resolved(out, resolved)
    reference = sumo_reference()
    rows = resolved['order'] if step == 'drives' else [resolved['row']]
    estimate = DRIVE_ESTIMATE_S if step == 'drives' else RENDER_ESTIMATE_S
    results, longest, most, stopped = {}, None, 0, None
    with R.session(resolved, sha, out, phase=PHASE, decision_allowance=DECISION_ALLOWANCE) as session:
        session.segment.update(physics_step=step, v15_work=['evaluation', 'physics'], training_episodes=0,
                               render_hz=resolved['render_hz'])
        for row in rows:
            sumo_decisions = resolved['sumo'][str(row)]['decisions']
            _fits(session, max(estimate, longest or 0.), max(sumo_decisions, most))
            _check_no_isaac()
            name = f'row{row:02d}'
            drive_out = out / name
            drive_out.mkdir(parents=True)
            started = time.monotonic()
            physical = server = record = failure = None
            try:
                physical = _remote(row, drive_out, resolved['render_hz'])
                record = drive(row, drive_out, physical, run_name=f'physics-v01-{step}-{name}')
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
                results[row] = dict(row=row, direction=direction(row), driver=DRIVER, failure=failure,
                                    seconds=seconds, physics=physics)
            else:
                most = max(most, int(record['decisions']))
                session.add_batch(SimpleNamespace(charged_decisions=record['decisions'], canary_decisions=0,
                                                  simulated_tasks=1, canary=None, worker_seconds=seconds,
                                                  simulated_seconds=record['simulated_seconds']))
                results[row] = dict(compare(row, drive_out, record, physics, reference), seconds=seconds,
                                    failure=failure)
            summary = dict(results[row], schema=SCHEMA + '_drive', motion=MOTION, charged=True,
                           render_hz=resolved['render_hz'], controller=CONTROLLER)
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
            if collided(results[row]):
                stopped = f'{name}: a collision in physics; the run stops'
                break
        session.segment.update(stopped=stopped)
    segment = session.segment
    S5P._write(out, 'charge.json', {k: segment.get(k) for k in (
        'status', 'charged_seconds', 'clock_seconds', 'decisions', 'evaluation_episodes', 'worker_seconds',
        'simulated_seconds', 'expected_decisions', 'started_at_unix', 'config_sha256', 'estimated_charges', 'stopped')})
    return dict(step=step, stopped=stopped, charge=json.loads((out / 'charge.json').read_text()),
                rows={r: _rank(d) for r, d in results.items()})


def run(step):
    if step == 'sumo':
        return run_sumo()
    return _physics_steps(step)


# --------------------------------------------------------------------------- the film and the report

def film():
    """The rendered drive's film: the 3D frames with the speed graph and the commanded vs measured acceleration strip
    (scripts/compose_highway_flow_3d_graph.py; no simulation)."""
    from traffic.physics_link import canonical_checkout
    resolved = json.loads((out_dir('render') / 'resolved-config.json').read_text(encoding='utf-8'))
    row = resolved['row']
    drive_out = out_dir('render') / f'row{row:02d}'
    summary = json.loads((drive_out / 'summary.json').read_text(encoding='utf-8'))
    physics = summary['sides']['physics']
    video_summary = drive_out / 'video-summary.json'
    video_summary.write_text(json.dumps(dict(stable_merge=physics['stable_merge'],
                                             source='summary.json, physics side (episode report)'), indent=1),
                             encoding='utf-8')
    title = (f'PHYSICS (Isaac Sim PhysX, controller C2): expert v12, development row {row} ({direction(row)} '
             f'{"Adams" if row in SOUTHBOUND else "Pasadena"} merge); other cars SUMO')
    # one camera pose per frame, from the physics log, as scripts/record_highway_flow_v14_physics.py writes them
    log = json.loads((drive_out / 'isaac/physics-log.json').read_text(encoding='utf-8'))
    poses = [dict(time=f['time'], frame=f['file'], camera=f.get('camera')) for f in log.get('frames', [])]
    if not poses:
        raise StopAndAsk('The rendered drive logged no frames: nothing to film')
    (drive_out / 'isaac/camera-poses.json').write_text(json.dumps(poses, indent=1), encoding='utf-8')
    ffmpeg = canonical_checkout() / 'outputs/sumo_recordings/encoder/ffmpeg.exe'
    command = [sys.executable, str(ROOT / 'scripts/compose_highway_flow_3d_graph.py'), str(drive_out / 'isaac'),
               str(ROOT / physics['directory']), '--car', 'agent_0', '--title', title, '--summary', str(video_summary),
               '--ffmpeg', str(ffmpeg), '--output', str(drive_out / 'physics-with-graph'),
               '--physics-log', str(drive_out / 'isaac/physics-log.json')]
    subprocess.run(command, cwd=ROOT, check=True)
    return drive_out / 'physics-with-graph'


def report():
    reference = json.loads((out_dir('sumo') / 'reference.json').read_text(encoding='utf-8'))['rows']
    sumo = {int(r): dict(recorded=t['recorded']['passed'], rebaselined=t['rebaselined']['passed'])
            for r, t in reference.items()}
    drives = drive_results()
    verdict = reading(sumo, drives)
    render = None
    if (out_dir('render') / 'resolved-config.json').is_file():
        row = json.loads((out_dir('render') / 'resolved-config.json').read_text())['row']
        path = out_dir('render') / f'row{row:02d}' / 'summary.json'
        render = json.loads(path.read_text(encoding='utf-8')) if path.is_file() else None
    charges = {s: json.loads((out_dir(s) / 'charge.json').read_text()) for s in STEPS
               if (out_dir(s) / 'charge.json').is_file()}
    result = dict(schema=SCHEMA + '_report', motion=MOTION, driver=DRIVER, controller=CONTROLLER, reading=verdict,
                  sumo=reference, drives={str(r): d for r, d in drives.items()}, render=render, charges=charges,
                  charged_seconds=round(sum(c.get('charged_seconds') or 0. for c in charges.values()), 1),
                  held_out='none: development rows only')
    S5P._write(OUT, 'report.json', result)
    return result


EVIDENCE = ROOT / 'documentation/evidence/physics-v01/drives.json'


def evidence():
    """A compact record of Step 1 for the repository (outputs/ stays out of Git): the reading, each row's gates on both
    sides, its flags, jerk, spawn and seconds, the rendered drive and the charges."""
    result = report()
    gates = lambda side: {g: dict(passed=side[g]['passed'], failures=side[g]['failures'])
                          for g in ('recorded', 'rebaselined')}
    rows = {}
    for row in ROWS:
        d = result['drives'].get(str(row))
        sumo = result['sumo'][str(row)]
        item = dict(direction=direction(row), sumo=gates(sumo))
        if d:
            physics = d['sides']['physics']
            item.update(physics=gates(physics), collisions=physics['collisions'],
                        flags=d['metrics']['flags'], intervention_fraction=round(d['metrics']['intervention_fraction'], 4),
                        stable_merge_window=d['metrics']['stable_merge_window'].get('agent_0'),
                        flags_at_breaks=d['flags_at_breaks'], peak_abs_jerk=round(d['metrics']['peak_abs_jerk'], 3),
                        acceleration_error=d['physics'].get('acceleration_error'),
                        wheels_off_ground_decisions=d['physics'].get('wheels_off_ground_decisions'),
                        max_abs_pitch_rad=d['physics'].get('max_abs_pitch_rad'),
                        spawn=d.get('spawn'), seconds=round(d['seconds'], 1), decisions=physics['decisions'],
                        sumo_decisions=sumo['decisions'])
        else:
            item['physics'] = 'not driven: the stop rule ended the step before this row'
        rows[str(row)] = item
    render = result['render']
    out = dict(schema=SCHEMA + '_evidence', motion=MOTION, driver=DRIVER, controller=CONTROLLER,
               reading={k: result['reading'][k] for k in ('headline', 'matches', 'physics_only_rows', 'road_rows',
                                                           'next_step', 'spawn_fix')},
               causes={r: {k: v.get(k) for k in ('status', 'cause', 'window_flags', 'window_flags_at_slope_change')}
                       for r, v in result['reading']['per_row'].items()},
               rows=rows,
               render=None if render is None else dict(
                   row=render['row'], physics=gates(render['sides']['physics']), flags=render['metrics']['flags'],
                   decisions=render['sides']['physics']['decisions'], seconds=round(render['seconds'], 1),
                   film=f"outputs/physics-v01/render/row{render['row']:02d}/physics-with-graph/physics-with-graph.mp4 "
                        '(not in Git)'),
               charges={s: dict(charged_seconds=round(c['charged_seconds'], 1), status=c['status'],
                                stopped=c.get('stopped') or c.get('failure'))
                        for s, c in result['charges'].items()},
               charged_seconds=result['charged_seconds'], phase=PHASE, phase_cap_seconds=PHASE_CAP,
               held_out=result['held_out'])
    EVIDENCE.parent.mkdir(parents=True, exist_ok=True)
    EVIDENCE.write_text(json.dumps(out, indent=1, default=str) + '\n', encoding='utf-8')
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('ideal', 'resolve', 'run', 'film', 'report', 'evidence'))
    parser.add_argument('target', nargs='?')
    args = parser.parse_args(argv)
    if args.command == 'ideal':
        row = int(args.target)
        out, result = ideal(row)
        print(json.dumps(dict(output=str(out.relative_to(ROOT)), elapsed_seconds=round(result['elapsed_seconds'], 1),
                              physics={k: result['physics'][k] for k in ('recorded', 'rebaselined', 'decisions',
                                                                          'events')}), indent=1, default=str))
    elif args.command == 'resolve':
        resolved = resolve(args.target)
        R.check_limits(resolved)
        form = R.write_slim(config_path(args.target), resolved)
        print(json.dumps(dict(config=config_path(args.target).relative_to(ROOT).as_posix(),
                              resolved_sha256=form['resolved_sha256'], charge=resolved['charge']), indent=1, default=str))
    elif args.command == 'run':
        print(json.dumps(run(args.target), indent=1, default=str))
    elif args.command == 'film':
        print(film())
    elif args.command == 'evidence':
        out = evidence()
        print(json.dumps(dict(reading=out['reading'], charges=out['charges'], charged_seconds=out['charged_seconds'],
                              render=out['render']), indent=1, default=str))
    else:
        result = report()
        print(json.dumps(dict(reading=result['reading'], charged_seconds=result['charged_seconds']), indent=1,
                         default=str))
    return 0


if __name__ == '__main__':
    sys.exit(main())

"""Decision v17-8: the stronger car's code check (traffic/v17_strong_car.py), before the charged search.

Uncharged and outside the ledger, as v13's and A2's code checks were: this process runs one SUMO episode at a time on
the pool's own code (experiments/v15_pool._execute, set up as a worker), with start and done lines in the coordination
master. Its rows are outside Phase B's 13, so the search's rows stay unseen, plus the pool's parity row:
- expert v3 on development row 52 (experiments/v16_benchmark.PARITY_ROW), no car made stronger: its report and trace
  hashes must equal Phase 2 run 3's, so the new hooks change nothing while no car is stronger;
- study row 10 (Pasadena northbound, 1 of 16 cars ours; it passes under option 1): candidate 1 ("go now") for agent_0
  with today's car and with the stronger car, and the stronger car again from a fresh driver and environment;
- study row 0 (the I-110 lane drop; it passes): candidate 1 for agent_0 with today's car and with the stronger car.
Checks, each recorded (all must hold before the search runs):
- parity: the hashes above;
- off: today's car's runs have no v17_strong_car in their reports;
- on: the stronger runs have it, for agent_0, from the branch time in the driver's records;
- prefix: before that time the stronger run's trace lines and expert records equal today's car's. On row 10 the
  branch time is the car's first decision, so there is nothing before it; row 0's branch comes later and must have a
  prefix to compare (the first version of this check ran row 10 only and could not show it);
- engaged: after it the car asks for and is given more than 2.0 m/s^2, never more than 3.0 or its ceiling, and SUMO
  carries each such command out within 0.05 m/s^2 (no 'native_realization_unattributed');
- ceiling: the stronger ceiling the driver used at each decision equals the ceiling the environment applied;
- others: every other car of ours keeps a ceiling and a request of at most 2.0 m/s^2 (row 0 has several);
- repeat: the second stronger run of row 10 has the first one's trace hash.

usage: python experiments/v17_strong_check.py
writes outputs/highway-merge-v17/strong/check/ and documentation/evidence/v17-merge/strong/code-check.json
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v16_benchmark as B              # noqa: E402
from experiments import v16_pool as V                   # noqa: E402
from experiments import v17_branch as BR                # noqa: E402
from experiments import v17_strong as ST                # noqa: E402
from traffic import v17_strong_car as S                 # noqa: E402

P = V.P
SCHEMA = 'highway_merge_v17_strong_check_v01'
OUT = ST.OUT_ROOT / 'check'
EVIDENCE = ST.EVIDENCE / 'code-check.json'
YIELD_ROW, I110_ROW, SUBJECT, CANDIDATE = 10, 0, 'agent_0', 1
RUNS = (  # (name, row set, row, driver, attempt)
    ('parity', B.DEV, B.PARITY_ROW, B.EXPERT_V3, 'first'),
    ('yield_today', V.STUDY_ROW_SET, YIELD_ROW, BR.driver_id(SUBJECT, CANDIDATE), 'first'),
    ('yield_strong', V.STUDY_ROW_SET, YIELD_ROW, BR.driver_id(SUBJECT, CANDIDATE, strong=True), 'first'),
    ('yield_strong_again', V.STUDY_ROW_SET, YIELD_ROW, BR.driver_id(SUBJECT, CANDIDATE, strong=True), 'repeat'),
    ('i110_today', V.STUDY_ROW_SET, I110_ROW, BR.driver_id(SUBJECT, CANDIDATE), 'first'),
    ('i110_strong', V.STUDY_ROW_SET, I110_ROW, BR.driver_id(SUBJECT, CANDIDATE, strong=True), 'first'),
)


def ceilings_match(directory, agent):
    """(decisions compared, worst |driver's stronger ceiling - the environment's ceiling|) after the branch time."""
    lines = {round(x['time'], 3): x for x in ST.journal(directory)}
    worst, compared = 0., 0
    for record in ST.expert_records(directory):
        strong = (record.get('branch') or {}).get('strong')
        if record['agent'] != agent or strong is None:
            continue
        line = lines.get(round(record['t'] + .1, 3))
        info = (line or {}).get('agents', {}).get(agent)
        if info is None:
            continue
        compared += 1
        worst = max(worst, abs(strong['ceiling'] - info['feasible_acceleration_ceiling']))
    return compared, worst


def strong_checks(directory, agent):
    mine = ST.strong_record(directory)
    branch = [x['branch'] for x in ST.expert_records(directory) if x['agent'] == agent and 'branch' in x]
    t0 = None if mine is None else mine['from_s']
    drove = ST.drive(directory, agent)
    compared, worst = ceilings_match(directory, agent)
    over = []
    for line in ST.journal(directory):
        info = line['agents'].get(agent)
        if info and 'v17_strong_car' in info:
            if info['applied_acceleration'] > min(S.TOP_M_S2, info['feasible_acceleration_ceiling']) + 1e-9:
                over.append(line['time'])
    return dict(
        on=bool(mine and mine['agent'] == agent and branch and abs(branch[0]['t0'] - t0) < 1e-6),
        t0=t0, record=mine, drive=drove,
        engaged=bool(mine and mine['requested_above_2'] and drove['applied_above_2']
                     and drove['worst_tracking_above_2_m_s2'] <= ST.TRACKING_M_S2
                     and not drove['native_changes_above_2'] and mine['max_applied_m_s2'] <= S.TOP_M_S2 + 1e-9
                     and not over),
        applied_over_ceiling=over,
        ceiling=dict(compared=compared, worst_m_s2=round(worst, 6), equal=compared > 0 and worst <= 1e-4),
        others=bool(drove['others_max_ceiling_m_s2'] is None or (drove['others_max_ceiling_m_s2'] <= 2. + 1e-9
                                                                 and drove['others_max_request_m_s2'] <= 2. + 1e-9)))


def main():
    if OUT.exists():
        raise FileExistsError(f'{OUT} exists: the check runs once')
    OUT.mkdir(parents=True)
    P._worker_setup('libsumo', B.ROUND_INDEX, OUT / 'policies')
    P._W['worker'] = 'v17-8-check'
    if P.set_priority(B.PRIORITY) != B.PRIORITY:
        raise RuntimeError(f'The check does not run at {B.PRIORITY} priority')
    records, started = {}, time.perf_counter()
    for name, row_set, row, driver, attempt in RUNS:
        record = P._execute(P.Task(row_set, row, driver, run='v17-8-check'), attempt, OUT)
        records[name] = record
        print(json.dumps(dict(run=name, row=row, driver=driver, seconds=round(record['seconds'], 1),
                              passed=record['passed'], trace_sha=record['trace_sha'][:12])), flush=True)
    seconds = time.perf_counter() - started
    want = B._baseline_records()[B.PARITY_ROW]
    d = {name: Path(r['directory']) for name, r in records.items()}
    today = [ST.strong_record(d['yield_today']), ST.strong_record(d['i110_today'])]
    yield_strong, i110 = strong_checks(d['yield_strong'], SUBJECT), strong_checks(d['i110_strong'], SUBJECT)
    same = ST.prefix(d['yield_strong'], d['yield_today'], yield_strong['t0']) if yield_strong['t0'] else None
    same_i110 = ST.prefix(d['i110_strong'], d['i110_today'], i110['t0']) if i110['t0'] else None
    checks = dict(
        parity=(records['parity']['report_sha'], records['parity']['trace_sha']) == (want['report_sha'],
                                                                                    want['trace_sha']),
        off=today == [None, None],
        on=yield_strong['on'] and i110['on'],
        prefix=bool(same and same['equal'] and same_i110 and same_i110['equal'] and same_i110['trace_lines'] > 0
                    and same_i110['expert_records'] > 0),
        engaged=yield_strong['engaged'] and i110['engaged'],
        ceiling=yield_strong['ceiling']['equal'] and i110['ceiling']['equal'],
        others=i110['others'] and yield_strong['others'],
        repeat=records['yield_strong_again']['trace_sha'] == records['yield_strong']['trace_sha'])
    result = dict(schema=SCHEMA, decision='v17-8', simulator='SUMO (libsumo); no physics',
                  charged=False, ledger='outside the ledger (a code check, as v13\'s and A2\'s)',
                  seconds=round(seconds, 1), checks=checks, passed=all(checks.values()),
                  runs={name: dict(row=r['fields']['row'], row_set=r['fields']['row_set'], driver=r['fields']['driver'],
                                   seconds=round(r['seconds'], 1), decisions=r['decisions'], passed=r['passed'],
                                   failures=r['failures'], report_sha=r['report_sha'], trace_sha=r['trace_sha'])
                        for name, r in records.items()},
                  parity_recorded=dict(report_sha=want['report_sha'], trace_sha=want['trace_sha'], source=B.BASELINE),
                  yield_row=dict(strong=yield_strong, prefix=same), i110_row=dict(strong=i110, prefix=same_i110))
    EVIDENCE.parent.mkdir(parents=True, exist_ok=True)
    EVIDENCE.write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    print(json.dumps(dict(passed=result['passed'], checks=checks, seconds=result['seconds']), indent=1))
    return result


if __name__ == '__main__':
    main()

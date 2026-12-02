"""Decision v17-10 (the user's "allow passing on the right", December 2, 2026): the code checks of the
'idm-overtake-right' variant (experiments/v15_pool.SUMO_OPTIONS: SUMO started with --lanechange.overtake-right true),
before any charged run.

Uncharged and outside the ledger, as v13's, A2's and v17-8's code checks were: this process runs one SUMO episode at a
time on the pool's own code (experiments/v15_pool._execute, set up as a worker), with start and done lines in the
coordination master. No study merge row runs here. Each check runs the pool's parity row (expert v3 on development
row 52, recorded background 'idm') and expert v11 on its rows, each 'off' (background 'idm') and 'on' (background
'idm-overtake-right'), and the first row 'on' again.

- Check 'a': study row 3 ('v05-validation-i110-following': the I-110 road and its background traffic, outside the
  240 merge rows). Run first. Its band check failed: that row has 7 background cars and none brakes below -3 m/s^2,
  off or on, so it can't show SUMO's rule.
- Check 'b', fixed after 'a' and before running it: development rows 0 and 14 (v15-development, the I-110 merge
  case; expert v11 failed both in dev-06 under the gate of the day). Their off runs must equal dev-06's.

A probe wraps the driver. At each decision it reads, and changes nothing: SUMO's value of the option
(simulation.getOption), and every background car's speed and acceleration from the environment's states
(environments/i110_merge_env.py refreshes them every step for every active vehicle).
Checks (all must hold before a charged run):
- parity: the parity row's hashes equal Phase 2 run 3's;
- off_reproduces: each off trace hash equals the recorded run's (study-01 for 'a', dev-06 for 'b');
- option: SUMO reads 'false' in every off run and 'true' in every on run;
- changes: each row's on trace differs from its off trace;
- band: SUMO's rule leaves a signature (documentation/evidence/v17-merge/braking-cause): background cars brake
  below -3 m/s^2 from 16.67-16.97 m/s, just above 60 km/h. The off runs must show it at least once in all, and the on
  runs less often in all;
- repeat: the repeated on run's trace hash equals the first on run's.

usage: python experiments/v17_overtake_right_check.py a|b
writes outputs/highway-merge-v17/overtake-right/check[-b]/ and
documentation/evidence/v17-merge/overtake-right/code-check[-b].json
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v16_benchmark as B              # noqa: E402
from experiments import v16_pool as V                   # noqa: E402
from experiments import v17_ceiling as C                # noqa: E402

P = V.P
SCHEMA = 'highway_merge_v17_overtake_right_check_v01'
BACKGROUND = 'idm-overtake-right'
OPTION = P.SUMO_OPTIONS[BACKGROUND][0].lstrip('-')
OUT_ROOT = ROOT / 'outputs/highway-merge-v17/overtake-right'
EVIDENCE_DIR = ROOT / 'documentation/evidence/v17-merge/overtake-right'
HARD_M_S2 = -3.                 # the nearby-braking check's line
BAND_M_S = (16.67, 16.97)       # where 33 of 37 hard drops started on the six I-110 rows (decision v17-9)
DEV_06 = ROOT / 'outputs/highway-merge-v16/benchmark/dev-06'
CHECKS = {
    'a': dict(out='check', evidence='code-check.json', row_set=V.STUDY_ROW_SET, rows=(3,),
              case='v05-validation-i110-following', recorded=C.STUDY_RUN),
    'b': dict(out='check-b', evidence='code-check-b.json', row_set=B.DEV, rows=(0, 14),
              case='v05-validation-i110-merge', recorded=DEV_06),
}


def runs(check):
    """(name, row set, row, driver, background, attempt) of a check, in the order they run."""
    spec = CHECKS[check]
    out = [('parity', B.DEV, B.PARITY_ROW, B.EXPERT_V3, 'idm', 'first')]
    for i, row in enumerate(spec['rows']):
        suffix = '' if len(spec['rows']) == 1 else f'_{row}'
        out.append((f'off{suffix}', spec['row_set'], row, V.V11, 'idm', 'first'))
        out.append((f'on{suffix}', spec['row_set'], row, V.V11, BACKGROUND, 'first'))
        if i == 0:
            out.append((f'on{suffix}_again', spec['row_set'], row, V.V11, BACKGROUND, 'repeat'))
    return tuple(out)


class Probe:
    """The driver, unchanged, plus read-only samples of the live environment at each decision."""

    def __init__(self, actor):
        self.actor = actor
        self.option = None
        self.version = None
        self.samples = {}

    def act(self, local, deterministic=True):
        env = P._W.get('env')
        if env is not None and env.conn is not None:
            if self.option is None:
                self.option = env.conn.simulation.getOption(OPTION)
                self.version = list(env.conn.getVersion())
            t = round(env.conn.simulation.getTime(), 3)
            for vehicle, state in env.states.items():
                if vehicle.startswith('agent_') or vehicle == 'slow_leader':
                    continue
                self.samples.setdefault(vehicle, []).append((t, state['speed'], state['acceleration']))
        return self.actor.act(local, deterministic)

    def __getattr__(self, name):
        return getattr(self.actor, name)


def hard_starts(samples):
    """Each background car's hard-braking episodes: the first sample below HARD_M_S2 after one at or above it, with
    the speed of the sample before (the speed it braked from)."""
    out = []
    for vehicle, rows in samples.items():
        for (t0, v0, a0), (t1, v1, a1) in zip(rows, rows[1:]):
            if a1 < HARD_M_S2 <= a0:
                out.append(dict(vehicle=vehicle, t=t1, from_m_s=round(v0, 3), acceleration=round(a1, 3)))
    return sorted(out, key=lambda x: (x['t'], x['vehicle']))


def in_band(starts):
    return [s for s in starts if BAND_M_S[0] <= s['from_m_s'] <= BAND_M_S[1]]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('check', choices=sorted(CHECKS))
    check = parser.parse_args(argv).check
    spec = CHECKS[check]
    out, evidence = OUT_ROOT / spec['out'], EVIDENCE_DIR / spec['evidence']
    if out.exists():
        raise FileExistsError(f'{out} exists: the check runs once')
    out.mkdir(parents=True)
    P._worker_setup('libsumo', B.ROUND_INDEX, out / 'policies')
    P._W['worker'] = f'v17-10-check-{check}'
    if P.set_priority(B.PRIORITY) != B.PRIORITY:
        raise RuntimeError(f'The check does not run at {B.PRIORITY} priority')
    original = P._driver
    probes, records, started = {}, {}, time.perf_counter()
    try:
        for name, row_set, row, driver, background, attempt in runs(check):
            def probed(d, task=None, key=None, name=name):
                probes[name] = Probe(original(d, task, key))
                return probes[name]
            P._driver = probed
            record = P._execute(P.Task(row_set, row, driver, background=background, run=f'v17-10-check-{check}'),
                                attempt, out)
            records[name] = record
            print(json.dumps(dict(run=name, row=row, driver=driver, background=background,
                                  seconds=round(record['seconds'], 1), passed=record['passed'],
                                  option=probes[name].option, trace_sha=record['trace_sha'][:12])), flush=True)
    finally:
        P._driver = original
    seconds = time.perf_counter() - started
    want = B._baseline_records()[B.PARITY_ROW]
    recorded = C._first(spec['recorded'], V.V11, row_set=spec['row_set'])
    rows = {}
    for name, row_set, row, driver, background, attempt in runs(check):
        if name == 'parity':
            continue
        if records[name]['fields']['case'] != spec['case']:
            raise ValueError(f'Row {row} of {row_set} is not {spec["case"]}')
        rows.setdefault(row, {})[name] = records[name]
    offs = [n for n in records if n.startswith('off')]
    ons = [n for n in records if n.startswith('on') and not n.endswith('_again')]
    again = next(n for n in records if n.endswith('_again'))
    starts = {name: hard_starts(probes[name].samples) for name in records if name != 'parity'}
    band = {name: in_band(s) for name, s in starts.items()}
    checks = dict(
        parity=(records['parity']['report_sha'], records['parity']['trace_sha']) == (want['report_sha'],
                                                                                    want['trace_sha']),
        off_reproduces=all(records[n]['trace_sha'] == recorded[(V.V11, records[n]['fields']['row'])]['trace_sha']
                           for n in offs),
        option=(all(probes[n].option == 'false' for n in offs)
                and all(probes[n].option == 'true' for n in ons + [again])),
        changes=all(records[on]['trace_sha'] != records[off]['trace_sha'] for off, on in zip(offs, ons)),
        band=sum(len(band[n]) for n in offs) >= 1 and sum(len(band[n]) for n in ons) < sum(len(band[n]) for n in offs),
        repeat=records[again]['trace_sha'] == records[ons[0]]['trace_sha'])
    result = dict(schema=SCHEMA, decision='v17-10', check=check, simulator='SUMO (libsumo); no physics',
                  sumo_version=probes[ons[0]].version, option=list(P.SUMO_OPTIONS[BACKGROUND]),
                  charged=False, ledger='outside the ledger (a code check, as v13\'s, A2\'s and v17-8\'s)',
                  seconds=round(seconds, 1), checks=checks, passed=all(checks.values()),
                  runs={name: dict(row=r['fields']['row'], row_set=r['fields']['row_set'], case=r['fields']['case'],
                                   driver=r['fields']['driver'], background=r['fields']['background'],
                                   seconds=round(r['seconds'], 1), decisions=r['decisions'], passed=r['passed'],
                                   failures=r['failures'], events={k: v for k, v in r['events'].items() if v},
                                   report_sha=r['report_sha'], trace_sha=r['trace_sha'],
                                   sumo_option=probes[name].option if name in probes else None)
                        for name, r in records.items()},
                  parity_recorded=dict(report_sha=want['report_sha'], trace_sha=want['trace_sha'], source=B.BASELINE),
                  recorded=dict(rows=list(spec['rows']), row_set=spec['row_set'], case=spec['case'],
                                trace_sha={str(r): recorded[(V.V11, r)]['trace_sha'] for r in spec['rows']},
                                source=Path(spec['recorded']).relative_to(ROOT).as_posix()),
                  background_hard_braking={name: dict(starts=len(s), in_band=len(band[name]),
                                                      cars=len(probes[name].samples), band_m_s=list(BAND_M_S),
                                                      line_m_s2=HARD_M_S2, band_starts=band[name],
                                                      all_starts=s) for name, s in starts.items()})
    evidence.parent.mkdir(parents=True, exist_ok=True)
    evidence.write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    print(json.dumps(dict(passed=result['passed'], checks=checks, seconds=result['seconds'],
                          hard_braking={k: (v['cars'], v['starts'], v['in_band']) for k, v in
                                        result['background_hard_braking'].items()}), indent=1))
    return result


if __name__ == '__main__':
    main()

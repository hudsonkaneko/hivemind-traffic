"""Plan v17 Phase B (the ceiling search): collect the evidence from the saved runs, offline.

Reads outputs/highway-merge-v17/ceiling/{b-checks,b-search,b-fix} (not in Git) and writes, beside this file:
- reports/<step>-report.json: each step's report as experiments/v17_ceiling.py wrote it (b-fix's rows are the merged
  results of all three steps: a later step's run of a row replaces the earlier one);
- snapshots/row-<n>.json: every car within 300 m at the branch time, one per Phase B row (from the row's first
  candidate run; v12 drives every car until then, so every candidate of a row starts from the same state);
- braking-subject.jsonl: A1's log lines (experiments' neighbour-braking.jsonl, nearby braking below -3 m/s^2) for
  the subject car of every merged search run, with the row, candidate and step. b-checks' runs have no log: it
  was in a file the pool doesn't build then (README, "Corrections");
- row-106-c7.jsonl: a trace excerpt of the subject (agent_0), the car behind it (agent_1) and the helper (agent_6)
  in candidate 7's run of row 106 after the fix, and SUMO's two warnings of that run.

Nothing is simulated or charged and no gate or recorded verdict changes (decision v16-16).

usage, from the repository root: python documentation/evidence/v17-merge/ceiling/collect.py
"""
import json
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT))
from experiments import v17_ceiling as C          # noqa: E402

STEPS = ('b-checks', 'b-search', 'b-fix')
EXCERPT_AGENTS = ('agent_0', 'agent_1', 'agent_6')


def merged():
    """{(driver, row): (step, record)} over the search steps, a later step replacing an earlier run."""
    out = {}
    for step in C.SEARCH_STEPS:
        for key, record in C._first(C.out_dir(step)).items():
            out[key] = (step, record)
    return out


def candidate(driver):
    """'branch:v12/agent_0:c7:t0.1' -> (subject, 7); other drivers -> (None, None)."""
    if not driver.startswith('branch:v12/') or driver == 'branch:v12/none':
        return None, None
    subject, k = driver.split('/', 1)[1].split(':')[:2]
    return subject, int(k[1:])


def episode(record):
    return sorted(Path(record['directory']).glob('episode-*'))[0]


def main():
    (HERE / 'reports').mkdir(exist_ok=True)
    (HERE / 'snapshots').mkdir(exist_ok=True)
    for step in STEPS:
        shutil.copyfile(C.out_dir(step) / 'report.json', HERE / 'reports' / f'{step}-report.json')
    runs = merged()
    rows = sorted({row for driver, row in runs if candidate(driver)[0]})
    lines = []
    for (driver, row), (step, record) in sorted(runs.items(), key=lambda kv: (kv[0][1], candidate(kv[0][0])[1] or 0)):
        subject, k = candidate(driver)
        if subject is None:
            continue
        path = episode(record) / 'neighbour-braking.jsonl'
        if path.exists():
            for line in path.read_text(encoding='utf-8').splitlines():
                x = json.loads(line)
                if x['agent'] == subject:
                    lines.append(dict(row=row, candidate=k, step=step, **x))
    (HERE / 'braking-subject.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in lines), encoding='utf-8',
                                                newline='\n')
    for row in rows:
        first = min(((candidate(d)[1], s, r) for (d, rr), (s, r) in runs.items() if rr == row and candidate(d)[0]),
                    key=lambda x: x[0])
        snapshot = episode(first[2]) / 'branch-snapshot.json'
        data = dict(row=row, candidate=first[0], step=first[1], snapshot=json.loads(snapshot.read_text('utf-8')))
        (HERE / 'snapshots' / f'row-{row}.json').write_text(json.dumps(data, indent=1) + '\n', encoding='utf-8',
                                                             newline='\n')
    (step, record), = [v for (d, r), v in runs.items() if r == 106 and candidate(d)[1] == 7]
    folder = episode(record)
    excerpt = []
    for line in (folder / 'expert.jsonl').read_text(encoding='utf-8').splitlines():
        x = json.loads(line)
        t = x['t']
        if x['agent'] in EXCERPT_AGENTS and (round(t * 10) % 5 == 0 or t >= 9.5):
            branch = x.get('branch') or {}
            excerpt.append(dict(t=t, agent=x['agent'], v=x['v'], a=x['a'], lane=x['lane'], leaders=x.get('leaders'),
                                terms=x.get('terms'), piece=branch.get('piece'), phase=branch.get('phase'),
                                gap=branch.get('gap'), stop_m=branch.get('stop'), helper=x.get('branch_helper')))
    warnings = (folder / 'sumo-errors.log').read_text(encoding='utf-8').splitlines()
    (HERE / 'row-106-c7.jsonl').write_text(
        json.dumps(dict(step=step, sumo_warnings=warnings)) + '\n' + ''.join(json.dumps(x) + '\n' for x in excerpt),
        encoding='utf-8', newline='\n')
    print(f'{len(lines)} braking lines, {len(rows)} snapshots, {len(excerpt)} excerpt lines')


if __name__ == '__main__':
    main()

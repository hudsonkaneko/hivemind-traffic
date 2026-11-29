"""A what-if only: every v16 benchmark step re-graded offline with one proposed extra rule. Nothing is simulated, and
no gate, runner or result changes; the proposal needs the user's decision (plan v16, the Pasadena yield waits).

Proposed rule 'queued_rear_ineligible': at a yield entry, while the car is at most WAIT_M_S (3 m/s) fast, a decision
is not graded when the environment's gap plan takes as the gap's rear a car queued behind us on our own approach (a
ramp-flow native 'ramp_*', or a controlled car whose own entry is active from the same source lane). The plan comes
from traffic/highway_flow_context.merge_context, which takes the nearest car behind us on any lane, so the gate's road
target then cannot see the mainline car the driver must yield to. Everything else is v15_regrade's RULES, unchanged;
the speed condition keeps a car that drives through the entry graded (without it two passing cars would fail).

Usage: python experiments/v16_whatif_queued_rear.py [workers<=12] [out.json]; WAIT_M_S=inf drops the speed condition.
Writes documentation/evidence/v16-dataset/whatif_queued_rear.json by default (12 workers, below-normal priority).
Steps recorded after the study dataset (held-out-5) take each row's baseline from this re-grade without the rule
(v15's rules alone), or, for a row with no graded merging car, from the step's committed evidence.
"""
from __future__ import annotations

import csv
import gzip
import json
import os
import sys
from collections import Counter, defaultdict
from multiprocessing import Pool
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BENCH = ROOT / 'outputs/highway-merge-v16/benchmark'
DATA = ROOT / 'outputs/highway-merge-v16/dataset'


def _init():
    sys.path.insert(0, str(ROOT))
    try:
        import ctypes
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)  # below normal
    except Exception:
        pass


WAIT_M_S = float(os.environ.get('WAIT_M_S', '3'))     # only while the car is at most this fast (m/s)


def queued_rear(line, agent):
    """True when this decision's gap plan (at a yield entry) takes a car queued behind us on our approach as its rear."""
    entry = line['agents'][agent]
    pre = (entry.get('v04_reward_audit') or {}).get('pre_action') or {}
    if ((pre.get('ego_state') or {}).get('speed') or 0.) > WAIT_M_S:
        return False
    follow = (pre.get('target') or {}).get('follow_gate') or {}
    plan = pre.get('gap_plan') or {}
    if not follow.get('yield_entry') or plan.get('slot') != 'between' or not plan.get('rear_id'):
        return False
    rear = plan['rear_id']
    if rear.startswith('ramp_'):
        return True
    other = line['agents'].get(rear)
    if other is None:
        return False
    mine = (pre.get('context') or {}).get('entry') or {}
    theirs = (((other.get('v04_reward_audit') or {}).get('pre_action') or {}).get('context') or {}).get('entry') or {}
    return bool(theirs.get('entry_active') and theirs.get('source_lane') and
                theirs.get('source_lane') == mine.get('source_lane'))


def work(item):
    from experiments import v15_regrade as G
    step, rec = item
    d = BENCH / step / 'episodes' / rec['key'][:16] / 'first'
    report = json.loads((d / 'report.json').read_text(encoding='utf-8'))
    agents = report.get('quality_merges') or {}
    if not agents:
        return step, rec['fields']['row'], None, None, {}
    with gzip.open(sorted(d.glob('episode-*/actions.jsonl.gz'))[0], 'rt', encoding='utf-8') as h:
        lines = [json.loads(x) for x in h]
    base = G.read_steps(lines, agents)
    new = {a: [] for a in agents}
    dropped = Counter()
    for line in lines:
        for agent in agents:
            e = (line.get('agents') or {}).get(agent)
            s = G.step_of(e) if e else None
            if s is None:
                continue
            if s['eligible'] and queued_rear(line, agent):
                s = dict(s, eligible=False)
                dropped[agent] += 1
            new[agent].append(s)
    q0 = G.episode_quality(base, report, G.RULES)
    q1 = G.episode_quality(new, report, G.RULES)
    v0, v1 = G.verdict(report, q0), G.verdict(report, q1)
    cars = {a: (q0[a]['qualified'], q1[a]['qualified'], round(q0[a]['speed_match_fraction'], 3),
                round(q1[a]['speed_match_fraction'], 3), q1[a]['counted_samples'], q1[a]['samples'], dropped[a])
            for a in agents}
    return step, rec['fields']['row'], v0['passed'], v1['passed'], cars


def _evidence_verdicts(step):
    """{row: re-baselined verdict} from a step's committed evidence, for steps the study dataset doesn't hold (those
    after it). Used only for rows with no graded merging car, where no grading rule can change the verdict."""
    path = ROOT / 'documentation/evidence/v16-benchmark' / step / 'rows.json.gz'
    return {int(k): bool(v['rebaselined']) for k, v in json.loads(gzip.decompress(path.read_bytes())).items()}


def main():
    eps = {(e['step'], int(e['row'])): e for e in csv.DictReader(open(DATA / 'episodes.csv', encoding='utf-8'))}
    evidence = {}
    items = []
    for step in sorted(p.name for p in BENCH.iterdir() if (p / 'results.jsonl').exists()):
        resolved = json.loads((BENCH / step / 'resolved-config.json').read_text(encoding='utf-8'))
        found = {}
        for line in open(BENCH / step / 'results.jsonl', encoding='utf-8'):
            r = json.loads(line)
            if (r['attempt'] == 'first' and r['fields']['driver'] == resolved['driver']
                    and r['fields']['row_set'] == resolved['row_set']):
                found.setdefault(r['fields']['row'], r)           # as experiments/v16_dataset.py selects them
        items += [(step, found[r]) for r in sorted(found)]
    workers = min(12, int(sys.argv[1]) if len(sys.argv) > 1 else 12)
    with Pool(workers, initializer=_init) as pool:
        results = pool.map(work, items, chunksize=4)
    per_step = defaultdict(lambda: Counter())
    changed_cars = []
    for step, row, p0, p1, cars in results:
        e = eps.get((step, row))
        if e:
            base = e['rebaselined_pass'] == '1'
        elif p0 is not None:
            base = p0                    # a step after the dataset: v15's rules alone, re-graded here
        else:
            base = evidence.setdefault(step, _evidence_verdicts(step))[row]
        if p0 is not None and p0 != base:
            per_step[step]['parity_mismatch'] += 1
        p0 = base if p0 is None else p0
        p1 = base if p1 is None else p1
        per_step[step]['rows'] += 1
        per_step[step]['pass_before'] += p0
        per_step[step]['pass_after'] += p1
        per_step[step]['fail_to_pass'] += (not p0) and p1
        per_step[step]['pass_to_fail'] += p0 and (not p1)
        for a, (q0, q1, f0, f1, c, n, dr) in cars.items():
            if q0 != q1:
                changed_cars.append(dict(step=step, row=row, agent=a, before=q0, after=q1, match_before=f0,
                                         match_after=f1, counted=c, samples=n, dropped=dr,
                                         road=(e or {}).get('road'), driver=(e or {}).get('driver_version')))
            per_step[step]['cars_dropped_samples'] += bool(dr)
    rule = ' '.join(__doc__.split(chr(10) * 2)[1].split())        # the docstring's second paragraph
    out = dict(rule=rule, wait_m_s=WAIT_M_S, per_step={k: dict(v) for k, v in sorted(per_step.items())},
               changed_cars=changed_cars)
    fresh = ('dev-d-01', 'held-out-3', 'held-out-4', 'study-01')
    out['v11_fresh'] = dict(before=sum(per_step[s]['pass_before'] for s in fresh),
                            after=sum(per_step[s]['pass_after'] for s in fresh),
                            rows=sum(per_step[s]['rows'] for s in fresh))
    later = [s for s in ('held-out-5',) if s in per_step]          # never-tuned steps after the study dataset
    out['v11_fresh_all'] = dict(steps=[*fresh, *later],
                                before=sum(per_step[s]['pass_before'] for s in (*fresh, *later)),
                                after=sum(per_step[s]['pass_after'] for s in (*fresh, *later)),
                                rows=sum(per_step[s]['rows'] for s in (*fresh, *later)))
    path = Path(sys.argv[2]) if len(sys.argv) > 2 else ROOT / 'documentation/evidence/v16-dataset/whatif_queued_rear.json'
    path.write_text(json.dumps(out, indent=1), encoding='utf-8')
    for k, v in sorted(per_step.items()):
        print(k, dict(v))
    print('v11 fresh:', out['v11_fresh'])
    print('v11 fresh, all steps:', out['v11_fresh_all'])
    print('cars changed:', len(changed_cars), Counter((c['before'], c['after'], c['road']) for c in changed_cars))


if __name__ == '__main__':
    main()

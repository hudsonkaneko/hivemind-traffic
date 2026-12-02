"""Decision v17-8's evidence: the counts and motion the README quotes, from the search's report and traces.

All SUMO. Reads outputs/highway-merge-v17/strong/s-search/ (its report and episode traces) and Phase B's runs of the
same candidates (outputs/highway-merge-v17/ceiling/); changes neither. Writes motion.json here and copies the search's
report.json here. It raises if a count the README quotes differs from the report.

usage: python documentation/evidence/v17-merge/strong/collect.py
"""
from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_regrade as G     # noqa: E402
from experiments import v16_regrade as G16   # noqa: E402
from experiments import v17_ceiling as C     # noqa: E402
from experiments import v17_strong as ST     # noqa: E402

HERE = Path(__file__).resolve().parent
TRACED = ((304, 1), (220, 1), (276, 1), (112, 1))   # the runs whose motion the README describes
EXPECTED = dict(found=0, passing_strong=0, passing_phase_b=0, runs=68, failure_sets_changed=12,
                emergencies_gone=['276:c1', '276:c4', '276:c5', '304:c1', '304:c3', '304:c4', '304:c5'],
                emergencies_new=[], speed_match_up=18, speed_match_down=0, runs_above_2=36,
                rows_never_above_2=['266', '406'], prefix_equal=68, prefix_with_lines=35)


def counts(report):
    changed, gone, new, up, down, above = [], [], [], [], [], {}
    for row, entry in sorted(report['rows'].items(), key=lambda kv: int(kv[0])):
        for k, c in sorted(entry['candidates'].items(), key=lambda kv: int(kv[0])):
            tag = f'{row}:c{k}'
            if sorted(c['failures']) != sorted(c['phase_b']['failures']):
                changed.append(dict(run=tag, phase_b=c['phase_b']['failures'], strong=c['failures']))
            a, b = c['events'].get('emergencies', 0), c['phase_b']['events'].get('emergencies', 0)
            if b and not a:
                gone.append(tag)
            if a and not b:
                new.append(tag)
            sm, sm0 = c['speed_match'], c['phase_b']['speed_match']
            if sm is not None and sm0 is not None and abs(sm - sm0) > 1e-9:
                (up if sm > sm0 else down).append(dict(run=tag, phase_b=sm0, strong=sm))
            if c['drive']['applied_above_2']:
                above.setdefault(row, []).append(int(k))
    prefix = report['prefix']
    return dict(found=report['found_count'], passing_strong=report['passing_runs']['strong'],
                passing_phase_b=report['passing_runs']['phase_b'], runs=report['passing_runs']['runs'],
                failure_sets_changed=len(changed), failure_set_changes=changed, emergencies_gone=gone,
                emergencies_new=new, speed_match_up=len(up), speed_match_rises=up, speed_match_down=len(down),
                runs_above_2=sum(len(v) for v in above.values()), rows_above_2=above,
                rows_never_above_2=sorted(set(report['rows']) - set(above), key=int), prefix_equal=prefix['equal'],
                prefix_with_lines=sum(1 for v in prefix['per_run'].values() if v.get('trace_lines', 0) > 0))


def motion(directory, agent):
    """The subject's graded samples (option 1's band, every 0.5 s) joined with its trace line of the same step."""
    directory = Path(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    car = G16.episode_steps(directory, report, G16.WIDE_WAIT_M_S)[agent]
    idx = G.window(car)
    band = G.bands(car, G.RULES, first=idx[0])
    lines = {round(x['time'], 3): x['agents'].get(agent) for x in ST.journal(directory)}
    samples, crossing, last, previous = [], None, None, None
    for i in idx:
        s = car[i]
        entry = (s['follow'] or {}).get('yield_entry')
        if crossing is None and previous and not entry:
            crossing = dict(t=round(s['pre_time'], 1), speed_m_s=round(s['speed'], 2))
        previous = entry
        if last is not None and s['pre_time'] - last < .5 - 1e-6:
            continue
        last = s['pre_time']
        info = lines.get(round(s['pre_time'] + .1, 3)) or {}
        lo, hi = band[i] if band[i] is not None else (None, None)
        flag = None
        if lo is not None:
            flag = ('below' if s['speed'] < lo - G.TOLERANCE_M_S
                    else 'above' if s['speed'] > hi + G.TOLERANCE_M_S else None)
        samples.append(dict(t=round(s['pre_time'], 1), speed_m_s=round(s['speed'], 2),
                            band_m_s=None if lo is None else [round(lo, 2), round(hi, 2)], outside=flag,
                            before_line=bool(entry),
                            applied_m_s2=None if 'applied_acceleration' not in info
                            else round(info['applied_acceleration'], 2),
                            ceiling_m_s2=None if 'feasible_acceleration_ceiling' not in info
                            else round(info['feasible_acceleration_ceiling'], 2),
                            following_bound_m_s2=None if (info.get('acceleration_bounds') or {}).get('following') is None
                            else round(info['acceleration_bounds']['following'], 2)))
    return dict(crossing=crossing, samples=samples)


def main():
    out = ST.out_dir()
    report = json.loads((out / 'report.json').read_text(encoding='utf-8'))
    got = counts(report)
    wrong = {k: (v, got[k]) for k, v in EXPECTED.items() if got[k] != v}
    if wrong:
        raise ValueError(f'The README\'s counts differ from the report: {wrong}')
    resolved = json.loads((out / 'resolved-config.json').read_text(encoding='utf-8'))
    strong, plain = C._first(out), ST.phase_b()
    traced = {}
    for row, cand in TRACED:
        task = next(t for t in resolved['batches'][0]['tasks'] if t.get('row') == row and t.get('candidate') == cand
                    and not t.get('parity'))
        traced[f'{row}:c{cand}'] = dict(
            subject=task['subject'],
            strong=motion(strong[(task['driver'], row)]['directory'], task['subject']),
            phase_b=motion(plain[(task['phase_b'], row)]['directory'], task['subject']))
    result = dict(schema='highway_merge_v17_strong_evidence_v01', decision='v17-8',
                  simulator='SUMO (libsumo); no physics', source=str(out.relative_to(ROOT).as_posix()),
                  band=f'option 1: a sample is outside when the speed is more than {G.TOLERANCE_M_S} m/s under the '
                       'band\'s lower edge or over its upper edge (experiments/v15_regrade.speed_match)',
                  counts=got, traced=traced)
    (HERE / 'motion.json').write_text(json.dumps(result, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    shutil.copyfile(out / 'report.json', HERE / 'report.json')
    print(json.dumps({k: v for k, v in got.items() if not isinstance(v, (list, dict))}, indent=1))
    for key, t in traced.items():
        print(key, 'crossing strong', t['strong']['crossing'], 'phase B', t['phase_b']['crossing'])


if __name__ == '__main__':
    main()

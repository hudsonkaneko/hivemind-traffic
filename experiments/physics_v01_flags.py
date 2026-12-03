"""Physics plan v01, after P-2 ("Keep model, controller"): what each realization flag of the Step 1 physics drives
coincides with. Offline: it reads the saved drives in outputs/physics-v01/drives and simulates nothing.

A flag is a decision where |realized - applied acceleration| > 0.05 m/s^2. Here the realized acceleration is the
physics car's horizontal forward speed change over the 0.1 s decision, and the applied one is the command the
controller (C2) was given; the script checks both identities before using them.

Usage: python experiments/physics_v01_flags.py  (writes documentation/evidence/physics-v01/controller-flags.json)
"""
import gzip
import json
import math
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DRIVES = ROOT / 'outputs/physics-v01/drives'
EVIDENCE = ROOT / 'documentation/evidence/physics-v01'
OUT = EVIDENCE / 'controller-flags.json'
ROWS = dict(southbound=(11, 25, 39, 53, 67), northbound=(10, 24, 38))      # rows 52 and 66 were not driven
DT, TOL, SLOPE_CHANGE, WINDOW_S, MAX_FRACTION = .1, .05, .005, 8., .05
STEP, PITCH = .05, .005             # a command change (m/s^2) and a suspension-pitch change (rad) worth tagging
SPEED_KP = 6.                       # C2


def load(row, drives=DRIVES):
    d = Path(drives) / f'row{row}'
    phys = {round(r['time'], 1): r for r in
            json.loads((d / 'isaac/physics-log.json').read_text(encoding='utf-8'))['rows']}
    report = json.loads(next(d.glob('episodes/*/first/report.json')).read_text(encoding='utf-8'))
    start = (((report.get('stable_merge') or {}).get('per_agent') or {}).get('agent_0') or {}).get(
        'lateral_merge_complete_time_s')
    out = []
    with gzip.open(next(d.glob('episodes/*/first/episode-*/actions.jsonl.gz')), 'rt', encoding='utf-8') as h:
        for line in h:
            a = (json.loads(line).get('agents') or {}).get('agent_0')
            if not a or a['realized_acceleration'] is None:       # the route's last decision has none
                continue
            t = round(a['v04_reward_audit']['quality_sample']['time_s'], 1)
            p = phys.get(t)
            if p is None:
                continue
            out.append(dict(t=t, applied=a['applied_acceleration'], realized=a['realized_acceleration'],
                            flag=bool(a['native_realization_changed']), cmd=p['commanded_acceleration'],
                            meas=p['measured_acceleration'], v=p['speed'], sat=p['saturated_ticks'],
                            bias=p['bias_n'], grade=p['grade_used'],
                            span=p['grade_used_range'][1] - p['grade_used_range'][0], pitch=p['pitch_rad'],
                            jounce=p['jounce'], window=start is not None and start - 1e-9 <= t <= start + WINDOW_S + 1e-9))
    for k, x in enumerate(out):
        p = out[k - 1] if k else x
        th, thp = math.asin(x['grade']), math.asin(p['grade'])
        x.update(k=k, row=row, e=x['realized'] - x['applied'], step=x['cmd'] - p['cmd'], eprev=p['e'] if k else 0.,
                 dgrade=x['grade'] - p['grade'],
                 # horizontal speed is v cos(theta): over a vertical curve it changes by -v sin(theta) dtheta/dt
                 kin=-x['v'] * math.sin(.5 * (th + thp)) * (th - thp) / DT,
                 susp=x['pitch'] - th, dbias=(x['bias'] - p['bias']) / 1800.,
                 djounce=max(abs(a - b) for a, b in zip(x['jounce'], p['jounce'])))
        x['dsusp'] = x['susp'] - p['susp'] if k else 0.
    return dict(row=row, window_start=start, report_window=(report.get('stable_merge') or {}), decisions=out)


def tags(x):
    t = []
    if abs(x['step']) > STEP:
        t.append('command change')
    if x['span'] > SLOPE_CHANGE or abs(x['dgrade']) > SLOPE_CHANGE:
        t.append('slope change')
    if abs(x['dsusp']) > PITCH:
        t.append('suspension pitch')
    if abs(x['eprev']) > TOL:
        t.append('after a flag')
    if abs(x['dbias']) > .005:
        t.append('bias learning')
    return t


def r2(rows, keys):
    e = np.array([x['e'] for x in rows])
    X = np.column_stack([[x[k] for x in rows] for k in keys] + [np.ones(len(rows))])
    b, *_ = np.linalg.lstsq(X, e, rcond=None)
    return round(float(1 - (e - X @ b).var() / e.var()), 3), [round(float(v), 4) for v in b[:-1]]


def main():
    drives = {r: load(r) for rs in ROWS.values() for r in rs}
    every = [x for d in drives.values() for x in d['decisions']]
    checks = dict(
        decisions=len(every), flags=sum(x['flag'] for x in every),
        flag_is_error_over_tolerance=all(x['flag'] == (abs(x['e']) > TOL) for x in every),
        max_abs_realized_minus_physics_measured=float(max(abs(x['realized'] - x['meas']) for x in every)),
        max_abs_applied_minus_physics_commanded=float(max(abs(x['applied'] - x['cmd']) for x in every)))
    south = set(ROWS['southbound'])
    groups = dict(southbound_window=lambda x: x['row'] in south and x['window'],
                  southbound_route=lambda x: x['row'] in south,
                  northbound_route=lambda x: x['row'] not in south)
    tagged = {}
    for name, sel in groups.items():
        fl = [x for x in every if x['flag'] and sel(x)]
        c = Counter(t for x in fl for t in tags(x))
        tagged[name] = dict(flags=len(fl), decisions=sum(1 for x in every if sel(x)), tags=dict(c.most_common()),
                            untagged=sum(1 for x in fl if not tags(x)))
    med = lambda v: round(float(np.median(np.abs(v))), 4)
    sizes = {k: dict(flagged=med([x[k] for x in every if x['flag']]),
                     unflagged=med([x[k] for x in every if not x['flag']]))
             for k in ('e', 'kin', 'step', 'dsusp', 'djounce', 'dgrade')}
    use = [x for x in every if x['k'] >= 3 and x['v'] >= 1. and x['sat'] == 0]
    fits = {'+'.join(keys): dict(zip(('r2', 'coefficients'), r2(use, keys)))
            for keys in (['kin'], ['step'], ['dsusp'], ['dbias'], ['eprev'],
                         ['step', 'kin', 'dsusp', 'dgrade', 'dbias', 'eprev'])}
    e, p = np.array([x['e'] for x in use]), np.array([x['eprev'] for x in use])
    windows, sizing = {}, {}
    for r, d in drives.items():
        w = [x for x in d['decisions'] if x['window']]
        windows[r] = dict(decisions=len(w), flags=sum(x['flag'] for x in w),
                          passes=len(w) > 0 and sum(x['flag'] for x in w) <= MAX_FRACTION * len(w))
        if r in south:
            sizing[r] = {str(f): sum(abs(f * x['e']) > TOL for x in w) for f in (1., .75, .57, .5, .33)}
    sb_window = np.abs([x['e'] for x in every if x['row'] in south and x['window']])
    passthrough = {str(kp): round((1 - math.exp(-kp * DT)) / (kp * DT), 3) for kp in (6., 10., 15., 20., 30.)}
    result = dict(
        schema='physics-v01-controller-flags', offline=True, simulated=0, rows=ROWS,
        definition='flag: |realized - applied| > 0.05 m/s^2 per 0.1 s decision; realized is the physics car\'s '
                   'horizontal forward speed change over the decision, applied the command C2 was given',
        checks=checks, windows=windows, groups=tagged, median_abs=sizes, fits=fits,
        error_persistence=round(float(np.corrcoef(e, p)[0, 1]), 3),
        southbound_window_abs_error_percentiles={str(q): round(float(v), 3) for q, v in
                                                 zip((50, 90, 95, 99, 100), np.percentile(sb_window, [50, 90, 95, 99, 100]))},
        window_flags_if_every_error_were_scaled=sizing,
        steady_disturbance_passthrough_by_speed_kp=passthrough,
        notes=['tags overlap; a flag can carry several',
               'the scaling what-if multiplies every error by one factor: a sizing aid, not a prediction',
               'passthrough: the share of a steady disturbance that reaches the measured acceleration when the speed '
               'reference restarts from the measured speed each decision, (1 - exp(-kp T)) / (kp T), T = 0.1 s'])
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(result, indent=1) + '\n', encoding='utf-8')
    print(json.dumps(dict(checks=checks, windows=windows, groups=tagged, fits=fits, sizing=sizing,
                          persistence=result['error_persistence'], passthrough=passthrough), indent=1))


if __name__ == '__main__':
    main()

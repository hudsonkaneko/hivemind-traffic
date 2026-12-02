"""Decision v17-7 (all merges under the variant): collect the evidence from the saved run, offline.

Reads outputs/highway-merge-v17/variant/all-merges (expert v11 on the 240 study merge rows under the 'eidm-cah'
variant) and study-01 (the same driver and rows on the recorded IDM background). Neither is in Git. Writes, beside this
file:
- report.json: the run's report as experiments/v17_variant_all.py wrote it;
- compare.json:
  - every row whose verdict differs between the backgrounds, with the checks that changed, each judged car's window
    under both (decision v17-3's window_metrics: speed match, merge completion, nearby braking, stops, peak jerk,
    overrides, and A1's braking log under the variant), and the class plan v17's rule gives it. The judged cars are
    the cars whose verdict changed, or every graded car if none did. "The same moment": every judged car merges within
    2 s of its IDM time. Otherwise "the traffic differs";
  - every row that fails under either background: its failure modes under each (`failure_modes`), with the grade's
    failing cars and SUMO's emergency brakings;
  - every graded car of the 240 rows: its merge completion under both backgrounds (merge_shift_s, variant minus IDM),
    summarized by case.

Self-checks, which raise on failure:
- study-01 regraded here under option 1 gives baseline.json's verdict and failures on every merge row;
- the variant's grade here equals the run report's;
- every car's qualified flag here equals the grade's (experiments/v16_benchmark.grade_records under option 1), under
  both backgrounds.

Nothing is simulated or charged and no gate or recorded verdict changes (decision v16-16).

usage, from the repository root: python documentation/evidence/v17-merge/variant-all/collect.py
"""
import importlib.util
import json
import shutil
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT))
from experiments import v16_pool as V           # noqa: E402
from experiments import v17_ceiling as C        # noqa: E402
from experiments import v17_variant_all as A    # noqa: E402

NEAR_S = 2.          # "the same moment", as in decision v17-3's evidence
MODES = ('nearby braking below -3 m/s^2', 'speed match under 0.9', 'stop over 1 s', 'SUMO emergency braking',
         'other checks')
COVERED = ('rolling_merge_quality', 'native_emergency_or_missing_accounting')   # the verdict failures MODES name


def _variant_collect():
    """Decision v17-3's evidence script (documentation/evidence/v17-merge/variant/collect.py), for window_metrics."""
    spec = importlib.util.spec_from_file_location('v17_variant_collect', HERE.parent / 'variant' / 'collect.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


W = _variant_collect()


def merge_times(directory, graded):
    """{agent: merge completion time or None} for every car the grade's window covers in one run, each car's qualified
    flag checked against the grade's."""
    directory = Path(directory)
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    steps = W.G16.episode_steps(directory, report, W.G16.WIDE_WAIT_M_S)
    quality = W.G.episode_quality(steps, report, W.G.RULES)
    missing = sorted(set(graded['cars']) - set(steps))
    if missing:
        raise ValueError(f'{directory}: the grade lists {missing}, which have no graded merge here')
    out = {}
    for agent, car in steps.items():
        if quality[agent]['qualified'] == (agent in graded['cars']):
            raise ValueError(f'{directory}: {agent} qualified={quality[agent]["qualified"]} disagrees with the grade')
        out[agent] = next((s['t'] for s in car if s['completed']), None)
    return out


def failure_modes(graded, directory):
    """A failing row's modes, from the option-1 grade: a car whose graded window has a nearby car braking below
    -3 m/s^2, a speed match under 0.9, or a stop over 1 s (in the window or on the approach); SUMO's emergency braking;
    and any other failed check (a car that fails none of the first three, or a verdict failure they don't cover, such
    as the route, jerk or control gates)."""
    found = set()
    for car in graded['cars'].values():
        named = [car['neighbor_below_3'] > 0, car['speed_match'] < .9, car['stop_s'] > 1. or car['approach_stop_s'] > 1.]
        found.update(m for m, hit in zip(MODES, named) if hit)
        if not any(named):
            found.add(MODES[4])
    if C.gate_detail(directory)['native_emergencies']:
        found.add(MODES[3])
    if set(graded['failures']) - set(COVERED):
        found.add(MODES[4])
    return sorted(found, key=MODES.index)


def _summary(values):
    values = [abs(v) for v in values]
    if not values:
        return dict(cars=0)
    return dict(cars=len(values), median_abs_s=round(statistics.median(values), 1),
                within_2_s=sum(1 for v in values if v <= NEAR_S), largest_abs_s=round(max(values), 1))


def main():
    out = A.out_dir()
    shutil.copyfile(out / 'report.json', HERE / 'report.json')
    report = json.loads((out / 'report.json').read_text(encoding='utf-8'))
    data = A.baseline()
    study = C.study_records()
    idm_graded = {row: g for (driver, row), g in C.grade(C.STUDY_RUN).items() if driver == V.V11}
    var_records = C._first(out, V.V11)
    var_graded = {row: g for (driver, row), g in C.grade(out).items() if driver == V.V11}
    rows = A.merge_rows()
    for row in rows:
        want = data['per_row'][str(row)]
        if (idm_graded[row]['passed'], idm_graded[row]['failures']) != (want['option_1'], want['failures']):
            raise ValueError(f'Row {row}: study-01 regraded here differs from baseline.json')
        if var_graded[row]['passed'] != report['rows'][str(row)]['passed']['variant']:
            raise ValueError(f'Row {row}: the variant grade here differs from the run report')
    shifts, per_row_shift, checked = {}, {}, 0
    changed = {}
    for row in rows:
        case = data['per_row'][str(row)]['case']
        idm_dir, var_dir = study[row]['directory'], var_records[(V.V11, row)]['directory']
        t_idm, t_var = merge_times(idm_dir, idm_graded[row]), merge_times(var_dir, var_graded[row])
        checked += len(t_idm) + len(t_var)
        row_shift = {a: round(t_var[a] - t_idm[a], 1) for a in sorted(set(t_idm) & set(t_var))
                     if t_idm[a] is not None and t_var[a] is not None}
        per_row_shift[str(row)] = row_shift
        shifts.setdefault(case, []).extend(row_shift.values())
        passed = dict(idm=idm_graded[row]['passed'], variant=var_graded[row]['passed'])
        if passed['idm'] == passed['variant']:
            continue
        cars = {}
        for agent in sorted(set(t_idm) | set(t_var) | set(idm_graded[row]['cars']) | set(var_graded[row]['cars'])):
            idm = W.window_metrics(idm_dir, agent, idm_graded[row])
            var = W.window_metrics(var_dir, agent, var_graded[row])
            cars[agent] = dict(idm=idm, variant=var, merge_shift_s=W.shift(idm, var))
        flipped = sorted(a for a, c in cars.items() if c['idm'].get('qualified') != c['variant'].get('qualified'))
        judged = flipped or sorted(a for a, c in cars.items() if c['idm'].get('graded') or c['variant'].get('graded'))
        same = bool(judged) and all(cars[a]['merge_shift_s'] is not None and abs(cars[a]['merge_shift_s']) <= NEAR_S
                                    for a in judged)
        if same:
            kind = ('same moment: failed on IDM\'s braking' if passed['variant'] else
                    'same moment: fails on the variant\'s own driving')
        else:
            kind = 'the traffic differs'
        changed[str(row)] = dict(
            case=case, passed=passed, direction='passes only under the variant' if passed['variant'] else
            'fails only under the variant', kind=kind,
            failures=dict(idm=idm_graded[row]['failures'], variant=var_graded[row]['failures']),
            events=dict(idm=idm_graded[row]['events'], variant=var_graded[row]['events']),
            cars_whose_verdict_changed=flipped, judged_on=judged,
            merge_shift_s={a: cars[a]['merge_shift_s'] for a in judged}, cars=cars)
    by_kind = {}
    for row, v in changed.items():
        by_kind.setdefault(v['kind'], []).append(int(row))
    failing = {}
    for row in rows:
        entry = {}
        for name, graded, directory in (('idm', idm_graded[row], study[row]['directory']),
                                        ('variant', var_graded[row], var_records[(V.V11, row)]['directory'])):
            if not graded['passed']:
                entry[name] = dict(modes=failure_modes(graded, directory), failures=graded['failures'],
                                   cars=graded['cars'], native_emergencies=C.gate_detail(directory)['native_emergencies'])
        if entry:
            failing[str(row)] = dict(case=data['per_row'][str(row)]['case'], **entry)
    modes = {name: {m: sorted(int(r) for r, v in failing.items() if name in v and m in v[name]['modes'])
                    for m in MODES} for name in ('idm', 'variant')}
    summary = dict(
        passed=report['passed'], merge_rows=report['merge_rows'], net=report['net'], changed=report['changed'],
        reading=report['reading'], broken_by_the_variant=report['broken_by_the_variant'],
        passing_only_under_the_variant=report['passing_only_under_the_variant'],
        changed_by_kind={k: sorted(v) for k, v in sorted(by_kind.items())},
        failing_rows_by_mode=modes,
        per_case=report['per_case'], repeat=report['repeat'], collisions=report['collisions'],
        emergencies=report['emergencies'], rows_with_sumo_emergency_braking=report['rows_with_sumo_emergency_braking'],
        merge_shift=dict(all=_summary([s for v in shifts.values() for s in v]),
                         by_case={k: _summary(v) for k, v in sorted(shifts.items())}),
        cars_checked_against_the_grade=checked, charge=report['charge'])
    (HERE / 'compare.json').write_text(json.dumps(dict(summary=summary, changed=changed, failing=failing,
                                                       merge_shift_s=per_row_shift),
                                                  indent=1, sort_keys=True, default=sorted) + '\n', encoding='utf-8',
                                       newline='\n')
    print(json.dumps({k: v for k, v in summary.items() if k != 'per_case'}, indent=1))


if __name__ == '__main__':
    main()

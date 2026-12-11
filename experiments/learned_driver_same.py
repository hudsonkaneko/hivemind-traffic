"""Did two loop runs make the same decisions? (experiments/learned_driver_run.py `loop`; traffic/la_sandbox_fast.py)

    python experiments/learned_driver_same.py same REF_RUN OTHER_RUN [--no-log-ok] [--need-state]

REF_RUN and OTHER_RUN are run folders: names under outputs/learned-driver (speed/ref-400), or paths. Reads only.

A loop run repeats bit for bit: the same seed and options give the same files. So a speed option that changes no
decision is proved by one run with it off and one with it on. Compared, in this order:

- the per-car log (scene/scene-*/policy-cars.jsonl.gz): one row for each policy car at each step, row for row in
  order. For the first row that differs: its time, its car, the first field that differs and both values;
- traces.npz: the speed, acceleration and lane of EVERY car at every step;
- every car's final position and the environment's message counters, its random generator's state and what every
  inbox holds, in order (state.json, written with the run's `--state`). Without it in both runs these are NOT
  compared, and the tool says so; `--need-state` makes that a failure;
- result.json, summary.json and marks.jsonl apart from their timing fields, cars.csv, the log's summary, SUMO's own
  record of every lane change (lanechanges.xml), and handed.json when both runs have one.

Left out: timing (`TIMING`), the record of which fast pieces were on (`fast`), cost.json, samples.npz, and the
random name of the episode folder.

A run made with `--fast no-log` has no per-car log. The tool then says that the log is missing and that its rows
were not compared; it does not pass such a pair unless `--no-log-ok` is given (the verdict then rests on the other
files).

Prints the number of log rows compared and `same decisions: True` or `False`. Exit code 0 only for True. False
with `NOT PROVED` means that nothing compared differs but a part that has to be compared was not.
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'outputs/learned-driver'
TIMING = frozenset(('built_s', 'step_ms', 'step_ms_p95', 'step_ms_slowest', 'of_real_time', 'helpers_ms', 'decide_ms',
                    'env_ms', 'sumo_ms', 'wall_s'))
IGNORED = TIMING | {'fast'}


def folder(name):
    path = Path(name)
    if not path.is_dir() and (OUT / name).is_dir():
        path = OUT / name
    if not path.is_dir():
        raise SystemExit(f'No run folder {name} (looked under {OUT} too)')
    return path


def strip(value):
    """`value` without the fields that are allowed to differ."""
    if isinstance(value, dict):
        return {k: strip(v) for k, v in value.items() if k not in IGNORED}
    if isinstance(value, list):
        return [strip(v) for v in value]
    return value


def difference(a, b, path=''):
    """The first place two JSON values differ, as (path, a's value, b's value), or None. NaN equals NaN."""
    if isinstance(a, dict) and isinstance(b, dict):
        for key in a:
            if key not in b:
                return f'{path}/{key}', a[key], '(missing)'
        for key in b:
            if key not in a:
                return f'{path}/{key}', '(missing)', b[key]
        for key in a:
            found = difference(a[key], b[key], f'{path}/{key}')
            if found:
                return found
        return None
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return f'{path} (length)', len(a), len(b)
        for k, (x, y) in enumerate(zip(a, b)):
            found = difference(x, y, f'{path}/{k}')
            if found:
                return found
        return None
    if isinstance(a, float) and isinstance(b, float) and math.isnan(a) and math.isnan(b):
        return None
    if type(a) is not type(b) or a != b:
        return path, a, b
    return None


def short(value, most=160):
    text = json.dumps(value) if not isinstance(value, str) else value
    return text if len(text) <= most else text[:most] + '...'


def log_rows(run):
    """The per-car log's lines, or None when the run has no log file."""
    files = sorted((run / 'scene').glob('scene-*/policy-cars.jsonl.gz'))
    if not files:
        return None
    rows = []
    for path in files:
        with gzip.open(path, 'rt', encoding='utf-8') as f:
            rows.extend(f.read().splitlines())
    return rows


def first_row_difference(a, b):
    """(row number, time, car, field, a's value, b's value) of the first log row that differs."""
    for k, (p, q) in enumerate(zip(a, b)):
        if p != q:
            x, y = json.loads(p), json.loads(q)
            for field in list(x) + [f for f in y if f not in x]:
                if field not in x or field not in y or difference(x[field], y[field]):
                    return (k, x.get('t'), x.get('car') if x.get('car') == y.get('car')
                            else f"{x.get('car')} | {y.get('car')}", field, x.get(field, '(missing)'),
                            y.get(field, '(missing)'))
            return k, x.get('t'), x.get('car'), '(text only)', p, q
    return None


def fast_pieces(run):
    try:
        return (json.loads((run / 'result.json').read_text(encoding='utf-8')).get('fast') or {}).get('pieces') or []
    except (OSError, ValueError):
        return []


def same(ref, other, no_log_ok=False, need_state=False, say=print):
    """Compare two runs; returns True when they made the same decisions (module text)."""
    import numpy as np
    ref, other = folder(ref), folder(other)
    say(f'reference: {ref}   fast pieces: {fast_pieces(ref) or "none"}')
    say(f'other:     {other}   fast pieces: {fast_pieces(other) or "none"}')
    ok, left_out, unproved = True, [], []

    def part(name, equal, note=''):
        nonlocal ok
        ok = ok and bool(equal)
        say(f"  {'same  ' if equal else 'DIFFER'}  {name}{('  ' + note) if note else ''}")

    def load(run, name):
        path = run / name
        return json.loads(path.read_text(encoding='utf-8')) if path.exists() else None

    # 1. the per-car log, row for row
    logs = [log_rows(ref), log_rows(other)]
    compared = 0
    missing = [str(run) for run, rows in zip((ref, other), logs) if not rows]
    if missing and not all(rows is not None and not rows for rows in logs):
        for run in missing:
            say(f'  THE PER-CAR LOG IS MISSING OR EMPTY in {run}'
                + (' (made with --fast no-log)' if 'no-log' in fast_pieces(Path(run)) else ''))
        say('  its rows were NOT compared' + ('' if no_log_ok else '; this pair is not passed without --no-log-ok'))
        left_out.append('the per-car log (missing in one run)')
        if not no_log_ok:
            unproved.append('the per-car log was not compared')
    else:
        a, b = logs
        compared = min(len(a), len(b))
        found = first_row_difference(a, b)
        part('per-car log rows', found is None and len(a) == len(b), f'{len(a):,} and {len(b):,} rows')
        if found is not None:
            k, t, car, field, x, y = found
            say(f'    first differing row: number {k:,}, time {t}, car {car}, field {field}: '
                f'{short(x)} (reference) against {short(y)} (other)')
        elif len(a) != len(b):
            say(f'    the first {compared:,} rows are the same; one run has more rows')

    # 2. every car, every step
    traces = [np.load(run / 'traces.npz') if (run / 'traces.npz').exists() else None for run in (ref, other)]
    if traces[0] is None or traces[1] is None:
        part('traces.npz', False, 'missing in a run (a run that did not finish?)')
    else:
        for key in traces[0].files:
            x, y = traces[0][key], traces[1][key] if key in traces[1].files else None
            equal = y is not None and x.shape == y.shape and bool(np.array_equal(x, y))
            note = ''
            if y is not None and x.shape == y.shape and not equal and x.ndim == 2:
                step, column = (int(v[0]) for v in np.nonzero(x != y))
                note = (f'first at step {step} (time {(step + 1) / 10:.1f} s), car '
                        f"{traces[0]['ids'][column]}: {x[step, column]} against {y[step, column]}")
            part(f'traces.npz {key} (every car, every step)', equal, note)

    # 3. final positions, message counters, generator, inboxes
    states = [load(ref, 'state.json'), load(other, 'state.json')]
    if states[0] is None or states[1] is None:
        which = ' and '.join(str(run) for run, s in zip((ref, other), states) if s is None)
        say(f'  NOT COMPARED: final positions, message counters, generator state, inboxes (no state.json in {which};'
            ' run with --state)')
        left_out.append('final positions and message counters (no state.json)')
        if need_state:
            unproved.append('no state.json')
    else:
        a, b = states
        for key, label in (('positions', "every car's final position"), ('messages', 'message counters'),
                           ('generator', "the message generator's state"), ('inboxes', 'what every inbox holds, in order')):
            found = difference(a.get(key), b.get(key))
            note = '' if found is None else f'{found[0]}: {short(found[1])} against {short(found[2])}'
            if key == 'positions' and found is None:
                note = f"{len(a.get(key) or {}):,} cars"
            if key == 'messages' and found is None:
                note = short(a.get(key))
            part(label, found is None, note)

    # 4. the rest of what a run writes
    for name in ('result.json', 'summary.json'):
        a, b = load(ref, name), load(other, name)
        if a is None or b is None:
            part(name, False, 'missing in a run')
            continue
        found = difference(strip(a), strip(b))
        part(f'{name} apart from timing', found is None,
             '' if found is None else f'{found[0]}: {short(found[1])} against {short(found[2])}')
    marks = [[strip(json.loads(line)) for line in (run / 'marks.jsonl').read_text(encoding='utf-8').splitlines()]
             if (run / 'marks.jsonl').exists() else None for run in (ref, other)]
    found = difference(marks[0], marks[1]) if None not in marks else ('marks.jsonl', 'missing', 'missing')
    part('marks.jsonl apart from timing', found is None, '' if found is None else f'{found[0]}: {short(found[1])} '
         f'against {short(found[2])}')
    texts = [(run / 'cars.csv').read_text(encoding='utf-8') if (run / 'cars.csv').exists() else None
             for run in (ref, other)]
    part('cars.csv', texts[0] is not None and texts[0] == texts[1])
    if not missing:
        sums = [[json.loads(p.read_text(encoding='utf-8')) for p in
                 sorted((run / 'scene').glob('scene-*/policy-cars-summary.json'))] for run in (ref, other)]
        found = difference(sums[0], sums[1])
        part("the log's summary", found is None, '' if found is None else f'{found[0]}: {short(found[1])} against '
             f'{short(found[2])}')
    changes = []
    for run in (ref, other):
        files = sorted((run / 'scene').glob('scene-*/episode-*/lanechanges.xml'))
        text = ''.join(p.read_text(encoding='utf-8') for p in files)
        changes.append(text[text.index('<lanechanges'):].split('>', 1)[-1] if '<lanechanges' in text else None)
    if None in changes:
        say("  NOT COMPARED: SUMO's lanechanges.xml (not in both runs)")
        left_out.append("SUMO's lane-change record")
    else:
        part("SUMO's own record of every lane change", changes[0] == changes[1],
             f"{changes[0].count('<change ')} changes")
    handed = [load(ref, 'handed.json'), load(other, 'handed.json')]
    if handed[0] is not None and handed[1] is not None:
        found = difference(handed[0], handed[1])
        part('handed.json', found is None, '' if found is None else f'{found[0]}')
    elif handed[0] is not None or handed[1] is not None:
        part('handed.json', False, 'in one run only (one is a hybrid run)')

    say(f'rows compared: {compared:,}')
    if left_out:
        say('not compared: ' + '; '.join(left_out))
    if ok and unproved:
        say(f"same decisions: False (NOT PROVED: {'; '.join(unproved)}. Nothing that was compared differs.)")
    else:
        say(f'same decisions: {ok}')
    return ok and not unproved


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('same', help='compare two run folders')
    p.add_argument('ref')
    p.add_argument('other')
    p.add_argument('--no-log-ok', action='store_true',
                   help='pass a pair in which one run has no per-car log (--fast no-log) on the other files alone')
    p.add_argument('--need-state', action='store_true',
                   help='fail when a run has no state.json (final positions, message counters)')
    args = parser.parse_args(argv)
    return 0 if same(args.ref, args.other, no_log_ok=args.no_log_ok, need_state=args.need_state) else 1


if __name__ == '__main__':
    sys.exit(main())

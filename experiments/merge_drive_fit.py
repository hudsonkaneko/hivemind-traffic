"""Merge drive: what a session's drives say, as a few numbers. Reads the drives; runs no simulation, trains nothing.

The user, December 6, 2026, on the worry that one person cannot drive enough merges to train from: "how can we fix
sample size issue", and "ok let's work on that". The answer built here: do not ask a hundred drives to describe a
network; ask them for a handful of numbers, and say how sure each one is.

From the lines of `<session>/drives.jsonl` (experiments/merge_drive.py writes one per finished drive):

- `numbers`: how the person merges. The gap they take and the gap they refuse, how they place the car in the gap,
  the lowest speed they let the car fall to, the pedals they use, how close they follow afterwards. Each with the
  number of drives behind it and a 90% interval from resampling the drives (`interval`).
- `repeatability`: scenes driven twice by the same hand, and how far the two drives are apart. This is the
  measure of how many drives are enough: when two drives of one scene differ little, more drives add little.
- `paired`: the same scenes driven by the person and by the driver alone, side by side.
- `slowdowns`: for each driver, the scenes where the car fell under SLOW_SHARE of the lane's speed, and whether
  the environment's guard held the car in that drive or the slowing was the driver's own.

    .venv-traffic\\Scripts\\python.exe experiments/merge_drive_fit.py outputs/merge-drive/session-01 outputs/merge-drive/policy-01
"""
from __future__ import annotations

import argparse
import json
import math
import random
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SLOW_SHARE = .6                 # a drive "slowed" when its lowest speed is under this share of the lane's speed
RESAMPLES = 2000


def load(folders):
    """Every finished drive of the session folders, with `who`: 'person' (a drive with the person's pedals in it)
    or the driver's id (the driver alone)."""
    drives = []
    for folder in folders:
        path = Path(folder) / 'drives.jsonl'
        if not path.is_file():
            raise FileNotFoundError(f'{path}: no drives yet')
        for line in path.read_text(encoding='utf-8').splitlines():
            if not line.strip():
                continue
            drive = json.loads(line)
            drive['who'] = 'person' if drive['mode'] != 'policy' and drive['summary'].get('human_steps') else drive['driver']
            drive['session'] = str(folder)
            drives.append(drive)
    return drives


def condition(drive):
    """What makes two drives the same scene for comparison: everything but the seed of the other lanes."""
    s = drive['scene']
    return (s['role'], s['background'], s['speed'], s['gap_s'], s['offset'], drive['guard'])


def interval(values, statistic=statistics.median, seed=0):
    """(value, low, high, n): a statistic of `values` and its 90% interval from resampling them with replacement.
    With fewer than 4 values there is no interval (None, None)."""
    values = [v for v in values if v is not None]
    if not values:
        return None, None, None, 0
    value = statistic(values)
    if len(values) < 4:
        return value, None, None, len(values)
    rng = random.Random(seed)
    draws = sorted(statistic(rng.choices(values, k=len(values))) for _ in range(RESAMPLES))
    return value, draws[int(.05 * RESAMPLES)], draws[int(.95 * RESAMPLES) - 1], len(values)


def took_a_gap(drive):
    """True: the driven ramp car went in between two right-lane cars (or ahead of the first). False: it let the
    whole lane go by, or never merged. None: not a ramp drive, or it ended in a collision."""
    summary = drive['summary']
    if drive['scene']['role'] != 'ramp' or summary.get('collision'):
        return None
    if not summary.get('merged'):
        return False
    return summary.get('car_behind') is not None


def critical_gap(drives):
    """The gap size at which a gap is as likely taken as refused, by a one-variable logistic fit of took-a-gap on
    the scene's gap (Newton's method). None unless both answers are present and they overlap or meet in order;
    with a clean split it is the middle between the largest refused and the smallest taken."""
    rows = [(d['scene']['gap_s'], took_a_gap(d)) for d in drives]
    rows = [(g, int(t)) for g, t in rows if t is not None]
    taken, refused = [g for g, t in rows if t], [g for g, t in rows if not t]
    out = dict(drives=len(rows), taken=len(taken), refused=len(refused),
               smallest_taken_s=min(taken) if taken else None, largest_refused_s=max(refused) if refused else None)
    if not taken or not refused:
        out['critical_gap_s'] = None
        out['note'] = ('every offered gap was taken: the smallest gap offered is still above the critical gap'
                       if taken else 'no gap was taken')
        return out
    if max(refused) < min(taken):
        out['critical_gap_s'] = round((max(refused) + min(taken)) / 2., 2)
        out['note'] = 'clean split: the middle between the largest refused and the smallest taken'
        return out
    a, b = 0., 0.
    mean = sum(g for g, _ in rows) / len(rows)
    for _ in range(50):
        ga = gb = haa = hab = hbb = 0.
        for g, t in rows:
            x = g - mean
            p = 1. / (1. + math.exp(-max(-30., min(30., a + b * x))))
            ga += t - p
            gb += (t - p) * x
            w = p * (1. - p)
            haa += w
            hab += w * x
            hbb += w * x * x
        haa += 1e-6
        hbb += 1e-6
        det = haa * hbb - hab * hab
        if abs(det) < 1e-12:
            break
        da, db = (hbb * ga - hab * gb) / det, (haa * gb - hab * ga) / det
        a, b = a + da, b + db
        if abs(da) + abs(db) < 1e-9:
            break
    out['critical_gap_s'] = round(mean - a / b, 2) if b > 1e-6 else None
    out['note'] = 'logistic fit' if b > 1e-6 else 'taking a gap does not rise with its size in these drives'
    return out


def numbers(drives, who='person', role='ramp'):
    """The person's (or a driver's) driving in a few numbers, each (value, low, high, n), for one role. As the ramp
    car: the gaps taken and how the car sat in them. As the right-lane car: how much it slowed for the ramp car, and
    whether the ramp car went in ahead of it or behind."""
    mine = [d for d in drives if d['who'] == who and d['scene']['role'] == role]
    merged = [d for d in mine if d['summary'].get('merged') and not d['summary'].get('collision')]

    def of(key, group=merged, statistic=statistics.median):
        return interval([d['summary'].get(key) for d in group], statistic)

    out = dict(
        who=who, role=role, drives=len(mine), merged=len(merged),
        collisions=sum(bool(d['summary'].get('collision')) for d in mine),
        lowest_speed_share=of('lowest_speed_share', mine), time_lost_s=of('time_lost_s'),
        strongest_brake_m_s2=of('strongest_brake_m_s2', mine),
        strongest_acceleration_m_s2=of('strongest_acceleration_m_s2', mine),
        hard_brake_steps=of('hard_brake_steps', mine, statistics.mean), stopped_s=of('stopped_s', mine, statistics.mean),
        closest_following_s=of('closest_following_s'),
        stable_merge=_share(d['summary'].get('environment', {}).get('stable_merge') for d in mine),
        quality_merge=_share(d['summary'].get('environment', {}).get('quality_merge') for d in mine))
    if role == 'ramp':
        out.update(gap=critical_gap(mine), gap_behind_at_merge_s=of('gap_behind_s'),
                   gap_ahead_at_merge_s=of('gap_ahead_s'), smallest_gap_behind_s=of('gap_behind_s', statistic=min),
                   smallest_gap_ahead_s=of('gap_ahead_s', statistic=min),
                   speed_at_merge_point_share=of('speed_at_merge_point_share'),
                   car_behind_strongest_brake_m_s2=of('car_behind_strongest_brake_m_s2'))
    else:
        went = [d['summary'].get('ramp_car_went') for d in merged]
        out['ramp_car_went'] = dict(ahead=went.count('ahead'), behind=went.count('behind'), of=len(went))
    return out


def _share(values):
    values = list(values)
    return dict(passed=sum(v is True for v in values), of=len(values))


def repeatability(drives, who='person'):
    """Scenes driven more than once by `who`: for each pair of drives of one scene, how far apart they are."""
    groups = {}
    for d in drives:
        if d['who'] == who:
            groups.setdefault(condition(d), []).append(d)
    pairs = [(a, b) for group in groups.values() for i, a in enumerate(group) for b in group[i + 1:]]

    def apart(key):
        values = [abs(a['summary'][key] - b['summary'][key]) for a, b in pairs
                  if a['summary'].get(key) is not None and b['summary'].get(key) is not None]
        return interval(values)

    same_place = [a['summary'].get('place_taken') == b['summary'].get('place_taken') for a, b in pairs
                  if a['scene']['role'] == 'ramp']
    return dict(who=who, scenes_repeated=sum(len(g) > 1 for g in groups.values()), pairs=len(pairs),
                same_place_taken=dict(same=sum(same_place), of=len(same_place)),
                time_to_merge_point_s_apart=apart('time_to_merge_point_s'),
                lowest_speed_share_apart=apart('lowest_speed_share'),
                gap_behind_s_apart=apart('gap_behind_s'))


def paired(drives, first='person', second=None):
    """Scenes driven by both `first` and `second` (default: every driver in turn): the median of first - second for
    each measure, over scenes (a scene driven several times by one side counts with its own median)."""
    out = {}
    others = [second] if second else sorted({d['who'] for d in drives} - {first})
    for other in others:
        a, b = {}, {}
        for d in drives:
            if d['who'] == first:
                a.setdefault(condition(d), []).append(d['summary'])
            elif d['who'] == other:
                b.setdefault(condition(d), []).append(d['summary'])
        shared = sorted(set(a) & set(b))
        rows = {}
        for key in ('time_lost_s', 'lowest_speed_share', 'hard_brake_steps', 'stopped_s',
                    'car_behind_strongest_brake_m_s2', 'gap_behind_s', 'speed_at_merge_point_share'):
            differences = []
            for scene in shared:
                x = [s[key] for s in a[scene] if s.get(key) is not None]
                y = [s[key] for s in b[scene] if s.get(key) is not None]
                if x and y:
                    differences.append(statistics.median(x) - statistics.median(y))
            rows[key] = interval(differences)
        out[other] = dict(scenes=len(shared), first_minus_second=rows,
                          slowed=dict(first=sum(statistics.median(s['lowest_speed_share'] for s in a[k]) < SLOW_SHARE
                                                for k in shared if all('lowest_speed_share' in s for s in a[k])),
                                      second=sum(statistics.median(s['lowest_speed_share'] for s in b[k]) < SLOW_SHARE
                                                 for k in shared if all('lowest_speed_share' in s for s in b[k])),
                                      of=len(shared)))
    return out


def slowdowns(drives):
    """Per driver or person: the drives whose lowest speed fell under SLOW_SHARE of the lane's speed, and in how
    many of those the environment's guard held the car at some step (the others slowed by the driver's own
    request)."""
    out = {}
    for d in drives:
        summary = d['summary']
        if 'lowest_speed_share' not in summary:
            continue
        row = out.setdefault(d['who'], dict(drives=0, slowed=0, slowed_with_guard_holding=0, slowed_own_request=0,
                                            others_hard_brake_steps=0))
        row['drives'] += 1
        row['others_hard_brake_steps'] += int(summary.get('other_cars_hard_brake_steps') or 0)
        if summary['lowest_speed_share'] < SLOW_SHARE:
            row['slowed'] += 1
            held = bool(summary.get('guard_held_steps'))
            row['slowed_with_guard_holding'] += int(held)
            row['slowed_own_request'] += int(not held)
    return out


def fit(drives):
    whos = sorted({d['who'] for d in drives})
    return dict(schema='merge_drive_fit_v01', drives=len(drives), who=whos,
                numbers={f'{who} | {role}': numbers(drives, who, role)
                         for who in whos for role in ('ramp', 'main')
                         if any(d['who'] == who and d['scene']['role'] == role for d in drives)},
                repeatability={who: repeatability(drives, who) for who in whos},
                paired=paired(drives) if 'person' in whos else {},
                slowdowns=slowdowns(drives),
                note='Staged SUMO scenes (kinematic), development traffic. Intervals are 90%, from resampling the '
                     'drives; a number from fewer than 4 drives has none.')


def _cell(value, digits=2):
    if isinstance(value, (tuple, list)) and len(value) == 4:
        v, low, high, n = value
        if v is None:
            return '-'
        if low is None:
            return f'{v:.{digits}f} (n={n})'
        return f'{v:.{digits}f} [{low:.{digits}f}, {high:.{digits}f}] (n={n})'
    return '-' if value is None else str(value)


def report(result):
    """The fit as text: one block per driver."""
    lines = [f"{result['drives']} drives; {result['note']}", '']
    for label, n in result['numbers'].items():
        who = n['who']
        lines.append(f"## {who}, as the {'ramp car' if n['role'] == 'ramp' else 'right-lane car'}: {n['drives']} "
                     f"drives, {n['merged']} merged, {n['collisions']} collisions")
        if n['role'] == 'ramp':
            gap = n['gap']
            lines.append(f"- gaps: {gap['taken']} taken, {gap['refused']} refused; smallest taken "
                         f"{gap['smallest_taken_s']} s, largest refused {gap['largest_refused_s']} s; critical gap "
                         f"{gap['critical_gap_s']} s ({gap['note']})")
        else:
            went = n['ramp_car_went']
            lines.append(f"- the ramp car went in ahead in {went['ahead']} and behind in {went['behind']} of {went['of']}")
        for key in ('gap_behind_at_merge_s', 'gap_ahead_at_merge_s', 'smallest_gap_behind_s', 'lowest_speed_share',
                    'speed_at_merge_point_share', 'time_lost_s', 'strongest_brake_m_s2',
                    'strongest_acceleration_m_s2', 'hard_brake_steps', 'stopped_s', 'closest_following_s',
                    'car_behind_strongest_brake_m_s2'):
            if key in n:
                lines.append(f"- {key}: {_cell(n[key])}")
        lines.append(f"- benchmark checks: stable merge {n['stable_merge']['passed']} of {n['stable_merge']['of']}, "
                     f"merge quality {n['quality_merge']['passed']} of {n['quality_merge']['of']}")
        lines.append('')
    for who in result['who']:
        r = result['repeatability'][who]
        lines.append(f"## {who}: repeats and slowing")
        lines.append(f"- repeated scenes: {r['scenes_repeated']} ({r['pairs']} pairs); same place taken in "
                     f"{r['same_place_taken']['same']} of {r['same_place_taken']['of']}; apart by "
                     f"{_cell(r['time_to_merge_point_s_apart'])} s to the merge point, "
                     f"{_cell(r['lowest_speed_share_apart'])} of the lane's speed at the lowest")
        s = result['slowdowns'].get(who)
        if s:
            lines.append(f"- slowed under {SLOW_SHARE:.0%} of the lane's speed in {s['slowed']} of {s['drives']} drives "
                         f"({s['slowed_with_guard_holding']} with the guard holding the car, "
                         f"{s['slowed_own_request']} by its own request); other cars' hard-brake steps: "
                         f"{s['others_hard_brake_steps']}")
        lines.append('')
    for other, p in result['paired'].items():
        lines.append(f"## person minus {other}, on {p['scenes']} shared scenes")
        for key, value in p['first_minus_second'].items():
            lines.append(f"- {key}: {_cell(value)}")
        lines.append(f"- slowed under {SLOW_SHARE:.0%}: person {p['slowed']['first']}, {other} {p['slowed']['second']} "
                     f"of {p['slowed']['of']}")
        lines.append('')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('sessions', nargs='+', help='session folders (each holds drives.jsonl)')
    parser.add_argument('--out', help='write the fit as JSON here')
    args = parser.parse_args(argv)
    result = fit(load(args.sessions))
    print(report(result))
    if args.out:
        Path(args.out).write_text(json.dumps(result, indent=1), encoding='utf-8')


if __name__ == '__main__':
    main()

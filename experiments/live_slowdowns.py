"""Slowdowns in the live scene's merge area, car by car, from the traces experiments/live_merge_check.py saves.

    python experiments/live_slowdowns.py --dir ramp-ease c16-s57 c16-s58 ...      # a table and the totals
    python experiments/live_slowdowns.py --dir ramp-ease --list 10 c16-s57        # every slowdown of 10 mph or more
    python experiments/live_slowdowns.py --dir put-back --roots cwait-s73 ...     # the car each slowdown started with

A **pass** is one car's trip through the merge area after the warm-up (experiments/live_merge_check.py: a ramp car
from 180 m before the conflict point, a main-road car that starts in the joined lane from 300 m before it, both to
250 m after it; a main-road car that moves out of the joined lane is followed to the same line). A pass's
**slowdown** is the most speed the car lost from the fastest it had been earlier in the pass (in mph). A car that
never gives up speed has a slowdown of 0, whatever its speed; a car that brakes from 50 to 35 mph and speeds up
again has 15. Kinematic SUMO runs; nothing here is physics.

`--roots` follows every pass that lost 10 mph or more back, car ahead by car ahead, to the car the slowing started
with (`roots`), and tallies that car's reason: for a car of ours the driver term that set its braking (runs made
with `live_merge_check.py run --why`), for a SUMO car that no slower car was ahead of it, and for a car behind a
slower car that had not itself slowed, a speed difference.
"""
import argparse
import bisect
import gzip
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments import live_merge_check as C                                    # noqa: E402

MPH = C.MPH
LEVELS = (5., 10., 20.)                 # mph lost
SLOW_MPH = 30.                          # "slow": under this anywhere in the area
FIRM_M_S2 = -3.


def passes(rows):
    """Every pass through the merge area: dict(car, ours, road, start, end, steps) with steps a list of
    (time, metres before the conflict point, speed, acceleration, lane)."""
    open_, out = {}, []
    for time, car, lane, position, speed, acceleration in rows:
        metres, road = C.place(lane, position)
        if metres is None:
            if car in open_:                                   # put back at the start, or off the area's roads
                del open_[car]
            continue
        p = open_.get(car)
        if p is None:
            begin = dict(main=C.AREA_MAIN_M, ramp=C.AREA_RAMP_M).get(road)
            if road and time > C.WARM_UP_S and begin - 10. <= metres <= begin:
                p = open_[car] = dict(car=car, ours=car.startswith('agent_'), road=road, start=time, steps=[])
            else:
                continue
        elif p['steps'] and metres > p['steps'][-1][1] + 50.:  # a new lap without a gap in the rows
            del open_[car]
            continue
        p['steps'].append((time, metres, speed, acceleration, lane))
        if metres <= -C.AREA_AFTER_M:
            p['end'] = time
            out.append(open_.pop(car))
    return out


def slowdown(p):
    """(mph lost from the fastest earlier speed, time and place of the lowest point of that loss, speed there,
    the peak before it, the hardest braking, the lowest speed)."""
    peak, worst = 0., (0., None, None, None, None)
    for time, metres, speed, acceleration, _ in p['steps']:
        peak = max(peak, speed)
        if peak - speed > worst[0]:
            worst = (peak - speed, time, metres, speed, peak)
    lost, time, metres, speed, peak = worst
    return dict(lost_mph=lost * MPH, time=time, metres=metres, low_mph=None if speed is None else speed * MPH,
                peak_mph=None if peak is None else peak * MPH,
                hardest_m_s2=min(s[3] for s in p['steps']), lowest_mph=min(s[2] for s in p['steps']) * MPH)


def measure(rows):
    out = []
    for p in passes(rows):
        p.update(slowdown(p))
        out.append(p)
    return out


def summary(ps):
    groups = {'ramp, ours': lambda p: p['road'] == 'ramp', 'main, ours': lambda p: p['road'] == 'main' and p['ours'],
              'main, SUMO': lambda p: p['road'] == 'main' and not p['ours'], 'all': lambda p: True}
    table = {}
    for name, keep in groups.items():
        g = [p for p in ps if keep(p)]
        lost = sorted(p['lost_mph'] for p in g)
        metres = sum(p['steps'][0][1] - p['steps'][-1][1] for p in g)
        seconds = sum(p['steps'][-1][0] - p['steps'][0][0] for p in g)
        table[name] = dict(
            passes=len(g), **{f'lost_{int(l)}_mph': sum(x >= l for x in lost) for l in LEVELS},
            mean_mph=round(metres / seconds * MPH, 1) if seconds > 0. else None,
            under_30_mph=sum(p['lowest_mph'] < SLOW_MPH for p in g),
            firm_braking=sum(p['hardest_m_s2'] <= FIRM_M_S2 for p in g),
            hard_braking=sum(p['hardest_m_s2'] <= C.HARD_M_S2 + 1e-6 for p in g),
            median_lost_mph=round(lost[len(lost) // 2], 1) if lost else None,
            p95_lost_mph=round(lost[int(.95 * (len(lost) - 1))], 1) if lost else None,
            worst_lost_mph=round(lost[-1], 1) if lost else None)
    return table


def _ramp_side(lane):
    return lane == C.RAMP or lane.startswith(C.JUNCTION + '_')


def _main_side(lane):
    return lane == C.RIGHT_LANE or lane == C.MAIN_JUNCTION + '_0'


def roots(rows, why, least=10., max_hops=15):
    """For every pass that lost `least` mph or more: (pass, the car its slowing started with, when, hops, reason).

    From the pass's low point the car ahead is looked up (in its lane; within 150 m of the conflict point also the
    car ahead on the other way of the merge, within 60 m). If that car is no faster and near enough to matter
    (2.5 s plus 10 m), the slowing is its doing: when it had itself lost 3 mph or more, the search goes on from
    it; when it had not, the reason is a speed difference. A car of ours whose braking was set by a merge term
    (yield_ramp, ramp, ramp_hold, side) is the start, whoever is ahead, unless the car ahead is a car of ours that
    the environment's ceiling braked: then that car is. The ceiling shows as a request that falls by more than
    1 m/s^2 from one decision to the next (the driver's own rate band allows 0.3 to 0.49).
    `why`: {car: {time: row of why.jsonl}}."""
    by_time, track = defaultdict(dict), defaultdict(list)
    for time, car, lane, position, speed, _ in rows:
        metres, _ = C.place(lane, position)
        by_time[time][car] = (lane, speed, metres)
        track[car].append((time, speed, lane))
    times = {car: [x[0] for x in steps] for car, steps in track.items()}

    def off_ramp(car, time, back=12.):
        return any(time - back <= t <= time and _ramp_side(lane) for t, _, lane in track[car][::5])

    def ahead(car, time):
        me = by_time[time].get(car)
        if me is None or me[2] is None:
            return None
        lane, _, metres = me
        index = lane.rsplit('_', 1)[-1]
        best = None
        for other, (other_lane, other_speed, other_metres) in by_time[time].items():
            if other == car or other_metres is None:
                continue
            gap = metres - other_metres
            if not 0. < gap < 100.:
                continue
            same = other_lane == lane or (not _ramp_side(lane) and not _ramp_side(other_lane)
                                          and other_lane.rsplit('_', 1)[-1] == index)
            merging = metres < 150. and gap < 60. and (
                (_main_side(lane) and _ramp_side(other_lane))
                or (_ramp_side(lane) and (_main_side(other_lane) or (other_lane.endswith('_0') and other_metres < 0.))))
            if (same or merging) and (best is None or gap < best[0]):
                best = (gap, other, other_speed, other_lane)
        return best

    def slowing(car, time):
        """(start, peak speed, speed at `time`) of the car's slowing that includes `time`."""
        steps = track[car]
        i = bisect.bisect_right(times[car], time) - 1
        if i < 0:
            return None
        peak, start, j = steps[i][1], steps[i][0], i
        while j > 0 and steps[i][0] - steps[j][0] < 25.:
            j -= 1
            if steps[j][0] < steps[j + 1][0] - 1.:
                break                                          # the car's last lap
            if steps[j][1] > peak + 1e-9:
                peak, start = steps[j][1], steps[j][0]
            elif steps[j][1] < peak - 2.:
                break                                          # an earlier, separate dip
        return start, peak, steps[i][1]

    def forced(car, start, end):
        """Whether the environment's ceiling cut this car's request between `start` and `end`."""
        log, previous = why.get(car) or {}, None
        for step_time in times[car][bisect.bisect_left(times[car], start):bisect.bisect_right(times[car], end)]:
            row = log.get(step_time)
            if row is None:
                previous = None
                continue
            if previous is not None and row['req'] < previous - 1. and row['req'] < -2.:
                return True
            previous = row['req']
        return False

    out = []
    for p in measure(rows):
        if p['lost_mph'] < least:
            continue
        car, time, seen, hops = p['car'], p['time'], {p['car']}, 0
        while True:
            phase = slowing(car, time)
            start = phase[0] if phase else time
            found = None
            for when in (time, round((start + time) / 2., 1)):
                front, me = ahead(car, when), by_time[when].get(car)
                if (front is not None and me is not None and front[2] < me[1] + .5
                        and front[0] < 2.5 * max(me[1], 5.) + 10.):
                    found = front, when
                    break
            ours = car.startswith('agent_')
            lane = by_time[time][car][0] if car in by_time[time] else ''
            kind = ('ramp car of ours' if _ramp_side(lane) else 'main-road car of ours') if ours else 'SUMO car'
            term = None
            if ours:
                asked = Counter()
                for step_time in times[car][bisect.bisect_left(times[car], start):bisect.bisect_right(times[car], time)]:
                    row = (why.get(car) or {}).get(step_time)
                    if row is not None and row['req'] < -.2:
                        asked[row.get('term') or '?'] += 1
                term = asked.most_common(1)[0][0] if asked else None
            if ours and forced(car, start - .2, time):
                reason = f"{kind}, braked by the environment's ceiling"
                break
            pushed = (found is not None and found[0][1].startswith('agent_') and found[0][1] not in seen
                      and forced(found[0][1], start - 3., time))
            if ours and term in ('yield_ramp', 'ramp', 'ramp_hold', 'side') and not pushed:
                reason = f'{kind}, term {term}'
                break
            if found is None or found[0][1] in seen or hops >= max_hops:
                reason = f"{kind}, term {term or 'none'}" if ours else f'{kind}, no slower car ahead'
                break
            (_, other, _, other_lane), when = found
            theirs = slowing(other, when)
            if theirs is None or (theirs[1] - theirs[2]) * MPH < 3.:
                who = 'ours' if other.startswith('agent_') else 'SUMO'
                came = ', just off the ramp' if _ramp_side(other_lane) or off_ramp(other, when) else ''
                reason = f'behind a slower car that had not slowed ({who}{came})'
                break
            seen.add(other)
            car, time, hops = other, when, hops + 1
        out.append((p, car, time, hops, reason))
    return out


def load_why(folder, name):
    path, out = folder / name / 'why.jsonl.gz', defaultdict(dict)
    if path.exists():
        with gzip.open(path, 'rt', encoding='utf-8') as handle:
            for line in handle:
                row = json.loads(line)
                out[row['car']][row['t']] = row
    return out


def load(folder, name):
    return [tuple(r) for r in json.loads((folder / name / 'trace.json').read_text(encoding='utf-8'))]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('names', nargs='+')
    parser.add_argument('--dir', default='merge-check', help='a folder under outputs/live-loop')
    parser.add_argument('--list', type=float, help='list every pass that lost this many mph or more')
    parser.add_argument('--json', help='write the per-run tables and the totals here')
    parser.add_argument('--roots', action='store_true', help='tally the car each slowdown of 10 mph or more '
                                                             'started with, and why')
    args = parser.parse_args(argv)
    folder = ROOT / 'outputs/live-loop' / args.dir
    everything, per_run, started = [], {}, Counter()
    for name in args.names:
        rows = load(folder, name)
        ps = measure(rows)
        if args.roots:
            started.update(reason for *_, reason in roots(rows, load_why(folder, name)))
        for p in ps:
            p['run'] = name
        per_run[name] = summary(ps)
        everything += ps
    total = summary(everything)
    keys = list(next(iter(total.values())))
    print(f"{'':12}" + ''.join(f'{k[:13]:>14}' for k in keys))
    for group, row in total.items():
        print(f'{group:12}' + ''.join(f'{str(row[k]):>14}' for k in keys))
    level = int(LEVELS[1])
    print(f'runs with a pass that lost {level} mph or more: '
          f"{sum(r['all'][f'lost_{level}_mph'] > 0 for r in per_run.values())} of {len(per_run)}; per run: "
          + ' '.join(f"{n.rsplit('-s', 1)[-1]}:{r['all'][f'lost_{level}_mph']}" for n, r in per_run.items()))
    if args.list is not None:
        for p in sorted(everything, key=lambda p: (p['run'], p['time'] or 0.)):
            if p['lost_mph'] >= args.list:
                print(f"  {p['run']:12} {p['time']:6.1f} s {p['car']:16} {p['road']:4} lost {p['lost_mph']:5.1f} mph "
                      f"({p['peak_mph']:.0f} to {p['low_mph']:.0f}) at {p['metres']:7.1f} m before the point, "
                      f"hardest braking {p['hardest_m_s2']:.1f}")
    if args.roots:
        count = sum(started.values())
        print(f'{count} passes lost 10 mph or more; the car the slowing started with:')
        for reason, k in started.most_common():
            print(f'  {k:4d} ({100 * k / max(count, 1):4.1f}%)  {reason}')
    if args.json:
        Path(args.json).write_text(json.dumps(dict(total=total, runs=per_run, roots=dict(started)), indent=1),
                                   encoding='utf-8', newline='\n')
    return total


if __name__ == '__main__':
    main()

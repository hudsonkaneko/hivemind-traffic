"""Slowdowns in the live scene's merge area, car by car, from the traces experiments/live_merge_check.py saves.

    python experiments/live_slowdowns.py --dir ramp-ease c16-s57 c16-s58 ...      # a table and the totals
    python experiments/live_slowdowns.py --dir ramp-ease --list 10 c16-s57        # every slowdown of 10 mph or more

A **pass** is one car's trip through the merge area after the warm-up (experiments/live_merge_check.py: a ramp car
from 180 m before the conflict point, a main-road car that starts in the joined lane from 300 m before it, both to
250 m after it; a main-road car that moves out of the joined lane is followed to the same line). A pass's
**slowdown** is the most speed the car lost from the fastest it had been earlier in the pass (in mph). A car that
never gives up speed has a slowdown of 0, whatever its speed; a car that brakes from 50 to 35 mph and speeds up
again has 15. Kinematic SUMO runs; nothing here is physics.
"""
import argparse
import json
import sys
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
        table[name] = dict(
            passes=len(g), **{f'lost_{int(l)}_mph': sum(x >= l for x in lost) for l in LEVELS},
            under_30_mph=sum(p['lowest_mph'] < SLOW_MPH for p in g),
            firm_braking=sum(p['hardest_m_s2'] <= FIRM_M_S2 for p in g),
            hard_braking=sum(p['hardest_m_s2'] <= C.HARD_M_S2 + 1e-6 for p in g),
            median_lost_mph=round(lost[len(lost) // 2], 1) if lost else None,
            p95_lost_mph=round(lost[int(.95 * (len(lost) - 1))], 1) if lost else None,
            worst_lost_mph=round(lost[-1], 1) if lost else None)
    return table


def load(folder, name):
    return [tuple(r) for r in json.loads((folder / name / 'trace.json').read_text(encoding='utf-8'))]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('names', nargs='+')
    parser.add_argument('--dir', default='merge-check', help='a folder under outputs/live-loop')
    parser.add_argument('--list', type=float, help='list every pass that lost this many mph or more')
    parser.add_argument('--json', help='write the per-run tables and the totals here')
    args = parser.parse_args(argv)
    folder = ROOT / 'outputs/live-loop' / args.dir
    everything, per_run = [], {}
    for name in args.names:
        ps = measure(load(folder, name))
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
    if args.json:
        Path(args.json).write_text(json.dumps(dict(total=total, runs=per_run), indent=1), encoding='utf-8',
                                   newline='\n')
    return total


if __name__ == '__main__':
    main()

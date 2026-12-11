"""The live SUMO scene's Adams merge, measured: one run per seed, and a chart of every ramp pass.

    python experiments/live_merge_check.py run --name after-s1 --seed 1
    python experiments/live_merge_check.py run --name before-s1 --seed 1 --before
    python experiments/live_merge_check.py run --name v14-s25 --seed 25 --driver rule:hivemind-v14-ramp
    python experiments/live_merge_check.py run --name gap10-s41 --seed 41 --lane-gap 1.0 --settings "{\"make_room\": true}"
    python experiments/live_merge_check.py totals before after           (names without their -s<seed>)
    python experiments/live_merge_check.py area v14 v15                  (the merge area's delay, and queue starts)
    python experiments/live_merge_check.py chart OUT.png before after
    python experiments/live_merge_check.py paths OUT.png 25 v14 v15      (every car's path, one run above the other)
    python experiments/live_merge_check.py lanes OUT.png v14 v15         (the joined lane and the next, by seed)
    python experiments/live_merge_check.py holes OUT.png v15             (holes in the next lane against the rule)

`run` drives traffic/la_live.LaPolicyLoop (the live app's scene: SUMO on the whole LA model, the policy on the Adams
corridor) without a viewer and writes outputs/live-loop/merge-check/<name>/trace.json (per step and car on the
corridor: time, id, lane, lane position, speed, acceleration) and totals.json. `--before`: the scene as it ran from
3ab376c to December 6, 2026: driver v09-ramp at the zipper copy of the corridor, whose lane graph had no ramp
entry, so the ramp planner never ran (traffic/la_live.declare_ramp_entries). SUMO only (kinematic); nothing here is
a benchmark row. documentation/ramp-zipper-driver-v01.md has the results; `area`, `paths` and `lanes` are the
measures and pictures of documentation/ramp-commit-driver-v01.md. `--dir` names another folder under
outputs/live-loop for the runs.

`--lane-gap H` is a what-if for this tool's runs only: the three 1.5 s checks a lane change of ours must pass (the
environment's mask, its 3.1 s projected check, the driver's headroom to its new leader) ask H seconds instead,
through experiments/hivemind_gap_rule (written for the I-110 rows; MOBIL's limit for the new follower and the
driver's IDM check behind its new leader are kept). The live app, the benchmark and every other run keep 1.5 s.
`--time-gap-only` drops the checks' braking term (the car ahead stopping at 9 m/s^2, the car behind at 4.5) and
`--no-driver-test` the driver's own test for a move that makes room. `--settings JSON` changes the ramp driver's settings for the run (for example make_room).
documentation/ramp-make-room-whatif-v01.md has that test.
"""
import argparse
import json
import os
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'outputs/live-loop/merge-check'
MPH = 2.23694
WARM_UP_S = 30.                 # left out of every total
LAST_M = 70.                    # a ramp pass: the ramp's last metres and the junction lane
RAMP, JUNCTION, RIGHT_LANE = 'mlk_on_0', ':n1_0', 'sb1_0'
SLOW_M_S, HARD_M_S2 = 5., -4.5
# the merge area (`merge_area`): main-road cars that start in the joined lane, from AREA_MAIN_M before the conflict
# point to AREA_AFTER_M after it; ramp cars from AREA_RAMP_M before it. The conflict point is CONFLICT_M before the
# shared lane's start (traffic/ramp_driver.py, Adams). Delay is against FREE_MAIN_M_S and FREE_RAMP_M_S.
MAIN_JUNCTION, NEXT_LANE, CAR_M = ':n1_1', 'sb1_1', 5.
RAMP_M, JUNCTION_M, MAIN_M = 192.8, 43.3, 412.2          # lane lengths in the LA network (ramp, junction, sb1_0)
AFTER = dict(sb2=0., sb3=103., sb4=209.7, sb5=316.4)     # where each edge after the junction starts, metres
CONFLICT_M, AREA_MAIN_M, AREA_RAMP_M, AREA_AFTER_M = 34., 300., 180., 250.
FREE_MAIN_M_S, FREE_RAMP_M_S = 23.5, 20.1
QUEUE_SLOW_M_S, QUEUE_FAST_M_S = 27. / MPH, 35. / MPH      # a queue start: under the first, behind a car over the second


def ramp_passes(rows):
    """Each pass of a car of ours over the ramp's last `LAST_M` and the junction lane, after the warm-up: a list of
    (time, metres from the ramp's end, speed, acceleration)."""
    length = max((r[3] for r in rows if r[2] == RAMP), default=0.)
    by_car = {}
    for time, car, lane, position, speed, acceleration in rows:
        if time <= WARM_UP_S:
            continue
        if lane == RAMP and position > length - LAST_M:
            by_car.setdefault(car, []).append((time, position - length, speed, acceleration))
        elif lane.startswith(JUNCTION):
            by_car.setdefault(car, []).append((time, position, speed, acceleration))
    out = []
    for steps in by_car.values():
        current = [steps[0]]
        for step in steps[1:]:
            if step[0] - current[-1][0] > 1.:
                out.append(current)
                current = [step]
            else:
                current.append(step)
        out.append(current)
    return [p for p in out if len(p) > 10]


def totals(rows):
    late = [r for r in rows if r[0] > WARM_UP_S]
    ours = lambda car: car.startswith('agent_')
    main = max((r[3] for r in rows if r[2] == RIGHT_LANE), default=0.)
    ramp = max((r[3] for r in rows if r[2] == RAMP), default=0.)     # no ramp car: a run with none of our cars

    def median_mph(keep):
        speeds = [r[4] for r in late if keep(r)]
        return round(statistics.median(speeds) * MPH, 1) if speeds else None

    lows = [min(step[2] for step in p) for p in ramp_passes(rows)]
    return dict(
        ramp_passes=len(lows), passes_under_11_mph=sum(low < SLOW_M_S for low in lows),
        passes_under_20_mph=sum(low < 9. for low in lows),
        lowest_pass_mph=round(min(lows) * MPH, 1) if lows else None,
        right_lane_last_160_m_mph=median_mph(lambda r: r[2] == RIGHT_LANE and r[3] > main - 160.),
        ramp_last_70_m_mph=median_mph(lambda r: r[2] == RAMP and r[3] > ramp - LAST_M),
        hard_brake_steps_ours=sum(ours(r[1]) and r[5] <= HARD_M_S2 for r in late),
        hard_brake_steps_sumo=sum(not ours(r[1]) and r[5] <= HARD_M_S2 for r in late),
        steps_at_3_m_s2_ours=sum(ours(r[1]) and r[5] <= -3. for r in late),
        steps_at_3_m_s2_sumo=sum(not ours(r[1]) and r[5] <= -3. for r in late))


def place(lane, position, own_lane_only=False):
    """(Metres before the conflict point, negative past it; 'ramp', 'main' or None for where the car is), (None, None)
    off the joined lane's way. With own_lane_only, cars in the lanes beside the joined one are left out."""
    if lane == RAMP:
        return RAMP_M - position + JUNCTION_M - CONFLICT_M, 'ramp'
    if lane.startswith(JUNCTION):
        return JUNCTION_M - position - CONFLICT_M, 'ramp'
    if lane == RIGHT_LANE:
        return MAIN_M - position + JUNCTION_M - CONFLICT_M, 'main'
    if lane == MAIN_JUNCTION + '_0':
        return JUNCTION_M - position - CONFLICT_M, 'main'
    if lane[:3] in AFTER and lane[3:4] == '_' and (not own_lane_only or lane.endswith('_0')):
        return -CONFLICT_M - AFTER[lane[:3]] - position, None
    if not own_lane_only and lane.startswith(RIGHT_LANE[:-1]):
        return MAIN_M - position + JUNCTION_M - CONFLICT_M, None            # a car that left the joined lane
    if not own_lane_only and lane.startswith(MAIN_JUNCTION):
        return JUNCTION_M - position - CONFLICT_M, None
    return None, None


def merge_area(rows):
    """Every car's travel time through the merge area (see AREA_*), for cars that enter it after 20 s and leave it
    before the run ends: counts, mean and 90th-percentile times by road, and the delay of all against free driving.
    `beside`: the same stretch for cars that enter it in the next lane over (not in the delay)."""
    start, kind, times = {}, {}, dict(main=[], ramp=[])
    beside, beside_start = [], {}
    for time, car, lane, position, speed, _ in rows:
        metres, road = place(lane, position)
        if metres is None:
            continue
        begin = dict(main=AREA_MAIN_M, ramp=AREA_RAMP_M).get(road)
        if road and car not in kind and time > 20. and begin - 10. <= metres <= begin:
            kind[car], start[car] = road, time
        if car in start and metres <= -AREA_AFTER_M:
            times[kind[car]].append(time - start.pop(car))
        if lane == NEXT_LANE and car not in beside_start and time > 20. and AREA_MAIN_M - 10. <= metres <= AREA_MAIN_M:
            beside_start[car] = time
        if beside_start.get(car) is not None and metres <= -AREA_AFTER_M:
            beside.append(time - beside_start[car])
            beside_start[car] = None
    free = dict(main=(AREA_MAIN_M + AREA_AFTER_M) / FREE_MAIN_M_S,
                ramp=AREA_RAMP_M / FREE_RAMP_M_S + AREA_AFTER_M / FREE_MAIN_M_S)
    return dict(main=times['main'], ramp=times['ramp'], beside=beside,
                delay_s=round(sum(x - free[k] for k in times for x in times[k]), 1))


def moves_left(rows, after_s=5.):
    """Every move of a car of ours from the joined lane to the next lane over before the conflict point: a list of
    dict(time, car, metres before the point, mph, the time gaps to the car ahead and from the car behind in the new
    lane when the lane id changes, and the hardest braking of the car and of that car behind in the `after_s` after)."""
    by_time, last, out = {}, {}, []
    for row in rows:
        by_time.setdefault(row[0], []).append(row)
    hardest = {}
    for time, car, lane, position, speed, acceleration in rows:
        hardest.setdefault(car, []).append((time, acceleration))
    brake = lambda car, start: min((a for t, a in hardest.get(car, ()) if start <= t <= start + after_s), default=0.)
    for time, car, lane, position, speed, _ in rows:
        before = last.get(car)
        last[car] = lane
        if not (car.startswith('agent_') and before == RIGHT_LANE and lane == NEXT_LANE):
            continue
        there = sorted((r[3], r[4], r[1]) for r in by_time[time] if r[2] == NEXT_LANE and r[1] != car)
        ahead = next((r for r in there if r[0] > position), None)
        behind = next((r for r in reversed(there) if r[0] < position), None)
        out.append(dict(
            time=time, car=car, metres=round(place(RIGHT_LANE, position)[0], 1), mph=round(speed * MPH, 1),
            ahead_s=round((ahead[0] - position - CAR_M) / max(speed, .5), 2) if ahead else None,
            behind_s=round((position - behind[0] - CAR_M) / max(behind[1], .5), 2) if behind else None,
            hardest_m_s2=brake(car, time), behind_hardest_m_s2=brake(behind[2], time) if behind else None,
            behind_ours=behind[2].startswith('agent_') if behind else None))
    return out


def queue_starts(rows):
    """Main-road cars that cross the conflict point under QUEUE_SLOW_M_S when the car before them crossed at
    QUEUE_FAST_M_S or more, after 8 s: a list of dict(time, car, ours, behind_ramp_car, mph)."""
    last, crossings = {}, []
    for time, car, lane, position, speed, _ in rows:
        metres, road = place(lane, position, own_lane_only=True)
        if metres is None:
            continue
        before = last.get(car)
        from_ramp = road == 'ramp' or (road is None and before is not None and before[1] and metres > -60.)
        if before is not None and before[0] > 0. >= metres:
            crossings.append((time, car, speed, before[1]))
        last[car] = (metres, from_ramp)
    crossings.sort()
    out = []
    for (_, _, front_speed, front_ramp), (time, car, speed, ramp) in zip(crossings, crossings[1:]):
        if time >= 8. and not ramp and speed < QUEUE_SLOW_M_S and front_speed >= QUEUE_FAST_M_S:
            out.append(dict(time=time, car=car, ours=car.startswith('agent_'), behind_ramp_car=bool(front_ramp),
                            mph=round(speed * MPH, 1)))
    return out


def _why_log(driver, path):
    """Write, for every decision of a car of ours, the driver's request and the term that set it (the lowest of its
    acceleration terms) to `path` (JSON lines, gzip). Returns the function that closes the file."""
    import gzip
    handle = gzip.open(path, 'wt', encoding='utf-8')
    decide = driver.decide
    notes = ('reason', 'ramp_why', 'smoothed_from', 'coast_from', 'held_from', 'start_from', 'urgent_from',
             'creep_from', 'stopped_from', 'capped_from')

    def logged(env, agent, ceiling):
        request, lane, record = decide(env, agent, ceiling)
        record = record or {}
        terms = {k: v for k, v in (record.get('terms') or {}).items() if isinstance(v, (int, float))}
        low = min(terms, key=terms.get) if terms else None
        state = env.states.get(agent) or {}
        row = dict(t=round(env.time, 1), car=agent, lane=state.get('lane_id'), v=round(state.get('speed', 0.), 2),
                   req=round(float(request), 3), term=low, value=None if low is None else round(terms[low], 3),
                   lane_request=lane or 0)
        row.update({k: record[k] for k in notes if k in record})
        if 'yield_ramp' in terms:
            row['yield_ramp'] = round(terms['yield_ramp'], 3)
        handle.write(json.dumps(row) + chr(10))
        return request, lane, record

    driver.decide = logged
    return handle.close


def run(args):
    os.chdir(ROOT)
    sys.path.insert(0, str(ROOT))
    from traffic import la_live, live_loop
    if args.before:
        live_loop.ZIPPER_DRIVER = live_loop.DRIVER
        la_live.declare_ramp_entries = lambda env, reference: None
    elif args.driver:
        live_loop.ZIPPER_DRIVER = args.driver
    if args.loop:
        live_loop.SETTINGS.update(json.loads(args.loop))
    out = _folder(args) / args.name
    out.mkdir(parents=True, exist_ok=True)
    scene = la_live.LaPolicyLoop(out / 'run', total=args.total, ours=args.ours, seed=args.seed)
    rows = []
    if args.settings:
        scene.policy.driver.ramp.update(json.loads(args.settings))
    if args.lane_gap:
        _lane_gap(scene.policy, args.lane_gap, args.time_gap_only, not args.no_driver_test)
    close_why = _why_log(scene.policy.driver, out / 'why.jsonl.gz') if args.why else (lambda: None)
    try:
        driver = scene.policy.driver_name
        for _ in range(int(args.seconds * 10)):
            scene.step()
            env = scene.policy.env
            for car, state in env.states.items():
                rows.append((round(env.time, 1), car, state['lane_id'], round(state['lane_position'], 1),
                             round(state['speed'], 2), round(state.get('acceleration', 0.), 2)))
        health = {k: v for k, v in dict(scene.policy.health).items() if isinstance(v, (int, float))}
        loop = scene.policy.env._loop
        put_back = {k: loop.get(k, 0) for k in ('recycled_ours', 'rejoined', 'rejoin_held_ticks', 'rejoin_slow',
                                                 'rejoin_timed_ticks', 'rejoin_holes', 'rejoin_main_ticks',
                                                 'rejoin_main_slow')}
        put_back['entries'] = loop.get('entry_excess', [])      # (time, car, plan cost over an empty road's, waited)
    finally:
        close_why()
        scene.close()
    (out / 'trace.json').write_text(json.dumps(rows), encoding='utf-8')
    result = dict(name=args.name, seed=args.seed, before=bool(args.before), driver=driver, total=args.total,
                  lane_gap_s=args.lane_gap, time_gap_only=args.time_gap_only, no_driver_test=args.no_driver_test,
                  settings=json.loads(args.settings) if args.settings else None,
                  loop=json.loads(args.loop) if args.loop else None, put_back=put_back,
                  ours=args.ours, seconds=args.seconds, collisions=health.get('collisions'), **totals(rows),
                  health=health)
    (out / 'totals.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    print(json.dumps(result))


def _time_gap_mask(h):
    """experiments/hivemind_gap_rule.base_mask (the environment's own current-gap check) asking 2.5 m + h seconds
    and nothing else: without the term for the car ahead braking at 9 m/s^2 and the car behind at 4.5."""
    def _mask(self, a, context):
        s, mask = self.states[a], [0., 1., 0.]
        if self.graph.lanes[s['lane_id']]['internal'] or self.time - self.last_change[a] < 5:
            return mask
        for label, index in (('right', 0), ('left', 2)):
            if not context['lane_exists'][label] or not context['adjacent_context_known']:
                continue
            safe = True
            for direction in ('front', 'rear'):
                n = context['neighbors'][label][direction]
                if n:
                    follower = s['speed'] if direction == 'front' else max(0., s['speed'] + n['relative_speed_m_s'])
                    safe &= n['bumper_gap_m'] >= 2.5 + h * follower
            if safe:
                mask[index] = 1.
        return mask
    return _mask


def _lane_gap(policy, h, time_gap_only=False, driver_test=True):
    """This run's lane changes of ours are checked at h seconds instead of 1.5 (see the module text).
    `time_gap_only`: the environment's two checks ask 2.5 m + h seconds now and 3.1 s on, without the braking term.
    `driver_test` off: a move to make room (`RampMerge._make_room`) skips the driver's own test (MOBIL's limit for
    the new follower, IDM behind the new leader); expert v12's other lane changes keep it, at h."""
    from experiments import hivemind_gap_rule as G
    from traffic import v15_rule_expert as v3
    if time_gap_only:                                     # this process only: one run per process
        G.base_mask = _time_gap_mask
        G.required_gap = lambda follower, leader, seconds: 2.5 + seconds * follower
    G.wrap(policy.env, h)
    driver = policy.driver
    test = G.lane_change_ok(h) if driver_test else (lambda speed, front, rear, s=None: (True, {}))
    inner, names = driver.decide, type(driver).v11_decide.__globals__

    def decide(env, agent, ceiling):
        original = v3.lane_change_ok                      # the ramp driver's `_make_room` reads it off the module
        v3.lane_change_ok = test
        try:
            with G.driver_rule(names, h):                 # expert v12's own decision code
                return inner(env, agent, ceiling)
        finally:
            v3.lane_change_ok = original
    driver.decide = decide


def _folder(args):
    return ROOT / 'outputs/live-loop' / args.dir if getattr(args, 'dir', None) else OUT


def _runs(name, folder=None, file='totals.json'):
    found = sorted((folder or OUT).glob(f'{name}-s*/{file}'), key=lambda p: int(p.parent.name.rsplit('-s', 1)[1]))
    return [json.loads(p.read_text(encoding='utf-8')) for p in found]


def show_area(args):
    """Per name, over its seeds: the merge area's car counts, travel times and delay, and the queue starts."""
    for name in args.names:
        main, ramp, beside, delay, starts, moves = [], [], [], 0., [], []
        traces = _runs(name, _folder(args), 'trace.json')
        for rows in traces:
            area = merge_area(rows)
            main += area['main']
            ramp += area['ramp']
            beside += area['beside']
            moves += moves_left(rows)
            delay += area['delay_s']
            starts += queue_starts(rows)
        ninth = lambda xs: round(sorted(xs)[int(.9 * len(xs))], 1) if xs else None
        mean = lambda xs: round(statistics.mean(xs), 1) if xs else None
        print(name, f'{len(traces)} seeds', dict(
            main_cars=len(main), main_mean_s=mean(main), main_90th_s=ninth(main), ramp_cars=len(ramp),
            ramp_mean_s=mean(ramp), ramp_90th_s=ninth(ramp), delay_s=round(delay),
            queue_starts=len(starts), of_ours_behind_a_ramp_car=sum(s['ours'] and s['behind_ramp_car'] for s in starts),
            next_lane_cars=len(beside), next_lane_mean_s=mean(beside), next_lane_90th_s=ninth(beside),
            moves_left=len(moves),
            moves_with_3_m_s2_by_the_car=sum(m['hardest_m_s2'] <= -3. for m in moves),
            moves_with_3_m_s2_behind=sum((m['behind_hardest_m_s2'] or 0.) <= -3. for m in moves)))
        if getattr(args, 'moves', False):
            for m in moves:
                print('   ', m)


def show_totals(args):
    keys = ('ramp_passes', 'passes_under_11_mph', 'passes_under_20_mph', 'hard_brake_steps_ours',
            'hard_brake_steps_sumo', 'steps_at_3_m_s2_ours', 'steps_at_3_m_s2_sumo', 'collisions')
    for name in args.names:
        runs = _runs(name, _folder(args))
        print(name, f'{len(runs)} seeds', {k: sum(r[k] or 0 for r in runs) for k in keys})
        for key in ('lowest_pass_mph', 'right_lane_last_160_m_mph', 'ramp_last_70_m_mph'):
            print('   ', key, [r[key] for r in runs])


def chart(args):
    """Speed against place for every ramp pass of two sets of runs, side by side (drawn with Pillow)."""
    from PIL import Image, ImageDraw, ImageFont
    k = 2                                   # drawn at twice the size, then halved
    width, height = 1760 * k, 760 * k
    ink, muted, grid, line, slow_colour = (31, 35, 40), (89, 99, 110), (216, 222, 228), (138, 155, 176), (196, 67, 43)

    def font(size, bold=False):
        return ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf' if bold else 'C:/Windows/Fonts/arial.ttf', size * k)

    image = Image.new('RGB', (width, height), 'white')
    draw = ImageDraw.Draw(image, 'RGBA')
    draw.text((28 * k, 20 * k), 'Our cars through the Adams merge in the live scene: each line is one pass',
              font=font(26, True), fill=ink)
    x0, x1, y1 = -LAST_M, 43., 52.
    for i, (name, title) in enumerate(zip(args.names, args.titles or args.names)):
        left, right, top, bottom = (90 + i * 860) * k, (860 + i * 860) * k, 170 * k, 650 * k
        px = lambda x: left + (x - x0) / (x1 - x0) * (right - left)
        py = lambda y: bottom - y / y1 * (bottom - top)
        passes = []
        for path in sorted(_folder(args).glob(f'{name}-s*/trace.json')):
            passes += ramp_passes(json.loads(path.read_text(encoding='utf-8')))
        slow = [p for p in passes if min(step[2] for step in p) < SLOW_M_S]
        hard = [(step[1], step[2] * MPH) for p in passes for step in p if step[3] <= HARD_M_S2]
        draw.text((left, 80 * k), title, font=font(22, True), fill=ink)
        draw.text((left, 114 * k), f'{len(passes)} ramp passes     {len(slow)} drop under 11 mph (red)     '
                                   f'{len(hard)} hard-braking steps (dots)', font=font(17), fill=muted)
        for y in range(0, 51, 10):
            draw.line([(left, py(y)), (right, py(y))], fill=grid, width=k)
            if i == 0:
                draw.text((left - 12 * k, py(y)), str(y), font=font(15), fill=muted, anchor='rm')
        draw.line([(px(0), top), (px(0), bottom)], fill=grid, width=2 * k)
        for x in range(int(px(x0)), int(px(x1)), 14 * k):
            draw.line([(x, py(45)), (x + 8 * k, py(45))], fill=(150, 160, 170), width=k)
        draw.text((left + 4 * k, py(45) - 4 * k), 'ramp limit 45 mph', font=font(14), fill=muted, anchor='lb')
        draw.text((px(0) + 8 * k, bottom - 6 * k), 'ramp ends, lanes join', font=font(14), fill=muted, anchor='lb')
        for x in range(-60, 41, 20):
            draw.text((px(x), bottom + 10 * k), str(x), font=font(15), fill=muted, anchor='mt')
        draw.text(((left + right) / 2, bottom + 40 * k), 'metres from the end of the ramp', font=font(16),
                  fill=muted, anchor='mt')
        for p in passes:
            if p not in slow:
                draw.line([(px(s[1]), py(s[2] * MPH)) for s in p], fill=line + (140,), width=int(1.5 * k),
                          joint='curve')
        for p in slow:
            draw.line([(px(s[1]), py(s[2] * MPH)) for s in p], fill=slow_colour + (255,), width=3 * k, joint='curve')
        for x, y in hard:
            draw.ellipse([px(x) - 3 * k, py(y) - 3 * k, px(x) + 3 * k, py(y) + 3 * k], fill=ink + (255,))
    label = Image.new('RGBA', (300 * k, 30 * k), (255, 255, 255, 0))
    ImageDraw.Draw(label).text((0, 0), 'speed of our ramp car (mph)', font=font(16), fill=muted)
    label = label.rotate(90, expand=True)
    image.paste(label, (22 * k, 300 * k), label)
    draw.text((28 * k, 722 * k), f'SUMO traffic (kinematic, not physics). The first {WARM_UP_S:.0f} s of each run '
                                 f'left out. Hard braking: {-HARD_M_S2} m/s² or more.', font=font(15), fill=muted)
    image.resize((width // k, height // k), Image.LANCZOS).save(args.out)
    print(args.out)


def _pen(k):
    from PIL import ImageFont
    return lambda size, bold=False: ImageFont.truetype(
        'C:/Windows/Fonts/arialbd.ttf' if bold else 'C:/Windows/Fonts/arial.ttf', size * k)


def paths(args):
    """Every car's path through the merge for one seed of two runs, one above the other: time across, place up, a
    line's shade its speed (drawn with Pillow from the saved positions; not the 3D viewer)."""
    from PIL import Image, ImageDraw
    k = 2
    width, panel = 1600 * k, 400 * k
    height = 150 * k + 2 * panel + 70 * k
    ink, muted, grid = (31, 35, 40), (89, 99, 110), (226, 230, 235)
    font = _pen(k)

    def shade(speed, road):                                  # dark: stopped; pale: 50 mph
        x = max(0., min(1., speed * MPH / 50.))
        slow, fast = ((150, 20, 20), (236, 205, 200)) if road == 'main' else ((14, 60, 150), (190, 212, 240))
        return tuple(int(slow[i] + (fast[i] - slow[i]) * x) for i in range(3))

    image = Image.new('RGB', (width, height), 'white')
    draw = ImageDraw.Draw(image)
    draw.text((30 * k, 20 * k), "The lane the ramp joins, before and after: every car's path through the Adams merge",
              font=font(26, True), fill=ink)
    draw.text((30 * k, 56 * k), f'Seed {args.seed} of the live scene. Each line is one car: time across, place up. '
              'A steep line is a fast car; a flat one is crawling. SUMO run, kinematic, not physics.',
              font=font(15), fill=muted)
    t0, t1, d0, d1 = 20., 180., AREA_MAIN_M, -AREA_AFTER_M
    left, right = 110 * k, width - 40 * k
    for i, (name, title) in enumerate(zip(args.names, args.titles or args.names)):
        top = 150 * k + i * (panel + 40 * k)
        bottom = top + panel - 40 * k
        px = lambda time: left + (right - left) * (time - t0) / (t1 - t0)
        py = lambda metres: top + (bottom - top) * (d0 - metres) / (d0 - d1)
        draw.text((left, top - 30 * k), title, font=font(18, True), fill=ink)
        for metres in (300, 200, 100, 0, -100, -200):
            draw.line([(left, py(metres)), (right, py(metres))], fill=(120, 130, 142) if metres == 0 else grid,
                      width=k if metres else 2 * k)
            draw.text((left - 10 * k, py(metres)), 'merge point' if metres == 0 else
                      (f'{metres} m before' if metres > 0 else f'{-metres} m after'), font=font(12), fill=muted,
                      anchor='rm')
        for time in range(20, 181, 20):
            draw.line([(px(time), top), (px(time), bottom)], fill=grid, width=k)
            if i == 1:
                draw.text((px(time), bottom + 8 * k), f'{time} s', font=font(13), fill=muted, anchor='ma')
        rows = json.loads((_folder(args) / f'{name}-s{args.seed}' / 'trace.json').read_text(encoding='utf-8'))
        lines, road_of = {}, {}
        for time, car, lane, position, speed, _ in rows:
            metres, road = place(lane, position, own_lane_only=True)
            if metres is None or time < t0 or not d1 <= metres <= d0:
                continue
            if road:
                road_of.setdefault(car, road)
            if car in road_of:
                lines.setdefault(car, []).append((time, metres, speed))
        for road in ('main', 'ramp'):
            for car, steps in lines.items():
                if road_of[car] != road:
                    continue
                for (ta, ma, _), (tb, mb, speed) in zip(steps, steps[1:]):
                    if tb - ta <= .25:
                        draw.line([(px(ta), py(ma)), (px(tb), py(mb))], fill=shade(speed, road),
                                  width=(2 if road == 'main' else 3) * k)
    x = 30 * k
    for road, text in (('main', 'main-road cars in the joined lane'), ('ramp', 'ramp cars (ours)')):
        for j in range(60):
            draw.line([(x + j * 2 * k, 100 * k), (x + j * 2 * k, 114 * k)], fill=shade(j / 60. * 50. / MPH, road),
                      width=2 * k)
        draw.text((x + 130 * k, 107 * k), f'{text}: dark = stopped, pale = 50 mph', font=font(15), fill=ink,
                  anchor='lm')
        x += 620 * k
    image.resize((width // k, height // k), Image.LANCZOS).save(args.out)
    print(args.out)


def lanes(args):
    """By seed: the median speed over the joined lane's last 160 m under each of two runs, and of the next lane over
    in the first (drawn with Pillow)."""
    from PIL import Image, ImageDraw
    next_lane = RIGHT_LANE[:-1] + '1'

    def medians(name):
        out = {}
        for path in (_folder(args)).glob(f'{name}-s*/trace.json'):
            rows = json.loads(path.read_text(encoding='utf-8'))
            end = max((r[3] for r in rows if r[2] == RIGHT_LANE), default=0.)
            speeds = {lane: [r[4] for r in rows if r[0] > WARM_UP_S and r[2] == lane and r[3] > end - 160.]
                      for lane in (RIGHT_LANE, next_lane)}
            out[int(path.parent.name.rsplit('-s', 1)[1])] = {
                lane: statistics.median(v) * MPH if v else None for lane, v in speeds.items()}
        return out

    first, second = medians(args.names[0]), medians(args.names[1])
    seeds = sorted(set(first) & set(second), key=lambda seed: first[seed][RIGHT_LANE])
    k = 2
    width, height = 1500 * k, (220 + 40 * len(seeds)) * k
    ink, muted, grid = (31, 35, 40), (89, 99, 110), (222, 227, 233)
    colours = (196, 67, 43), (36, 99, 196), (120, 130, 142)
    font = _pen(k)
    image = Image.new('RGB', (width, height), 'white')
    draw = ImageDraw.Draw(image)
    draw.text((30 * k, 22 * k), 'The lane the ramp joins, and the lane beside it, by seed', font=font(28, True),
              fill=ink)
    draw.text((30 * k, 60 * k), 'Median speed over the last 160 m before the Adams merge, one row per seed of the '
              'live scene. SUMO run, kinematic, not physics.', font=font(16), fill=muted)
    left, right, top, bottom = 150 * k, width - 60 * k, 170 * k, height - 80 * k
    px = lambda mph: left + (right - left) * mph / 55.
    row = (bottom - top) / max(len(seeds), 1)
    for mph in range(0, 56, 10):
        draw.line([(px(mph), top - 8 * k), (px(mph), bottom)], fill=grid, width=k)
        draw.text((px(mph), bottom + 10 * k), str(mph), font=font(15), fill=muted, anchor='ma')
    draw.text(((left + right) / 2, bottom + 38 * k), 'mph', font=font(15), fill=muted, anchor='ma')

    def mark(kind, x, y, colour, r=8 * k):
        if kind == 'circle':
            draw.ellipse([x - r, y - r, x + r, y + r], fill=colour, outline='white', width=2 * k)
        elif kind == 'diamond':
            draw.polygon([(x, y - r * 1.25), (x + r * 1.25, y), (x, y + r * 1.25), (x - r * 1.25, y)], fill=colour,
                         outline='white')
        else:
            draw.ellipse([x - r, y - r, x + r, y + r], outline=colour, width=3 * k)

    for i, seed in enumerate(seeds):
        y = top + row * (i + .5)
        a, b, beside = first[seed][RIGHT_LANE], second[seed][RIGHT_LANE], first[seed][next_lane]
        draw.text((left - 18 * k, y), f'seed {seed}', font=font(15), fill=muted, anchor='rm')
        draw.line([(px(min(a, b)), y), (px(beside), y)], fill=grid, width=3 * k)
        mark('ring', px(beside), y, colours[2])
        mark('circle', px(a), y, colours[0])
        mark('diamond', px(b), y, colours[1])
    titles = args.titles or args.names
    x = 30 * k
    for kind, colour, text in (('circle', colours[0], f'joined lane, {titles[0]}'),
                               ('diamond', colours[1], f'joined lane, {titles[1]}'),
                               ('ring', colours[2], f'next lane over ({titles[0]})')):
        mark(kind, x + 10 * k, 122 * k, colour)
        draw.text((x + 28 * k, 122 * k), text, font=font(16), fill=ink, anchor='lm')
        x += draw.textlength(text, font=font(16)) + 70 * k
    image.resize((width // k, height // k), Image.LANCZOS).save(args.out)
    print(args.out)


def next_lane_holes(rows, near_m=90., far_m=300.):
    """For every step of a car of ours in the joined lane between `far_m` and `near_m` before the conflict point,
    after the warm-up: (the hole beside it in the next lane, bumper to bumper of the cars ahead and behind there, m;
    the car's speed; the speed of the car behind there). Steps with no car on one side are left out."""
    by_time, out = {}, []
    for row in rows:
        if row[0] > WARM_UP_S and row[2] in (RIGHT_LANE, NEXT_LANE):
            by_time.setdefault(row[0], []).append(row)
    for step in by_time.values():
        there = sorted((r[3], r[4]) for r in step if r[2] == NEXT_LANE)
        for _, car, lane, position, speed, _ in step:
            if lane != RIGHT_LANE or not car.startswith('agent_') or not near_m <= place(lane, position)[0] <= far_m:
                continue
            ahead = next((r for r in there if r[0] > position), None)
            behind = next((r for r in reversed(there) if r[0] <= position), None)
            if ahead and behind:
                out.append((ahead[0] - behind[0] - CAR_M, speed, behind[1]))
    return out


def hole_needed(speed, seconds, braking_term=True):
    """The hole a lane change needs at equal speeds: the gap the rule asks ahead and behind, and the car between.
    The rule's gap is 2.5 m + the larger of `seconds` of travel and, with `braking_term`, the projected check's
    0.3 s of travel + the follower's stop at 4.5 m/s^2 less the leader's at 9 (highway_flow_rl_v03_rewards)."""
    gap = 2.5 + max(seconds * speed, .3 * speed + speed * speed / 18. if braking_term else 0.)
    return 2. * gap + CAR_M


def holes(args):
    """How long the holes in the next lane are beside our joined-lane cars, against what each rule needs (Pillow)."""
    from PIL import Image, ImageDraw
    found = []
    for rows in _runs(args.name, _folder(args), 'trace.json'):
        found += next_lane_holes(rows)
    lengths = sorted(hole for hole, _, _ in found)
    speed = statistics.median(behind for _, _, behind in found)
    rules = (('today (1.5 s)', hole_needed(speed, 1.5), (196, 67, 43)),
             ('1.0 s time gap only', hole_needed(speed, 1., False), (120, 130, 142)),
             ('0.7 s time gap only', hole_needed(speed, .7, False), (120, 130, 142)))
    share = lambda metres: sum(x >= metres for x in lengths) / len(lengths)
    k = 2
    width, height = 1400 * k, 640 * k
    ink, muted, grid, bar = (31, 35, 40), (89, 99, 110), (222, 227, 233), (36, 99, 196)
    font = _pen(k)
    image = Image.new('RGB', (width, height), 'white')
    draw = ImageDraw.Draw(image)
    draw.text((30 * k, 22 * k), 'The holes in the next lane are shorter than a lane change needs', font=font(28, True),
              fill=ink)
    draw.text((30 * k, 60 * k), f'Hole beside each car of ours in the joined lane, {len(lengths):,} moments on '
              f'{len(_runs(args.name, _folder(args)))} seeds of the live scene (median {lengths[len(lengths) // 2]:.0f} m).'
              ' SUMO runs, kinematic, not physics.', font=font(16), fill=muted)
    left, right, top, bottom = 90 * k, width - 50 * k, 200 * k, height - 90 * k
    step, last = 4., 120.
    counts = [0] * int(last / step)
    for x in lengths:
        counts[min(int(x / step), len(counts) - 1)] += 1
    tallest = max(counts) / len(lengths)
    px = lambda metres: left + (right - left) * metres / last
    py = lambda part: bottom - (bottom - top) * part / (tallest * 1.05)
    part = .0
    while part <= tallest * 1.05:
        draw.line([(left, py(part)), (right, py(part))], fill=grid, width=k)
        draw.text((left - 10 * k, py(part)), f'{100 * part:.0f}%', font=font(14), fill=muted, anchor='rm')
        part += .05
    for i, count in enumerate(counts):
        if count:
            y = py(count / len(lengths))
            draw.rounded_rectangle([px(i * step) + k, y, px((i + 1) * step) - k, bottom],
                                   radius=min(3 * k, (bottom - y) / 2.), fill=bar, corners=(True, True, False, False))
    for metres in range(0, int(last) + 1, 20):
        draw.text((px(metres), bottom + 10 * k), f'{metres} m', font=font(14), fill=muted, anchor='ma')
    draw.text(((left + right) / 2, bottom + 40 * k), 'hole in the next lane, bumper to bumper (the last bar: 116 m '
              'or more)', font=font(15), fill=muted, anchor='ma')
    for i, (label, metres, colour) in enumerate(reversed(rules)):
        y = top - 78 * k + i * 24 * k
        draw.line([(px(metres), y + 8 * k), (px(metres), bottom)], fill=colour, width=2 * k)
        draw.text((px(metres) + 8 * k, y), f'{label}: needs {metres:.0f} m; {100 * share(metres):.0f}% of holes are '
                  'that long', font=font(15), fill=ink, anchor='lm')
    draw.text((30 * k, height - 26 * k), f"Needs are at equal speeds of {speed * MPH:.0f} mph (the next lane's "
              "median): the rule's gap ahead, the car, the rule's gap behind. A long enough hole must also be "
              'beside the car.', font=font(14), fill=muted, anchor='lm')
    image.resize((width // k, height // k), Image.LANCZOS).save(args.out)
    print(args.out, {label: (round(metres, 1), round(share(metres), 3)) for label, metres, _ in rules},
          'median hole', round(lengths[len(lengths) // 2], 1), 'speed m/s', round(speed, 1))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = parser.add_subparsers(dest='command', required=True)
    r = sub.add_parser('run')
    r.add_argument('--name', required=True, help='the run folder; end it -s<seed> for `totals` and `chart`')
    r.add_argument('--seed', type=int, default=1)
    r.add_argument('--seconds', type=float, default=180.)
    r.add_argument('--total', type=int, default=1500, help='cars in the scene (2,000 in the runs before '
                   'December 7, 2026: name it for those)')
    r.add_argument('--ours', type=int, default=24)
    r.add_argument('--before', action='store_true', help='the scene as it ran until December 6, 2026')
    r.add_argument('--driver', help='the zipper merge\'s driver id instead of live_loop.ZIPPER_DRIVER')
    r.add_argument('--lane-gap', type=float, help='what-if: seconds a lane change of ours must leave (1.5 today)')
    r.add_argument('--time-gap-only', action='store_true', help='with --lane-gap: no braking term in the checks')
    r.add_argument('--no-driver-test', action='store_true', help='with --lane-gap: make-room moves skip the '
                   'own test of the driver')
    r.add_argument('--settings', help='JSON of ramp driver settings to change for this run')
    r.add_argument('--why', action='store_true', help='also write why.jsonl.gz: each decision of a car of ours '
                                                      'with the driver term that set it')
    r.add_argument('--loop', help='JSON of traffic/live_loop.SETTINGS to change for this run, for example '
                                  '{"rejoin_ramp_share": null} for put-backs with no wait for room')
    r.set_defaults(call=run)
    t = sub.add_parser('totals')
    t.add_argument('names', nargs='+')
    t.set_defaults(call=show_totals)
    a = sub.add_parser('area')
    a.add_argument('names', nargs='+')
    a.add_argument('--moves', action='store_true', help='list every move left of a car of ours')
    a.set_defaults(call=show_area)
    w = sub.add_parser('paths')
    w.add_argument('out')
    w.add_argument('seed', type=int)
    w.add_argument('names', nargs=2)
    w.add_argument('--titles', nargs=2)
    w.set_defaults(call=paths)
    n = sub.add_parser('lanes')
    n.add_argument('out')
    n.add_argument('names', nargs=2)
    n.add_argument('--titles', nargs=2)
    n.set_defaults(call=lanes)
    c = sub.add_parser('chart')
    c.add_argument('out')
    c.add_argument('names', nargs=2)
    c.add_argument('--titles', nargs=2)
    c.set_defaults(call=chart)
    o = sub.add_parser('holes')
    o.add_argument('out')
    o.add_argument('name')
    o.set_defaults(call=holes)
    for command in (r, t, a, w, n, c, o):
        command.add_argument('--dir', help='a folder under outputs/live-loop instead of merge-check')
    args = parser.parse_args(argv)
    args.call(args)


if __name__ == '__main__':
    main()

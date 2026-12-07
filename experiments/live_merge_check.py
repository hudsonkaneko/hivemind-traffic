"""The live SUMO scene's Adams merge, measured: one run per seed, and a chart of every ramp pass.

    python experiments/live_merge_check.py run --name after-s1 --seed 1
    python experiments/live_merge_check.py run --name before-s1 --seed 1 --before
    python experiments/live_merge_check.py run --name v14-s25 --seed 25 --driver rule:hivemind-v14-ramp
    python experiments/live_merge_check.py totals before after           (names without their -s<seed>)
    python experiments/live_merge_check.py area v14 v15                  (the merge area's delay, and queue starts)
    python experiments/live_merge_check.py chart OUT.png before after
    python experiments/live_merge_check.py paths OUT.png 25 v14 v15      (every car's path, one run above the other)
    python experiments/live_merge_check.py lanes OUT.png v14 v15         (the joined lane and the next, by seed)

`run` drives traffic/la_live.LaPolicyLoop (the live app's scene: SUMO on the whole LA model, the policy on the Adams
corridor) without a viewer and writes outputs/live-loop/merge-check/<name>/trace.json (per step and car on the
corridor: time, id, lane, lane position, speed, acceleration) and totals.json. `--before`: the scene as it ran from
3ab376c to December 6, 2026: driver v09-ramp at the zipper copy of the corridor, whose lane graph had no ramp
entry, so the ramp planner never ran (traffic/la_live.declare_ramp_entries). SUMO only (kinematic); nothing here is
a benchmark row. documentation/ramp-zipper-driver-v01.md has the results; `area`, `paths` and `lanes` are the
measures and pictures of documentation/ramp-commit-driver-v01.md. `--dir` names another folder under
outputs/live-loop for the runs.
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
MAIN_JUNCTION = ':n1_1'
RAMP_M, JUNCTION_M, MAIN_M = 192.8, 43.3, 412.2          # lane lengths in the LA network (ramp, junction, sb1_0)
AFTER = dict(sb2=0., sb3=103., sb4=209.7, sb5=316.4)     # where each edge after the junction starts, metres
CONFLICT_M, AREA_MAIN_M, AREA_RAMP_M, AREA_AFTER_M = 34., 300., 180., 250.
FREE_MAIN_M_S, FREE_RAMP_M_S = 23.5, 20.1
QUEUE_SLOW_M_S, QUEUE_FAST_M_S = 27. / MPH, 35. / MPH      # a queue start: under the first, behind a car over the second


def ramp_passes(rows):
    """Each pass of a car of ours over the ramp's last `LAST_M` and the junction lane, after the warm-up: a list of
    (time, metres from the ramp's end, speed, acceleration)."""
    length = max(r[3] for r in rows if r[2] == RAMP)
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
    ramp = max(r[3] for r in rows if r[2] == RAMP)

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
    before the run ends: counts, mean and 90th-percentile times by road, and the delay of all against free driving."""
    start, kind, times = {}, {}, dict(main=[], ramp=[])
    for time, car, lane, position, speed, _ in rows:
        metres, road = place(lane, position)
        if metres is None:
            continue
        begin = dict(main=AREA_MAIN_M, ramp=AREA_RAMP_M).get(road)
        if road and car not in kind and time > 20. and begin - 10. <= metres <= begin:
            kind[car], start[car] = road, time
        if car in start and metres <= -AREA_AFTER_M:
            times[kind[car]].append(time - start.pop(car))
    free = dict(main=(AREA_MAIN_M + AREA_AFTER_M) / FREE_MAIN_M_S,
                ramp=AREA_RAMP_M / FREE_RAMP_M_S + AREA_AFTER_M / FREE_MAIN_M_S)
    return dict(main=times['main'], ramp=times['ramp'],
                delay_s=round(sum(x - free[k] for k in times for x in times[k]), 1))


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


def run(args):
    os.chdir(ROOT)
    sys.path.insert(0, str(ROOT))
    from traffic import la_live, live_loop
    if args.before:
        live_loop.ZIPPER_DRIVER = live_loop.DRIVER
        la_live.declare_ramp_entries = lambda env, reference: None
    elif args.driver:
        live_loop.ZIPPER_DRIVER = args.driver
    out = _folder(args) / args.name
    out.mkdir(parents=True, exist_ok=True)
    scene = la_live.LaPolicyLoop(out / 'run', total=args.total, ours=args.ours, seed=args.seed)
    rows = []
    try:
        driver = scene.policy.driver_name
        for _ in range(int(args.seconds * 10)):
            scene.step()
            env = scene.policy.env
            for car, state in env.states.items():
                rows.append((round(env.time, 1), car, state['lane_id'], round(state['lane_position'], 1),
                             round(state['speed'], 2), round(state.get('acceleration', 0.), 2)))
        health = {k: v for k, v in dict(scene.policy.health).items() if isinstance(v, (int, float))}
    finally:
        scene.close()
    (out / 'trace.json').write_text(json.dumps(rows), encoding='utf-8')
    result = dict(name=args.name, seed=args.seed, before=bool(args.before), driver=driver, total=args.total,
                  ours=args.ours, seconds=args.seconds, collisions=health.get('collisions'), **totals(rows),
                  health=health)
    (out / 'totals.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    print(json.dumps(result))


def _folder(args):
    return ROOT / 'outputs/live-loop' / args.dir if getattr(args, 'dir', None) else OUT


def _runs(name, folder=None, file='totals.json'):
    found = sorted((folder or OUT).glob(f'{name}-s*/{file}'), key=lambda p: int(p.parent.name.rsplit('-s', 1)[1]))
    return [json.loads(p.read_text(encoding='utf-8')) for p in found]


def show_area(args):
    """Per name, over its seeds: the merge area's car counts, travel times and delay, and the queue starts."""
    for name in args.names:
        main, ramp, delay, starts = [], [], 0., []
        traces = _runs(name, _folder(args), 'trace.json')
        for rows in traces:
            area = merge_area(rows)
            main += area['main']
            ramp += area['ramp']
            delay += area['delay_s']
            starts += queue_starts(rows)
        ninth = lambda xs: round(sorted(xs)[int(.9 * len(xs))], 1) if xs else None
        mean = lambda xs: round(statistics.mean(xs), 1) if xs else None
        print(name, f'{len(traces)} seeds', dict(
            main_cars=len(main), main_mean_s=mean(main), main_90th_s=ninth(main), ramp_cars=len(ramp),
            ramp_mean_s=mean(ramp), ramp_90th_s=ninth(ramp), delay_s=round(delay),
            queue_starts=len(starts), of_ours_behind_a_ramp_car=sum(s['ours'] and s['behind_ramp_car'] for s in starts)))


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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = parser.add_subparsers(dest='command', required=True)
    r = sub.add_parser('run')
    r.add_argument('--name', required=True, help='the run folder; end it -s<seed> for `totals` and `chart`')
    r.add_argument('--seed', type=int, default=1)
    r.add_argument('--seconds', type=float, default=180.)
    r.add_argument('--total', type=int, default=2000)
    r.add_argument('--ours', type=int, default=24)
    r.add_argument('--before', action='store_true', help='the scene as it ran until December 6, 2026')
    r.add_argument('--driver', help='the zipper merge\'s driver id instead of live_loop.ZIPPER_DRIVER')
    r.set_defaults(call=run)
    t = sub.add_parser('totals')
    t.add_argument('names', nargs='+')
    t.set_defaults(call=show_totals)
    a = sub.add_parser('area')
    a.add_argument('names', nargs='+')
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
    for command in (r, t, a, w, n, c):
        command.add_argument('--dir', help='a folder under outputs/live-loop instead of merge-check')
    args = parser.parse_args(argv)
    args.call(args)


if __name__ == '__main__':
    main()

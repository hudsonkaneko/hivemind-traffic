"""The live SUMO scene's Adams merge, measured: one run per seed, and a chart of every ramp pass.

    python experiments/live_merge_check.py run --name after-s1 --seed 1
    python experiments/live_merge_check.py run --name before-s1 --seed 1 --before
    python experiments/live_merge_check.py totals before after           (names without their -s<seed>)
    python experiments/live_merge_check.py chart OUT.png before after

`run` drives traffic/la_live.LaPolicyLoop (the live app's scene: SUMO on the whole LA model, the policy on the Adams
corridor) without a viewer and writes outputs/live-loop/merge-check/<name>/trace.json (per step and car on the
corridor: time, id, lane, lane position, speed, acceleration) and totals.json. `--before`: the scene as it ran from
3ab376c to December 6, 2026: driver v09-ramp at the zipper copy of the corridor, whose lane graph had no ramp
entry, so the ramp planner never ran (traffic/la_live.declare_ramp_entries). SUMO only (kinematic); nothing here is
a benchmark row. documentation/ramp-zipper-driver-v01.md has the results.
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


def run(args):
    os.chdir(ROOT)
    sys.path.insert(0, str(ROOT))
    from traffic import la_live, live_loop
    if args.before:
        live_loop.ZIPPER_DRIVER = live_loop.DRIVER
        la_live.declare_ramp_entries = lambda env, reference: None
    out = OUT / args.name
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


def _runs(name):
    found = sorted(OUT.glob(f'{name}-s*/totals.json'), key=lambda p: int(p.parent.name.rsplit('-s', 1)[1]))
    return [json.loads(p.read_text(encoding='utf-8')) for p in found]


def show_totals(args):
    keys = ('ramp_passes', 'passes_under_11_mph', 'passes_under_20_mph', 'hard_brake_steps_ours',
            'hard_brake_steps_sumo', 'steps_at_3_m_s2_ours', 'steps_at_3_m_s2_sumo', 'collisions')
    for name in args.names:
        runs = _runs(name)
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
        for path in sorted(OUT.glob(f'{name}-s*/trace.json')):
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
    r.set_defaults(call=run)
    t = sub.add_parser('totals')
    t.add_argument('names', nargs='+')
    t.set_defaults(call=show_totals)
    c = sub.add_parser('chart')
    c.add_argument('out')
    c.add_argument('names', nargs=2)
    c.add_argument('--titles', nargs=2)
    c.set_defaults(call=chart)
    args = parser.parse_args(argv)
    args.call(args)


if __name__ == '__main__':
    main()

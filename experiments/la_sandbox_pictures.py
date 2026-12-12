"""The pictures of a sandbox check (experiments/la_sandbox_check.py), drawn with Pillow.

- `maps`: every car on the model at a minute mark. A dot's blue is its speed (dark: slow, light: fast), a red
  square is a car standing still, a black ring is a policy car.
- `charts`: the per-car numbers as histograms, policy cars against SUMO's, each as a share of its own kind.
- `worst`: the speed over the run of the slowest policy cars and of the cars that stood longest.
Text is ink; colour carries the kind of car only (blue SUMO, orange policy: the Okabe-Ito pair).
"""
from __future__ import annotations

from pathlib import Path

MPH = 2.2369362920544
INK, MUTED, GRID, PAPER = (28, 28, 30), (105, 105, 112), (226, 226, 230), (252, 252, 250)
SUMO, POLICY, STANDING, ROAD = (0, 114, 178), (213, 94, 0), (200, 16, 46), (214, 214, 218)
SLOW, FAST = (8, 36, 96), (170, 208, 240)               # the map's speed ramp, one hue
TOP_MPH = 70.


def _font(size, bold=False):
    from PIL import ImageFont
    for name in (('arialbd.ttf', 'DejaVuSans-Bold.ttf') if bold else ('arial.ttf', 'DejaVuSans.ttf')):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def _ramp(mph):
    f = max(0., min(1., mph / TOP_MPH))
    return tuple(round(a + (b - a) * f) for a, b in zip(SLOW, FAST))


def maps(out, places, shapes, policy, size=1800, margin=70, top=110):
    """One picture per (minute, {car: (x, y, speed)}) of `places`; `shapes`: {lane: [(x, y), ...]}."""
    from PIL import Image, ImageDraw
    xs = [p[0] for shape in shapes.values() for p in shape]
    ys = [p[1] for shape in shapes.values() for p in shape]
    scale = (size - 2 * margin) / max(max(xs) - min(xs), max(ys) - min(ys))
    at = lambda x, y: (margin + (x - min(xs)) * scale, top + size - margin - (y - min(ys)) * scale)
    paths = []
    for minute, cars in places:
        image = Image.new('RGB', (size, size + top), PAPER)
        draw = ImageDraw.Draw(image)
        for shape in shapes.values():
            draw.line([at(x, y) for x, y in shape], fill=ROAD, width=2)
        standing = 0
        for car, (x, y, speed) in sorted(cars.items(), key=lambda item: (item[0] in policy, -item[1][2])):
            px, py = at(x, y)
            if speed < .5:
                standing += 1
                draw.rectangle((px - 4, py - 4, px + 4, py + 4), fill=STANDING, outline=INK)
            else:
                draw.ellipse((px - 3, py - 3, px + 3, py + 3), fill=_ramp(speed * MPH))
            if car in policy:
                draw.ellipse((px - 7, py - 7, px + 7, py + 7), outline=INK, width=2)
        speeds = [c[2] for c in cars.values()]
        draw.text((margin, 24), f'Minute {minute:g}: {len(cars):,} cars, {sum(1 for c in cars if c in policy)} policy cars',
                  fill=INK, font=_font(30, True))
        draw.text((margin, 66), f'mean {sum(speeds) / len(speeds) * MPH:.0f} mph, {standing} standing still. '
                  'SUMO simulation (kinematic), not physics.', fill=MUTED, font=_font(22))
        x0, y0 = size - margin - 400, 40                                    # the key, beside the title
        for k in range(200):
            draw.line((x0 + k, y0, x0 + k, y0 + 16), fill=_ramp(k / 199 * TOP_MPH))
        draw.text((x0, y0 + 20), '0 mph', fill=MUTED, font=_font(18))
        draw.text((x0 + 150, y0 + 20), f'{TOP_MPH:.0f} mph', fill=MUTED, font=_font(18))
        draw.rectangle((x0 + 236, y0 + 2, x0 + 248, y0 + 14), fill=STANDING, outline=INK)
        draw.text((x0 + 256, y0 - 2), 'standing still', fill=INK, font=_font(18))
        draw.ellipse((x0 + 235, y0 + 28, x0 + 249, y0 + 42), outline=INK, width=2)
        draw.text((x0 + 256, y0 + 24), 'policy car', fill=INK, font=_font(18))
        path = Path(out) / f'map-{minute:05.2f}.png'.replace('.00', '')
        image.save(path)
        paths.append(path)
    return paths


def _panel(draw, box, title, series, low, high, bins=24, unit=''):
    """Histograms of `series` ({name: (values, colour)}) as shares of each kind, as outlined steps."""
    x0, y0, x1, y1 = box
    draw.text((x0, y0 - 34), title, fill=INK, font=_font(20, True))
    counts = {}
    for name, (values, colour) in series.items():
        values = [v for v in values if v is not None]
        row = [0] * bins
        for v in values:
            row[max(0, min(bins - 1, int((v - low) / max(high - low, 1e-9) * bins)))] += 1
        counts[name] = ([c / max(len(values), 1) for c in row], colour, len(values))
    top = max([max(row) for row, _, _ in counts.values()] + [1e-9])
    for k in range(5):
        y = y1 - (y1 - y0) * k / 4
        draw.line((x0, y, x1, y), fill=GRID)
        draw.text((x0 - 46, y - 9), f'{top * k / 4 * 100:.0f}%', fill=MUTED, font=_font(15))
    width = (x1 - x0) / bins
    for name, (row, colour, n) in counts.items():
        points = []
        for k, share in enumerate(row):
            y = y1 - (y1 - y0) * share / top
            points += [(x0 + k * width, y), (x0 + (k + 1) * width, y)]
        draw.line([(x0, y1)] + points + [(x1, y1)], fill=colour, width=3, joint='curve')
    for k in range(5):
        value = low + (high - low) * k / 4
        draw.text((x0 + (x1 - x0) * k / 4 - 12, y1 + 6), f'{value:g}', fill=MUTED, font=_font(15))
    draw.text((x1 - 60, y1 + 26), unit, fill=MUTED, font=_font(15))
    return counts


def charts(path, rows, summary, size=(1800, 1180)):
    from PIL import Image, ImageDraw
    image = Image.new('RGB', size, PAPER)
    draw = ImageDraw.Draw(image)
    policy = [r for r in rows if r['who'] == 'policy']
    sumo = [r for r in rows if r['who'] == 'sumo']
    draw.text((60, 20), f"Every car of the run: {summary['total']:,} cars, {summary['policy']} policy, "
              f"{summary['minutes']:g} minutes, seed {summary['seed']}", fill=INK, font=_font(30, True))
    draw.text((60, 60), f"Share of each kind of car. SUMO simulation (kinematic). The scene ran at "
              f"{summary['of_real_time']} of real time.", fill=MUTED, font=_font(20))
    draw.line((1340, 34, 1380, 34), fill=POLICY, width=4)
    draw.text((1390, 22), f'policy cars ({len(policy)})', fill=INK, font=_font(20))
    draw.line((1340, 64, 1380, 64), fill=SUMO, width=4)
    draw.text((1390, 52), f"SUMO's cars ({len(sumo):,})", fill=INK, font=_font(20))
    panels = (('Mean speed over the run', 'mean_mph', 0, 70, 'mph'),
              ('Cruising speed on main lanes (90th percentile)', 'cruise_mph', 30, 75, 'mph'),
              ('Time standing still, in all', 'stood_s', 0, max(10., max(r['stood_s'] for r in rows)), 's'),
              ('Longest single stand', 'longest_stand_s', 0, max(10., max(r['longest_stand_s'] for r in rows)), 's'),
              ('Hard-braking events (-4.5 m/s2 or harder)', 'hard_brake_events', 0,
               max(8, max(r['hard_brake_events'] for r in rows)), 'events'),
              ('Median time gap behind the car ahead, above 22 mph', 'median_gap_s', 0, 5, 's'))
    for k, (title, field, low, high, unit) in enumerate(panels):
        col, line = k % 3, k // 3
        box = (110 + col * 580, 170 + line * 520, 110 + col * 580 + 470, 170 + line * 520 + 360)
        _panel(draw, box, title, {'policy': ([r.get(field) for r in policy], POLICY),
                                  'sumo': ([r.get(field) for r in sumo], SUMO)}, low, high, unit=unit)
    image.save(path)
    return path


def worst(path, rows, speed, ids, summary, each=5, size=(1800, 1240)):
    """Speed over the run of the `each` slowest policy cars and the `each` cars that stood longest."""
    from PIL import Image, ImageDraw
    column = {car: j for j, car in enumerate(ids)}
    slow = sorted((r for r in rows if r['who'] == 'policy'), key=lambda r: r['mean_mph'])[:each]
    stood = sorted((r for r in rows if r not in slow), key=lambda r: -r['longest_stand_s'])[:each]
    picked = [(r, 'slowest policy cars') for r in slow] + [(r, 'longest stand') for r in stood]
    image = Image.new('RGB', size, PAPER)
    draw = ImageDraw.Draw(image)
    draw.text((60, 20), 'The worst cars of the run: speed over time', fill=INK, font=_font(30, True))
    draw.text((60, 60), f"{each} slowest policy cars, then the {each} other cars that stood longest. 0 to 70 mph in "
              'each strip. SUMO simulation (kinematic).', fill=MUTED, font=_font(20))
    steps = speed.shape[0]
    x0, x1, top, height = 60, size[0] - 60, 120, (size[1] - 170) / max(len(picked), 1)
    for k, (row, why) in enumerate(picked):
        y0, y1 = top + k * height + 30, top + (k + 1) * height - 8
        colour = POLICY if row['who'] == 'policy' else SUMO
        where = f", longest stand {row['longest_stand_s']:g} s on {row['longest_stand_lane']} at " \
                f"{row['longest_stand_t']:g} s" if row['longest_stand_s'] else ', never stood'
        draw.text((x0, y0 - 26), f"{row['car']} ({'policy' if row['who'] == 'policy' else 'SUMO'}): mean "
                  f"{row['mean_mph']:.0f} mph{where}; {row['hard_brake_events']} hard-braking events",
                  fill=INK, font=_font(17))
        draw.line((x0, y1, x1, y1), fill=GRID)
        draw.line((x0, y0, x1, y0), fill=GRID)
        trace = speed[:, column[row['car']]] * MPH
        stride = max(1, steps // (x1 - x0))
        points = [(x0 + (x1 - x0) * i / max(steps - 1, 1), y1 - (y1 - y0) * min(float(trace[i]), TOP_MPH) / TOP_MPH)
                  for i in range(0, steps, stride)]
        draw.line(points, fill=colour, width=2)
    for k in range(6):
        x = x0 + (x1 - x0) * k / 5
        draw.text((x - 16, size[1] - 40), f'{summary["minutes"] * k / 5:g} min', fill=MUTED, font=_font(16))
    image.save(path)
    return path

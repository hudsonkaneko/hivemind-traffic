"""Hive-mind showcase, the close line: moments of its SUMO runs drawn to scale, each from the run's own recording.

A strip is one moment: the cars where SUMO recorded them, along 150 m of road, driving right. It is a drawing of
recorded positions, so a reader can see the gaps in car lengths without a renderer. It is not a film frame and
nothing in it is physics.

    python -m experiments.hivemind_line_sheet --out outputs/hivemind-mappo/close-line-01/sheets/close-line-moments.png

The runs are the checks of experiments/hivemind_line.py (`RUNS` names the recording each section reads). Every number
written on the sheet is measured from the frame drawn.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SURFACE, INK, MUTED, LANE, EDGE = '#fcfcfb', '#0b0b0b', '#52514e', '#ecebe6', '#c9c7be'
LINE_CAR, OTHER_CAR = '#eb6834', '#2a78d6'           # the reference palette's slots 2 and 1 (validated together)
CAR_M, WIDTH_M, LANE_M, STRETCH_M = 4.8, 1.8, 3.7, 150.
W, MARGIN = 1700, 50
SCALE = (W - 2 * MARGIN) / STRETCH_M
BOLD, REGULAR = 'C:/Windows/Fonts/segoeuib.ttf', 'C:/Windows/Fonts/segoeui.ttf'
MPH = 2.23694
LINE = tuple(f'agent_{i}' for i in range(8))
# section -> (the check's record, the moments drawn)
# The braking run's middle moment is its slowest and closest: 24.5 s, 1.5 s after the first car lets off.
RUNS = dict(steady=('L1-beside', (15.,)), brake=('L1-brake-2', (20., 24.5, 33.6)),
            silent=('L1-silent-3', (20., 24., 44.)))


def frames(recording):
    data = json.loads((Path(recording) / 'recording.json').read_text(encoding='utf-8'))
    return {round(f['time'], 1): {v['id']: v for v in f['vehicles']} for f in data['frames']}


def along(vehicle, heading_deg):
    """A car's front end along the road, in metres: its position on the direction of travel (SUMO's heading: 0 is
    north, clockwise)."""
    h = math.radians(heading_deg)
    return vehicle['x'] * math.sin(h) + vehicle['y'] * math.cos(h)


def moment(frame, line=LINE):
    """One recorded moment as the sheet draws it: every car's front end along the road measured back from the
    line's first car (0 for that car, negative behind it), its lane counted from the right, and its speed; and the
    line's gaps, front to back."""
    lead = frame[line[0]]
    origin = along(lead, lead['heading'])
    cars = {name: dict(s=along(v, lead['heading']) - origin, lane=(v.get('lane_identity') or {}).get('index_from_right'),
                       speed=v['speed'], ours=name in line) for name, v in frame.items()}
    gaps = [cars[a]['s'] - cars[b]['s'] - frame[a].get('length', CAR_M) for a, b in zip(line, line[1:])]
    return cars, gaps


def _fonts():
    from PIL import ImageFont
    return dict(title=ImageFont.truetype(BOLD, 44), head=ImageFont.truetype(BOLD, 34),
                text=ImageFont.truetype(REGULAR, 29), small=ImageFont.truetype(REGULAR, 25),
                bold=ImageFont.truetype(BOLD, 27))


def _strip(draw, fonts, top, cars, lanes, note, marked=None):
    """One strip: `lanes` (counted from the right) drawn bottom to top, the line's middle at the strip's middle."""
    line = sorted(c['s'] for c in cars.values() if c['ours'])
    centre = (line[0] - CAR_M + line[-1]) / 2.
    lane_px = LANE_M * SCALE
    draw.text((MARGIN, top), note, font=fonts['text'], fill=INK)
    road_top = top + 44
    draw.rectangle((MARGIN, road_top, W - MARGIN, road_top + lane_px * len(lanes)), fill=LANE)
    for k in range(len(lanes) + 1):
        draw.line((MARGIN, road_top + k * lane_px, W - MARGIN, road_top + k * lane_px), fill=EDGE, width=2)
    for name, c in cars.items():
        if c['lane'] not in lanes:
            continue
        row = len(lanes) - 1 - lanes.index(c['lane'])          # the right-hand lane at the bottom
        front = MARGIN + (STRETCH_M / 2. + (c['s'] - centre)) * SCALE
        rear = front - CAR_M * SCALE
        if front < MARGIN + 4 or rear > W - MARGIN - 4:
            continue
        rear, front = max(rear, MARGIN), min(front, W - MARGIN)
        mid = road_top + (row + .5) * lane_px
        half = WIDTH_M * SCALE / 2.
        draw.rounded_rectangle((rear, mid - half, front, mid + half), radius=4, fill=LINE_CAR if c['ours'] else OTHER_CAR)
        if front - rear > 20:
            draw.rectangle((front - 12, mid - half + 3, front - 8, mid + half - 3), fill=SURFACE)   # the windscreen
        if name == marked:                                     # named under the road, clear of the strip's note
            draw.text((rear - 22, road_top + lane_px * len(lanes) + 4), 'radio off', font=fonts['small'], fill=INK)
    return road_top + lane_px * len(lanes) + (34 if marked else 0)


def _mph(speeds):
    low, high = min(speeds) * MPH, max(speeds) * MPH
    return f'{low:.0f} mph' if high - low < 1. else f'{low:.0f} to {high:.0f} mph'


def _gaps(gaps):
    low, high = min(gaps), max(gaps)
    return f'{low:.1f} m' if high - low < .15 else f'{low:.1f} to {high:.1f} m'


def draw_sheet(base, out):
    """Draw the sheet from the checks' recordings under `base`; returns what was written on it."""
    from PIL import Image, ImageDraw
    fonts, base = _fonts(), Path(base)
    lane_px = LANE_M * SCALE
    height = 2010
    image = Image.new('RGB', (W, height), SURFACE)
    draw = ImageDraw.Draw(image)
    said = {}
    y = 36
    draw.text((MARGIN, y), 'The close line in SUMO: eight of our cars 7.9 m apart at 60 mph', font=fonts['title'], fill=INK)
    y += 62
    draw.text((MARGIN, y), 'Each strip is one moment of a staged run, drawn to scale from its recording: 150 m of road, '
              'cars driving right.', font=fonts['text'], fill=MUTED)
    y += 38
    draw.text((MARGIN, y), 'A staged demonstration in SUMO, not a benchmark result and not a physics drive.',
              font=fonts['text'], fill=MUTED)
    y += 54
    x = MARGIN
    for colour, label in ((LINE_CAR, 'Our cars following by the close rule'),
                          (OTHER_CAR, 'Our cars following by the ordinary rule')):
        draw.rounded_rectangle((x, y + 9, x + 44, y + 27), radius=4, fill=colour)
        draw.text((x + 56, y - 2), label, font=fonts['text'], fill=MUTED)
        x += 56 + draw.textlength(label, font=fonts['text']) + 48
    y += 62

    # 1. steady, with the lanes beside it
    record, times = RUNS['steady']
    found = frames(base / 'isaac-input' / record)
    cars, gaps = moment(found[times[0]])
    beside = {}
    for lane in (1, 3):
        behind = sorted((c['s'] for c in cars.values() if c['lane'] == lane), reverse=True)
        beside[lane] = [a - b - CAR_M for a, b in zip(behind, behind[1:])]
    others = [g for group in beside.values() for g in group]
    speeds = [c['speed'] for c in cars.values() if c['ours']]
    draw.text((MARGIN, y), '1. Steady', font=fonts['head'], fill=INK)
    y += 50
    note = (f'{times[0]:g} s in: the line is {_gaps(gaps)} apart ({sum(gaps) / len(gaps) / CAR_M:.1f} car lengths) at '
            f'{_mph(speeds)}. The cars beside it are {_gaps(others)} apart.')
    said['steady'] = dict(t=times[0], gaps_m=[round(min(gaps), 2), round(max(gaps), 2)],
                          beside_m=[round(min(others), 1), round(max(others), 1)], note=note)
    y = _strip(draw, fonts, y, cars, [1, 2, 3], note) + 44

    # 2. the hardest braking; 3. a radio stops
    for key, title, marked in (('brake', '2. The first car brakes from 60 to 30 mph, up to its hardest braking, from 20 s', None),
                               ('silent', "3. The fourth car's radio stops at 20 s", 'agent_3')):
        record, times = RUNS[key]
        found = frames(base / 'isaac-input' / record)
        draw.text((MARGIN, y), title, font=fonts['head'], fill=INK)
        y += 50
        said[key] = []
        for t in times:
            cars, gaps = moment(found[t])
            cars = {name: c for name, c in cars.items() if c['ours']}
            speeds = [c['speed'] for c in cars.values()]
            if key == 'silent' and t > 20.:
                rest = gaps[:3] + gaps[4:]
                behind, ahead = _mph(speeds[4:]), _mph(speeds[:4])
                note = (f'{t:g} s: {gaps[3]:.1f} m behind the silent car; the other gaps {_gaps(rest)}. '
                        + (f'All eight at {ahead}.' if behind == ahead else
                           f'The four behind it at {behind}, the four ahead at {ahead}.'))
            else:
                note = f'{t:g} s: {_gaps(gaps)} apart at {_mph(speeds)}.'
            said[key].append(dict(t=t, gaps_m=[round(g, 2) for g in gaps], note=note))
            y = _strip(draw, fonts, y, cars, [2], note, marked=marked if t > 20. else None) + 26
        y += 22

    # the scale
    draw.line((MARGIN, y, MARGIN + 50 * SCALE, y), fill=INK, width=3)
    for metres in (0, 10, 20, 30, 40, 50):
        x = MARGIN + metres * SCALE
        draw.line((x, y - 8, x, y + 8), fill=INK, width=3)
        draw.text((x - 10, y + 14), str(metres), font=fonts['small'], fill=MUTED)
    draw.text((MARGIN + 50 * SCALE + 26, y - 18), 'metres. Each car is 4.8 m long.', font=fonts['small'], fill=MUTED)
    y += 70
    image = image.crop((0, 0, W, min(height, y)))
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    image.save(out)
    return dict(file=str(out), size=list(image.size), runs={k: v[0] for k, v in RUNS.items()}, said=said)


# The still for the user to judge before any film: two views of one moment of the picture's run, drawn by the
# project's replay renderer (experiments/hivemind_render.py; the renderer itself is unchanged). (folder, the rows of
# the 720-line frame kept, what the view is)
STILL_T = 15.
STILL_VIEWS = (('still-01', (262, 492), 'From the side: all eight cars of the line, and two in each lane beside it'),
               ('still-02', (150, 720), 'From behind the last car'))


def compose_still(base, out):
    """The two rendered views of `STILL_T` one above the other, with what the recording says of that moment.
    Returns what was written on it."""
    from PIL import Image, ImageDraw
    fonts, base = _fonts(), Path(base)
    cars, gaps = moment(frames(base / 'isaac-input' / RUNS['steady'][0])[STILL_T])
    others = []
    for lane in (1, 3):
        behind = sorted((c['s'] for c in cars.values() if c['lane'] == lane), reverse=True)
        others += [a - b - CAR_M for a, b in zip(behind, behind[1:])]
    speeds = [c['speed'] for c in cars.values() if c['ours']]
    head = f'Eight of our cars {_gaps(gaps)} apart at {_mph(speeds)}'
    lines = [f'Yellow: the close line, {sum(gaps) / len(gaps) / CAR_M:.1f} car lengths apart. Cyan: the same cars under '
             f'the ordinary rule, {_gaps(others)} apart.',
             f'A staged SUMO run at {STILL_T:g} s, drawn as a kinematic replay. Not physics and not a benchmark result.']
    views = []
    for folder, (top, bottom), what in STILL_VIEWS:
        frame = Image.open(base / 'renders' / folder / 'frames' / '00000.png').convert('RGB')
        views.append((frame.crop((0, top, frame.width, bottom)), what))
    width = views[0][0].width
    height = 150 + sum(view.height + 52 for view, _ in views) + 16
    image = Image.new('RGB', (width, height), SURFACE)
    draw = ImageDraw.Draw(image)
    draw.text((24, 16), head, font=fonts['head'], fill=INK)
    for k, line in enumerate(lines):
        draw.text((24, 66 + 34 * k), line, font=fonts['small'], fill=MUTED)
    y = 150
    for view, what in views:
        draw.text((24, y), what, font=fonts['bold'], fill=INK)
        image.paste(view, (0, y + 40))
        y += view.height + 52
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    image.save(out)
    return dict(file=str(out), size=list(image.size), t=STILL_T, head=head, lines=lines,
                views=[folder for folder, _, _ in STILL_VIEWS])


def main(argv=None):
    from experiments import hivemind_line as L
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--base', default=str(L.OUT))
    parser.add_argument('--out', required=True)
    parser.add_argument('--still', action='store_true', help='compose the rendered still, not the drawn sheet')
    args = parser.parse_args(argv)
    print(json.dumps((compose_still if args.still else draw_sheet)(args.base, args.out), indent=1))


if __name__ == '__main__':
    main()

"""Hive-mind showcase, the merge into the close line on the LA model: its film.

The user, December 4, 2026: "Yes, film it", in answer to "Film LA run 2 as it is, with its missed line said on
screen?" (documentation/hivemind-line-merge-la-v01.md, decision M-2).

One clip of one saved run: the second staged run on the LA model (record `M2-la-merge-2`), from its first recorded
frame to 18 s. No run is made for the film. The project's replay renderer, unchanged
(scripts/render_i110_merge_replay.py through experiments/hivemind_render.py), draws it twice over the LA road model,
with every car at the height of the model's lanes, as it drew the still the user saw: from above and beside our car
from the ramp, and from behind it. The film puts the two views one above the other.

**The film is a kinematic replay: each car is drawn where SUMO recorded it.** Nothing is driven with physics, and a
staged run is not a benchmark result. The film says so on every frame, and it says that this run missed one of the
ten lines fixed before it ran.

What is written on a frame is never typed in:
- the clock, the gaps and the speeds are measured from the recording at that frame's time, with the judge's own
  measure (experiments/hivemind_join: `in_order`, `gaps`); the gap the place needs is the driver's own rule
  (traffic/hivemind_merge.hole_gap with the driver's gap settings), at the recorded speeds;
- the radio messages are the episode's own log (`hivemind.events` of its report), and the phases start at the times
  the judge measured (`measured` in the run's evidence);
- a label over a car, or a bracket on the road, is placed by projecting the car's recorded position, at the height
  the renderer drew it, through the camera pose the renderer saved for that frame (`project`);
- the result on the last frame is the evidence's own ten lines, their values and their limits;
- before the film is put together, every frame of the upper view is checked against the recording: the hood and the
  boot of every car must be that car's colour where the recording puts them (`frame_check`).

Three moments 0.1 s apart are held on screen, so that they can be read, and the clock says "paused" while they are:
the ask, the pick of a place and the agreement. The last frame is held too, with the result.

    python -m experiments.hivemind_merge_film framing                     # is every car in each picture?
    python -m experiments.hivemind_merge_film commands --ffmpeg <ffmpeg>  # the two render commands
    python -m experiments.hivemind_merge_film check                       # every upper frame against its recording
    python -m experiments.hivemind_merge_film compose --ffmpeg <ffmpeg>   # the film
    python -m experiments.hivemind_merge_film record --watched <notes.json>
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import math
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import hivemind_join as J  # noqa: E402
from experiments import hivemind_line_film as F  # noqa: E402

SCHEMA = 'hivemind_line_merge_film_v01'
RECORD, CHECK = 'M2-la-merge-2', 'la-merge'
TITLE = 'Our car merges into a close line of seven, on the LA model'
LABEL = ('Kinematic replay of a staged SUMO run over the LA road model: each car is drawn where SUMO recorded it. '
         'Not physics, not a benchmark result.')
KEY = ('Amber: our car from the ramp. Cyan: our line of seven, numbered from the front. All eight cars are ours; '
       'there is no other traffic.')
WINDOW = (.1, 18.)
FPS, DT = F.FPS, F.DT
FRAME, F_PX = F.FRAME, F.F_PX
SIZE = (1280, 1080)
# Each pass the renderer asks for becomes PASSES, so a pose is drawn 60 times before its frame is saved. With 12 (the
# close line's follow cameras, and the still) every car here carried a streak in front of and behind it, and its wheels
# blurred: the picture had not settled from the pose before. Tested on 13.5 to 14.3 s on December 4: with 60 the cars
# are sharp; with 12 and FXAA in place of the default DLSS they are not. (renders/test-u20-side, test-fxaa-side)
PASSES = 20
ISAAC_PYTHON = F.ISAAC_PYTHON
ROAD_MODEL = 'highway_usd/la_10_110/la_10_110_flat.usdc'
# Over the LA road model the renderer's denoiser leaves a trail behind every moving car (hivemind_film's lesson), so
# it is off, as it was for the still.
RENDER_SETTINGS = ('/rtx-transient/dldenoiser/enabled=false',)
RAMP = 'agent_0'
LINE = tuple(f'agent_{i}' for i in range(1, 8))
CARS = (RAMP,) + LINE
CAR_M, MPH = F.CAR_M, F.MPH
# A view: where the camera stands from the point it looks at (metres east, north, up; the renderer's follow camera
# looks at a point 8 m south of where it has followed our car to), the rows of the 720-line frame the film keeps, and
# the cars that must stay in the picture. From above (the still's camera) all eight stay in for the whole clip. From
# behind, the cars behind our car's place pass beside the camera, so only our car and the cars around its place
# must stay in.
VIEWS = dict(
    side=dict(offset=(-24., -50., 50.), rows=(95, 445), what='From above, beside our car from the ramp', cars=CARS),
    behind=dict(offset=(-55., 0., 20.), rows=(200, 600), what='From behind our car from the ramp',
                cars=(RAMP, 'agent_3', 'agent_4', 'agent_5', 'agent_6')))
UPPER, LOWER = 'side', 'behind'
HOLD = dict(ask=12, confirm=10, acked=14)   # extra frames each of the three radio moments is held
END_HOLD = 45                                # extra frames the last frame is held, with the result
SHOW_S = 1.5                                 # how long a message's label stays over its car, in run time
# Where each part sits on a film frame (pixels from the top). Each view carries its caption in its top left corner.
LAYOUT = dict(title=10, phase=50, upper=92, readout=452, lower=598, label=1008, key=1036)
LINE_STEP = 30
SURFACE, INK, MUTED, PANEL = F.SURFACE, F.INK, F.MUTED, (252, 252, 251, 238)
BOLD, REGULAR = F.BOLD, F.REGULAR
AMBER, CYAN = 'amber', 'cyan'


# --------------------------------------------------------------------------- the run

def base_dir():
    return J.OUT


def times():
    """The times of the drawn frames: one per 0.1 s of the window, both ends in."""
    start, end = WINDOW
    return [round(start + DT * k, 1) for k in range(int(round((end - start) / DT)) + 1)]


def recorded(base=None):
    """{time: {car: its recorded state}} of the window."""
    base = Path(base or base_dir())
    data = json.loads((base / 'isaac-input' / RECORD / 'recording.json').read_text(encoding='utf-8'))
    found = {round(f['time'], 1): {v['id']: v for v in f['vehicles']} for f in data['frames']}
    return {t: found[t] for t in times()}


def evidence():
    return json.loads((J.EVIDENCE / f'{RECORD}.json').read_text(encoding='utf-8'))


def radio(base=None):
    """The episode's own log of the calls: its `hivemind.events`, in order."""
    base = Path(base or base_dir())
    summary = json.loads((base / f'{RECORD}.json').read_text(encoding='utf-8'))
    report = json.loads((Path(summary['episode']) / 'report.json').read_text(encoding='utf-8'))
    return list((report.get('hivemind') or {}).get('events') or ())


def moments(found_evidence=None):
    """The times the film's phases start at, and the place, from the evidence the judge wrote."""
    ev = found_evidence or evidence()
    m = ev['measured']
    call = m['call']
    return dict(ask=call['ask_t'], confirm=call['confirm_t'], acked=call['ack_t'], start=m['change_start_t'],
                end=m['change_end_t'], steady=round(m['change_end_t'] + m['after']['steady_after_s'], 1),
                front=call['front'], rear=call['rear'])


def number(car):
    """A car of the line by its place from the front: agent_1 is car 1."""
    return LINE.index(car) + 1


def cars_named(cars):
    numbers = sorted(number(car) for car in cars)
    if len(numbers) == 1:
        return f'car {numbers[0]}'
    if numbers == list(range(numbers[0], numbers[-1] + 1)):
        return f'cars {numbers[0]} to {numbers[-1]}' if len(numbers) > 2 else f'cars {numbers[0]} and {numbers[1]}'
    return 'cars ' + ', '.join(str(n) for n in numbers[:-1]) + f' and {numbers[-1]}'


# --------------------------------------------------------------------------- where the renderer draws a car

def _renderer():
    """The replay renderer's own module, for its road-height functions (its top level imports nothing of Isaac)."""
    spec = importlib.util.spec_from_file_location('_replay_renderer', ROOT / 'scripts' / 'render_i110_merge_replay.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def manifest_path():
    from traffic import hivemind_la_site as SITE
    return ROOT / Path(SITE.NETWORK).parent / 'corridor-manifest.json'


def heights(found, base=None):
    """{time: {car: the height the renderer draws it at}}: the model road under the car, as the renderer reads it
    for this run (its read_model_surface and surface_elevation), not SUMO's z."""
    base = Path(base or base_dir())
    renderer = _renderer()
    surface, _ = renderer.read_model_surface(manifest_path(), base / 'isaac-input' / RECORD / 'network.net.xml')
    return {t: {car: renderer.surface_elevation(v[car], surface, 4.) for car in CARS} for t, v in found.items()}


def on_car(vehicle, z, back_m, up_m, right_m=0.):
    """A point of a car: `back_m` behind its front end along its heading, `right_m` to its right, `up_m` above the
    road under it (SUMO's heading: 0 is north, clockwise; its position is the middle of the front end)."""
    h = math.radians(vehicle['heading'])
    return (vehicle['x'] - back_m * math.sin(h) + right_m * math.cos(h),
            vehicle['y'] - back_m * math.cos(h) - right_m * math.sin(h), z + up_m)


def follow_poses(found, drawn, offset, focal=RAMP):
    """The poses the renderer's follow camera takes for the focal car, frame by frame (see the renderer: it starts on
    the car, moves 35% of the way to it each frame, and looks at a point 8 m south of where it has got to)."""
    return F.follow_poses([(found[t][focal]['x'], found[t][focal]['y'], drawn[t][focal]) for t in sorted(found)],
                          offset)


def project(point, pose):
    return F.project(point, pose['eye'], pose['target'])


def framing(found, drawn, view=None, offset=None, rows=None, cars=None):
    """Before drawing: does every car the view must keep stay inside its kept rows in every frame? Uses the poses the
    follow camera would take. Returns the pixel range the cars cover and how close each car comes to an edge."""
    v = VIEWS[view] if view else dict(offset=offset, rows=rows, cars=cars or CARS)
    order = sorted(found)
    xs, ys, worst = [], [], {}
    for t, pose in zip(order, follow_poses(found, drawn, v['offset'])):
        for car in v['cars']:
            for back in (0., CAR_M):
                for side in (-.9, .9):
                    px = project(on_car(found[t][car], drawn[t][car], back, .6 if back else 1.4, side), pose)
                    if px is None:
                        return dict(inside=False, why=f'{car} is behind the camera at {t} s')
                    xs.append(px[0])
                    ys.append(px[1])
                    edge = min(px[0], FRAME[0] - px[0], px[1] - v['rows'][0], v['rows'][1] - px[1])
                    if car not in worst or edge < worst[car][0]:
                        worst[car] = (round(edge), t)
    inside = min(xs) >= 8 and max(xs) <= FRAME[0] - 8 and min(ys) >= v['rows'][0] + 8 and max(ys) <= v['rows'][1] - 8
    return dict(inside=inside, x=[round(min(xs)), round(max(xs))], y=[round(min(ys)), round(max(ys))],
                rows=list(v['rows']), cars=list(v['cars']),
                closest_to_an_edge={car: dict(px=e, t=t) for car, (e, t) in worst.items()})


# --------------------------------------------------------------------------- drawing the views

def render_name(view):
    return f'film-la-merge-{view}'


def render_command(view, base, ffmpeg):
    """The command that draws one view, run from the checkout with Isaac Sim's Python. The renderer is unchanged;
    experiments/hivemind_render.py only asks it for more passes a pose and turns the denoiser off."""
    base, name = Path(base).as_posix(), render_name(view)
    settings = [part for setting in RENDER_SETTINGS for part in ('--set', setting)]
    return [ISAAC_PYTHON, 'experiments/hivemind_render.py', '--updates', str(PASSES), *settings, '--',
            '--recording', f'{base}/isaac-input/{RECORD}', '--output', f'{base}/renders/{name}',
            '--ffmpeg', str(ffmpeg), '--video-name', f'{name}.mp4',
            '--start-time', f'{WINDOW[0]:g}', '--end-time', f'{WINDOW[1]:g}',
            '--focal-agent', RAMP, '--highlight-agents', RAMP,
            '--camera-mode', 'follow', '--camera-offset', *(f'{c:g}' for c in VIEWS[view]['offset']),
            '--road-model', ROAD_MODEL, '--road-surface', manifest_path().relative_to(ROOT).as_posix()]


def poses(base, view):
    """The poses the renderer saved for a view, one a frame."""
    path = Path(base) / 'renders' / render_name(view) / 'camera-poses.json'
    return json.loads(path.read_text(encoding='utf-8'))


def colour_of(pixel):
    """The colours the renderer gives our cars here: amber for the highlighted car (our car from the ramp), cyan for
    the others (measured on the still: about (250, 235, 130) and (95, 247, 250)). None for the road and the cabins."""
    r, g, b = pixel[:3]
    if r > 200 and g > 170 and b < 175 and r - b > 70:
        return AMBER
    if r < 160 and g > 200 and b > 200 and g - r > 80:
        return CYAN
    return None


def frame_check(base, view=UPPER, found=None, drawn=None):
    """Every frame of a view against the recording: the hood and the boot of each car, projected through the frame's
    own camera pose at the height the renderer drew the car, must be that car's colour. Returns the share that are,
    how far each point that is not lies from the car's colour (a point on a car's outline is a blend of the car and
    the road), and the worst frames. The view from behind is not checked this way: there the cars hide one another."""
    from PIL import Image
    found = recorded(base) if found is None else found
    drawn = heights(found, base) if drawn is None else drawn
    folder = Path(base) / 'renders' / render_name(view) / 'frames'
    saved, order = poses(base, view), sorted(found)
    if len(saved) != len(order) or len(list(folder.glob('*.png'))) != len(order):
        raise ValueError(f'{render_name(view)}: {len(order)} frames expected')
    hits, total, worst, away = 0, 0, [], {}
    for index, (t, pose) in enumerate(zip(order, saved)):
        if abs(pose['time'] - t) > 1e-6:
            raise ValueError(f'{render_name(view)} frame {index} is {pose["time"]} s, not {t} s')
        image = Image.open(folder / f'{index:05d}.png').convert('RGB')
        missed = 0
        for car in CARS:
            want = AMBER if car == RAMP else CYAN
            for back in (.6, CAR_M - .5):
                px = project(on_car(found[t][car], drawn[t][car], back, 1.1), pose)
                if px is None or not (2 <= px[0] < FRAME[0] - 2 and 2 <= px[1] < FRAME[1] - 2):
                    continue                                   # outside the picture: `framing` is the check for that
                total += 1
                x, y = int(round(px[0])), int(round(px[1]))
                if colour_of(image.getpixel((x, y))) == want:
                    hits += 1
                    continue
                missed += 1
                ring = next((r for r in range(1, 7) for dx in range(-r, r + 1) for dy in range(-r, r + 1)
                             if max(abs(dx), abs(dy)) == r and 0 <= x + dx < FRAME[0] and 0 <= y + dy < FRAME[1]
                             and colour_of(image.getpixel((x + dx, y + dy))) == want), None)
                away[ring] = away.get(ring, 0) + 1
        if missed:
            worst.append((t, missed))
    return dict(view=render_name(view), frames=len(order), points=total, on_the_car=hits,
                share=round(hits / max(1, total), 4),
                misses_by_pixels_to_the_cars_colour={str(r): n for r, n in
                                                     sorted(away.items(), key=lambda a: a[0] or 99)},
                frames_with_a_miss=sorted(worst, key=lambda w: -w[1])[:10])


# --------------------------------------------------------------------------- what the recording says at a frame

def settings():
    return J.gap_settings(evidence()['driver'])


def members(t, when):
    return list(LINE) + ([RAMP] if t >= when['start'] - 1e-9 else [])


def gaps_at(cars, t, when):
    """The judge's order and bumper gaps at this frame: the line, and our car once its change has started."""
    order = J.in_order(cars, members(t, when))
    return order, J.gaps(cars, order)


def hole_at(cars, when):
    """The gap between the two cars of the place, by the judge's measure, while our car is not yet in the line."""
    order, found = gaps_at(cars, 0., when)
    i = order.index(when['front'])
    return found[i] if order[i + 1] == when['rear'] else None


def hole_needed(cars, when, s):
    """The gap the place needs by the driver's own rule (traffic/hivemind_merge.hole_gap: the car behind the place
    at its own speed, our car at its speed, and our car's length), at the recorded speeds."""
    from traffic import hivemind_merge as MERGE
    return MERGE.hole_gap(cars[when['rear']]['speed'], cars[RAMP]['speed'],
                          cars[RAMP].get('length', J.LINE.LENGTH_M), s)


def _mph(speeds, digits=0):
    low, high = min(speeds) * MPH, max(speeds) * MPH
    if round(high, digits) - round(low, digits) < 10 ** -digits / 2:
        return f'{low:.{digits}f} mph'
    return f'{low:.{digits}f} to {high:.{digits}f} mph'


def _metres(gaps):
    return F._metres(gaps)


def message(event, when):
    """A radio message of the log in words, or None for the ones the film does not show (it shows the call's ask,
    offers, pick, agreement and end)."""
    kind, car = event['event'], event['car']
    if kind == 'ask' and car == RAMP:
        return f'our car asks {cars_named(event.get("group") or LINE)} for a place'
    if kind == 'confirm' and car == RAMP:
        return f'our car takes the place between {cars_named([event["front"], event["rear"]])}'
    if kind == 'acked' and car == RAMP:
        return f'{cars_named([event["rear"]])} agrees'
    if kind == 'done' and car == RAMP:
        return 'our car is in, and ends the call'
    return None


def radio_lines(log, t, when):
    """The messages sent up to this frame, oldest first, as (time, words). Offers made in the same decision are one
    message ("car 5 offers to drop back; cars 1 to 4 to stay ahead"); repeats of an offer are left out."""
    out, offered = [], set()
    for at in sorted({e['t'] for e in log if e['t'] <= t + 1e-9}):
        here = [e for e in log if abs(e['t'] - at) < 1e-9]
        offers = [e for e in here if e['event'] == 'offer' and e['car'] not in offered]
        if offers:
            rear = [e['car'] for e in offers if e.get('can') == 'rear']
            front = [e['car'] for e in offers if e.get('can') == 'front']
            words = []
            if rear:
                words.append(f'{cars_named(rear)} {"offers" if len(rear) == 1 else "offer"} to drop back')
            if front:
                words.append(f'{cars_named(front)} {"" if rear else "offer "}to stay ahead')
            out.append((at, '; '.join(words)))
            offered |= {e['car'] for e in offers}
        released = sorted(e['car'] for e in here if e['event'] == 'released')
        for e in here:
            words = message(e, when)
            if words:
                out.append((at, words))
        if released:
            out.append((at, f'{cars_named(released)} {"are" if len(released) > 1 else "is"} released'))
    return out


def phase(t, when, final=False):
    """What the film says is happening, by the judge's measured times."""
    front, rear = number(when['front']), number(when['rear'])
    if final:
        return 'The result, by the ten lines fixed before the run'
    if t < when['confirm'] - 1e-9:
        return '1. Our car from the ramp asks the line for a place, by radio'
    if t < when['acked'] - 1e-9:
        return f'1. It takes the place between car {front} and car {rear}'
    if t < when['acked'] + SHOW_S - 1e-9:
        return f'1. Car {rear} agrees to open a gap in front of itself'
    if t < when['start'] - 1e-9:
        return f'2. Car {rear} and the cars behind it drop back to open the gap'
    if t <= when['end'] + 1e-9:
        return '3. Our car moves over into the gap, at the speed of the line'
    if t < when['steady'] - 1e-9:
        return '4. The line closes up again'
    return '5. The line of eight is steady'


def readout(cars, t, when, s):
    """The two measured lines under the upper view."""
    speeds = {car: cars[car]['speed'] for car in CARS}
    if t < when['start'] - 1e-9:
        rear_i = LINE.index(when['rear'])
        ahead, behind = LINE[:rear_i], LINE[rear_i:]
        braking = -min(cars[car]['acceleration'] for car in behind)
        doing = f', slowing at up to {braking:.1f} m/s²' if braking >= .05 else ''
        hole = hole_at(cars, when)
        return [f'The gap for our car, between car {number(when["front"])} and car {number(when["rear"])}: '
                f'{hole:.1f} m. The place needs about {hole_needed(cars, when, s):.1f} m.',
                f'Our car: {_mph([speeds[RAMP]])}. {cars_named(ahead).capitalize()}: '
                f'{_mph([speeds[c] for c in ahead])}. {cars_named(behind).capitalize()}: '
                f'{_mph([speeds[c] for c in behind])}{doing}.']
    order, found = gaps_at(cars, t, when)
    i = order.index(RAMP)
    ahead, behind = found[i - 1], found[i]
    if t <= when['end'] + 1e-9:
        front, rear = order[i - 1], order[i + 1]
        return [f'Moving over: {ahead:.1f} m to car {number(front)} ahead, '
                f'{behind:.1f} m to car {number(rear)} behind.',
                f'Our car: {speeds[RAMP] * MPH:.1f} mph. Car {number(front)}: {speeds[front] * MPH:.1f} mph. '
                f'Car {number(rear)}: {speeds[rear] * MPH:.1f} mph.']
    others = found[:i - 1] + found[i + 1:]
    first = cars[LINE[0]]
    if t < when['steady'] - 1e-9:
        easing = f' Car 1 is easing off at {-first["acceleration"]:.1f} m/s².' if first['acceleration'] <= -.05 else ''
        return [f'Around our car: {ahead:.1f} m ahead, {behind:.1f} m behind. The other gaps: {_metres(others)}.',
                f'Speeds: {_mph(list(speeds.values()), 1)}.{easing}']
    lengths = sum(found) / len(found) / CAR_M
    return [f'Every gap {_metres(found)} ({lengths:.1f} car lengths on average). Around our car: {ahead:.1f} m ahead, '
            f'{behind:.1f} m behind.',
            f'Every car at {_mph(list(speeds.values()), 1)}.']


def missed_line(ev):
    """The evidence's missed lines, in words, from their own values and the run's limits."""
    out = []
    for line in ev['lines']:
        if line['passed']:
            continue
        if line['line'].startswith('once it is in'):
            value, limit = line['value'], ev['limits']['joined_gap_m']
            over = [(side, value[side]) for side in ('ahead', 'behind')
                    if value[side] is not None and value[side] > limit]
            out += [f'Missed line: once in, the gap {side} our car was {gap:.2f} m, over the limit of {limit:g} m by '
                    f'{gap - limit:.2f} m.' for side, gap in over]
        else:
            raise ValueError(f'No words for the missed line {line["line"]!r}')
    return out


# The ten lines, in the order the judge writes them: what each is called on the last frame, its limit from the run's
# limits, and its value in words. A line whose text does not start as expected stops the film.
RESULT = (
    ('no collision, emergency braking or stop', lambda l: 'No collision, emergency braking or stop',
     lambda v: 'none'),
    ('the ramp car changes lane into the line', lambda l: 'It changes lane into the line',
     lambda v: f'{v["start_t"]:g} to {v["end_t"]:g} s'),
    ('its place is agreed by radio first', lambda l: 'Its place is agreed by radio before it moves',
     lambda v: f'asked {v["ask_t"]:g} s, agreed {v["ack_t"]:g} s'),
    ('it moves over at', lambda l: f'It moves over at {l["entry_speed_m_s"]:g} m/s or more, within '
                                   f'{l["entry_match_m_s"]:g} m/s of the car ahead',
     lambda v: f'{v["speed_m_s"]:.2f} m/s, {v["difference"]:.2f} off'),
    ('the hole it moves into is', lambda l: f'The gap it moves into is {l["hole_m"]:g} m or less',
     lambda v: f'{v:.2f} m'),
    ('once it is in', lambda l: f'Once in, its gaps ahead and behind are {l["joined_gap_m"]:g} m or less',
     lambda v: f'{v["ahead"]:.2f} m and {v["behind"]:.2f} m'),
    ('within 10 s the line of eight is steady', lambda l: f'The line of eight is steady within {l["settle_s"]:g} s',
     lambda v: f'after {v["steady_after_s"]:g} s'),
    ('no car of ours brakes harder than', lambda l: f'No car brakes harder than {l["brake_m_s2"]:g} m/s²',
     lambda v: f'{-v:.2f} m/s²'),
    ('the change ends', lambda l: f'The change ends {l["before_end_m"]:g} m or more before the lane ends',
     lambda v: f'{v:.1f} m before'),
    ('braking room in the line', lambda l: f'Braking room in the line: a margin of {l["margin_m"]:g} m or more',
     lambda v: f'{v["margin_m"]:+.2f} m'),
)


def result_rows(ev):
    """(passed, what, value) for the ten lines of the run's evidence."""
    if len(ev['lines']) != len(RESULT):
        raise ValueError(f'{len(ev["lines"])} lines in the evidence, not {len(RESULT)}')
    rows = []
    for line, (start, what, value) in zip(ev['lines'], RESULT):
        if not line['line'].startswith(start):
            raise ValueError(f'Line {line["line"]!r} is not {start!r}')
        rows.append((line['passed'], what(ev['limits']), value(line['value'])))
    return rows


def marks(cars, t, when, log, hole_growing):
    """The labels over cars at this frame's time: [(car, text)]. A message stays over its sender for SHOW_S of run
    time; the others are shown only while the recording says so."""
    out = {}
    for at, car, text in ((e['t'], e['car'], e) for e in log):
        if not at - 1e-9 <= t < at + SHOW_S - 1e-9:
            continue
        if text['event'] == 'ask' and car == RAMP:
            out[RAMP] = 'asks for a place'
        elif text['event'] == 'offer' and text.get('can') == 'rear':
            out[car] = 'offers to drop back'
        elif text['event'] == 'confirm' and car == RAMP:
            out[RAMP] = f'takes the place ahead of car {number(text["rear"])}'
        elif text['event'] == 'acked' and car == RAMP:
            out[text['rear']] = 'agrees'
    if when['acked'] + SHOW_S - 1e-9 <= t < when['start'] - 1e-9 and hole_growing:
        out[when['rear']] = 'opening the gap'
    if when['start'] - 1e-9 <= t <= when['end'] + 1e-9:
        out[RAMP] = 'moving over'
    elif when['end'] + 1e-9 < t < when['end'] + SHOW_S:
        out[RAMP] = 'in the line'
    if t > when['end'] + 1e-9 and cars[LINE[0]]['acceleration'] <= -.3:
        out[LINE[0]] = 'easing off'
    return sorted(out.items())


def brackets(cars, t, when):
    """The gaps drawn on the road at this frame: [(car ahead, car behind, metres)]. Before our car moves over, the
    gap of its place; from then on, the gaps ahead of and behind it."""
    if t < when['start'] - 1e-9:
        return [(when['front'], when['rear'], hole_at(cars, when))]
    order, found = gaps_at(cars, t, when)
    i = order.index(RAMP)
    return [(order[i - 1], RAMP, found[i - 1]), (RAMP, order[i + 1], found[i])]


# --------------------------------------------------------------------------- the film

def _fonts():
    from PIL import ImageFont
    fonts = F._fonts()
    fonts.update(phase=ImageFont.truetype(BOLD, 24), clock=ImageFont.truetype(REGULAR, 21),
                 tag=ImageFont.truetype(BOLD, 15), radio=ImageFont.truetype(REGULAR, 20),
                 strong=ImageFont.truetype(BOLD, 22), row=ImageFont.truetype(REGULAR, 20),
                 row_bold=ImageFont.truetype(BOLD, 20), heading=ImageFont.truetype(BOLD, 24))
    return fonts


def _fits(draw, text, font, width):
    return draw.textlength(text, font=font) <= width


def _check(draw, text, font, width):
    if not _fits(draw, text, font, width):
        raise ValueError(f'Too long for the frame: {text!r}')


def _free(box, taken):
    return all(box[2] <= o[0] or box[0] >= o[2] or box[3] <= o[1] or box[1] >= o[3] for o in taken)


def _place(draw, x, y, text, font, taken, top, lifts):
    """A box for `text` centred over (x, y), as low as it goes clear of the boxes already `taken` and below `top`:
    the first of `lifts` (pixels from y up to the box's bottom) that does. (box, lift), or None if none does."""
    width = draw.textlength(text, font=font)
    left = min(max(x - width / 2. - 7, 4.), SIZE[0] - 4. - width - 14)
    for lift in lifts:
        box = (left, y - lift - 26, left + width + 14, y - lift)
        if box[1] >= top + 2 and _free(box, taken):
            taken.append(box)
            return box, lift
    return None


def _view(image, draw, frame, pose, view, top, cars, drawn_t, t, when, log, hole_growing, fonts, labels=True,
          caption=True):
    """One rendered view pasted at `top`, with its caption, the brackets of the gaps, the number of each car of the
    line on its roof and, if `labels`, what the cars are doing. No two boxes overlap: a label that would cover
    another is lifted, and left out if it cannot be."""
    rows = VIEWS[view]['rows']
    image.paste(frame.crop((0, rows[0], FRAME[0], rows[1])), (0, top))

    def at(point, margin=4):
        px = project(point, pose)
        if px is None or not (margin <= px[0] <= FRAME[0] - margin and rows[0] + margin <= px[1] <= rows[1] - margin):
            return None
        return px[0], top + px[1] - rows[0]

    taken, boxes, stems, lines, numbers = [], [], [], [], []
    words = VIEWS[view]['what']
    caption_box = (12, top + 8, 12 + draw.textlength(words, font=fonts['caption']) + 16, top + 40)
    if caption:
        taken.append(caption_box)
    for car in LINE:
        # where the car is big enough in the picture to carry it
        roof = at(on_car(cars[car], drawn_t[car], CAR_M / 2., 1.5))
        ends = [at(on_car(cars[car], drawn_t[car], back, 1.5, side))
                for back, side in ((CAR_M / 2., -.9), (CAR_M / 2., .9), (0., 0.), (CAR_M, 0.))]
        if roof and all(ends) and max(math.dist(*ends[:2]), math.dist(*ends[2:])) >= 18:
            numbers.append((car, roof))
            taken.append((roof[0] - 11, roof[1] - 11, roof[0] + 11, roof[1] + 11))
    for ahead, behind, metres in brackets(cars, t, when):
        # on the road, 2.6 m to the left of the cars, from the back of the car ahead to the front of the car behind
        a = at(on_car(cars[ahead], drawn_t[ahead], CAR_M, .2, -2.6))
        b = at(on_car(cars[behind], drawn_t[behind], 0., .2, -2.6))
        if a is None or b is None:
            continue
        lines.append((a, b))
        mid = ((a[0] + b[0]) / 2., (a[1] + b[1]) / 2.)
        text = f'{metres:.1f} m'
        placed = _place(draw, mid[0], mid[1], text, fonts['mark'], taken, top, (8, 38, 68))
        if placed:
            box, lift = placed
            boxes.append((box, text))
            if lift > 8:
                stems.append(((mid[0], box[3]), mid))
    numbered = {car for car, _ in numbers}
    for car, text in (marks(cars, t, when, log, hole_growing) if labels else ()):
        roof = at(on_car(cars[car], drawn_t[car], CAR_M / 2., 1.5))
        if roof is None:
            continue
        foot = (roof[0], roof[1] - (12 if car in numbered else 4))
        placed = _place(draw, foot[0], foot[1], text, fonts['mark'], taken, top, (20, 50, 80, 110))
        if placed:
            boxes.append((placed[0], text))
            stems.append(((foot[0], placed[0][3]), foot))
    for a, b in lines:
        draw.line((a, b), fill=INK, width=3)
        dx, dy = b[0] - a[0], b[1] - a[1]
        size = math.hypot(dx, dy) or 1.
        nx, ny = -dy / size * 7, dx / size * 7
        for p in (a, b):
            draw.line(((p[0] - nx, p[1] - ny), (p[0] + nx, p[1] + ny)), fill=INK, width=3)
    for stem in stems:
        draw.line(stem, fill=INK, width=2)
    for car, roof in numbers:
        text = str(number(car))
        width = draw.textlength(text, font=fonts['tag'])
        draw.ellipse((roof[0] - 10, roof[1] - 10, roof[0] + 10, roof[1] + 10), fill=SURFACE, outline=INK, width=2)
        draw.text((roof[0] - width / 2., roof[1] - 10), text, font=fonts['tag'], fill=INK)
    for box, text in boxes:
        draw.rounded_rectangle(box, radius=5, fill=SURFACE, outline=INK, width=2)
        draw.text((box[0] + 7, box[1] + 1), text, font=fonts['mark'], fill=INK)
    if caption:
        draw.rounded_rectangle(caption_box, radius=5, fill=SURFACE, outline=INK, width=1)
        draw.text((caption_box[0] + 8, caption_box[1] + 3), words, font=fonts['caption'], fill=INK)


def _result_panel(image, draw, top, height, ev, fonts):
    """The last frame's panel over the lower view: the ten lines, passed or missed, with their values."""
    from PIL import Image
    rows = result_rows(ev)
    passed = sum(1 for ok, _, _ in rows if ok)
    overlay = Image.new('RGBA', (SIZE[0], height), PANEL)
    image.paste(overlay, (0, top), overlay)
    heading = f'{passed} of {len(rows)} lines passed. Fixed in code before the run:'
    _check(draw, heading, fonts['heading'], SIZE[0] - 60)
    draw.text((30, top + 12), heading, font=fonts['heading'], fill=INK)
    y = top + 52
    for ok, what, value in rows:
        status = 'Passed' if ok else 'Missed'
        font = fonts['row'] if ok else fonts['row_bold']
        draw.text((30, y), status, font=fonts['row_bold'], fill=INK if not ok else MUTED)
        _check(draw, what, font, 860)
        draw.text((120, y), what, font=font, fill=INK)
        width = draw.textlength(value, font=font)
        draw.text((SIZE[0] - 30 - width, y), value, font=font, fill=INK)
        y += 31


def film_frame(t, cars, drawn_t, upper, lower, upper_pose, lower_pose, when, log, ev, s, hole_growing, fonts,
               paused=False, final=False):
    """One frame of the film: the two rendered views, cut to their kept rows, with the measured words."""
    from PIL import Image, ImageDraw
    image = Image.new('RGB', SIZE, SURFACE)
    draw = ImageDraw.Draw(image)
    lay = LAYOUT
    _check(draw, TITLE, fonts['title'], SIZE[0] - 40)
    draw.text((20, lay['title']), TITLE, font=fonts['title'], fill=INK)
    clock = f'Run time {t:.1f} s' + (', paused' if paused else '')
    clock_w = draw.textlength(clock, font=fonts['clock'])
    text = phase(t, when, final)
    _check(draw, text, fonts['phase'], SIZE[0] - 60 - clock_w)
    draw.text((20, lay['phase']), text, font=fonts['phase'], fill=INK)
    draw.text((SIZE[0] - 20 - clock_w, lay['phase'] + 3), clock, font=fonts['clock'], fill=MUTED)
    _view(image, draw, upper, upper_pose, UPPER, lay['upper'], cars, drawn_t, t, when, log, hole_growing, fonts)
    if final:
        # under the result panel, the picture alone
        rows = VIEWS[LOWER]['rows']
        image.paste(lower.crop((0, rows[0], FRAME[0], rows[1])), (0, lay['lower']))
    else:
        # from behind, the cars hide one another's labels: that view carries the gaps and the numbers only
        _view(image, draw, lower, lower_pose, LOWER, lay['lower'], cars, drawn_t, t, when, log, hole_growing, fonts,
              labels=False)
    y = lay['readout']
    for line in readout(cars, t, when, s):
        _check(draw, line, fonts['text'], SIZE[0] - 40)
        draw.text((20, y), line, font=fonts['text'], fill=INK)
        y += LINE_STEP + 2
    said = radio_lines(log, t, when)
    if said and t <= when['end'] + SHOW_S:
        # the latest messages that fit on one line, oldest first
        shown = [f'{at:g} s {words}' for at, words in said]
        while len(shown) > 1 and not _fits(draw, 'Radio: ' + '  ·  '.join(shown), fonts['radio'], SIZE[0] - 40):
            shown = shown[1:]
        line = 'Radio: ' + '  ·  '.join(shown)
        _check(draw, line, fonts['radio'], SIZE[0] - 40)
        draw.text((20, y + 2), line, font=fonts['radio'], fill=INK)
    if t > when['end'] + 1e-9:
        for k, line in enumerate(missed_line(ev)):
            _check(draw, line, fonts['strong'], SIZE[0] - 40)
            draw.text((20, y + 2 + LINE_STEP * (k + 1)), line, font=fonts['strong'], fill=INK)
    if final:
        rows = VIEWS[LOWER]['rows']
        _result_panel(image, draw, lay['lower'], rows[1] - rows[0], ev, fonts)
    for text, key in ((LABEL, 'label'), (KEY, 'key')):
        _check(draw, text, fonts['label'], SIZE[0] - 40)
        draw.text((20, lay[key]), text, font=fonts['label'], fill=MUTED)
    return image


def compose(base, ffmpeg, name='la-merge.mp4'):
    """Put the film together from the two rendered views and encode it. Returns its record."""
    from PIL import Image
    base = Path(base)
    out = base / 'film-la-merge'
    frames_dir = out / 'frames'
    if frames_dir.exists():
        raise SystemExit(f'{frames_dir} exists: a film is put together in a new folder')
    found = recorded(base)
    drawn = heights(found, base)
    ev, log, s = evidence(), radio(base), settings()
    when = moments(ev)
    upper_poses, lower_poses = poses(base, UPPER), poses(base, LOWER)
    order = sorted(found)
    if len(upper_poses) != len(order) or len(lower_poses) != len(order):
        raise SystemExit('The rendered views do not have one pose a frame')
    frames_dir.mkdir(parents=True)
    fonts, index, said, holes = _fonts(), 0, {}, {}
    held = {round(when[k], 1): extra for k, extra in HOLD.items()}
    for k, t in enumerate(order):
        cars = found[t]
        if abs(upper_poses[k]['time'] - t) > 1e-6 or abs(lower_poses[k]['time'] - t) > 1e-6:
            raise SystemExit(f'Frame {k} is not {t} s')
        holes[t] = hole_at(cars, when) if t < when['start'] - 1e-9 else None
        growing = k > 0 and holes[t] is not None and holes.get(order[k - 1]) is not None and \
            holes[t] - holes[order[k - 1]] > .005
        upper = Image.open(base / 'renders' / render_name(UPPER) / 'frames' / f'{k:05d}.png').convert('RGB')
        lower = Image.open(base / 'renders' / render_name(LOWER) / 'frames' / f'{k:05d}.png').convert('RGB')
        copies = [dict(paused=t in held)] * (1 + held.get(t, 0))
        if k == len(order) - 1:
            copies += [dict(paused=True, final=True)] * END_HOLD
        for copy in copies:
            film_frame(t, cars, drawn[t], upper, lower, upper_poses[k], lower_poses[k], when, log, ev, s, growing,
                       fonts, **copy).save(frames_dir / f'{index:05d}.png')
            index += 1
        if k % 10 == 0 or t in held:
            said[f'{t:g}'] = dict(phase=phase(t, when), readout=readout(cars, t, when, s),
                                  marks=marks(cars, t, when, log, growing),
                                  brackets=[[a, b, round(m, 2)] for a, b, m in brackets(cars, t, when)])
    video = out / name
    encode = [str(ffmpeg), '-hide_banner', '-n', '-framerate', str(FPS), '-i', str(frames_dir / '%05d.png'),
              '-c:v', 'libx264', '-preset', 'slow', '-crf', '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
              str(video)]
    done = subprocess.run(encode, capture_output=True, text=True)
    if done.returncode != 0:
        raise SystemExit(done.stderr[-2000:])
    probe = subprocess.run([str(ffmpeg), '-v', 'error', '-i', str(video), '-progress', 'pipe:1', '-f', 'null', '-'],
                           capture_output=True, text=True, check=True)
    decoded = [int(line.split('=')[1]) for line in probe.stdout.splitlines() if line.startswith('frame=')]
    if not decoded or decoded[-1] != index:
        raise SystemExit(f'The film decodes to {decoded[-1:]} frames, not {index}')
    return dict(schema=SCHEMA,
                kind='Kinematic replay of a staged SUMO run. Not a physics drive; not a benchmark result.',
                file=video.relative_to(ROOT).as_posix(), sha256=hashlib.sha256(video.read_bytes()).hexdigest(),
                size=list(SIZE), fps=FPS, frames=index, seconds=round(index / FPS, 1), title=TITLE, label=LABEL,
                key=KEY, record=RECORD, check=CHECK, drawn=list(WINDOW), held=dict(HOLD, end=END_HOLD),
                passes_per_pose=3 * PASSES, render_settings=list(RENDER_SETTINGS), moments=when,
                missed=missed_line(ev), said=said,
                views={name: dict(offset=list(v['offset']), rows=list(v['rows']), what=v['what'], cars=list(v['cars']))
                       for name, v in VIEWS.items()})


def record(base, film, watched):
    """Keep the film's record beside the merge's evidence: what `compose` returned, how each view was drawn and from
    which run, the frame check, the framing, and what was seen on watching it."""
    base, renders = Path(base), {}
    ev = evidence()
    found = recorded(base)
    drawn = heights(found, base)
    for view in VIEWS:
        folder = base / 'renders' / render_name(view)
        report = json.loads((folder / 'render-report.json').read_text(encoding='utf-8'))
        render_settings = json.loads((folder / 'render-settings.json').read_text(encoding='utf-8'))
        renders[render_name(view)] = dict(
            run=RECORD, driver=ev['driver'], trace_sha=ev['trace_sha'], frames=report['frames'],
            start_time=report['start_time'], end_time=report['end_time'], focal_agent=report['focal_agent'],
            camera_offset=report['camera_offset'], recording_sha256=report['source_recording_sha256'],
            renderer_sha256=report['renderer_source_sha256'], road_model=ROAD_MODEL,
            road_model_sha256=report['road_model_sha256'],
            vehicle_heights={k: report['vehicle_heights'][k] for k in
                             ('source', 'corridor_manifest_sha256', 'lanegraph_sha256', 'lanes')},
            max_position_error_m=report['max_position_error_m'], passed=report['passed'],
            updates_per_renderer_update=render_settings['updates_per_renderer_update'],
            settings_set=render_settings['settings_set'])
    kept = dict(film, renders=renders, frame_check=frame_check(base, UPPER, found, drawn),
                framing={view: framing(found, drawn, view) for view in VIEWS}, watched=watched,
                note='The film is under outputs/ and is not in Git. `python -m experiments.hivemind_merge_film` gives '
                     'the render commands and puts it together again from the saved run.')
    (J.EVIDENCE / 'film-la-merge.json').write_text(json.dumps(kept, indent=1, sort_keys=True) + '\n',
                                                    encoding='utf-8', newline='\n')
    return kept


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('commands', 'framing', 'check', 'compose', 'record'))
    parser.add_argument('--base', default=str(base_dir()))
    parser.add_argument('--ffmpeg')
    parser.add_argument('--film', help='record: the JSON compose printed')
    parser.add_argument('--watched', help='record: a JSON file of what was seen on watching the film')
    args = parser.parse_args(argv)
    base = Path(args.base)
    if args.command == 'commands':
        for view in VIEWS:
            print(' '.join(render_command(view, base.resolve().relative_to(ROOT), args.ffmpeg)))
    elif args.command == 'framing':
        found = recorded(base)
        drawn = heights(found, base)
        for view in VIEWS:
            print(render_name(view), json.dumps(framing(found, drawn, view)))
    elif args.command == 'check':
        print(json.dumps(frame_check(base, UPPER)))
    elif args.command == 'compose':
        film = compose(base, args.ffmpeg)
        (base / 'film-la-merge' / 'film.json').write_text(json.dumps(film, indent=1) + '\n', encoding='utf-8')
        print(json.dumps({k: film[k] for k in ('file', 'sha256', 'frames', 'seconds')}, indent=1))
    else:
        film = json.loads(Path(args.film or base / 'film-la-merge' / 'film.json').read_text(encoding='utf-8'))
        watched = json.loads(Path(args.watched).read_text(encoding='utf-8'))
        kept = record(base, film, watched)
        print(json.dumps(dict(frame_check=kept['frame_check'], file=kept['file']), indent=1))


if __name__ == '__main__':
    main()

"""Hive-mind showcase, the close line: its film.

The user, December 3, 2026: "Yes, film it", in answer to "Render the film from the three saved runs?"
(documentation/hivemind-close-line-v01.md, decision CL-1).

Three clips, one after another, each a staged SUMO run of experiments/hivemind_line.py as it was saved. No run is
made for the film:

1. steady: the line of eight with our cars under the ordinary rule in the lanes beside it (`L1-beside`);
2. the first car brakes from 60 to 30 mph (`L1-brake-2`);
3. the fourth car's radio stops (`L1-silent-3`).

Every clip is drawn twice by the project's replay renderer, unchanged (scripts/render_i110_merge_replay.py through
experiments/hivemind_render.py): from the side, where all eight cars are in the picture, and from behind the last
car. The film puts the two views one above the other, as the still the user judged did.

**The film is a kinematic replay: each car is drawn where SUMO recorded it.** Nothing is driven with physics, and a
staged run is not a benchmark result. The film says so on every frame.

What is written on a frame is never typed in:
- the two lines under the side view are measured from the recording at that frame's time (`readout`);
- a label over a car ("braking", "radio off") is placed by projecting the car's recorded position through the
  camera pose the renderer saved for that frame (`project`), and shown only while the recording says so;
- before the film is put together every side-view frame is checked against the recording: the hood and the boot of
  each car of the line must be the line's colour where the recording puts them (`frame_check`). A frame that showed
  another moment, or a car drawn twice, fails it.

    python -m experiments.hivemind_line_film commands --ffmpeg <ffmpeg.exe>      # the six render commands
    python -m experiments.hivemind_line_film framing                             # is the whole line in each picture?
    python -m experiments.hivemind_line_film check                               # every side frame against its recording
    python -m experiments.hivemind_line_film compose --ffmpeg <ffmpeg.exe>       # the film
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCHEMA = 'hivemind_close_line_film_v01'
LABEL = ('Kinematic replay of staged SUMO runs: every car is drawn where SUMO recorded it. Not a physics drive, not a '
         'benchmark result.')
TITLE = 'The close line: eight of our cars following 0.2 s apart'
FPS, DT = 10, .1
FRAME = (1280, 720)                    # what the renderer draws
F_PX = FRAME[0] * 24. / 36.            # its camera: focal length 24, horizontal aperture 36
SIZE = (1280, 1080)                    # the film
PASSES = 4                             # passes a pose (experiments/hivemind_film.PASSES: a frame then fits its time)
ISAAC_PYTHON = 'C:/isaacsim/python.bat'
LINE = tuple(f'agent_{i}' for i in range(8))
SILENT_CAR, RADIO_OFF_S = 'agent_3', 20.
BRAKING_M_S2 = 1.                      # the first car is labelled "braking" while it brakes at least this hard
CAR_M, MPH = 4.8, 2.23694
# A view: where the camera stands from the point it looks at (metres east, north, up; the road runs south), and
# the rows of the 720-line frame the film keeps. `wide` is the side view of the clip whose line grows to 127 m.
VIEWS = dict(side=dict(offset=(-50., 0., 60.), rows=(262, 492), what='From the side'),
             wide=dict(offset=(-76., 0., 91.), rows=(262, 492), what='From the side'),
             behind=dict(offset=(-26., 78., 16.), rows=(190, 710), what='From behind the last car'))
# A clip: the check's record it replays, the seconds drawn (`window`) and the part of them the film shows (`show`),
# the car the cameras follow and its side view. A steady line does not move in a camera that follows it, so 10 s of
# it is enough; the radio clip stops once the gap behind the silent car has all but stopped growing. Every clip is
# shown from 1 s into what was drawn: the follow camera starts on its car and takes that long to settle 5 m behind.
CLIPS = (
    dict(name='steady', record='L1-beside', window=(5., 20.), show=(6., 16.), focal='agent_4', side='side',
         title='1 of 3. Steady, with our cars under the ordinary rule in the lanes beside the line'),
    dict(name='brake', record='L1-brake-2', window=(18., 38.), show=(19., 38.), focal='agent_4', side='side',
         title='2 of 3. The first car brakes from 60 to 30 mph'),
    dict(name='silent', record='L1-silent-3', window=(18., 45.), show=(19., 42.), focal='agent_4', side='wide',
         title="3 of 3. The fourth car's radio stops"),
)
# Where each part sits on a film frame (pixels from the top).
LAYOUT = dict(title=12, clip=54, side_caption=96, side=128, readout=372, behind_caption=448, behind=480, label=1042)
SURFACE, INK, MUTED = '#fcfcfb', '#0b0b0b', '#52514e'
BOLD, REGULAR = 'C:/Windows/Fonts/segoeuib.ttf', 'C:/Windows/Fonts/segoeui.ttf'


# --------------------------------------------------------------------------- the recording

def times(clip):
    """The times of a clip's frames: one per 0.1 s of its window, both ends in."""
    start, end = clip['window']
    return [round(start + DT * k, 1) for k in range(int(round((end - start) / DT)) + 1)]


def recorded(base, clip):
    """{time: {car: its recorded state}} of a clip's window."""
    data = json.loads((Path(base) / 'isaac-input' / clip['record'] / 'recording.json').read_text(encoding='utf-8'))
    found = {round(f['time'], 1): {v['id']: v for v in f['vehicles']} for f in data['frames']}
    return {t: found[t] for t in times(clip)}


def on_car(vehicle, back_m, up_m):
    """A point of a car: `back_m` behind its front end along its heading, `up_m` above the road (SUMO's heading: 0
    is north, clockwise; its position is the middle of the front end)."""
    h = math.radians(vehicle['heading'])
    return (vehicle['x'] - back_m * math.sin(h), vehicle['y'] - back_m * math.cos(h), vehicle.get('z', 0.) + up_m)


def gap_m(ahead, behind):
    return math.hypot(ahead['x'] - behind['x'], ahead['y'] - behind['y']) - ahead.get('length', CAR_M)


def line_gaps(cars):
    return [gap_m(cars[a], cars[b]) for a, b in zip(LINE, LINE[1:])]


# --------------------------------------------------------------------------- the camera

def project(point, eye, target, frame=FRAME, f_px=F_PX):
    """Where a point in the world falls in the renderer's frame, in pixels, or None behind the camera. The camera
    looks from `eye` at `target` with the sky up, as the renderer sets it."""
    forward = [t - e for t, e in zip(target, eye)]
    norm = math.sqrt(sum(c * c for c in forward))
    forward = [c / norm for c in forward]
    right = [forward[1], -forward[0], 0.]                     # forward x up, with up (0, 0, 1)
    norm = math.hypot(right[0], right[1])
    right = [c / norm for c in right]
    up = [right[1] * forward[2] - right[2] * forward[1], right[2] * forward[0] - right[0] * forward[2],
          right[0] * forward[1] - right[1] * forward[0]]
    offset = [p - e for p, e in zip(point, eye)]
    depth = sum(a * b for a, b in zip(offset, forward))
    if depth <= .1:
        return None
    return (frame[0] / 2. + f_px * sum(a * b for a, b in zip(offset, right)) / depth,
            frame[1] / 2. - f_px * sum(a * b for a, b in zip(offset, up)) / depth)


def follow_poses(positions, offset):
    """The camera poses the renderer's follow camera takes for a focal car's positions, frame by frame: it moves
    35% of the way to the car each frame and looks at a point 8 m south of where it stands."""
    poses, at = [], None
    for position in positions:
        at = tuple(position) if at is None else tuple(.65 * a + .35 * b for a, b in zip(at, position))
        target = (at[0], at[1] - 8., at[2])
        poses.append(dict(eye=[t + o for t, o in zip(target, offset)], target=list(target)))
    return poses


def poses(base, clip, view):
    """The poses the renderer saved for a clip's view, one a frame."""
    path = Path(base) / 'renders' / render_name(clip, view) / 'camera-poses.json'
    return json.loads(path.read_text(encoding='utf-8'))


def framing(found, clip, view):
    """Before drawing: is every car of the line inside the picture, in every frame of the clip? Uses the poses the
    follow camera would take. Returns the pixel range the line covers and whether it stays inside the kept rows."""
    order = sorted(found)
    v = VIEWS[view]
    at = [(found[t][clip['focal']]['x'], found[t][clip['focal']]['y'], found[t][clip['focal']].get('z', 0.))
          for t in order]
    xs, ys = [], []
    for t, pose in zip(order, follow_poses(at, v['offset'])):
        for car in LINE:
            for back in (0., CAR_M):
                px = project(on_car(found[t][car], back, .6), pose['eye'], pose['target'])
                if px is None:
                    return dict(inside=False, why=f'{car} is behind the camera at {t} s')
                xs.append(px[0])
                ys.append(px[1])
    inside = min(xs) >= 8 and max(xs) <= FRAME[0] - 8 and min(ys) >= v['rows'][0] + 8 and max(ys) <= v['rows'][1] - 8
    return dict(inside=inside, x=[round(min(xs)), round(max(xs))], y=[round(min(ys)), round(max(ys))],
                rows=list(v['rows']))


# --------------------------------------------------------------------------- drawing the clips

def render_name(clip, view):
    return f'film-{clip["name"]}-{view}'


def views_of(clip):
    return (clip['side'], 'behind')


def render_command(clip, view, base, ffmpeg):
    """The command that draws one view of one clip, run from the checkout with Isaac Sim's Python. The renderer is
    unchanged; experiments/hivemind_render.py only asks it for more passes a pose."""
    base, name = Path(base).as_posix(), render_name(clip, view)
    return [ISAAC_PYTHON, 'experiments/hivemind_render.py', '--updates', str(PASSES), '--',
            '--recording', f'{base}/isaac-input/{clip["record"]}', '--output', f'{base}/renders/{name}',
            '--ffmpeg', str(ffmpeg), '--video-name', f'{name}.mp4',
            '--start-time', f'{clip["window"][0]:g}', '--end-time', f'{clip["window"][1]:g}',
            '--focal-agent', clip['focal'], '--highlight-agents', *LINE,
            '--camera-mode', 'follow', '--camera-offset', *(f'{c:g}' for c in VIEWS[view]['offset'])]


def is_line_colour(pixel):
    """The colour the renderer gives the line's cars: a warm yellow. Cyan cars, the road and the cabins are not."""
    r, g, b = pixel[:3]
    return r > 170 and g > 130 and b < 150 and r - b > 80


def frame_check(base, clip, view, found=None):
    """Every frame of a side view against the recording: the hood and the boot of each car of the line, projected
    through the frame's own camera pose, must be the line's colour. Returns the share that are, and the worst
    frames. The view from behind is not checked this way: there the cars hide one another."""
    from PIL import Image
    found = recorded(base, clip) if found is None else found
    folder = Path(base) / 'renders' / render_name(clip, view) / 'frames'
    saved, order = poses(base, clip, view), sorted(found)
    if len(saved) != len(order) or len(list(folder.glob('*.png'))) != len(order):
        raise ValueError(f'{render_name(clip, view)}: {len(order)} frames expected')
    hits, total, worst = 0, 0, []
    for index, (t, pose) in enumerate(zip(order, saved)):
        if abs(pose['time'] - t) > 1e-6:
            raise ValueError(f'{render_name(clip, view)} frame {index} is {pose["time"]} s, not {t} s')
        image = Image.open(folder / f'{index:05d}.png').convert('RGB')
        missed = 0
        for car in LINE:
            for back in (.6, CAR_M - .5):
                px = project(on_car(found[t][car], back, 1.1), pose['eye'], pose['target'])
                if px is None or not (2 <= px[0] < FRAME[0] - 2 and 2 <= px[1] < FRAME[1] - 2):
                    continue                                   # outside the picture: `framing` is the check for that
                total += 1
                if is_line_colour(image.getpixel((int(round(px[0])), int(round(px[1]))))):
                    hits += 1
                else:
                    missed += 1
        if missed:
            worst.append((t, missed))
    return dict(view=render_name(clip, view), frames=len(order), points=total, on_the_car=hits,
                share=round(hits / max(1, total), 4), frames_with_a_miss=sorted(worst, key=lambda w: -w[1])[:10])


# --------------------------------------------------------------------------- the words on a frame

def _mph(speeds):
    low, high = min(speeds) * MPH, max(speeds) * MPH
    return f'{low:.0f} mph' if round(high) - round(low) < 1 else f'{low:.0f} to {high:.0f} mph'


def _metres(gaps):
    low, high = min(gaps), max(gaps)
    return f'{low:.1f} m' if high - low < .15 else f'{low:.1f} to {high:.1f} m'


def readout(clip, cars, t):
    """The two lines under the side view, measured from the recording at this frame's time."""
    gaps = line_gaps(cars)
    speeds = [cars[car]['speed'] for car in LINE]
    if clip['name'] == 'steady':
        beside = {}
        for name, v in cars.items():
            lane = (v.get('lane_identity') or {}).get('index_from_right')
            if name not in LINE:
                beside.setdefault(lane, []).append(v)
        others = []
        for group in beside.values():
            group.sort(key=lambda v: v['y'])                   # the road runs south: the first car has the least y
            others += [gap_m(a, b) for a, b in zip(group, group[1:])]
        return [f'The line (yellow): {_metres(gaps)} apart, {sum(gaps) / len(gaps) / CAR_M:.1f} car lengths, at '
                f'{_mph(speeds)}.',
                f'The cars beside it (cyan), by the ordinary rule: {_metres(others)} apart.']
    if clip['name'] == 'brake':
        first = cars[LINE[0]]
        doing = (f'braking at {-first["acceleration"]:.1f} m/s²' if first['acceleration'] <= -.05 else
                 f'speeding up at {first["acceleration"]:.1f} m/s²' if first['acceleration'] >= .05 else 'steady')
        return [f'The first car: {first["speed"] * MPH:.0f} mph, {doing}.',
                f'The gaps in the line: {_metres(gaps)}. The last car: {cars[LINE[-1]]["speed"] * MPH:.0f} mph.']
    index = LINE.index(SILENT_CAR)
    rest = gaps[:index] + gaps[index + 1:]
    if t < RADIO_OFF_S - 1e-9:
        return [f'Every radio is on. The line: {_metres(gaps)} apart at {_mph(speeds)}.',
                f"The fourth car's radio stops at {RADIO_OFF_S:g} s. This is {t:.1f} s."]
    return [f"The fourth car's radio has been off for {t - RADIO_OFF_S:.1f} s. The gap behind it: {gaps[index]:.1f} m.",
            f'The other gaps: {_metres(rest)}. The four cars behind it: {_mph(speeds[index + 1:])}; the four ahead: '
            f'{_mph(speeds[:index + 1])}.']


METER = dict(x=920, width=320, full_mph=60., track='#e3e2dc')


def speed_meter(clip, cars):
    """The braking clip's bar: the first car's speed at this frame's time, in mph. None for the other clips."""
    if clip['name'] != 'brake':
        return None
    return dict(label="The first car's speed, mph", mph=cars[LINE[0]]['speed'] * MPH)


def marks(clip, cars, t):
    """The labels over cars at this frame's time: [(car, text)]. Each is shown only while the recording says so."""
    if clip['name'] == 'brake' and cars[LINE[0]]['acceleration'] <= -BRAKING_M_S2:
        return [(LINE[0], 'braking')]
    if clip['name'] == 'silent' and t >= RADIO_OFF_S - 1e-9:
        return [(SILENT_CAR, 'radio off')]
    return []


# --------------------------------------------------------------------------- the film

def _fonts():
    from PIL import ImageFont
    return dict(title=ImageFont.truetype(BOLD, 30), clip=ImageFont.truetype(BOLD, 24),
                caption=ImageFont.truetype(BOLD, 21), text=ImageFont.truetype(REGULAR, 25),
                mark=ImageFont.truetype(BOLD, 19), label=ImageFont.truetype(REGULAR, 19))


def _fits(draw, text, font, width):
    return draw.textlength(text, font=font) <= width


def film_frame(clip, t, cars, side, behind, side_pose, behind_pose, fonts):
    """One frame of the film: the two rendered views, cut to their kept rows, with the measured words."""
    from PIL import Image, ImageDraw
    image = Image.new('RGB', SIZE, SURFACE)
    draw = ImageDraw.Draw(image)
    lay = LAYOUT
    draw.text((20, lay['title']), TITLE, font=fonts['title'], fill=INK)
    draw.text((20, lay['clip']), clip['title'], font=fonts['clip'], fill=INK)
    placed = (('side', clip['side'], side, side_pose, lay['side_caption'], lay['side']),
              ('behind', 'behind', behind, behind_pose, lay['behind_caption'], lay['behind']))
    for _, view, frame, pose, caption_y, top in placed:
        rows = VIEWS[view]['rows']
        draw.text((20, caption_y), VIEWS[view]['what'], font=fonts['caption'], fill=INK)
        image.paste(frame.crop((0, rows[0], FRAME[0], rows[1])), (0, top))
        for car, text in marks(clip, cars, t):
            roof = project(on_car(cars[car], CAR_M / 2., 1.5), pose['eye'], pose['target'])
            if roof is None or not (30 <= roof[0] <= FRAME[0] - 30 and rows[0] + 34 <= roof[1] <= rows[1] - 4):
                continue
            x, y = roof[0], top + roof[1] - rows[0]
            width = draw.textlength(text, font=fonts['mark'])
            box = (x - width / 2. - 7, y - 50, x + width / 2. + 7, y - 24)
            draw.line((x, y - 24, x, y - 4), fill=INK, width=2)
            draw.rounded_rectangle(box, radius=5, fill=SURFACE, outline=INK, width=2)
            draw.text((x - width / 2., y - 49), text, font=fonts['mark'], fill=INK)
    meter = speed_meter(clip, cars)
    for k, line in enumerate(readout(clip, cars, t)):
        if not _fits(draw, line, fonts['text'], (METER['x'] - 60 if meter else SIZE[0] - 40)):
            raise ValueError(f'Too long for the frame: {line!r}')
        draw.text((20, lay['readout'] + 34 * k), line, font=fonts['text'], fill=INK)
    if meter:
        # a follow camera does not show a line slowing down, so the first car's speed is drawn as a bar as well
        x, y, w = METER['x'], lay['readout'] + 34, METER['width']
        draw.text((x, lay['readout'] - 2), meter['label'], font=fonts['label'], fill=MUTED)
        draw.rounded_rectangle((x, y, x + w, y + 14), radius=7, fill=METER['track'])
        filled = w * max(0., min(1., meter['mph'] / METER['full_mph']))
        if filled >= 14:
            draw.rounded_rectangle((x, y, x + filled, y + 14), radius=7, fill=MUTED)
        for mph in (0, 30, 60):
            tick = x + w * mph / METER['full_mph']
            draw.line((tick, y + 18, tick, y + 24), fill=MUTED, width=2)
            text = str(mph)
            draw.text((tick - draw.textlength(text, font=fonts['label']) / 2., y + 25), text, font=fonts['label'], fill=MUTED)
    if not _fits(draw, LABEL, fonts['label'], SIZE[0] - 40) or not _fits(draw, clip['title'], fonts['clip'], SIZE[0] - 40):
        raise ValueError('The label or a clip title is too long for the frame')
    draw.text((20, lay['label']), LABEL, font=fonts['label'], fill=MUTED)
    return image


def compose(base, ffmpeg, name='close-line.mp4'):
    """Put the film together from the rendered clips and encode it. Returns its record."""
    from PIL import Image
    base = Path(base)
    out = base / 'film'
    frames_dir = out / 'frames'
    if frames_dir.exists():
        raise SystemExit(f'{frames_dir} exists: a film is put together in a new folder')
    frames_dir.mkdir(parents=True)
    fonts, index, clips = _fonts(), 0, []
    for clip in CLIPS:
        found = recorded(base, clip)
        side_poses, behind_poses = poses(base, clip, clip['side']), poses(base, clip, 'behind')
        first, said = index, {}
        for k, t in enumerate(sorted(found)):
            if not clip['show'][0] - 1e-9 <= t <= clip['show'][1] + 1e-9:
                continue
            side = Image.open(base / 'renders' / render_name(clip, clip['side']) / 'frames' / f'{k:05d}.png').convert('RGB')
            behind = Image.open(base / 'renders' / render_name(clip, 'behind') / 'frames' / f'{k:05d}.png').convert('RGB')
            film_frame(clip, t, found[t], side, behind, side_poses[k], behind_poses[k], fonts).save(
                frames_dir / f'{index:05d}.png')
            if k % 10 == 0:
                said[f'{t:g}'] = dict(readout=readout(clip, found[t], t), marks=marks(clip, found[t], t))
            index += 1
        clips.append(dict(name=clip['name'], record=clip['record'], drawn=list(clip['window']),
                          shown=list(clip['show']), title=clip['title'], focal=clip['focal'],
                          views=list(views_of(clip)), frames=[first, index - 1], said=said))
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
    return dict(schema=SCHEMA, kind='Kinematic replay of staged SUMO runs. Not a physics drive; not a benchmark result.',
                file=video.relative_to(ROOT).as_posix(), sha256=hashlib.sha256(video.read_bytes()).hexdigest(),
                size=list(SIZE), fps=FPS, frames=index, seconds=round(index / FPS, 1), title=TITLE, label=LABEL,
                passes_per_pose=3 * PASSES, clips=clips,
                views={name: dict(offset=list(v['offset']), rows=list(v['rows']), what=v['what'])
                       for name, v in VIEWS.items()})


def record(base, film, watched):
    """Keep the film's record beside the checks' evidence: what `compose` returned, how every view was drawn and
    from which run, the frame checks, and what was seen on watching it."""
    from experiments import hivemind_line as L
    base, renders, checks, kept_in_picture = Path(base), {}, [], {}
    for clip in CLIPS:
        run = json.loads((L.EVIDENCE / f'{clip["record"]}.json').read_text(encoding='utf-8'))
        found = recorded(base, clip)
        checks.append(frame_check(base, clip, clip['side'], found))
        for view in views_of(clip):
            folder = base / 'renders' / render_name(clip, view)
            report = json.loads((folder / 'render-report.json').read_text(encoding='utf-8'))
            settings = json.loads((folder / 'render-settings.json').read_text(encoding='utf-8'))
            kept_in_picture[render_name(clip, view)] = framing(found, clip, view)
            renders[render_name(clip, view)] = dict(
                run=clip['record'], driver=run['driver'], trace_sha=run['trace_sha'], frames=report['frames'],
                start_time=report['start_time'], end_time=report['end_time'], focal_agent=report['focal_agent'],
                camera_offset=report['camera_offset'], recording_sha256=report['source_recording_sha256'],
                renderer_sha256=report['renderer_source_sha256'], max_position_error_m=report['max_position_error_m'],
                updates_per_renderer_update=settings['updates_per_renderer_update'], passed=report['passed'])
    kept = dict(film, renders=renders, frame_checks=checks, line_in_the_picture=kept_in_picture, watched=watched,
                note='The film is under outputs/ and is not in Git. `python -m experiments.hivemind_line_film` gives '
                     'the render commands and puts it together again from the saved runs.')
    (L.EVIDENCE / 'film.json').write_text(json.dumps(kept, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                          newline='\n')
    return kept


def main(argv=None):
    from experiments import hivemind_line as L
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('commands', 'framing', 'check', 'compose'))
    parser.add_argument('--base', default=str(L.OUT))
    parser.add_argument('--ffmpeg')
    args = parser.parse_args(argv)
    if args.command == 'commands':
        for clip in CLIPS:
            for view in views_of(clip):
                print(' '.join(render_command(clip, view, Path(args.base).resolve().relative_to(ROOT), args.ffmpeg)))
    elif args.command == 'framing':
        for clip in CLIPS:
            found = recorded(args.base, clip)
            for view in views_of(clip):
                print(render_name(clip, view), json.dumps(framing(found, clip, view)))
    elif args.command == 'check':
        for clip in CLIPS:
            print(json.dumps(frame_check(args.base, clip, clip['side'])))
    else:
        print(json.dumps(compose(args.base, args.ffmpeg), indent=1))


if __name__ == '__main__':
    main()

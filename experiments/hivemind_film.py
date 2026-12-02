"""Hive-mind showcase plan v01, Phase C: how each scene's clips are drawn, and the film made from them.

The user, December 1, 2026: "Yes, start", in answer to "Start the first four scenes (record and render, Phases A to
C)?" (documentation/hivemind-showcase-plan-v01.md).

A film shows one row under two or three drivers, with the same road, traffic and seed. This module holds:
- how each clip is drawn (`RENDERS`, `render_command`): the camera, the 30 seconds shown and any render setting.
  Isaac Sim draws the clips, with the project's replay renderer unchanged (scripts/render_i110_merge_replay.py);
- the words on screen (`words`): every number in them is read from the scene's saved runs
  (experiments/hivemind_showcase.facts) or measured from the recording being shown (`measured`), never typed in;
- the film itself (`graph`, `compose`): the clips side by side, in a grid or stacked, with their captions and the
  label that says what the film is;
- the film's record (`record`), kept beside the scene's check in documentation/evidence/hivemind-showcase.

Every film is a kinematic replay: each car is placed where SUMO recorded it. Nothing is driven with physics, and
the films say so on screen.

    python -m experiments.hivemind_film commands S4 --base outputs/hivemind-mappo/showcase-01
    python -m experiments.hivemind_film compose S1 --base outputs/hivemind-mappo/showcase-01 --ffmpeg <ffmpeg.exe>
    python -m experiments.hivemind_film record S1 --base outputs/hivemind-mappo/showcase-01 --watched notes.json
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

SCHEMA = 'hivemind_film_v01'
LABEL = 'Kinematic replay of SUMO episodes (same road, traffic and seed). Not a physics drive.'
SECONDS, FPS = 30, 10
# The renderer asks Isaac Sim for three passes a pose and then saves the frame. Two things follow, both found by
# watching the frames on December 1, 2026, and they are handled differently for the two kinds of camera.
#
# A camera that follows a car (S2, S5; the road drawn from the SUMO network). With three passes a frame shows the
# poses of one step earlier, and now and then one frame comes out with every car drawn twice. Measured on the S2
# braking clip: the distances between cars in seven frames fit one scale (8.5 pixels a metre) against the recording
# one step before each frame's time and none against its own time. With twelve passes (`PASSES` 4) they fit the
# frame's own time, and no frame had a doubled car.
#
# A fixed camera over the 3D road model (S1, S4). The denoiser that Isaac Sim's real-time path tracing uses by
# default leaves a trail of earlier frames behind every car: at the Pasadena ramp with three passes, and at the
# Adams ramp too once there are twelve. With it off the cars are solid and the picture has a little grain. More
# passes then leave a short smear behind each car, so these scenes keep the renderer's three, and their frames
# trail their time by one step.
PASSES = 4              # each pass the renderer asks for becomes this many (experiments/hivemind_render.py)
FRAME_LAG_S = .1        # how far a frame trails its time when the renderer's own three passes are used
ROAD_MODEL = 'highway_usd/la_10_110/la_10_110_flat.usdc'
CORRIDORS = 'outputs/highway-flow-rl/v12/la-corridors-exact-01'
ISAAC_PYTHON = 'C:/isaacsim/python.bat'
PREPARED_CAR = 'C:/Users/hudso/Documents/highwaysim/vehicles/sim_ready/americano-i7-ev/v14/assets/vehicle.usda'
FONT, FONT_BOLD = 'C:/Windows/Fonts/arial.ttf', 'C:/Windows/Fonts/arialbd.ttf'
DENOISER_OFF = {'/rtx-transient/dldenoiser/enabled': False}
# Side-on, 100 m from the car it follows and about 70 degrees up. At 55 degrees (offset -57 0 82) sunlight that
# bounced off the road and a car's side reached the camera, and the car 32 m behind the centre came out half white.
SIDE_ON = ('--camera-mode', 'follow', '--camera-offset', '-34', '0', '94')


def _fixed(center, offset, corridor):
    return ('--camera-mode', 'merge-fixed', '--merge-center', *center, '--camera-offset', *offset,
            '--road-model', ROAD_MODEL, '--road-surface', f'{CORRIDORS}/{corridor}/corridor-manifest.json')


# How each scene's clips are drawn. `orange` are the cars the renderer colours orange; `follow` is the car the
# renderer centres on (a fixed camera needs one named too, and ignores it).
RENDERS = {
    'S1': dict(window=(.1, 30.), follow='agent_0', orange=('agent_3', 'agent_0', 'agent_10', 'agent_12'),
               camera=_fixed(('-44', '-205'), ('36', '-58', '60'), 'la-110-sb-adams-onramp'), settings=DENOISER_OFF,
               passes=1),
    'S2': dict(window=(31., 60.9), follow='agent_6', orange=('agent_1', 'agent_4', 'agent_7'), camera=SIDE_ON,
               settings={}, passes=PASSES),
    'S4': dict(window=(.1, 30.), follow='agent_0', orange=('agent_2', 'agent_13', 'agent_0', 'agent_4'),
               camera=_fixed(('33', '123'), ('-36', '58', '60'), 'la-110-nb-pasadena-onramp'), settings=DENOISER_OFF,
               passes=1),
    # the window stops at 30.9 s: after that the end of the drawn road comes into view under v05
    'S5': dict(window=(1., 30.9), follow='agent_0', orange=('agent_7', 'agent_10'), camera=SIDE_ON, settings={},
               passes=PASSES, prepared=True),
}
# How each film is laid out. `side`: the clips next to each other. `grid`: three clips and a panel of words.
# `stack`: a band cut from each clip (`band`: its top edge and height in the 720-line picture), one above another.
FILMS = {
    'S1': dict(layout='side', clips=('v05', 'v06')),
    'S2': dict(layout='stack', clips=('v12', 'gap06-brake', 'gap06-brake-loss'), band=(232, 236)),
    'S4': dict(layout='grid', clips=('v06', 'v06-loss30', 'v06-silent-late')),
    'S5': dict(layout='stack', clips=('v12', 'v05'), band=(196, 300)),
}
S2_PAIRS = (('agent_1', 'agent_6'), ('agent_4', 'agent_2'), ('agent_7', 'agent_3'))    # (the car ahead, the car behind)
S5_WHITE, S5_OTHER = 'agent_0', 'agent_15'     # the two cars whose lane ends: the one followed, and the one ahead of it
HARD_M_S2, BRAKING_M_S2 = 4., 1.


# --------------------------------------------------------------------------- drawing the clips

def render_command(scene, clip, base, ffmpeg):
    """The command that draws one clip, run from the checkout with Isaac Sim's Python. A scene with more passes or
    a render setting goes through experiments/hivemind_render.py, which leaves the renderer itself unchanged."""
    r, base = RENDERS[scene], Path(base).as_posix()
    name = f'{scene}-{clip}'
    renderer = ['--recording', f'{base}/isaac-input/{name}', '--output', f'{base}/renders/{name}', '--ffmpeg',
                str(ffmpeg), '--video-name', f'{name}.mp4', '--start-time', f'{r["window"][0]:g}', '--end-time',
                f'{r["window"][1]:g}', '--focal-agent', r['follow'], '--highlight-agents', *r['orange'], *r['camera']]
    if r.get('prepared'):
        renderer += ['--simready-main', PREPARED_CAR]
    if not r['settings'] and r['passes'] == 1:
        return [ISAAC_PYTHON, 'scripts/render_i110_merge_replay.py', *renderer]
    own = ['--updates', str(r['passes'])] if r['passes'] != 1 else []
    own += [x for key, value in r['settings'].items() for x in ('--set', f'{key}={json.dumps(value)}')]
    return [ISAAC_PYTHON, 'experiments/hivemind_render.py', *own, '--', *renderer]


def frame_lag(scene):
    """How far a frame of this scene trails its time: one step with the renderer's own passes, none with more.
    Measured for one and for four only."""
    return FRAME_LAG_S if RENDERS[scene]['passes'] == 1 else 0.


def frames_of(scene):
    """The frames a clip of this scene has: one per 0.1 s of its window."""
    start, end = RENDERS[scene]['window']
    return round((end - start) * FPS) + 1


# --------------------------------------------------------------------------- numbers from the recording on screen

def _frames(recording, window):
    data = json.loads((Path(recording) / 'recording.json').read_text(encoding='utf-8'))
    return [f for f in data['frames'] if window[0] - 1e-6 <= f['time'] <= window[1] + 1e-6]


def pair_gaps(frames, pairs=S2_PAIRS):
    """(smallest, largest) gap in metres between each car and the car ahead of it in its lane, over the frames:
    the distance between the two cars' front ends less the length of the car ahead."""
    found = []
    for frame in frames:
        cars = {v['id']: v for v in frame['vehicles']}
        for ahead, behind in pairs:
            if ahead in cars and behind in cars:
                a, b = cars[ahead], cars[behind]
                found.append(math.hypot(a['x'] - b['x'], a['y'] - b['y']) - a['length'])
    if not found:
        raise ValueError('None of the pairs is in the frames')
    return min(found), max(found)


def hard_braking(frames, limit=HARD_M_S2):
    """(first time, last time, hardest m/s2) at which any car brakes at `limit` or more, or None."""
    times = [(f['time'], v['acceleration']) for f in frames for v in f['vehicles'] if v['acceleration'] <= -limit]
    if not times:
        return None
    return min(t for t, _ in times), max(t for t, _ in times), -min(a for _, a in times)


def measured(scene, base):
    """What a scene's captions need from the recordings on screen, beyond the saved runs' own numbers."""
    inputs, window = Path(base) / 'isaac-input', RENDERS[scene]['window']
    if scene == 'S5':
        last = _frames(inputs / 'S5-v12', window)[-1]
        other = next(v for v in last['vehicles'] if v['id'] == S5_OTHER)
        return dict(clip_ends_s=round(last['time'], 1), v12_other_speed_m_s=round(other['speed'], 1))
    if scene != 'S2':
        return {}
    plain, brake = _frames(inputs / 'S2-v12', window), _frames(inputs / 'S2-gap06-brake', window)
    low, high = pair_gaps(plain)
    speed = sum(v['speed'] for f in plain for v in f['vehicles']) / sum(len(f['vehicles']) for f in plain)
    start = hard_braking(brake, BRAKING_M_S2)[0]          # when the test's braking begins
    hardest = hard_braking(brake)[2]
    slowest = min(v['speed'] for f in brake for v in f['vehicles'])
    return dict(v12_gap_m=(round(low, 1), round(high, 1)), v12_speed_m_s=round(speed, 1),
                v12_hard_braking=hard_braking(plain) is not None, brake_from_s=round(start, 1),
                brake_hardest_m_s2=round(hardest, 1), brake_slowest_m_s=round(slowest, 1))


# --------------------------------------------------------------------------- the words on screen

def _merged(f):
    times = sorted(m['merge_completed_t'] for m in f['movement'].values() if m['merge_completed_t'] is not None)
    return ', '.join(f'{t:.1f}' for t in times) + ' s'


def _slowest(f):
    return min(f['movement'][car]['lowest_m_s'] for car in f['ramp'])


def _count(n, thing):
    return f'{"No" if n == 0 else n} {thing}{"" if n == 1 else "s"}'


def _done(n):
    return 'none completed' if n == 0 else f'{n} completed'


def _quiet(found):
    return all(v == 0 for f in found.values() for v in f['events'].values())


def words_s1(found, _):
    a, b = found['v05'], found['v06']
    panel = lambda f: (f'{_count(f["tally"]["calls"], "request")}, {_done(f["tally"]["done"])}. '
                       f'Merged at {_merged(f)}. Slowest {_slowest(f):.1f} m/s')
    return dict(panels=[('Requests without a commitment (driver v05)', panel(a)),
                        ('Merge order agreed early, helpers commit (driver v06)', panel(b))],
                footer=[LABEL,
                        'Adams ramp onto I-110 south, every car automated. Orange: the four ramp cars. '
                        'Blue: the other cars. One row picked to show the idea, not the average.'])


def words_s2(found, m):
    brake, loss = found['gap06-brake']['follow'], found['gap06-brake-loss']['follow']
    low, high = m['v12_gap_m']
    speed = m['v12_speed_m_s']
    contact = lambda f: 'no contact' if f['events']['collisions'] == 0 else 'CONTACT'
    test = 'This run has no braking test' if not m['v12_hard_braking'] else 'A CAR BRAKES HARD'
    return dict(panels=[('No messages between cars (expert v12)',
                         f'Each car keeps the spacing it starts with: {low:.0f} to {high:.0f} m behind the car ahead '
                         f'({low / speed:.1f} to {high / speed:.1f} s). {test}'),
                        ('Cars that tell each other their braking follow at 2.5 m + 0.6 s',
                         f'Mean headway {brake["short_mean_headway_s"]:.2f} s. From {m["brake_from_s"]:.0f} s the lead '
                         f'cars (orange) brake at up to {m["brake_hardest_m_s2"]:.1f} m/s², down to '
                         f'{m["brake_slowest_m_s"]:.0f} m/s: smallest gap {brake["gap_ours_m"]:.1f} m, '
                         f'{contact(found["gap06-brake"])}'),
                        ('The same with 3 in 10 status messages lost',
                         f'Mean headway {loss["short_mean_headway_s"]:.2f} s, smallest gap {loss["gap_ours_m"]:.1f} m, '
                         f'{contact(found["gap06-brake-loss"])}')],
                footer=[LABEL,
                        'I-110 south, eight automated cars. Orange: the first car of each line of two.',
                        'Blue: the cars behind them, and two cars driving alone.'])


def words_s4(found, _):
    plain, lost, late = found['v06'], found['v06-loss30'], found['v06-silent-late']
    times = lambda f: {c: m['merge_completed_t'] for c, m in f['movement'].items() if m['merge_completed_t'] is not None}
    worst = max(abs(times(late)[car] - t) for car, t in times(plain).items())
    agreed = lambda f: ('No request agreed' if f['tally']['confirmed'] == 0 else
                        f'{_count(f["tally"]["confirmed"], "request")} agreed, {_done(f["tally"]["done"])}')
    safe = 'No collision and no emergency braking in any of the three.' if _quiet(found) else 'A SAFETY EVENT.'
    return dict(panels=[('Every message arrives', f'{agreed(plain)}. Merged at {_merged(plain)}'),
                        ('3 in 10 messages lost, the rest 0.4 s late',
                         f'{agreed(lost)}: the cars merge without help. Merged at {_merged(lost)}'),
                        ('A helper\u2019s radio dies 6.5 s after it agrees',
                         f'It goes on holding the gap. Merged at {_merged(late)}')],
                cell=['The radio fails', safe,
                      f'With the dead radio every merge is within {worst:.1f} s of the run with no fault.',
                      'In the simulator the helper still sees its ramp car after the radio dies.',
                      'A real car might not: the clip shows the hold outlives the request, no more.',
                      'Pasadena ramp onto I-110 north, every car automated.',
                      'Orange: the four ramp cars. Blue: the other cars.', LABEL])


def words_s5(found, m):
    plain, ours = found['v12'], found['v05']
    change = lambda f, car: f['movement'][car]['lane_change_t']
    end = m['clip_ends_s']

    def other(f):
        t = change(f, S5_OTHER)
        if t is not None and t <= end:
            return f'the other car in that lane at {t:.1f} s'
        return f'the other car in that lane is still there ({m["v12_other_speed_m_s"]:.1f} m/s) when the clip ends'

    slowest = min(ours['movement'][c]['lowest_m_s'] for c in (S5_WHITE, S5_OTHER))
    return dict(panels=[('No messages between cars (expert v12)',
                         f'The orange cars drive past. The white car changes lane at {change(plain, S5_WHITE):.1f} s; '
                         f'{other(plain)}'),
                        ('The cars ask each other for room (driver v05)',
                         f'The orange cars agree and hold back. The white car changes lane at '
                         f'{change(ours, S5_WHITE):.1f} s, {other(ours)}. Slowest {slowest:.1f} m/s')],
                footer=[LABEL,
                        'I-110 south where the on-ramp lane ends, every car automated. White: a car that must change lane.',
                        'Orange: the two cars that make room when asked. Blue: the others.'])


WORDS = dict(S1=words_s1, S2=words_s2, S4=words_s4, S5=words_s5)


def words(scene, found, numbers=None):
    """The scene's words on screen, from its saved runs (`found`) and the recording's own numbers."""
    return WORDS[scene](found, numbers or {})


# --------------------------------------------------------------------------- the film

SIZES = dict(title=24, sub=20, foot=21, cell_title=38, cell=23)
PANEL = (960, 540)
BAR = 70            # the caption bar over a side-by-side panel, and the strip above a stacked band
CLOCK = 150         # the room the clock takes at the right of the footer's first line


def foot_height(w):
    return 16 + 34 * len(w['footer'])


def _esc(text):
    """Text for ffmpeg's drawtext, inside single quotes."""
    if "'" in text:
        raise ValueError(f'drawtext cannot carry an apostrophe here: {text!r}')
    return text.replace('\\', '\\\\').replace(':', '\\:').replace('%', '\\%')


def _text(text, size, x, y, bold=False, color='white'):
    font = (FONT_BOLD if bold else FONT).replace(':', '\\:')
    return f"drawtext=fontfile='{font}':text='{_esc(text)}':fontcolor={color}:fontsize={size}:x={x}:y={y}"


def _clock(x, y, start):
    """The episode's own clock: the film's time plus the time the clip starts at, so it reads as the captions do."""
    font = FONT.replace(':', '\\:')
    return (f"drawtext=fontfile='{font}':text='t = %{{eif\\:t+{start:g}\\:d}} s':fontcolor=white:"
            f"fontsize={SIZES['foot']}:x={x}:y={y}")


def _caption(title, sub):
    return ','.join([_text(title, SIZES['title'], 14, 8, bold=True), _text(sub, SIZES['sub'], 14, 41)])


def film_width(scene):
    return 2 * PANEL[0] if FILMS[scene]['layout'] in ('side', 'grid') else 1280


def lines(scene, w):
    """Every line of words as (text, font size, bold, the room it has in pixels), to check that each fits."""
    layout = FILMS[scene]['layout']
    room = (PANEL[0] if layout in ('side', 'grid') else 1280) - 28
    out = [(t, SIZES['title'], True, room) for t, _ in w['panels']]
    out += [(s, SIZES['sub'], False, room) for _, s in w['panels']]
    if layout == 'grid':
        out += [(w['cell'][0], SIZES['cell_title'], True, PANEL[0] - 60)]
        out += [(t, SIZES['cell'], False, PANEL[0] - 60) for t in w['cell'][1:]]
    else:
        wide = film_width(scene) - 28
        out += [(t, SIZES['foot'], False, wide - (CLOCK if n == 0 else 0)) for n, t in enumerate(w['footer'])]
    return out


def too_wide(scene, w):
    """The lines that do not fit their room, measured with the film's own font. Needs Pillow."""
    from PIL import ImageFont
    fonts = {}
    found = []
    for text, size, bold, room in lines(scene, w):
        font = fonts.setdefault((size, bold), ImageFont.truetype(FONT_BOLD if bold else FONT, size))
        if font.getlength(text) > room:
            found.append((text, round(font.getlength(text)), room))
    return found


def graph(scene, w, seconds=SECONDS):
    """The ffmpeg filter graph that makes the scene's film from its clips, in the order of FILMS[scene]['clips']."""
    film = FILMS[scene]
    count = len(film['clips'])
    if len(w['panels']) != count:
        raise ValueError('One caption for each clip')
    head = f'trim=duration={seconds},setpts=PTS-STARTPTS'
    start = round(RENDERS[scene]['window'][0] - frame_lag(scene), 3)
    parts = []
    if film['layout'] in ('side', 'grid'):
        for i, (title, sub) in enumerate(w['panels']):
            parts.append(f'[{i}:v]{head},scale={PANEL[0]}:{PANEL[1]},drawbox=x=0:y=0:w={PANEL[0]}:h={BAR}:'
                         f'color=black@0.62:t=fill,{_caption(title, sub)}[p{i}]')
    if film['layout'] == 'side':
        foot = [_text(t, SIZES['foot'], 14, PANEL[1] + 12 + 34 * n) for n, t in enumerate(w['footer'])]
        parts.append(f'[p0][p1]hstack=inputs=2,pad={2 * PANEL[0]}:{PANEL[1] + foot_height(w)}:0:0:color=black,'
                     + ','.join(foot + [_clock(2 * PANEL[0] - CLOCK + 20, PANEL[1] + 12, start)]) + '[out]')
    elif film['layout'] == 'grid':
        cell = [_text(w['cell'][0], SIZES['cell_title'], 30, 36, bold=True)]
        cell += [_text(t, SIZES['cell'], 30, 112 + 44 * n) for n, t in enumerate(w['cell'][1:])]
        parts.append(f'color=c=0x14181c:s={PANEL[0]}x{PANEL[1]}:r={FPS}:d={seconds},'
                     + ','.join(cell + [_clock(30, PANEL[1] - 62, start)]) + '[cell]')
        parts.append('[p0][p1]hstack=inputs=2[top]')
        parts.append('[p2][cell]hstack=inputs=2[bottom]')
        parts.append('[top][bottom]vstack=inputs=2[out]')
    else:
        top, height = film['band']
        names = []
        for i, (title, sub) in enumerate(w['panels']):
            parts.append(f'color=c=black:s=1280x{BAR}:r={FPS}:d={seconds},{_caption(title, sub)}[c{i}]')
            parts.append(f'[{i}:v]{head},crop=1280:{height}:0:{top}[b{i}]')
            names += [f'[c{i}]', f'[b{i}]']
        foot = [_text(t, SIZES['foot'], 14, 12 + 34 * n) for n, t in enumerate(w['footer'])]
        parts.append(f'color=c=black:s=1280x{foot_height(w)}:r={FPS}:d={seconds},'
                     + ','.join(foot + [_clock(1280 - CLOCK + 20, 12, start)]) + '[foot]')
        parts.append(''.join(names) + f'[foot]vstack=inputs={2 * count + 1}[out]')
    return ';\n'.join(parts) + '\n'


def film_name(scene):
    from experiments import hivemind_showcase as S
    slug = ''.join(c if c.isalnum() else '-' for c in S.SCENES[scene]['title'].lower()).strip('-')
    while '--' in slug:
        slug = slug.replace('--', '-')
    return f'hivemind-{scene.lower()}-{slug}-kinematic-replay.mp4'


def clip_file(base, scene, clip):
    return Path(base) / 'renders' / f'{scene}-{clip}' / f'{scene}-{clip}.mp4'


def compose(scene, base, ffmpeg, w=None):
    """Make the scene's film from its rendered clips. Returns the film's path and the words it carries."""
    from experiments import hivemind_showcase as S
    base = Path(base)
    w = words(scene, S.facts(scene), measured(scene, base)) if w is None else w
    wide = too_wide(scene, w)
    if wide:
        raise ValueError(f'These lines do not fit their panel: {wide}')
    clips = [clip_file(base, scene, clip) for clip in FILMS[scene]['clips']]
    missing = [str(c) for c in clips if not c.is_file()]
    if missing:
        raise FileNotFoundError(f'Clips not rendered yet: {missing}')
    films = base / 'films'
    films.mkdir(parents=True, exist_ok=True)
    script = films / f'{scene}-graph.txt'
    script.write_text(graph(scene, w), encoding='utf-8', newline='\n')
    out = films / film_name(scene)
    command = [str(ffmpeg), '-y', '-loglevel', 'error']
    for clip in clips:
        command += ['-i', str(clip)]
    command += ['-filter_complex_script', str(script), '-map', '[out]', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                '-crf', '20', '-r', str(FPS), '-movflags', '+faststart', str(out)]
    subprocess.run(command, check=True, cwd=ROOT)
    return out, w


# --------------------------------------------------------------------------- the record

def _sha(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def _drawn(settings):
    """What experiments/hivemind_render.py wrote down for a clip: the passes and the settings it set."""
    if not settings.is_file():
        return dict(passes_per_renderer_pass=1, settings_set={})
    kept = json.loads(settings.read_text(encoding='utf-8'))
    return dict(passes_per_renderer_pass=kept['updates_per_renderer_update'], settings_set=kept['settings_set'])


def record(scene, base, w, watched=None):
    """The film's record: the film and its clips by hash, how each clip was drawn, the words on screen, and what
    was watched before it was sent. Added to the scene's evidence file."""
    from experiments import hivemind_showcase as S
    base = Path(base)
    film = base / 'films' / film_name(scene)
    clips = {}
    for clip in FILMS[scene]['clips']:
        folder = clip_file(base, scene, clip).parent
        report = json.loads((folder / 'render-report.json').read_text(encoding='utf-8'))
        settings = folder / 'render-settings.json'
        clips[clip] = dict(passed=report['passed'], frames=report['frames'], start_time=report['start_time'],
                           end_time=report['end_time'], camera_mode=report['camera_mode'],
                           camera_offset=report['camera_offset'], merge_center=report['merge_center'],
                           focal_agent=report['focal_agent'], highlighted_agents=report['highlighted_agents'],
                           controller=report['controller'], recording_sha256=report['source_recording_sha256'],
                           renderer_sha256=report['renderer_source_sha256'], video_sha256=report['video_sha256'],
                           max_position_error_m=report['max_position_error_m'], motion_owner=report['motion_owner'],
                           **_drawn(settings))
    kept = dict(schema=SCHEMA, file=film.name, sha256=_sha(film), bytes=film.stat().st_size, label=LABEL,
                layout=FILMS[scene]['layout'], seconds=SECONDS, fps=FPS, frame_trails_its_time_by_s=frame_lag(scene),
                words=w, clips=clips,
                watched=watched or [])
    path = S.EVIDENCE / f'{scene}.json'
    whole = json.loads(path.read_text(encoding='utf-8'))
    whole['film'] = kept
    path.write_text(json.dumps(whole, indent=1, sort_keys=True, ensure_ascii=False) + '\n', encoding='utf-8',
                    newline='\n')
    return kept


def main(argv=None):
    from experiments import hivemind_showcase as S
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('commands', 'words', 'compose', 'record'))
    parser.add_argument('scenes', nargs='+')
    parser.add_argument('--base', required=True)
    parser.add_argument('--ffmpeg', default='ffmpeg')
    parser.add_argument('--watched')
    args = parser.parse_args(argv)
    for scene in args.scenes:
        if args.command == 'commands':
            for clip in FILMS[scene]['clips']:
                print(' '.join(render_command(scene, clip, args.base, args.ffmpeg)))
            continue
        w = words(scene, S.facts(scene), measured(scene, args.base))
        if args.command == 'words':
            print(json.dumps(w, indent=1, ensure_ascii=False))
            print('too wide:', too_wide(scene, w))
        elif args.command == 'compose':
            out, _ = compose(scene, args.base, args.ffmpeg, w)
            print(f'{scene}: {out} ({out.stat().st_size} bytes)')
        else:
            watched = json.loads(Path(args.watched).read_text(encoding='utf-8'))[scene] if args.watched else None
            kept = record(scene, args.base, w, watched)
            print(f'{scene}: recorded {kept["file"]} {kept["sha256"][:12]}')


if __name__ == '__main__':
    main()

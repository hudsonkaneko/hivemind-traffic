"""A flat drawing, from above, of saved experiments/gpudrive_la_test.py drives: frames and a film to watch the motion.

    python experiments/gpudrive_la_film.py OUT.mp4 RUN[:slowdown[:from_s]] [RUN[:slowdown[:from_s]] ...]

Each run is drawn in turn, the car at the middle, the road turned so that travel is to the right. `slowdown` (default
1) shows a run that many times slower than real time; `from_s` leaves out the drive before that time. It is a drawing of the saved positions: the car is moved by
GPUDrive's bicycle model and the others by SUMO, so it is kinematic and not physics. Drawn with Pillow; the film
needs the project's ffmpeg (outputs/sumo_recordings/encoder/ffmpeg.exe in the main checkout).
"""
from __future__ import annotations

import gzip
import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from traffic import gpudrive_la as G
from experiments.gpudrive_la_test import CAR, NETWORK

W, H, SCALE = 1280, 720, 9.            # pixels, and pixels a metre
TURN = math.radians(94.)               # the corridor runs at about -94 degrees: turned so that travel is to the right
MPH = 2.2369363


def ffmpeg():
    common = subprocess.check_output(['git', 'rev-parse', '--path-format=absolute', '--git-common-dir'], cwd=ROOT,
                                     text=True).strip()
    for base in (ROOT, Path(common).parent):
        exe = base / 'outputs/sumo_recordings/encoder/ffmpeg.exe'
        if exe.is_file():
            return str(exe)
    return shutil.which('ffmpeg')


def draw_run(run, corridor, folder, first, slowdown, fonts, from_s=0.):
    run = Path(run)
    result = json.loads((run / 'result.json').read_text(encoding='utf-8'))
    with gzip.open(run / 'steps.jsonl.gz', 'rt', encoding='utf-8') as f:
        rows = [json.loads(line) for line in f]
    with gzip.open(run / 'frames.jsonl.gz', 'rt', encoding='utf-8') as f:
        frames = [json.loads(line) for line in f]
    c, s = math.cos(TURN), math.sin(TURN)
    big, small = fonts
    n = first
    ended = result['ended'].replace('_', ' ')
    left = result.get('first_corner_outside_the_lanes_at_s')
    for k, (row, fr) in enumerate(zip(rows, frames)):
        if row['t'] < from_s:
            continue
        ex, ey = fr['ego'][0], fr['ego'][1]

        def px(p):
            dx, dy = p[0] - ex, p[1] - ey
            return W / 2 + (c * dx - s * dy) * SCALE, H / 2 - (s * dx + c * dy) * SCALE

        def box(x, y, yaw, colour, outline=None):
            cy, sy = math.cos(yaw), math.sin(yaw)
            pts = [px((x + cy * a - sy * b, y + sy * a + cy * b))
                   for a, b in ((-CAR['length'] / 2, -CAR['width'] / 2), (CAR['length'] / 2, -CAR['width'] / 2),
                                (CAR['length'] / 2, CAR['width'] / 2), (-CAR['length'] / 2, CAR['width'] / 2))]
            d.polygon(pts, fill=colour, outline=outline)
        im = Image.new('RGB', (W, H), (236, 238, 240))
        d = ImageDraw.Draw(im)
        near = [r for r in corridor.roads if abs(r['start'][0] - ex) + abs(r['start'][1] - ey) < 220.]
        for name, lane in corridor.lanes.items():
            pts = lane['points']
            if np.abs(pts - (ex, ey)).sum(axis=1).min() < 220.:
                d.line([px(p) for p in pts], fill=(120, 124, 130), width=int(lane['width'] * SCALE), joint='curve')
        for r in near:
            if r['type'] == G.LINE:
                d.line([px(r['start']), px(r['end'])], fill=(235, 235, 235), width=2)
            elif r['type'] == G.EDGE:
                d.line([px(r['start']), px(r['end'])], fill=(250, 250, 250), width=3)
        for x, y, yaw in fr['cars']:
            box(x, y, yaw, (70, 110, 170))
        for x, y in fr['tracks'] or []:
            u, v = px((x, y))
            d.ellipse([u - 4, v - 4, u + 4, v + 4], outline=(20, 20, 20), width=2)
        gx, gy = px(fr['goal'])
        d.line([gx - 8, gy, gx + 8, gy], fill=(20, 160, 60), width=3)
        d.line([gx, gy - 8, gx, gy + 8], fill=(20, 160, 60), width=3)
        box(fr['ego'][0], fr['ego'][1], fr['ego'][2], (240, 150, 20), (0, 0, 0))
        d.rectangle([0, 0, W, 62], fill=(20, 22, 26))
        d.text((14, 6), f"GPUDrive driver (frozen), {result['scene']} scene: {row['t']:.1f} s, "
               f"{row['speed'] * MPH:.0f} mph", font=big, fill=(255, 255, 255))
        d.text((14, 36), 'Flat drawing of a kinematic run (GPUDrive bicycle model, SUMO traffic), not physics. '
               'Orange: the car. Circles: sensor tracks. Green cross: its goal.', font=small, fill=(210, 210, 210))
        d.rectangle([0, H - 34, W, H], fill=(20, 22, 26))
        steer = 'straight' if abs(math.tan(row['steering'])) < 1e-3 else ('left' if math.tan(row['steering']) > 0 else 'right')
        d.text((14, H - 30), f"its choice: throttle {row['raw_accel']:+.1f} m/s2, steer {steer};   lane {row['lane']}, "
               f"{row['offset']:+.1f} m from its middle" + (f";   shown {slowdown:g}x slower" if slowdown != 1 else '')
               + (f";   ENDED: {ended}" if k >= len(rows) - 3 else
                  ';   a corner is outside the lanes' if left is not None and row['t'] >= left else ''), font=small, fill=(255, 255, 255))
        for _ in range(max(1, int(round(slowdown)))):
            im.save(folder / f'{n:05d}.png')
            n += 1
    last = Image.open(folder / f'{n - 1:05d}.png')
    for _ in range(15):                                   # hold the last picture 1.5 s
        last.save(folder / f'{n:05d}.png')
        n += 1
    return n


def main():
    out = Path(sys.argv[1])
    corridor = G.CorridorMap(ROOT / NETWORK)
    folder = out.parent / (out.stem + '-frames')
    shutil.rmtree(folder, ignore_errors=True)
    folder.mkdir(parents=True)
    fonts = (ImageFont.truetype('C:/Windows/Fonts/segoeui.ttf', 22), ImageFont.truetype('C:/Windows/Fonts/segoeui.ttf', 16))
    n = 0
    for spec in sys.argv[2:]:
        run, numbers = spec, []
        while len(numbers) < 2:
            head, _, tail = run.rpartition(':')
            if not head or not tail.replace('.', '', 1).isdigit():
                break
            run, numbers = head, [float(tail)] + numbers
        n = draw_run(run, corridor, folder, n, *((numbers + [1., 0.][len(numbers):])[:1]), fonts,
                     from_s=(numbers + [1., 0.][len(numbers):])[1])
    subprocess.run([ffmpeg(), '-y', '-loglevel', 'error', '-framerate', '10', '-i', str(folder / '%05d.png'),
                    '-vf', 'fps=30', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', str(out)], check=True)
    print('film', out, n, 'pictures', round(n / 10., 1), 's')


if __name__ == '__main__':
    main()

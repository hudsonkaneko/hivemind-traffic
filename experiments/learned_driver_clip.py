"""A short top-down clip of a saved loop-scene run of experiments/learned_driver_run.py (the `loop` sub-command).

    python experiments/learned_driver_clip.py RUN_DIR --out OUT.mp4 [--start 30 --seconds 150 --speed 8]

RUN_DIR is a loop run folder such as outputs/learned-driver/dev-d3-forced/loop-s873. The positions drawn are the ones
the run saved: x and y of every policy car (`agent_N`) at every 0.1 s step, in scene/*/policy-cars.jsonl.gz. The run's
traces.npz holds only speed, acceleration and a lane index for all 2,000 cars, not where on the lane a car is, so the
other (SUMO) cars cannot be placed from it. If the run folder has positions.npz (the loop runner's --positions option:
ids, t every 0.2 s, xy [frame, car, 2], NaN when absent), the other cars are drawn from it as small grey dots at the
nearest saved time; without it they are not drawn. The roads are the lanes of the run's own SUMO network
(scene/*/episode-*/network.net.xml).

The frame is split: the whole loop on the left with the window marked, and on the right a fixed window (default 650 m)
chosen from the data as the one the most policy-car steps pass through in the shown time (or given with --centre X,Y).
Policy cars are orange dots with a short trail; a car under 0.5 m/s is drawn red. It is a drawing of a kinematic SUMO
run, not physics, and the label on every frame says so. The one exception: --against with two ramp runs of
experiments/learned_driver_physics.py (PhysX policy cars) is drawn the same way and labelled as physics. Drawn with Pillow and encoded with the project's ffmpeg
(outputs/sumo_recordings/encoder/ffmpeg.exe in the main checkout), as experiments/gpudrive_la_film.py does.
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 1280, 720
TOP, BOTTOM = 58, 34                    # label bars, pixels
SPLIT = 500                             # the whole-map panel's width, pixels
DT = 0.1                                # the run's step, s
MPH = 2.2369363
BACK = (24, 26, 30)
ROAD_MAP = (78, 82, 90)
ROAD_ZOOM = (58, 62, 70)
POLICY = (255, 150, 30)
STOPPED = (235, 50, 50)
OTHER_ZOOM = (125, 140, 165)            # SUMO's cars, when the run saved their positions
OTHER_MAP = (130, 140, 160)
ROAD_COMPARE = (64, 68, 76)
OTHER_COMPARE = (150, 168, 195)


def ffmpeg():
    common = subprocess.check_output(['git', 'rev-parse', '--path-format=absolute', '--git-common-dir'], cwd=ROOT,
                                     text=True).strip()
    for base in (ROOT, Path(common).parent):
        exe = base / 'outputs/sumo_recordings/encoder/ffmpeg.exe'
        if exe.is_file():
            return str(exe)
    return shutil.which('ffmpeg')


def lanes(network):
    """Every lane's (shape as an n x 2 array, width in m, internal or not) from a SUMO .net.xml."""
    out = []
    for edge in ET.parse(network).getroot().iter('edge'):
        internal = edge.get('function') == 'internal'
        for lane in edge.iter('lane'):
            pts = np.array([[float(v) for v in p.split(',')[:2]] for p in lane.get('shape').split()])
            out.append((pts, float(lane.get('width', 3.2)), internal))
    return out


def load_policy(run):
    """Times (s), car names, and x, y, speed arrays [step, car] of the policy cars, as saved by the run."""
    files = sorted(run.glob('scene/*/policy-cars.jsonl.gz')) or sorted(run.glob('run/*/*/policy-cars.jsonl.gz'))
    if not files:
        raise SystemExit(f'no scene/*/policy-cars.jsonl.gz in {run}: this run saved no policy-car positions')
    rows = []
    with gzip.open(files[0], 'rt', encoding='utf-8') as f:
        for line in f:
            r = json.loads(line)
            rows.append((int(round(r['t'] / DT)), r['car'], r['x'], r['y'], r['speed_m_s']))
    cars = sorted({r[1] for r in rows}, key=lambda c: int(c.split('_')[1]))
    col = {c: i for i, c in enumerate(cars)}
    first, last = min(r[0] for r in rows), max(r[0] for r in rows)
    x, y, v = (np.full((last - first + 1, len(cars)), np.nan) for _ in range(3))
    for k, car, px, py, sp in rows:
        x[k - first, col[car]], y[k - first, col[car]], v[k - first, col[car]] = px, py, sp
    return np.arange(first, last + 1) * DT, cars, x, y, v


def load_others(run):
    """Times (s) and xy [frame, car, 2] of the cars that are not policy cars, from RUN_DIR/positions.npz (written by
    the loop runner's --positions option); None when the run has no such file."""
    f = run / 'positions.npz'
    if not f.is_file():
        return None
    data = np.load(f)
    ids = np.asarray(data['ids']).astype(str)
    other = np.array([not c.startswith('agent_') for c in ids])
    return np.asarray(data['t'], dtype=float), np.asarray(data['xy'], dtype=float)[:, other], int(other.sum())


def at(times, a, t):
    """a [step, car] at time t, linear between saved steps."""
    f = (t - times[0]) / DT
    i = int(np.clip(math.floor(f), 0, len(times) - 2))
    w = float(np.clip(f - i, 0., 1.))
    return a[i] * (1 - w) + a[i + 1] * w


def best_window(x, y, keep, size, network_lanes):
    """The centre of the size x size window (on a 25 m grid over the roads) that most kept policy-car steps fall in."""
    px, py = x[keep].ravel(), y[keep].ravel()
    ok = np.isfinite(px) & np.isfinite(py)
    px, py = px[ok], py[ok]
    allpts = np.vstack([p for p, _, _ in network_lanes])
    lo, hi = allpts.min(axis=0), allpts.max(axis=0)
    best, centre = -1, None
    for cx in np.arange(lo[0] + size / 2, hi[0] - size / 2 + 1, 25.):
        inx = np.abs(px - cx) <= size / 2
        for cy in np.arange(lo[1] + size / 2, hi[1] - size / 2 + 1, 25.):
            n = int((inx & (np.abs(py - cy) <= size / 2)).sum())
            if n > best:
                best, centre = n, (float(cx), float(cy))
    return centre, best / max(1, len(px))


# ---------------------------------------------------------------- side-by-side comparison (--against)

def layout(kind):
    """Panel size and the two panels' top-left corners. 'side': left and right (the default for loops); 'stacked':
    one above the other, wide, for a ramp corridor turned to run left to right."""
    if kind == 'side':
        pw, ph = (W - 30) // 2, 572
        return pw, ph, ((10, 90), (20 + pw, 90))
    ph = (H - TOP - 26) // 2 - 50
    return W - 20, ph, ((10, TOP + 26), (10, TOP + 26 + ph + 50))


def find_network(run):
    files = sorted(run.glob('scene/*/episode-*/network.net.xml')) or sorted(run.glob('run/*/*/episode-*/network.net.xml'))
    if not files:
        raise SystemExit(f'no network.net.xml under {run}')
    return files[0]


def lane_table(network):
    """lane id -> (shape n x 2, distance along the shape at each point, the lane's length in m)."""
    out = {}
    for lane in ET.parse(network).getroot().iter('lane'):
        pts = np.array([[float(v) for v in q.split(',')[:2]] for q in lane.get('shape').split()])
        cum = np.r_[0., np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
        out[lane.get('id')] = (pts, cum, float(lane.get('length', cum[-1])))
    return out


def trace_others(run, table):
    """For a ramp run: SUMO's cars from trace.json (rows t, car, lane, position along the lane, speed, acceleration),
    placed with the lane shapes. Returns (times, [n x 2 array per time], number of cars) or None."""
    f = run / 'trace.json'
    if not f.is_file():
        return None
    rows = [r for r in json.loads(f.read_text(encoding='utf-8')) if not r[1].startswith('agent_')]
    if not rows:
        return None
    k = np.array([int(round(r[0] / DT)) for r in rows])
    xy = np.full((len(rows), 2), np.nan)
    by_lane = {}
    for i, r in enumerate(rows):
        by_lane.setdefault(r[2], []).append(i)
    for lane, idx in by_lane.items():
        if lane not in table:
            continue
        pts, cum, length = table[lane]
        pos = np.array([rows[i][3] for i in idx]) * (cum[-1] / length if length > 0 else 1.)
        xy[idx, 0], xy[idx, 1] = np.interp(pos, cum, pts[:, 0]), np.interp(pos, cum, pts[:, 1])
    steps = np.unique(k)
    order = np.argsort(k, kind='stable')
    split = np.searchsorted(k[order], steps)
    frames = np.split(xy[order], split[1:])
    return steps * DT, frames, len({r[1] for r in rows})


def npz_others(run):
    o = load_others(run)
    return None if o is None else (o[0], list(o[1]), o[2])


def others_at(o, t):
    times, frames, _ = o
    xy = frames[int(np.abs(times - t).argmin())]
    ok = np.isfinite(xy).all(axis=1)
    return xy[ok, 0], xy[ok, 1]


def merge_point(run, table):
    """Where two roads that policy cars drive on join: the start of the edge that policy cars enter from two
    different edges (the most such entries). None if there is no such edge."""
    files = sorted(run.glob('scene/*/policy-cars.jsonl.gz')) or sorted(run.glob('run/*/*/policy-cars.jsonl.gz'))
    last, into = {}, {}
    with gzip.open(files[0], 'rt', encoding='utf-8') as f:
        for line in f:
            r = json.loads(line)
            e = r['edge']
            if e.startswith(':'):
                continue
            prev = last.get(r['car'])
            if prev and prev != e:
                into.setdefault(e, {}).setdefault(prev, 0)
                into[e][prev] += 1
            last[r['car']] = e
    joins = {e: sum(n.values()) for e, n in into.items() if len(n) >= 2}
    if not joins:
        return None
    e = max(joins, key=joins.get)
    shapes = [v[0] for lane, v in table.items() if lane.rsplit('_', 1)[0] == e]
    heading = np.mean([q[-1] - q[0] for q in shapes], axis=0)
    return (tuple(float(c) for c in np.mean([q[0] for q in shapes], axis=0)), e, sorted(into[e]),
            heading / np.hypot(*heading))


def network_name(run, result):
    name = (result.get('drove') or {}).get('network')
    if not name and (run / 'cost.json').is_file():
        cmd = json.loads((run / 'cost.json').read_text(encoding='utf-8')).get('command', [])
        if '--network' in cmd:
            name = cmd[cmd.index('--network') + 1]
    return Path(name).name if name else None


def split_jumps(pts, most=40.):
    """A trail as pieces, broken where a car moved more than `most` metres between two points (a car put back at
    the start of the road), so no line is drawn across the map."""
    pieces, cur = [], []
    for q in pts:
        if cur and math.hypot(q[0] - cur[-1][0], q[1] - cur[-1][1]) > most:
            pieces.append(cur)
            cur = []
        cur.append(q)
    pieces.append(cur)
    return [c for c in pieces if len(c) > 1]


def compare(a):
    runs = (a.run, a.against)
    results = [json.loads((r / 'result.json').read_text(encoding='utf-8')) for r in runs]
    kinds = {res.get('kind', '') for res in results}
    physx = kinds == {'PhysX policy cars, SUMO other cars'}      # experiments/learned_driver_physics.py, both runs
    for r, res in zip(runs, results):
        if not physx and 'kinematic' not in res.get('kind', ''):
            raise SystemExit(f'{r}: run kind is {res.get("kind")!r}: give two kinematic SUMO runs or two PhysX runs')
    kind_text = ('PHYSICS (PhysX policy cars, seen from above).'
                 if physx else 'SUMO, kinematic (not physics).')
    if results[0].get('seed') != results[1].get('seed') or results[0].get('scene') != results[1].get('scene') \
            or results[0].get('corridor') != results[1].get('corridor'):
        raise SystemExit('the two runs are not the same scene and seed')
    if network_name(runs[0], results[0]):
        raise SystemExit(f'{runs[0]} was driven by a network; give the rule-driver run first')
    net_name = network_name(runs[1], results[1])
    ramp = results[0].get('scene') == 'ramp'
    seed = results[0].get('seed')
    nets = [find_network(r) for r in runs]
    same_network = nets[0].read_bytes() == nets[1].read_bytes()
    table = lane_table(nets[0])
    roads = lanes(nets[0])
    data = [load_policy(r) for r in runs]                  # times, cars, x, y, v
    others = [trace_others(r, table) if ramp else npz_others(r) for r in runs]
    draw_others = all(o is not None for o in others)

    window = a.window or (500. if ramp else 650.)
    run_end = min(float(d[0][-1]) for d in data)
    coll = None
    for c in results[1].get('collisions') or []:
        cars = [c.get('victim'), c.get('collider')] + list(c.get('network_cars') or [])
        car = next((n for n in cars if n in data[1][1]), None)
        coll = dict(t=float(c['t']), car=car, other=c.get('collider') if car == c.get('victim') else c.get('victim'))
        break
    centre, how, heading, m = None, None, np.array([1., 0.]), None
    if a.centre:
        centre, how = tuple(float(c) for c in a.centre.split(',')), 'given'
    elif ramp:
        m = merge_point(runs[0], table)
        if m:
            centre, how = m[0], f'centred on the merge ({" and ".join(m[2])} into {m[1]})'
    kind = a.layout if a.layout != 'auto' else ('stacked' if ramp else 'side')
    if kind == 'stacked' and ramp and m:
        heading = m[3]                                      # turned so that travel runs to the right
    seconds = a.seconds or (60. if ramp else 150.)
    if a.start is not None:
        start = a.start
    elif ramp and centre:                                   # the busiest stretch near the merge, both runs together
        best = -1
        for s0 in np.arange(30., max(30., run_end - seconds) + 1e-6, 5.):
            n = 0
            for times, _, x, y, _ in data:
                keep = (times >= s0) & (times <= s0 + seconds)
                n += int((np.hypot(x[keep] - centre[0], y[keep] - centre[1]) < 120.).sum())
            if n > best:
                best, start = n, float(s0)
    else:
        start = 30.
    end = min(start + seconds, run_end)
    shown_coll = coll is not None and coll['car'] is not None and start <= coll['t'] <= end + 0.05
    if centre is None and shown_coll:
        times, cars, x, y, _ = data[1]
        k = cars.index(coll['car'])
        centre = (float(at(times, x, coll['t'])[k]), float(at(times, y, coll['t'])[k]))
        how = f'centred on the collision ({coll["car"]})'
    if centre is None:
        px = np.concatenate([d[2][(d[0] >= start) & (d[0] <= end)].ravel() for d in data])
        py = np.concatenate([d[3][(d[0] >= start) & (d[0] <= end)].ravel() for d in data])
        centre, share = best_window(px[None], py[None], np.array([True]), window, roads)
        how = f'most policy-car steps of both runs ({share:.0%})'
    speed = a.speed or max(1., float(round((end - start) / 18.)))

    PW, PH, corners = layout(kind)
    zs = (PW if kind == 'stacked' else min(PW, PH)) / window
    hx, hy = PW / zs / 2, PH / zs / 2
    hc, hs = float(heading[0]), float(heading[1])

    def turn(px, py):                                       # metres along and across the view from its centre
        dx, dy = px - centre[0], py - centre[1]
        return hc * dx + hs * dy, -hs * dx + hc * dy

    def to_panel(px, py):
        u, w = turn(px, py)
        return PW / 2 + u * zs, PH / 2 - w * zs

    def in_view(px, py, pad=0.):
        u, w = turn(px, py)
        return (np.abs(u) <= hx + pad) & (np.abs(w) <= hy + pad)

    if kind == 'stacked':                                   # the road across the middle of the wide panels
        u, w = turn(np.concatenate([d[2].ravel() for d in data]), np.concatenate([d[3].ravel() for d in data]))
        ok = np.isfinite(u) & (np.abs(u) <= hx)
        if ok.any():
            off = float(np.median(w[ok]))
            centre = (centre[0] - hs * off, centre[1] + hc * off)

    road_panel = Image.new('RGB', (PW, PH), BACK)
    rd = ImageDraw.Draw(road_panel)
    reach = math.hypot(hx, hy) + 60
    zone = (centre[0] - reach, centre[1] - reach, centre[0] + reach, centre[1] + reach)
    for pts, width, internal in roads:
        if (pts[:, 0].max() > zone[0] and pts[:, 0].min() < zone[2] and pts[:, 1].max() > zone[1]
                and pts[:, 1].min() < zone[3] and len(pts) > 1):
            rd.line([to_panel(*q) for q in pts], fill=ROAD_COMPARE, width=max(1, int(round(width * zs))), joint='curve')
    font = lambda n: ImageFont.truetype('C:/Windows/Fonts/segoeui.ttf', n)
    big, mid, small, tiny = font(21), font(18), font(15), font(13)
    sb = 100 * zs
    rd.line([PW - 20 - sb, PH - 18, PW - 20, PH - 18], fill=(200, 200, 200), width=3)
    rd.text((PW - 20 - sb, PH - 38), '100 m', font=tiny, fill=(200, 200, 200))

    n_ours = len(data[0][1])
    total = results[0].get('total')
    where = f'{results[0].get("corridor")} ramp' if ramp else 'loop'
    if draw_others:
        o_text = ('grey: SUMO\'s cars near the ramp (placed from trace.json)' if ramp
                  else f'grey: SUMO\'s other {others[0][2]} cars')
    elif any(o is not None for o in others):
        o_text = ('SUMO\'s cars not drawn: only the ' + ('rule' if others[0] is not None else 'network')
                  + ' run saved their positions')
    else:
        o_text = f'SUMO\'s other {total - n_ours if total else ""} cars not drawn (positions not saved)'
    titles = ('Rule driver', f'Network ({net_name})' if net_name else 'Network')

    out = a.out
    out.parent.mkdir(parents=True, exist_ok=True)
    enc = subprocess.Popen([ffmpeg(), '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                            '-s', f'{W}x{H}', '-framerate', str(a.fps), '-i', '-', '-c:v', 'libx264',
                            '-pix_fmt', 'yuv420p', '-crf', '20', str(out)], stdin=subprocess.PIPE)
    n_frames = int(round((end - start) / speed * a.fps)) + 1          # the last one at the end time
    hold = int(2 * a.fps) if shown_coll else 0
    frame = None
    for i in range(n_frames):
        t = min(start + i * speed / a.fps, end)
        im = Image.new('RGB', (W, H), BACK)
        d = ImageDraw.Draw(im)
        for side, (times, cars, x, y, v) in enumerate(data):
            zp = road_panel.copy()
            dz = ImageDraw.Draw(zp)
            if draw_others:
                ox, oy = others_at(others[side], t)
                near = in_view(ox, oy, 10.)
                r = 4. if zs > 1.5 else 2.5
                for px_, py_ in zip(ox[near], oy[near]):
                    u, w = to_panel(px_, py_)
                    dz.ellipse([u - r, w - r, u + r, w + r], fill=OTHER_COMPARE)
            trail = [(at(times, x, s), at(times, y, s)) for s in np.arange(max(times[0], t - a.trail), t + 1e-6, 0.4)]
            for k in range(len(cars)):
                pts = [(tx[k], ty[k]) for tx, ty in trail if np.isfinite(tx[k]) and in_view(tx[k], ty[k], 40.)]
                for piece in split_jumps(pts):
                    dz.line([to_panel(*q) for q in piece], fill=(150, 95, 35), width=3)
            cx, cy, cv = at(times, x, t), at(times, y, t), at(times, v, t)
            inside = 0
            for k in range(len(cars)):
                if not np.isfinite(cx[k]):
                    continue
                if in_view(cx[k], cy[k]):
                    inside += 1
                    u, w = to_panel(cx[k], cy[k])
                    dz.ellipse([u - 6, w - 6, u + 6, w + 6], fill=STOPPED if cv[k] < 0.5 else POLICY,
                               outline=(255, 255, 255), width=1)
            ring = side == 1 and shown_coll and t >= coll['t'] - 1.
            if ring:
                k = cars.index(coll['car'])
                u, w = to_panel(at(times, x, coll['t'])[k], at(times, y, coll['t'])[k])
                dz.ellipse([u - 18, w - 18, u + 18, w + 18], outline=STOPPED, width=4)
            PX, PY = corners[side]
            im.paste(zp, (PX, PY))
            d.rectangle([PX, PY, PX + PW, PY + PH], outline=(110, 115, 125))
            title = titles[side] + (f'   collision at {coll["t"]:.1f} s ({coll["car"]} and {coll["other"]})'
                                    if side == 1 and shown_coll and t >= coll['t'] - 1. else '')
            d.text((PX + 2, PY - 25), title, font=mid, fill=(255, 120, 110) if ring else (255, 255, 255))
            stood = int((cv < 0.5).sum())
            d.text((PX + 2, PY + PH + 3), f'{inside} policy cars in view   all {len(cars)}: mean '
                   f'{np.nanmean(cv) * MPH:.1f} mph, {stood} standing (under 0.5 m/s)', font=small, fill=(230, 230, 230))
        d.rectangle([0, 0, W, TOP], fill=(12, 13, 16))
        d.text((14, 4), f'Seed {seed}, {where}   t = {t:5.1f} s   (shown x{speed:g} real time)   same place, same '
               f'time in both', font=big, fill=(255, 255, 255))
        d.text((14, 34), f'{kind_text} Orange: the {n_ours} policy cars (trail = last {a.trail:g} s), '
               f'red: under 0.5 m/s. {o_text}.', font=small, fill=(215, 215, 215))
        d.rectangle([0, H - 26, W, H], fill=(12, 13, 16))
        d.text((14, H - 23), f'View {2 * hx:.0f} x {2 * hy:.0f} m, {how}'
               + (', turned so that travel runs to the right.' if kind == 'stacked' and ramp else '.') + ('' if same_network else
               '   The two runs\' network files differ; roads drawn from the rule run\'s.'), font=tiny,
               fill=(170, 170, 170))
        frame = im.tobytes()
        enc.stdin.write(frame)
    for _ in range(hold):                                   # hold the collision 2 s
        enc.stdin.write(frame)
    enc.stdin.close()
    if enc.wait():
        raise SystemExit('ffmpeg failed')
    print(json.dumps(dict(out=str(out), frames=n_frames + hold, video_s=round((n_frames + hold) / a.fps, 2),
                          fps=a.fps, run_s=[start, round(end, 1)], speed=speed, window_m=window,
                          centre=[round(c, 1) for c in centre], chosen_by=how, layout=kind, others_drawn=draw_others,
                          same_network=same_network, collision=coll, collision_shown=shown_coll)))


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('run', type=Path)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--against', type=Path, help='a network run of the same scene and seed: draws RUN (the rule driver) '
                   'and this run side by side')
    p.add_argument('--start', type=float, help='first run second shown (default 30, after the warm-up; for a ramp '
                   'comparison the busiest stretch after 30 s)')
    p.add_argument('--seconds', type=float, help='run seconds shown (default 150; ramp comparison 60)')
    p.add_argument('--speed', type=float, help='times faster than real time (default 8; comparison: about 18 s of video)')
    p.add_argument('--fps', type=int, default=25)
    p.add_argument('--layout', choices=('auto', 'side', 'stacked'), default='auto',
                   help='comparison panels: side by side, or stacked with the road turned to run left to right '
                        '(auto: stacked for a ramp, side by side for the loop)')
    p.add_argument('--window', type=float, help='zoom window side, m (default 650; ramp comparison 500, along the road)')
    p.add_argument('--centre', help='zoom window centre "X,Y" in network metres (default: chosen from the data)')
    p.add_argument('--trail', type=float, default=4., help='trail length, run seconds (default 4)')
    a = p.parse_args()
    if a.against:
        return compare(a)
    a.start = 30. if a.start is None else a.start
    a.seconds = 150. if a.seconds is None else a.seconds
    a.speed = 8. if a.speed is None else a.speed
    a.window = 650. if a.window is None else a.window

    run = a.run
    summary = json.loads((run / 'summary.json').read_text(encoding='utf-8'))
    result = json.loads((run / 'result.json').read_text(encoding='utf-8'))
    seed, total, ours = summary.get('seed', result.get('seed')), result.get('total'), result.get('ours')
    kind = result.get('kind', summary.get('kind', ''))
    if 'kinematic' not in kind:
        raise SystemExit(f'run kind is {kind!r}, not a kinematic SUMO run: this clip maker labels only those')
    network_drove = result.get('drove', {}).get('network')
    net_file = sorted(run.glob('scene/*/episode-*/network.net.xml'))[0]
    roads = lanes(net_file)
    times, cars, x, y, v = load_policy(run)
    others = load_others(run)

    end = min(a.start + a.seconds, float(times[-1]))
    keep = (times >= a.start) & (times <= end)
    if a.centre:
        centre, share = tuple(float(c) for c in a.centre.split(',')), None
    else:
        centre, share = best_window(x, y, keep, a.window, roads)

    # the whole-map panel
    allpts = np.vstack([q for q, _, _ in roads])
    lo, hi = allpts.min(axis=0), allpts.max(axis=0)
    mw, mh = SPLIT - 30, H - TOP - BOTTOM - 30
    ms = min(mw / (hi[0] - lo[0]), mh / (hi[1] - lo[1]))
    mx0 = 15 + (mw - (hi[0] - lo[0]) * ms) / 2
    my0 = TOP + 15 + (mh - (hi[1] - lo[1]) * ms) / 2

    def to_map(px, py):
        return mx0 + (px - lo[0]) * ms, my0 + (hi[1] - py) * ms

    # the zoom panel
    zw, zh = W - SPLIT - 20, H - TOP - BOTTOM - 20
    zs = min(zw, zh) / a.window
    hx, hy = zw / zs / 2, zh / zs / 2                  # the panel shows a little more than the window across

    box = (SPLIT + 10, TOP + 10, SPLIT + 10 + zw, TOP + 10 + zh)

    def to_zoom(px, py):                               # pixels inside the zoom panel's own picture
        return zw / 2 + (px - centre[0]) * zs, zh / 2 - (py - centre[1]) * zs

    base = Image.new('RGB', (W, H), BACK)
    d = ImageDraw.Draw(base)
    for pts, width, internal in roads:
        d.line([to_map(*q) for q in pts], fill=ROAD_MAP, width=1)
    zone = (centre[0] - hx - 60, centre[1] - hy - 60, centre[0] + hx + 60, centre[1] + hy + 60)
    zoom_panel = Image.new('RGB', (zw, zh), BACK)
    zd = ImageDraw.Draw(zoom_panel)
    for pts, width, internal in roads:
        near = (pts[:, 0].max() > zone[0] and pts[:, 0].min() < zone[2] and pts[:, 1].max() > zone[1]
                and pts[:, 1].min() < zone[3])       # by extent: a long straight lane may have no point inside
        if near and len(pts) > 1:
            zd.line([to_zoom(*q) for q in pts], fill=ROAD_ZOOM, width=max(1, int(round(width * zs))), joint='curve')
    a0, a1 = to_map(centre[0] - hx, centre[1] + hy), to_map(centre[0] + hx, centre[1] - hy)
    d.rectangle([a0[0], a0[1], a1[0], a1[1]], outline=(230, 230, 230), width=2)
    sb = 100 * zs                                                            # a 100 m scale bar
    zd.line([zw - 20 - sb, zh - 18, zw - 20, zh - 18], fill=(200, 200, 200), width=3)

    font = lambda n: ImageFont.truetype('C:/Windows/Fonts/segoeui.ttf', n)
    big, small, tiny = font(21), font(15), font(13)
    zd.text((zw - 20 - sb, zh - 38), '100 m', font=tiny, fill=(200, 200, 200))
    d.text((18, TOP + 6), f'whole loop (white box: the {2 * hx:.0f} x {2 * hy:.0f} m window on the right)', font=tiny, fill=(170, 170, 170))

    n_frames = int(round((end - a.start) / a.speed * a.fps))
    out = a.out
    out.parent.mkdir(parents=True, exist_ok=True)
    enc = subprocess.Popen([ffmpeg(), '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                            '-s', f'{W}x{H}', '-framerate', str(a.fps), '-i', '-', '-c:v', 'libx264',
                            '-pix_fmt', 'yuv420p', '-crf', '20', str(out)], stdin=subprocess.PIPE)
    who = f'The network ({Path(network_drove).name})' if network_drove else 'The policy'
    for i in range(n_frames):
        t = a.start + i * a.speed / a.fps
        im = base.copy()
        d = ImageDraw.Draw(im)
        cx, cy, cv = at(times, x, t), at(times, y, t), at(times, v, t)
        # trails in the zoom window
        steps = np.arange(t - a.trail, t + 1e-6, 0.4)
        trail = [(at(times, x, s), at(times, y, s)) for s in steps]
        zp = zoom_panel.copy()                         # drawn apart and pasted, so nothing spills out of the panel
        d_zoom = ImageDraw.Draw(zp)
        if others is not None:                         # SUMO's cars at the nearest saved time, under the policy cars
            o_t, o_xy, _ = others
            ox, oy = o_xy[int(np.abs(o_t - t).argmin())].T
            ok = np.isfinite(ox) & np.isfinite(oy)
            ox, oy = ox[ok], oy[ok]
            d.point([to_map(px_, py_) for px_, py_ in zip(ox, oy)], fill=OTHER_MAP)
            near = (np.abs(ox - centre[0]) <= hx + 10) & (np.abs(oy - centre[1]) <= hy + 10)
            for px_, py_ in zip(ox[near], oy[near]):
                u, w = to_zoom(px_, py_)
                d_zoom.ellipse([u - 2.5, w - 2.5, u + 2.5, w + 2.5], fill=OTHER_ZOOM)
        for k in range(len(cars)):
            pts = [to_zoom(tx[k], ty[k]) for tx, ty in trail if np.isfinite(tx[k])
                   and abs(tx[k] - centre[0]) < hx + 40 and abs(ty[k] - centre[1]) < hy + 40]
            if len(pts) > 1:
                d_zoom.line(pts, fill=(150, 95, 35), width=3)
        inside = 0
        for k in range(len(cars)):
            if not np.isfinite(cx[k]):
                continue
            colour = STOPPED if cv[k] < 0.5 else POLICY
            u, w = to_map(cx[k], cy[k])
            d.ellipse([u - 3, w - 3, u + 3, w + 3], fill=colour)
            if abs(cx[k] - centre[0]) <= hx and abs(cy[k] - centre[1]) <= hy:
                inside += 1
                u, w = to_zoom(cx[k], cy[k])
                d_zoom.ellipse([u - 6, w - 6, u + 6, w + 6], fill=colour, outline=(255, 255, 255), width=1)
        im.paste(zp, box[:2])
        d.rectangle(box, outline=(110, 115, 125))
        d.rectangle([0, 0, W, TOP], fill=(12, 13, 16))
        d.text((14, 4), f'Seed {seed}   t = {t:5.1f} s   (shown x{a.speed:g} real time)', font=big, fill=(255, 255, 255))
        d.text((14, 34), f'SUMO, kinematic (not physics). {who} drives the {len(cars)} highlighted cars; '
               + (f"the other {others[2]} cars (small grey dots) are SUMO's." if others is not None else
                  f'{total - len(cars) if total else "the other"} SUMO cars are not drawn (their positions were not saved).'),
               font=small, fill=(215, 215, 215))
        d.rectangle([0, H - BOTTOM, W, H], fill=(12, 13, 16))
        stood = int((cv < 0.5).sum())
        d.text((14, H - BOTTOM + 7), f'orange: policy car ({inside} in the window, trail = last {a.trail:g} s)   '
               f'red: policy car under 0.5 m/s ({stood} now)   mean policy speed {np.nanmean(cv) * MPH:.0f} mph',
               font=small, fill=(230, 230, 230))
        enc.stdin.write(im.tobytes())
    enc.stdin.close()
    if enc.wait():
        raise SystemExit('ffmpeg failed')
    print(json.dumps(dict(out=str(out), frames=n_frames, video_s=round(n_frames / a.fps, 2), fps=a.fps,
                          run_s=[a.start, round(end, 1)], speed=a.speed, centre=[round(c, 1) for c in centre],
                          window_m=a.window, share_of_policy_steps_in_window=None if share is None else round(share, 3),
                          policy_cars=len(cars), other_cars_drawn=None if others is None else others[2],
                          network=str(net_file))))


if __name__ == '__main__':
    main()

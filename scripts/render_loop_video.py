"""Render a recording from scripts/record_loop_video.py as a top-down mp4: the whole loop on the left, a zoom on the
place where cooperation was busiest on the right. Hivemind (policy) cars blue, SUMO's regular cars grey; a hivemind
car asking for a gap orange, a car helping it green, with a line from helper to asker.

    python scripts/render_loop_video.py outputs/loop-video/rec --out loop.mp4 [--center X Y] [--zoom-m 320]
"""
from __future__ import annotations

import argparse
import math
import pickle
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FFMpegWriter  # noqa: E402
from matplotlib.collections import LineCollection, PolyCollection  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

BG, ROAD, INTERNAL = '#0f1620', '#2b3542', '#252e3a'
HIVE, REG, ASK, HELP = '#3d9bff', '#d9dee5', '#ff9d2e', '#36d67a'


def lane_lines(net_path):
    import sumolib
    net = sumolib.net.readNet(str(net_path), withInternal=True)
    normal, internal = [], []
    joins = []
    for node in net.getNodes():
        ins = [e for e in node.getIncoming() if e.getFunction() != 'internal']
        outs = [e for e in node.getOutgoing() if e.getFunction() != 'internal']
        if len(ins) >= 2 or len(outs) >= 2:
            joins.append(node.getCoord())
    for edge in net.getEdges(withInternal=True):
        for lane in edge.getLanes():
            (internal if edge.getFunction() == 'internal' else normal).append(np.array(lane.getShape()))
    return normal, internal, np.array(joins)


def car_poly(x, y, angle, length=4.8, width=1.9):
    # SUMO: position is the front bumper, angle in degrees clockwise from north
    a = math.radians(angle)
    hx, hy = math.sin(a), math.cos(a)
    px, py = hy, -hx
    bx, by = x - hx * length, y - hy * length
    w = width / 2
    return [(x + px * w, y + py * w), (x - px * w, y - py * w), (bx - px * w, by - py * w), (bx + px * w, by + py * w)]


def busiest(frames, joins, radius):
    """The merge or split node with the most helper-car steps within `radius` (a helper is a car opening a gap)."""
    score = np.zeros(len(joins))
    for f in frames:
        for helper in f['helping']:
            if helper in f['cars']:
                d = np.hypot(*(joins - np.array(f['cars'][helper][:2])).T)
                score[d < radius] += 1
    i = int(score.argmax())
    print('busiest merge/split nodes:', [(tuple(np.round(joins[k])), int(score[k])) for k in score.argsort()[::-1][:6]])
    return tuple(joins[i])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('recording', type=Path)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--center', type=float, nargs=2, default=None)
    ap.add_argument('--zoom-m', type=float, default=220., help='side of the square zoom window, metres')
    ap.add_argument('--fps', type=int, default=20)
    ap.add_argument('--stride', type=int, default=1, help='use every Nth recorded frame')
    ap.add_argument('--start-s', type=float, default=0.)
    ap.add_argument('--end-s', type=float, default=1e9)
    a = ap.parse_args()

    data = pickle.load(open(a.recording / 'frames.pkl', 'rb'))
    meta, frames = data['meta'], data['frames']
    frames = [f for f in frames if a.start_s <= f['t'] <= a.end_s][::a.stride]
    hive = set(meta['treated'])
    net = sorted(a.recording.glob('cell/scene/*/*/network.net.xml'))[0]
    normal, internal, joins = lane_lines(net)
    allpts = np.concatenate(normal)
    lo, hi = allpts.min(0), allpts.max(0)
    cx, cy = a.center if a.center else busiest(frames, joins, a.zoom_m / 2)
    half = a.zoom_m / 2
    speedup = a.fps * meta['dt'] * a.stride
    print(f'zoom centre {cx:.0f}, {cy:.0f}; {len(frames)} frames; {speedup:g}x speed')

    fig = plt.figure(figsize=(16, 9), dpi=100, facecolor=BG)
    ax0 = fig.add_axes([0.01, 0.06, 0.49, 0.82])
    ax1 = fig.add_axes([0.51, 0.06, 0.48, 0.82])
    for ax in (ax0, ax1):
        ax.set_facecolor(BG)
        ax.set_aspect('equal')
        ax.set_xticks([]); ax.set_yticks([])
        for s in ax.spines.values():
            s.set_color('#2a3442')
        ax.add_collection(LineCollection(internal, colors=INTERNAL, linewidths=.6 if ax is ax0 else 2.5, zorder=1))
        ax.add_collection(LineCollection(normal, colors=ROAD, linewidths=1.2 if ax is ax0 else 3.2 * 768 / a.zoom_m * .72,
                                         zorder=1, capstyle='butt'))
    pad = 60
    ax0.set_xlim(lo[0] - pad, hi[0] + pad); ax0.set_ylim(lo[1] - pad, hi[1] + pad)
    ax1.set_xlim(cx - half, cx + half); ax1.set_ylim(cy - half, cy + half)
    ax0.add_patch(Rectangle((cx - half, cy - half), 2 * half, 2 * half, fill=False, ec='white', lw=1.2,
                            zorder=5))
    title = fig.text(.01, .955, '', color='white', fontsize=19, weight='bold')
    sub = fig.text(.01, .915, '', color='#b4c2d3', fontsize=12)
    clock = fig.text(.99, .955, '', color='white', fontsize=17, ha='right', family='monospace')
    stats = fig.text(.99, .915, '', color='#b4c2d3', fontsize=12, ha='right')
    ax0.set_title('Whole LA loop (I-10 / I-110)', color='#d6dee8', fontsize=12, loc='left')
    ax1.set_title('Zoom: merge area where cooperation was busiest', color='#d6dee8', fontsize=12, loc='left')
    handles = [Line2D([], [], marker='s', ls='', color=c, ms=9, label=l) for c, l in
               ((HIVE, 'hivemind (policy) car'), (REG, 'SUMO regular car'), (ASK, 'hivemind car asking for a gap'),
                (HELP, 'hivemind car opening the gap'))]
    fig.legend(handles=handles, loc='lower center', ncol=4, frameon=False, labelcolor='#d6dee8', fontsize=12,
               bbox_to_anchor=(.5, .0))
    title.set_text('Hivemind traffic: full loop, mixed traffic, cooperation on')
    sub.set_text(f"{meta['total']} cars, {meta['share']}% hivemind ({len(hive)} policy cars), seed {meta['seed']}. "
                 f"SUMO top-down replay, {speedup:g}x speed")

    dots = {k: ax0.scatter([], [], s=s, c=c, zorder=z, linewidths=0) for k, s, c, z in
            (('reg', 3, REG, 2), ('hive', 4, HIVE, 3), ('help', 14, HELP, 4), ('ask', 18, ASK, 4))}
    polys = PolyCollection([], zorder=3, linewidths=.6, edgecolors='#0b0f14')
    ax1.add_collection(polys)
    links = LineCollection([], colors=HELP, linewidths=1.6, linestyles='--', zorder=4)
    ax1.add_collection(links)
    xlim, ylim = ax1.get_xlim(), ax1.get_ylim()
    margin = 15

    agreed = 0
    seen_jobs = set()
    writer = FFMpegWriter(fps=a.fps, codec='libx264', bitrate=6000, extra_args=['-pix_fmt', 'yuv420p'])
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with writer.saving(fig, str(a.out), dpi=100):
        for n, f in enumerate(frames):
            cars = f['cars']
            askers = set(f['jobs'])
            helpers = set(f['helping'])
            seen_jobs |= askers
            groups = {'reg': [], 'hive': [], 'help': [], 'ask': []}
            for car, (x, y, *_r) in cars.items():
                k = 'ask' if car in askers else 'help' if car in helpers else 'hive' if car in hive else 'reg'
                groups[k].append((x, y))
            for k, pts in groups.items():
                dots[k].set_offsets(np.array(pts) if pts else np.empty((0, 2)))
            vs, cs = [], []
            for car, (x, y, ang, _sp) in cars.items():
                if xlim[0] - margin < x < xlim[1] + margin and ylim[0] - margin < y < ylim[1] + margin:
                    vs.append(car_poly(x, y, ang))
                    cs.append(ASK if car in askers else HELP if car in helpers else HIVE if car in hive else REG)
            polys.set_verts(vs)
            polys.set_facecolors(cs)
            segs = []
            for helper, asker in f['helping'].items():
                if helper in cars and asker in cars:
                    segs.append([cars[helper][:2], cars[asker][:2]])
            links.set_segments(segs)
            hv = [c[3] for k, c in cars.items() if k in hive]
            rg = [c[3] for k, c in cars.items() if k not in hive]
            clock.set_text(f"t = {f['t']:5.1f} s")
            stats.set_text(f"mean speed: hivemind {np.mean(hv) * 2.237 if hv else 0:4.1f} mph, "
                           f"regular {np.mean(rg) * 2.237 if rg else 0:4.1f} mph | asking now {len(askers)}, "
                           f"helping now {len(helpers)} | collisions {len(f['collisions'])}")
            writer.grab_frame(facecolor=BG)
            if n % 100 == 0:
                print(n, '/', len(frames), flush=True)


if __name__ == '__main__':
    main()

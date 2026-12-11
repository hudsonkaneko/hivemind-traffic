"""A top-down video of a chain-formation run's recorded positions (experiments/chain_formation_run.py --record).

The camera follows one hivemind car (by default the one that spent the most recorded frames in a chain). Cars are
drawn as 5 m x 2 m boxes: regular cars grey, hivemind cars by role (looking blue, approaching orange, following
in a chain green, leading one light green, leaving purple). Road lanes from the sandbox network. SUMO kinematics, not physics.

    python experiments/chain_formation_video.py outputs/chain-formation/video/frames.npz --out demo.mp4
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

COLORS = {0: '#b8b8b8', 1: '#2f6fdb', 2: '#f08c00', 5: '#7ee08a', 3: '#1a9e3f', 4: '#8a3fd1'}
LABELS = {1: 'hivemind: looking', 2: 'hivemind: approaching a peer', 5: 'hivemind: leading a chain',
          3: 'hivemind: following in a chain', 4: 'hivemind: leaving a chain', 0: 'regular car'}


def lanes(network):
    import sumolib
    net = sumolib.net.readNet(str(network), withInternal=False)
    return [[p[:2] for p in lane.getShape()] for edge in net.getEdges() for lane in edge.getLanes()]


def main():
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter
    from matplotlib.collections import LineCollection, PolyCollection
    ap = argparse.ArgumentParser()
    ap.add_argument('frames')
    ap.add_argument('--out', required=True)
    ap.add_argument('--network', default='outputs/live-loop/la-sandbox-net-01/network.net.xml')
    ap.add_argument('--follow', type=int, default=None, help='hash of the car to follow')
    ap.add_argument('--width', type=float, default=360.)
    ap.add_argument('--every', type=int, default=2, help='draw every Nth 0.1 s frame')
    ap.add_argument('--speedup', type=float, default=2.)
    ap.add_argument('--title', default='')
    a = ap.parse_args()
    data = np.load(a.frames)
    frames = [data[k] for k in sorted(data.files, key=lambda k: int(k.split('_')[1]))]
    if a.follow is None:
        counts = {}
        for f in frames:
            for h in f[f[:, 4] == 3][:, 5]:
                counts[int(h)] = counts.get(int(h), 0) + 1
        follow = max(counts, key=counts.get)
    else:
        follow = a.follow
    road = LineCollection(lanes(a.network), colors='#3a3a3a', linewidths=3.2, zorder=1)
    fig, ax = plt.subplots(figsize=(12.8, 7.2), dpi=100)
    fig.subplots_adjust(0, 0, 1, 1)
    ax.add_collection(road)
    ax.set_facecolor('#1e1e1e')
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    cars = PolyCollection([], zorder=3, edgecolors='none')
    ax.add_collection(cars)
    text = ax.text(.012, .975, '', transform=ax.transAxes, va='top', ha='left', color='white', fontsize=12,
                   family='monospace', zorder=5)
    for k, (role, label) in enumerate(LABELS.items()):
        ax.text(.988, .975 - .04 * k, label + '  ■', transform=ax.transAxes, va='top', ha='right',
                color=COLORS[role], fontsize=11, zorder=5)
    height = a.width * 9 / 16
    cx = cy = None
    writer = FFMpegWriter(fps=round(10 * a.speedup / a.every), bitrate=4000)
    with writer.saving(fig, a.out, dpi=100):
        for n, f in enumerate(frames[::a.every]):
            me = f[f[:, 5] == follow]
            if len(me):
                tx, ty = float(me[0, 0]), float(me[0, 1])
                cx, cy = (tx, ty) if cx is None else (cx + .25 * (tx - cx), cy + .25 * (ty - cy))
            if cx is None:
                continue
            near = f[(abs(f[:, 0] - cx) < a.width) & (abs(f[:, 1] - cy) < a.width)]
            polys, colors = [], []
            for x, y, angle, speed, role, h in near:
                th = math.radians(90. - angle)          # SUMO: degrees clockwise from north; x, y is the front
                dx, dy = math.cos(th), math.sin(th)
                bx, by = x - 2.5 * dx, y - 2.5 * dy
                px, py = -dy, dx
                polys.append([(bx + 2.5 * dx + .95 * px, by + 2.5 * dy + .95 * py),
                              (bx + 2.5 * dx - .95 * px, by + 2.5 * dy - .95 * py),
                              (bx - 2.5 * dx - .95 * px, by - 2.5 * dy - .95 * py),
                              (bx - 2.5 * dx + .95 * px, by - 2.5 * dy + .95 * py)])
                colors.append(COLORS[int(role)])
            cars.set_verts(polys)
            cars.set_facecolors(colors)
            ax.set_xlim(cx - a.width / 2, cx + a.width / 2)
            ax.set_ylim(cy - height / 2, cy + height / 2)
            chain = int(((f[:, 4] == 3) | (f[:, 4] == 5)).sum())
            hive = int((f[:, 4] > 0).sum())
            text.set_text(f'{a.title}\nt = {n * a.every / 10:5.1f} s  (x{a.speedup:g})\n'
                          f'hivemind cars in a chain role: {chain}/{hive}')
            writer.grab_frame()
    print(a.out, 'following', follow)


if __name__ == '__main__':
    main()

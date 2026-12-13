"""A clip of a hivemind train forming: record a run, then render a camera that rides with the train.

Record (a sweep layer that changes nothing; stack it last):
    CHAIN_REC_OUT=outputs/chain/clip/chain.pkl CHAIN_REC_T0=300 CHAIN_REC_T1=540 python experiments/sumo_sweep.py cell \
        --seed 1 --share 80 --total 1000 --minutes 9.1 --arm clip --out outputs/chain/clip/run --arm-spec \
        clip=traffic.driver_traits:UniformAV+traffic.sumo_follow:CloseFollow+traffic.sumo_reroute:RerouteSolo+traffic.sumo_chain:ChainForm+experiments.chain_clip:Recorder
Find trains:   python experiments/chain_clip.py find outputs/chain/clip/chain.pkl
Render:        python experiments/chain_clip.py render outputs/chain/clip/chain.pkl CAR T0 T1 out.mp4 [--still out.png]
"""
from __future__ import annotations

import os
import pickle
import subprocess
import sys

import numpy as np

LINK_S, OPEN_M_S = 1.2, 22.


class Recorder:
    name = 'chain-recorder'

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.v = env, env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.t0 = float(os.environ.get('CHAIN_REC_T0', 300))
        self.t1 = float(os.environ.get('CHAIN_REC_T1', 480))
        self.out = os.environ['CHAIN_REC_OUT']
        self.frames, self.done, self.steps = [], False, 0

    def tick(self):
        self.steps += 1
        t = round(self.env.time - self.env.start_time, 1)
        if t < self.t0 or self.done or self.steps % 2:
            return
        if t >= self.t1:
            os.makedirs(os.path.dirname(self.out) or '.', exist_ok=True)
            with open(self.out, 'wb') as f:
                pickle.dump(dict(hive=sorted(self.hive), frames=self.frames, network=str(self.env.network)), f)
            self.done = True
            return
        v, factor = self.v, self.env.__dict__.get('chain_factor') or {}
        ids, num, leads = [], [], []
        for c in v.getIDList():
            x, y = v.getPosition(c)
            lead = v.getLeader(c, 300.)
            ids.append(c)
            leads.append(lead[0] if lead else None)
            num.append((x, y, v.getAngle(c), v.getSpeed(c), lead[1] if lead else -1., factor.get(c, 0.)))
        self.frames.append((t, ids, np.array(num, dtype=np.float32), leads))


def lines(frame, hive):
    """car -> (cars in its line, the line's head) for hivemind cars linked at LINK_S or less, at any speed."""
    t, ids, num, leads = frame
    link = {}
    for i, c in enumerate(ids):
        if c in hive and leads[i] in hive and 0 <= num[i, 4] <= LINK_S * max(num[i, 3], 1.):
            link[c] = leads[i]
    behind = {b: a for a, b in link.items()}
    out = {}
    for c in set(link) | set(behind):
        head = c
        while head in link:
            head = link[head]
        n, x = 1, head
        while x in behind:
            x, n = behind[x], n + 1
        out[c] = (n, head)
    return out


def find(path, span_s=90.):
    d = pickle.load(open(path, 'rb'))
    hive, fr = set(d['hive']), d['frames']
    every = max(1, int(round(5. / (fr[1][0] - fr[0][0]))))
    series = {}                                              # head -> [(t, line size, head speed)]
    for f in fr[::every]:
        speed = dict(zip(f[1], f[2][:, 3]))
        for c, (n, head) in lines(f, hive).items():
            if c == head:
                series.setdefault(head, []).append((f[0], n, float(speed[head])))
    rows = []
    for head, s in series.items():
        fast = [x for x in s if x[2] >= OPEN_M_S]
        if len(fast) < 6:
            continue
        best = max(fast, key=lambda x: x[1])
        rows.append((best[1], len(fast) * 5, head, fast[0][0], best[0], [x[1] for x in fast][:40]))
    for r in sorted(rows, reverse=True)[:15]:
        print(f'line of {r[0]} at t={r[4]:.0f}s, head {r[2]}, head of a line at speed for {r[1]} s from t={r[3]:.0f}: sizes {r[5]}')


def render(path, car, t0, t1, out, still=None, half_w=220., half_h=104., fps=10, speed=2.):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import sumolib
    from matplotlib.collections import LineCollection, PolyCollection
    from matplotlib.transforms import Affine2D

    d = pickle.load(open(path, 'rb'))
    hive = set(d['hive'])
    fr = [f for f in d['frames'] if t0 <= f[0] < t1 and car in f[1]]
    dt = fr[1][0] - fr[0][0]
    speed = max(1, int(round(speed / (fps * dt)))) * fps * dt        # what the frames recorded allow
    net = sumolib.net.readNet(d['network'], withInternal=True)
    shapes = [(np.asarray(l.getShape(), float), l.getWidth()) for e in net.getEdges(withInternal=True) for l in e.getLanes()]
    HUMAN, HIVE, CATCH, LINKED = '#9aa0a6', '#3b82f6', '#22c55e', '#f59e0b'
    fig = plt.figure(figsize=(16, 9), dpi=120, facecolor='#111418')
    ax = fig.add_axes([.01, .09, .98, .82])
    ax.set_facecolor('#111418'); ax.set_aspect('equal'); ax.set_xlim(-half_w, half_w); ax.set_ylim(-half_h, half_h)
    ax.set_xticks([]); ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_color('#333')
    px_per_m = 16 * 120 * .98 / (2 * half_w)
    road = LineCollection([s for s, _ in shapes], colors='#2a2f36', linewidths=[w * .92 * px_per_m * 72 / 120 for _, w in shapes],
                          capstyle='butt', zorder=1)
    dash = LineCollection([s for s, _ in shapes], colors='#3d444d', linewidths=.4, linestyles=[(0, (6, 10))], zorder=2)
    cars = PolyCollection([], zorder=5, edgecolors='none')
    links = LineCollection([], colors=LINKED, lw=1.8, zorder=4, alpha=.9)
    for a in (road, dash, cars, links):
        ax.add_collection(a)
    title = fig.text(.012, .945, 'Hivemind cars catching up and forming a train', color='white', fontsize=17)
    note = fig.text(.988, .948, '', color='#d0d4d9', fontsize=13, ha='right')
    fig.text(.012, .035, f'LA loop, 1,000 cars, 80% hivemind. The camera rides with one train. {speed:g}x speed', color='#aab', fontsize=11)
    for x, c, lab in ((.40, HUMAN, 'human driver'), (.49, HIVE, 'hivemind car'), (.585, CATCH, 'catching up (+5 mph at most)'),
                      (.775, LINKED, 'in the train (line = link to the car ahead)')):
        fig.text(x, .035, '■ ' + lab, color=c, fontsize=11)
    # the camera's heading: the followed car's, smoothed
    ang = np.array([f[2][f[1].index(car), 2] for f in fr], float)
    un = np.unwrap(np.radians(ang))
    k = max(1, int(4. / (fr[1][0] - fr[0][0])))
    un = np.convolve(np.pad(un, (k, k), mode='edge'), np.ones(2 * k + 1) / (2 * k + 1), mode='valid')

    def polys(xy, heading, L=4.8, W=2.2):
        a = np.radians(90. - heading)
        dd = np.stack([np.cos(a), np.sin(a)], 1); n = np.stack([-dd[:, 1], dd[:, 0]], 1)
        b = xy - dd * L
        return np.stack([xy + n * W / 2, xy - n * W / 2, b - n * W / 2, b + n * W / 2], 1)

    def draw(i):
        t, ids, num, leads = fr[i]
        me = ids.index(car)
        cx, cy = num[me, 0], num[me, 1]
        # rotate so the followed car drives to the right; it sits right of centre so the cars behind are in view
        tr = Affine2D().translate(-cx, -cy).rotate(un[i] - np.pi / 2).translate(half_w * .45, 0) + ax.transData
        for a in (road, dash, cars, links):
            a.set_transform(tr)
        near = (np.abs(num[:, 0] - cx) < 2.2 * half_w) & (np.abs(num[:, 1] - cy) < 2.2 * half_w)
        idx = {c: j for j, c in enumerate(ids)}
        is_h = np.array([c in hive for c in ids])
        lead_h = np.array([l in hive for l in leads])
        linked = is_h & lead_h & (num[:, 4] >= 0) & (num[:, 4] <= LINK_S * np.maximum(num[:, 3], 1.))
        has_follower = np.zeros(len(ids), bool)
        for j in np.nonzero(linked)[0]:
            has_follower[idx[leads[j]]] = True
        catching = is_h & ~linked & (num[:, 5] > 1.001)
        col = np.where(linked | (has_follower & is_h), LINKED, np.where(catching, CATCH, np.where(is_h, HIVE, HUMAN)))
        P = polys(num[:, :2].astype(float), num[:, 2].astype(float))
        cars.set_verts(P[near]); cars.set_facecolor(col[near])
        links.set_segments([[P[j][:2].mean(0), P[idx[leads[j]]][2:].mean(0)] for j in np.nonzero(linked & near)[0]])
        n, head = lines(fr[i], hive).get(car, (1, car))
        note.set_text(f'minute {int(t // 60)}:{t % 60:04.1f}     this train: {n} car{"s" if n != 1 else ""}     '
                      f'{num[me, 3] / .44704:.0f} mph')

    if still:
        draw(len(fr) - 1 if still.endswith('end.png') else len(fr) // 2)
        fig.savefig(still, facecolor=fig.get_facecolor())
    if not out:
        return
    step = max(1, int(round(speed / (fps * dt))))
    p = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', '1920x1080', '-r',
                          str(fps), '-i', '-', '-r', '30', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '21', out], stdin=subprocess.PIPE)
    for i in range(0, len(fr), step):
        draw(i); fig.canvas.draw(); p.stdin.write(fig.canvas.buffer_rgba())
    p.stdin.close(); p.wait()


if __name__ == '__main__':
    if sys.argv[1] == 'find':
        find(sys.argv[2])
    else:
        still = sys.argv[sys.argv.index('--still') + 1] if '--still' in sys.argv else None
        render(sys.argv[2], sys.argv[3], float(sys.argv[4]), float(sys.argv[5]), sys.argv[6] if sys.argv[6] != '-' else None, still)

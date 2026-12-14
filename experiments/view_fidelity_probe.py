"""How faithfully the live 3D view draws SUMO's cars: a check that needs no renderer.

Runs the live scene (traffic/live_sumo_hive.py) as the viewer's server does, takes every frame the viewer would
receive, and measures what the viewer draws from it against the LA model and against SUMO:

  height     the drawn car's height (the frame's z, which traffic/la_live.on_model_road already puts on the model's
             lane graph) against the model's road DECK MESHES (highway_usd/la_10_110/layers/roads.usda), sampled
             under the car's middle: a car floats (+) or sinks (-)
  pitch      the deck's slope along the car: the viewer turns cars about the vertical axis only, so on a slope the
             nose or tail sits in or above the deck by half the car length times the slope
  heading    the drawn heading (SUMO's angle) against the direction the car actually moved over the step
  jumps      sideways moves in one 0.1 s step (SUMO's lane changes are instant unless told otherwise), moves far
             larger than the speed allows, and cars that the viewer's blend draws without smoothing (over 30 m)
  overlap    consecutive cars in a lane whose drawn bodies (4.6 m block, nose at the SUMO position) overlap
  links      every link's two ends are cars in the same frame

    python experiments/view_fidelity_probe.py --total 1000 --share 80 --seconds 300 --out outputs/view-fidelity
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
V5 = ('traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo+traffic.sumo_chain:ChainFormEase+'
      'traffic.sumo_link:LinkBrake+traffic.sumo_room:MergeRoom')
BODY_M, BACK_M, DT = 4.6, 2.3, .1


class Decks:
    """Heights of the model's drivable deck meshes under points (all levels; the caller picks the nearest)."""

    def __init__(self, path=ROOT / 'highway_usd/la_10_110/layers/roads.usda', cell=8.):
        from pxr import Usd, UsdGeom
        stage = Usd.Stage.Open(str(path))
        tris = []
        for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)):
            if prim.GetTypeName() != 'Mesh' or prim.GetName() != 'Deck':
                continue
            m = UsdGeom.Mesh(prim)
            p = np.asarray(m.GetPointsAttr().Get(), float)
            xf = np.asarray(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
            p = p @ xf[:3, :3] + xf[3, :3]
            counts, idx, k = m.GetFaceVertexCountsAttr().Get(), m.GetFaceVertexIndicesAttr().Get(), 0
            for n in counts:
                f = idx[k:k + n]
                for j in range(1, n - 1):
                    tris.append(p[[f[0], f[j], f[j + 1]]])
                k += n
        t = np.asarray(tris)
        u, w = t[:, 1, :2] - t[:, 0, :2], t[:, 2, :2] - t[:, 0, :2]
        area = np.abs(u[:, 0] * w[:, 1] - u[:, 1] * w[:, 0])
        self.t = t[area > 1e-6]
        self.cell = cell
        lo, hi = np.floor(self.t[:, :, :2].min(1) / cell).astype(int), np.floor(self.t[:, :, :2].max(1) / cell).astype(int)
        self.grid = collections.defaultdict(list)
        for i, (a, b) in enumerate(zip(lo, hi)):
            for gx in range(a[0], b[0] + 1):
                for gy in range(a[1], b[1] + 1):
                    self.grid[(gx, gy)].append(i)
        self.n = len(self.t)

    def heights(self, x, y):
        """All deck heights under (x, y)."""
        out = []
        for i in self.grid.get((int(math.floor(x / self.cell)), int(math.floor(y / self.cell))), ()):
            a, b, c = self.t[i]
            d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
            l1 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / d
            l2 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / d
            l3 = 1. - l1 - l2
            if min(l1, l2, l3) >= -1e-6:
                out.append(l1 * a[2] + l2 * b[2] + l3 * c[2])
        return out

    def near(self, x, y, z):
        h = self.heights(x, y)
        return min(h, key=lambda v: abs(v - z)) if h else None


def pct(a, q):
    return round(float(np.percentile(a, q)), 3) if len(a) else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--total', type=int, default=1000)
    ap.add_argument('--share', type=float, default=80.)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--warm', type=float, default=60.)
    ap.add_argument('--seconds', type=float, default=300.)
    ap.add_argument('--every', type=int, default=5, help='deck heights checked on every n-th frame')
    ap.add_argument('--behaviour', default=V5)
    ap.add_argument('--out', default='outputs/view-fidelity')
    a = ap.parse_args()
    out = ROOT / a.out
    out.mkdir(parents=True, exist_ok=True)
    from traffic.live_sumo_hive import LiveSumoHive
    started = time.time()
    decks = Decks()
    print(f'decks: {decks.n} triangles ({time.time() - started:.0f} s)', flush=True)
    scene = LiveSumoHive(str(out / 'scene'), total=a.total, share=a.share, seed=a.seed, behaviour=a.behaviour)
    v = scene.box.env.conn.vehicle
    for _ in range(int(a.warm / DT)):
        scene.step()
    dz, off_deck, slope, head_err, side, overspeed, unsmoothed = [], 0, [], [], [], [], 0
    worst = dict(dz=[], side=[], head=[], overlap=[])
    overlap, pairs_seen, link_bad, links_seen, car_frames, deck_checked = 0, 0, 0, 0, 0, 0
    prev = None
    for k in range(int(a.seconds / DT)):
        scene.step()
        f = scene.frame()
        t = f['t']
        cars = {c[0]: c for c in f['cars']}
        car_frames += len(cars)
        for lead, car, kind in f['links']:
            links_seen += 1
            link_bad += lead not in cars or car not in cars
        if k % a.every == 0:
            for vid, c in cars.items():
                x, y, z, ang = c[1], c[2], c[3], c[4]
                yaw = math.radians(90. - ang)
                mx, my = x - BACK_M * math.cos(yaw), y - BACK_M * math.sin(yaw)
                h = decks.near(mx, my, z)
                deck_checked += 1
                if h is None:
                    off_deck += 1
                    continue
                dz.append(z - h)
                if abs(z - h) > .3:
                    worst['dz'].append((round(abs(z - h), 2), t, vid, round(mx, 1), round(my, 1), v.getLaneID(vid)))
                hn = decks.near(x, y, h)
                ht = decks.near(x - BODY_M * math.cos(yaw), y - BODY_M * math.sin(yaw), h)
                if hn is not None and ht is not None:
                    slope.append(abs(hn - ht) / BODY_M)
            # bodies overlapping: SUMO leader gap below 0 for the drawn 4.6 m body (SUMO length may differ)
            for vid in cars:
                lead = v.getLeader(vid, 20.)
                if lead and lead[0] in cars:
                    pairs_seen += 1
                    gap_drawn = lead[1] + v.getMinGap(vid) - (BODY_M - v.getLength(lead[0]))
                    if gap_drawn < 0:
                        overlap += 1
                        worst['overlap'].append((round(gap_drawn, 2), t, vid, lead[0]))
        if prev is not None:
            for vid, c in cars.items():
                o = prev.get(vid)
                if o is None:
                    continue
                dx, dy = c[1] - o[1], c[2] - o[2]
                d = math.hypot(dx, dy)
                if d >= 30.:
                    unsmoothed += 1
                    continue
                expect = max(c[5], o[5]) * DT
                overspeed.append(d - expect)
                yaw = math.radians(90. - o[4])
                lat = -dx * math.sin(yaw) + dy * math.cos(yaw)
                side.append(abs(lat))
                if abs(lat) > .5:
                    worst['side'].append((round(abs(lat), 2), t, vid, v.getLaneID(vid)))
                if d > .5:
                    move = math.degrees(math.atan2(dy, dx))
                    err = abs((move - (90. - c[4]) + 180.) % 360. - 180.)
                    head_err.append(err)
                    if err > 10.:
                        worst['head'].append((round(err, 1), t, vid, v.getLaneID(vid), round(c[5], 1)))
        prev = cars
        if k % 500 == 0:
            print(f't={t:.0f} cars={len(cars)} wall={time.time() - started:.0f}s', flush=True)
    dz, side, head_err, slope, overspeed = map(np.asarray, (dz, side, head_err, slope, overspeed))
    lanes = collections.Counter(w[-1] for w in worst['side'])
    hlanes = collections.Counter(w[3] for w in worst['head'])
    zlanes = collections.Counter(w[-1] for w in worst['dz'])
    report = dict(
        setup=dict(total=a.total, share=a.share, seed=a.seed, warm_s=a.warm, seconds=a.seconds, behaviour=a.behaviour,
                   car_frames=car_frames, deck_checked=deck_checked),
        height=dict(off_deck_share=round(off_deck / max(deck_checked, 1), 4), n=len(dz),
                    abs_p50=pct(np.abs(dz), 50), abs_p95=pct(np.abs(dz), 95), abs_p99=pct(np.abs(dz), 99),
                    max_float=pct(dz, 100), max_sink=pct(dz, 0), over_30cm_share=round(float((np.abs(dz) > .3).mean()), 4),
                    over_30cm_lanes=zlanes.most_common(10)),
        pitch=dict(slope_p50=pct(slope, 50), slope_p95=pct(slope, 95), slope_max=pct(slope, 100),
                   nose_tail_error_m_p95=pct(slope * BODY_M / 2, 95), nose_tail_error_m_max=pct(slope * BODY_M / 2, 100)),
        heading=dict(n=len(head_err), err_deg_p50=pct(head_err, 50), err_deg_p95=pct(head_err, 95),
                     err_deg_p99=pct(head_err, 99), over_10deg_share=round(float((head_err > 10).mean()), 4),
                     over_10deg_lanes=hlanes.most_common(10)),
        jumps=dict(sideways_over_0_5m_per_1000_car_steps=round(1000 * float((side > .5).mean()), 3),
                   sideways_max_m=pct(side, 100), sideways_lanes=lanes.most_common(10),
                   beyond_speed_p99_m=pct(overspeed, 99), beyond_speed_max_m=pct(overspeed, 100),
                   unsmoothed_over_30m=unsmoothed),
        overlap=dict(pairs=pairs_seen, overlapping=overlap, share=round(overlap / max(pairs_seen, 1), 4)),
        links=dict(seen=links_seen, ends_missing=link_bad),
        safety=f['safety'], wall_s=round(time.time() - started))
    worst = {k: sorted(w, reverse=k != 'overlap')[:25] for k, w in worst.items()}
    (out / 'report.json').write_text(json.dumps(dict(report, worst=worst), indent=1))
    print(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()

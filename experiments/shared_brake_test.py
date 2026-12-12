"""Does the link make the short gap safe? A hard-braking test on one lane (December 11, 2026).

Why: on baseline-v4 at 80% share the no-cooperation control (every automated car at a 0.8 s time gap,
`traffic.sumo_queue:ShortGapAlways`) cut goal time 12.0% and close following behind hivemind leaders only
(`traffic.sumo_follow:CloseFollow`) 10.2% (3 seeds, PC). The gain is the gap. The claim left for the hivemind is
"the link makes the gap safe", and nothing so far tested it: in the loop SUMO's cars see the car ahead perfectly
and act within 0.1 s, which no sensor does.

Why not SUMO for this: tried first. SUMO's actionStepLength is not a sensing delay (a car with a 1.0 s action step
and a 0.8 s gap still stopped 2.2 m behind a leader braking at 9 m/s^2: SUMO lets it brake at once in an
emergency), so SUMO cannot show the difference in question. This file is therefore its own small model, stated in
full here, and its result is a statement about this model.

The model. `cars` identical cars on one lane, 0.01 s steps. Each follows the car ahead with the IDM (the uniform AV's
settings from `traffic.driver_traits.AV`: acceleration 1.5, comfortable braking 2.0, standstill gap 2.5 m; time gap
`tau`), its braking limited to `max_brake`. They start at `speed` at the IDM's equilibrium gap. At t = 0 the first
car brakes at `lead_brake` m/s^2 to a stop.

  sense    a follower's IDM acts on the picture (its gap, its speed, the speed ahead) as it was `delay` seconds ago. This is the whole
           perception-to-brake lag of a car that has only its own sensors.
  shared   the same car, and in addition every car's commanded acceleration reaches the car behind it over the
           link, `link_s` (0.1 s) late. The follower brakes at least as hard as the car ahead said it is braking:
           acceleration = min(its own delayed IDM, the linked value).

A collision is a gap below zero; the cars are stopped there and the closing speed at that moment is the impact
speed. Reported per case: collisions among the followers, the highest impact speed, the smallest gap, the hardest
follower braking.

Run: python experiments/shared_brake_test.py --out outputs/shared-brake/v01
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from traffic.driver_traits import AV  # noqa: E402

H = .01               # step
LINK_S = .1


def idm(v, gap, v_lead, tau, v0):
    a, b, s0 = AV['accel'], AV['decel'], AV['minGap']
    s_star = s0 + max(0., v * tau + v * (v - v_lead) / (2. * math.sqrt(a * b)))
    return a * (1. - (v / v0) ** 4 - (s_star / max(gap, .01)) ** 2)


def case(kind, tau, delay, speed, lead_brake, max_brake=9., cars=8, link_s=LINK_S):
    v0 = speed * 1.0001 + 1e-9
    gap0 = AV['minGap'] + tau * speed            # start at the nominal gap; the IDM holds it within centimetres
    x = [-(gap0) * i for i in range(cars)]       # front bumper = rear bumper (lengths cancel): gap = x[i-1] - x[i]
    v = [speed] * cars
    acc = [0.] * cars
    crashed = [False] * cars
    n_delay, n_link = int(round(delay / H)), int(round(link_s / H))
    hist = []                                    # per step: (x list, v list, acc list)
    impacts, min_gap, hardest = [], float('inf'), 0.
    t = 0.
    while t < 120.:
        hist.append((x[:], v[:], acc[:]))
        seen = hist[max(0, len(hist) - 1 - n_delay)]
        said = hist[max(0, len(hist) - 1 - n_link)]
        new = [0.] * cars
        new[0] = -lead_brake if v[0] > 0. else 0.
        for i in range(1, cars):
            if crashed[i]:
                continue
            gap_seen = seen[0][i - 1] - seen[0][i]     # the whole picture is `delay` old: gap and both speeds
            a = idm(seen[1][i], gap_seen, seen[1][i - 1], tau, v0)
            if kind == 'shared':
                a = min(a, said[2][i - 1])
            new[i] = max(-max_brake, min(AV['accel'], a))
        for i in range(cars):
            if crashed[i]:
                v[i] = 0.
                continue
            acc[i] = new[i] if v[i] > 0. or new[i] > 0. else 0.
            nv = max(0., v[i] + acc[i] * H)
            x[i] += (v[i] + nv) / 2. * H
            v[i] = nv
        for i in range(1, cars):
            gap = x[i - 1] - x[i]
            if not crashed[i]:
                min_gap = min(min_gap, gap)
                hardest = max(hardest, -acc[i])
                if gap < 0.:
                    impacts.append((i, round(v[i] - v[i - 1], 2)))
                    crashed[i] = True
                    x[i], v[i] = x[i - 1], 0.    # stopped where it hit
        t += H
        if all(s < 1e-3 for s in v):
            break
    return dict(kind=kind, tau_s=tau, delay_s=delay, speed_m_s=speed, lead_brake_m_s2=lead_brake,
                max_brake_m_s2=max_brake, cars=cars, collisions=len(impacts),
                worst_impact_m_s=max([s for _, s in impacts], default=0.), min_gap_m=round(max(min_gap, 0.), 2),
                hardest_follower_brake_m_s2=round(hardest, 2), hit=[i for i, _ in impacts])


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--out', default='outputs/shared-brake/v01')
    p.add_argument('--taus', type=float, nargs='+', default=[0.8, 1.5])
    p.add_argument('--delays', type=float, nargs='+', default=[0.1, 0.3, 0.5, 1.0])
    p.add_argument('--speeds', type=float, nargs='+', default=[20., 29.])
    p.add_argument('--brakes', type=float, nargs='+', default=[3., 6., 9.])
    p.add_argument('--max-brakes', type=float, nargs='+', default=[9., 6.])
    p.add_argument('--cars', type=int, default=8)
    a = p.parse_args()
    out = ROOT / a.out
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for tau, speed, mb, brake, delay, kind in itertools.product(a.taus, a.speeds, a.max_brakes, a.brakes, a.delays,
                                                               ('sense', 'shared')):
        r = case(kind, tau, delay, speed, brake, mb, a.cars)
        rows.append(r)
        print(f"tau {tau} v {speed} maxbrake {mb} lead {brake} delay {delay} {kind:6s}: collisions "
              f"{r['collisions']} impact {r['worst_impact_m_s']} m/s min gap {r['min_gap_m']} m "
              f"hardest {r['hardest_follower_brake_m_s2']}", flush=True)
    (out / 'results.json').write_text(json.dumps(rows, indent=1) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()

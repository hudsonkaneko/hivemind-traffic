"""Hive-mind showcase, the close line: its control loop run offline, without SUMO.

One lane, a line of our cars, each decision made by the same functions the driver and the environment use
(traffic/hivemind_gaps.py for the following rule and its bound, v11's `compose` for the request and its comfort band,
the environment's `condition_acceleration`), in the order the loop calls them. SUMO's part is done by hand: with the
environment's control mode a car's speed changes by its command x 0.1 s and its position by its new speed x 0.1 s.

**It is not SUMO and its numbers are not SUMO's.** It has no junctions, no other traffic and no lanes, and the drive
limit is one constant. It is for trying a change before spending counted SUMO time on it, and for saying what a
check that was not run in SUMO would probably show. Where both exist the two agree closely: the braking check's
smallest gap is 5.98 m in both, and the line is steady again after 10.5 s in SUMO and 10.6 s here (`against_sumo`).

What it copies, because each mattered in the close line's first SUMO runs:
- a status message carries the request of the decision before the one it is sent in, and is read one decision after
  that, so a follower hears a leader's plan two decisions late (`late` adds more);
- the driver's request may change by 0.3 m/s^2 a decision around the measured acceleration, and the environment's
  comfort limit by 0.4, unless the car's limit asks for more braking;
- the limit a car is given is worked out from the measured gap and speeds at the moment of its decision.

    python -m experiments.hivemind_line_offline            # every check of experiments/hivemind_line.py, offline
"""
from __future__ import annotations

import json
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

DT, LENGTH_M = .1, 4.8
DRIVE_M_S2 = 1.72            # the drive limit on the flat cruise road at 60 mph, as the saved runs record it
FREE_M_S = 26.82             # the road's speed: what a car of the line aims at
START_S = .1                 # the time of SUMO's first decision


def run(settings, cars=8, seconds=45., speed=26., brake=None, late=0, silent=None, loss=0., seed=0,
        first_limit=None):
    """A line of `cars` at the rule's gap for `speed`, for `seconds`.

    `brake` (from s, seconds): the first car's hard-braking test. `late`: more decisions of delay for every message.
    `silent` (car numbers, from s): those cars' messages stop. `loss`: the share of messages lost, drawn from
    `seed`. `first_limit`: the limit every follower is given at its first decision (-4.5 is the fault of the close
    line's first SUMO run). Returns the series [(time, gaps, speeds, accelerations)] and what stands out in it."""
    from traffic import hivemind_gaps as G
    from traffic import v16_rule_expert_v11 as v11
    from traffic.highway_flow_rl_v05_rewards import condition_acceleration
    rng = random.Random(seed)
    s = dict(G.SETTINGS, **settings)
    ours = set(range(cars))
    gap0 = s['standstill_m'] + s['short_gap_s'] * speed
    x = [-i * (LENGTH_M + gap0) for i in range(cars)]
    v, a = [float(speed)] * cars, [0.] * cars
    last_request = [0.] * cars                         # each car's request of the decision before this one
    command = [None] * cars                            # the driver's last following command
    heard_t = [[START_S] * cars for _ in range(cars)]  # heard_t[i][j]: when the newest message i holds from j was sent
    heard_r = [[0.] * cars for _ in range(cars)]       # ...and the request it carried
    pending = []                                       # (the decision it is read at, receiver, sender, sent, request)
    out = dict(series=[], min_gap=math.inf, margin=math.inf, hardest=[0.] * cars, lowest=[float(speed)] * cars,
               brake_t=None)
    t = START_S
    for k in range(1, int(round(seconds / DT)) + 1):
        gaps = [x[i - 1] - x[i] - LENGTH_M for i in range(1, cars)]
        ages = [None] + [t - heard_t[i][i - 1] for i in range(1, cars)]
        kinds = [None] + [G.kind(i - 1, ours, ages[i], s) for i in range(1, cars)]
        limits = [DRIVE_M_S2] + [max(-4.5, min(2., DRIVE_M_S2, G.following_bound(
            v[i], v[i - 1], gaps[i - 1], kinds[i], s, ages[i]))) for i in range(1, cars)]
        if first_limit is not None and k == 1:
            limits = [DRIVE_M_S2] + [first_limit] * (cars - 1)
        requests, applied = [], []
        for i in range(cars):
            extra, inside, leads = {}, False, False
            if i > 0:
                last = command[i] if command[i] is not None else a[i]
                if kinds[i] == G.TALKING:
                    command[i] = G.cacc(last, v[i], a[i], v[i - 1], heard_r[i][i - 1], gaps[i - 1], s['short_gap_s'], s)
                    inside = True
                else:
                    command[i] = G.reopen(last, v[i], a[i], v[i - 1], gaps[i - 1], s, ages[i])
                extra['cacc'] = command[i]
            ease = 0.
            if i < cars - 1 and G.kind(i, ours, t - heard_t[i + 1][i], s) == G.TALKING:
                room_s = max(0., gaps[i] - s['standstill_m']) / max(1., v[i + 1])
                leads = not inside and room_s <= s['short_gap_s'] + s['join_slack_s']
                if s['line_easing'] != 'head':
                    ease = G.easing(gaps[i], max(1., v[i + 1]), G.TALKING, s)
                elif not inside:                        # the first car of a line, for the furthest behind its place
                    j = i
                    while j < cars - 1 and G.kind(j, ours, t - heard_t[j + 1][j], s) == G.TALKING and \
                            (gaps[j] - s['standstill_m']) / max(1., v[j + 1]) <= s['join_range_s']:
                        ease = max(ease, G.easing(gaps[j], max(1., v[j + 1]), G.TALKING, s))
                        j += 1
            if brake and i == 0:
                if out['brake_t'] is None and leads and t >= brake[0] - 1e-9:
                    out['brake_t'] = round(t, 1)
                if out['brake_t'] is not None and out['brake_t'] - 1e-9 <= t < out['brake_t'] + brake[1] - 1e-9:
                    extra['brake_test'] = -s['brake_m_s2']
            request, _ = v11.compose(v[i], a[i], max(0., FREE_M_S - ease), limits[i], leaders=(), extra=extra or None)
            requests.append(request)
            applied.append(min(condition_acceleration(request, a[i], limits[i])['conditioned'], limits[i]))
        for sender in range(cars):                     # this step's messages: the request of the decision before
            quiet = silent is not None and sender in silent[0] and t >= silent[1] - 1e-9
            for receiver in range(cars):
                if receiver != sender and not quiet and not (loss and rng.random() < loss):
                    pending.append((k + late, receiver, sender, t, last_request[sender]))
        for i in range(cars):
            last_request[i] = requests[i]
            new = max(0., v[i] + applied[i] * DT)
            a[i], v[i] = (new - v[i]) / DT, new
            x[i] += new * DT
        t = round(t + DT, 1)
        for _, receiver, sender, sent, request in [p for p in pending if p[0] <= k]:
            heard_t[receiver][sender], heard_r[receiver][sender] = sent, request
        pending = [p for p in pending if p[0] > k]
        gaps = [x[i - 1] - x[i] - LENGTH_M for i in range(1, cars)]
        out['min_gap'] = min([out['min_gap']] + gaps)
        out['margin'] = min([out['margin']] + [g - G.min_gap_m(v[i + 1], v[i], s) for i, g in enumerate(gaps)])
        out['hardest'] = [min(h, b) for h, b in zip(out['hardest'], a)]
        out['lowest'] = [min(h, b) for h, b in zip(out['lowest'], v)]
        out['series'].append((t, gaps, list(v), list(a)))
    return out


def check(name, seed=0):
    """One of experiments/hivemind_line.py's checks, offline: the same driver settings, measured the same way."""
    from experiments import hivemind_line as L
    c = L.CHECKS[name]
    s = L.gap_settings(c['driver'])
    quiet = s.get('status_silent')
    out = run(s, seconds=25. if c['row'] == 1 else 45., brake=s.get('brake_test'),
              late=int(s.get('status_delay_steps') or 0), loss=float(s.get('status_loss') or 0.), seed=seed,
              silent=None if not quiet else ({int(car.split('_')[1]) for car in quiet[0]}, quiet[1]))
    steady = [(g, speeds) for t, g, speeds, _ in out['series'] if L.LIMITS['steady'][0] <= t <= L.LIMITS['steady'][1]]
    found = dict(steady_gap_m=[round(min(min(g) for g, _ in steady), 2), round(max(max(g) for g, _ in steady), 2)],
                 steady_speed_m_s=[round(min(min(b) for _, b in steady), 2), round(max(max(b) for _, b in steady), 2)],
                 smallest_gap_m=round(out['min_gap'], 2), margin_m=round(out['margin'], 2),
                 hardest_m_s2=[round(h, 2) for h in out['hardest']], lowest_m_s=[round(b, 2) for b in out['lowest']],
                 after_braking_s=L.after_braking([(t, g, b) for t, g, b, _ in out['series']])
                 if c['kind'] == 'brake' else None,
                 end_gaps_m=[round(g, 1) for g in out['series'][-1][1]],
                 note='The loop run offline (experiments/hivemind_line_offline.py). Not SUMO.')
    if quiet and len(quiet[0]) == 1:
        i = int(quiet[0][0].split('_')[1])
        opened = next((round(t - quiet[1], 1) for t, g, speeds, _ in out['series'] if t >= quiet[1] and
                       g[i] >= s['standstill_m'] + s['silent_delay_s'] * speeds[i + 1] - 1e-6), None)
        found.update(opened_after_s=opened, gap_end_m=round(out['series'][-1][1][i], 1))
    return found


def against_sumo(name, record=None):
    """A check offline beside what SUMO measured for it (the evidence file of its run), or None if it has none."""
    from experiments import hivemind_line as L
    path = L.EVIDENCE / f'{record or L.record_name(name)}.json'
    if not path.is_file():
        return None
    sumo, mine = json.loads(path.read_text(encoding='utf-8'))['measured'], check(name)
    return dict(check=name, record=path.stem,
                smallest_gap_m=[sumo['smallest']['gap_m'], mine['smallest_gap_m']],
                steady_gap_m=[sumo['steady']['gap_m'], mine['steady_gap_m']],
                hardest_m_s2=[min(sumo['hardest_m_s2']), min(mine['hardest_m_s2'])],
                lowest_m_s=[min(sumo['lowest_m_s']), min(mine['lowest_m_s'])],
                after_braking_s=[sumo.get('after_braking_s'), mine['after_braking_s']],
                opened_after_s=[(sumo.get('silent') or {}).get('opened_after_s'), mine.get('opened_after_s')],
                order='[SUMO, offline]')


def main():
    from experiments import hivemind_line as L
    for name in L.CHECKS:
        print(name, json.dumps(check(name)))
    for name, record in (('brake', 'L1-brake-2'), ('silent', 'L1-silent-3'), ('beside', 'L1-beside')):
        print('against SUMO', json.dumps(against_sumo(name, record)))
    for seed in (3, 4, 5, 6):
        print(f'brake-loss10, draws {seed}', json.dumps(check('brake-loss10', seed)))


if __name__ == '__main__':
    main()

"""Hive-mind MAPPO plan v01, Phase 2: decision H-3's following gate, graded from a recorded episode.

Today's per-car gate fails any car that is ever under 1.5 s of headway or 3 s to collision behind its leader,
whoever that leader is (experiments/run_highway_flow_rl_v05.ruled_gates, 'per_car_route_comfort_or_control'). With the
gap table on, a car of ours follows another of ours at 0.6 s on purpose, so that check fails by construction.

Decision H-3, taken as recommended under the user's instruction of November 30, 2026 ("continue working through
the phases without needing my approval"): keep today's limits behind a human driver, and behind a car of ours that
is talking require instead that the gap never falls under the smallest gap the braking arithmetic allows
(traffic/hivemind_gaps.min_gap_m: standstill, the message delay times the speed, and the difference of the two
braking distances). Today's gate is still reported beside it, on every row, so old and new results stay comparable.

What is read: each controlled car's own record at every decision (actions.jsonl.gz): its speed, and the car ahead
in its lane (id, bumper gap, relative speed). No simulation runs.

What this cannot see: whether the leader's last message was fresh at each decision. The journal does not record
message ages. Rows are run without message loss unless a row says otherwise, and a leader of ours is graded as
talking. A row with loss has to say so: `lossy=True` grades every leader of ours with the arithmetic's longer delay
for a car that has only its sensors (`silent_delay_s`), and `talking=False` grades every leader by today's limits.
The margin under the longer delay is reported on every row, beside the one that decides.
"""
from __future__ import annotations

import gzip
import json
import math
from pathlib import Path

from traffic import hivemind_gaps as gaps

SCHEMA = 'hivemind_follow_gate_v01'
HEADWAY_S, TTC_S = 1.5, 3.          # today's limits (the per-car check)
CLOSING_M_S = .1                    # a time to collision is counted only while the car closes on its leader
SHORT_S = 1.                        # a sample behind one of ours under this headway counts as close following


def read_steps(trace, ours):
    """[(time, car, speed, leader id, bumper gap, leader speed)] for every decision at which a car of ours had a
    leader in its lane. `trace`: a path to actions.jsonl.gz, or decoded lines."""
    if isinstance(trace, (str, Path)):
        with gzip.open(trace, 'rt', encoding='utf-8') as handle:
            lines = [json.loads(line) for line in handle]
    else:
        lines = list(trace)
    out = []
    for line in lines:
        for car, entry in (line.get('agents') or {}).items():
            if car not in ours:
                continue
            front = (((entry.get('flow_context') or {}).get('corridors') or {}).get('own') or {}).get('front')
            ego = ((entry.get('v04_reward_audit') or {}).get('pre_action') or {}).get('ego_state') or {}
            if not front or ego.get('speed') is None:
                continue
            speed = float(ego['speed'])
            out.append((round(line['time'] - .1, 1), car, speed, front['id'], float(front['bumper_gap_m']),
                        max(0., speed + float(front['relative_speed_m_s']))))
    return out


def grade(steps, ours, settings=None, talking=True, lossy=False):
    """{car: its following record under decision H-3}.

    Behind a human driver (or any leader when `talking` is False): the lowest headway (gap over speed) and time to
    collision, against today's 1.5 s and 3 s. Behind one of ours: the lowest margin over the arithmetic's smallest
    gap at the two speeds (negative: under it), with the delay of a talking leader, or with `lossy` the longer
    delay of a silent one; the lowest headway it drove at; and how long and how close it followed under 1 s.
    `passed`: every limit held."""
    s = dict(gaps.SETTINGS, **(settings or {}))
    cars = {}
    for t, car, speed, leader, gap, leader_speed in steps:
        c = cars.setdefault(car, dict(samples=0, behind_ours=0, behind_human=0, headway_human_s=None,
                                      ttc_human_s=None, margin_ours_m=None, margin_silent_m=None,
                                      headway_ours_s=None, gap_ours_m=None, worst_t=None, short_samples=0,
                                      short_headway_sum_s=0.))
        c['samples'] += 1
        headway = gap / speed if speed > .5 else None
        if talking and leader in ours:
            c['behind_ours'] += 1
            silent = gap - gaps.min_gap_m(speed, leader_speed, s, s['silent_delay_s'])
            margin = silent if lossy else gap - gaps.min_gap_m(speed, leader_speed, s)
            if c['margin_ours_m'] is None or margin < c['margin_ours_m']:
                c['margin_ours_m'], c['worst_t'] = margin, t
            c['margin_silent_m'] = silent if c['margin_silent_m'] is None else min(c['margin_silent_m'], silent)
            if headway is not None and (c['headway_ours_s'] is None or headway < c['headway_ours_s']):
                c['headway_ours_s'] = headway
            if headway is not None and headway < SHORT_S:
                c['short_samples'] += 1
                c['short_headway_sum_s'] += headway
            c['gap_ours_m'] = gap if c['gap_ours_m'] is None else min(c['gap_ours_m'], gap)
        else:
            c['behind_human'] += 1
            if headway is not None and (c['headway_human_s'] is None or headway < c['headway_human_s']):
                c['headway_human_s'] = headway
            closing = speed - leader_speed
            if closing > CLOSING_M_S:
                ttc = gap / closing
                c['ttc_human_s'] = ttc if c['ttc_human_s'] is None else min(c['ttc_human_s'], ttc)
    for c in cars.values():
        c['passed'] = bool((c['headway_human_s'] is None or c['headway_human_s'] >= HEADWAY_S - 1e-9)
                           and (c['ttc_human_s'] is None or c['ttc_human_s'] >= TTC_S - 1e-9)
                           and (c['margin_ours_m'] is None or c['margin_ours_m'] >= -1e-9))
        for key in ('headway_human_s', 'ttc_human_s', 'margin_ours_m', 'margin_silent_m', 'headway_ours_s',
                    'gap_ours_m', 'short_headway_sum_s'):
            if c[key] is not None:
                c[key] = round(c[key], 3)
    return dict(sorted(cars.items()))


def episode(directory, ours, settings=None, talking=True, lossy=False):
    """An episode's following record, from its folder (the pool's episodes/<key>/<attempt>)."""
    traces = sorted(Path(directory).glob('episode-*/actions.jsonl.gz'))
    if len(traces) != 1:
        raise ValueError(f'Expected one trace in {directory}')
    return grade(read_steps(traces[0], set(ours)), set(ours), settings, talking, lossy)


def verdict(gate, following):
    """Today's gate verdict (the pool's ruled gates: dict(passed, failures, per_car)) with each car's headway and
    time-to-collision checks replaced by decision H-3's. Every other check, per car and per row, stands.
    Returns dict(passed, failures, changed): `changed` lists the cars whose per-car result differs."""
    cars, changed = {}, []
    for car, record in (gate.get('per_car') or {}).items():
        checks = dict(record['checks'])
        new = following.get(car)
        if new is not None:
            checks.update(headway=new['passed'], ttc=new['passed'])
        cars[car] = all(checks.values())
        if cars[car] != record['passed']:
            changed.append(car)
    failures = [f for f in gate['failures'] if f != 'per_car_route_comfort_or_control']
    if not cars or not all(cars.values()):
        failures.append('per_car_route_comfort_or_control')
    return dict(passed=not failures, failures=failures, changed=sorted(changed))


def summary(following):
    """A row's following record in a few numbers: over its cars of ours, the lowest of each measure."""
    def low(key):
        values = [c[key] for c in following.values() if c[key] is not None]
        return min(values) if values else None
    short = sum(c['short_samples'] for c in following.values())
    return dict(cars=len(following), passed=sum(c['passed'] for c in following.values()),
                behind_ours=sum(c['behind_ours'] for c in following.values()),
                behind_human=sum(c['behind_human'] for c in following.values()),
                headway_human_s=low('headway_human_s'), ttc_human_s=low('ttc_human_s'),
                margin_ours_m=low('margin_ours_m'), margin_silent_m=low('margin_silent_m'),
                headway_ours_s=low('headway_ours_s'), gap_ours_m=low('gap_ours_m'),
                short_seconds=round(short * .1, 1),
                short_mean_headway_s=None if not short else round(
                    sum(c['short_headway_sum_s'] for c in following.values()) / short, 3))

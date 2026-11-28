"""Plan v16 Phase 0b: gap-opening on the stream rows (8, 9, 22, 37), from saved records only.

User decision of November 28, 2026: "Yes, run Phase 0" (decision v16-1). Offline: nothing is simulated in SUMO or
charged; post hoc; open loop for SUMO's cars except the simple follower model below.

The question: when the stream that a ramp car must enter has no gap that passes expert v3's gap test, could one of
OUR mainline cars (a controlled car in that stream) slow down early and gently to open one? How much must it slow,
how much sooner would the ramp car cross, and what does it cost that car and the cars behind it?

Method (each piece reuses the v15 stream-gap tool, experiments/v15_stream_gaps.py, and its saved evidence):
- **The stream** is the one that tool reconstructed from the records (each mainline car's passing time and speed at
  the stop point, at constant speed). A gap is the space in front of a car R; R is ours in the cases tried here.
- **The slowdown:** from the ramp car's first decision, R brakes at `SLOW_M_S2` (1.0 m/s^2, half of M1's 2.0) by
  dv, then holds the lower speed. At time T it is then dx(T) further back and dv slower.
- **The gap test** is v3's, as the tool applies it: the ramp car crosses at T, at least 1 s after the car ahead of the
  gap passed, at the highest line speed it can have then (brake at once at most `BRAKE` then run up at v3's 1.5
  m/s^2, curve-capped); R, now behind it, would brake at most 2.0 m/s^2 by its IDM (free term 0, as v3 computes it).
  Two approach limits for the ramp car: 4.5 m/s^2 (the tool's best case) and 1.9 m/s^2 (gentle: under M1's 2.0).
  The least dv (0.1 m/s steps, R kept above 5 m/s) and, for it, the earliest T that passes.
- **The cars behind** R (the rest of the reconstructed stream) follow by IDM with their own SUMO parameters
  (routes.rou.xml; our cars by the 'controlled' type's numbers, a proxy: they are driven by v3, not by IDM). Each
  one's desired speed is set so that, in the recorded state at the first decision, its free term equals its
  interaction term (an assumption: it would hold its speed if its leader did). After T, R follows the merged car by
  the same model, and the merged car runs up at 1.5 m/s^2 to its free-road speed on the mainline (v3's free road
  from the legal speed its records show after its recorded crossing). The same model without the slowdown and the
  merge is the baseline. Reported per car: hardest braking, the longest run of decisions braking at 2.0 m/s^2 or
  more (M1's test, counted whether or not a leader is close), seconds below 5 m/s, M4's swings (1 m/s up then 1 m/s
  down), and how far behind the baseline it ends 20 s after the merge.

Usage: python experiments/v16_phase0_gaps.py   (writes documentation/evidence/v16-phase0/gaps.*)
"""
from __future__ import annotations

import gzip
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_expert_v4_replay as X      # noqa: E402
from experiments import v15_stream_gaps as SG          # noqa: E402
from traffic import v15_rule_expert as v3              # noqa: E402

SCHEMA = 'highway_merge_v16_phase0_gaps_v01'
STREAM_GAPS = 'documentation/evidence/v15-stream-gaps/stream_gaps.json.gz'
OUT = 'documentation/evidence/v16-phase0'
LABEL = ('offline reading of saved SUMO records (expert v3, v15 Phase 2 run 3) and of the stream the v15 stream-gap '
         'tool reconstructed from them; open loop except an IDM follower model; nothing simulated in SUMO; post hoc')
ROWS = (8, 9, 22, 37)
OPEN_ROWS = (22, 37)                         # rows whose stream has no passing gap before its end (stream-gap tool)
DT = 0.1
SLOW_M_S2 = 1.0                              # R's slowdown
APPROACH = {'best_case_4.5': SG.BRAKE, 'gentle_1.9': 1.9}
SAFE = v3.SETTINGS['entry_safe_m_s2']
RUN_UP = v3.SETTINGS['run_up_m_s2']
AFTER_S = 20.                                # how long after the merge the follower model runs
M1_BRAKE, M1_RUN, M2_SPEED, M4_SWING = 2.0, 3, 5.0, 1.0


def below_normal():
    import ctypes
    if hasattr(ctypes, 'windll'):
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)


# --------------------------------------------------------------------------- pieces

def slowed(v, p, t, ts, dv, a=SLOW_M_S2):
    """(distance before the stop point, speed) at t of a car passing it at p at v, braking by dv at a from ts."""
    d0 = v * (p - t)
    if t <= ts or dv <= 0.:
        return d0, v
    ramp = dv / a
    if t - ts <= ramp:
        return d0 + a * (t - ts) ** 2 / 2., v - a * (t - ts)
    return d0 + dv * (t - ts - ramp / 2.), v - dv


def approach(v0, distance, T, cap, b):
    """The ramp car's approach to cross the line at T s from now at the highest speed (v15_stream_gaps.line_speed_max's
    profile, braking at most b): (line speed, lowest speed on the way, seconds stopped), or None if it cannot reach
    the line by T or cannot stop before it."""
    go, top = v3.run_up(v0, distance, cap)
    if T < go - 1e-9:
        return None

    def profile(w):
        rest = distance - (v0 * v0 - w * w) / (2. * b)
        t_up, u = v3.run_up(w, max(rest, 0.), cap)
        return (v0 - w) / b + t_up, u, rest
    floor = math.sqrt(max(0., v0 * v0 - 2. * b * distance))
    t_floor, u_floor, _ = profile(floor)
    if T >= t_floor - 1e-9:
        if floor > 1e-9:
            return None                           # it would reach the line before T even braking all the way
        return round(u_floor, 3), 0., round(T - t_floor, 2)
    lo, hi = floor, v0
    for _ in range(80):
        mid = (lo + hi) / 2.
        lo, hi = (mid, hi) if profile(mid)[0] > T else (lo, mid)
    return round(profile(hi)[1], 3), round(hi, 3), 0.


def calibrated(v, leader_v, gap, params):
    """The IDM desired speed at which a car at v, `gap` m behind a leader at leader_v, has zero acceleration (None if
    it is closer than its desired gap, so it brakes whatever it wants)."""
    a, b, tau, s0 = params
    star = s0 + max(0., v * tau + v * (v - leader_v) / (2. * math.sqrt(a * b)))
    k = (star / max(gap, .1)) ** 2
    if k >= 1.:
        return None
    return v / (1. - k) ** .25


def idm(v, leader_v, gap, desired, params):
    if desired is None:                                        # closer than its desired gap: interaction alone
        a, b, tau, s0 = params
        star = s0 + max(0., v * tau + v * (v - leader_v) / (2. * math.sqrt(a * b)))
        return -a * (star / max(gap, .1)) ** 2
    return v3.background_response(v, leader_v, gap, desired, params)


def movement(series):
    """M1-M4-style numbers of a speed/acceleration series [(t, v, a)]."""
    run = longest = 0
    below = 0
    low = high = None
    swings = 0
    for _, v, a in series:
        run = run + 1 if a <= -M1_BRAKE else 0
        longest = max(longest, run)
        below += v < M2_SPEED
        if high is None:
            low = v if low is None else min(low, v)
            if v >= low + M4_SWING:
                high = v
        else:
            high = max(high, v)
            if v <= high - M4_SWING:
                swings += 1
                low, high = v, None
    return dict(hardest_brake=round(min((a for _, _, a in series), default=0.), 2), m1_run=longest,
                m1=longest >= M1_RUN, below_5_s=round(below * DT, 1), m4_swings=swings,
                min_speed=round(min((v for _, v, _ in series), default=0.), 2))


def follow(stream, lengths, params, rear, ts, dv, merge, t_end):
    """The stream from R back, by the follower model. stream: [(passing, speed, id)] sorted by passing time; rear:
    R's id; merge: None or dict(T, u, cap, length) (the ramp car enters at the stop point at T at speed u). Returns
    {id: dict(series, end_x)} for R and every car behind it, positions as distance past the stop point."""
    order = [c for c in stream]
    i = next(k for k, c in enumerate(order) if c[2] == rear)
    ahead = order[i - 1] if i else None
    chain = order[i:]
    state, desired, out = {}, {}, {}
    for k, (p, v, vid) in enumerate(chain):
        x = -v * (p - ts)
        state[vid] = [x, v]
        lead = ahead if k == 0 else chain[k - 1]
        if lead is None:
            desired[vid] = v
        else:
            lx, lv = -lead[1] * (lead[0] - ts), lead[1]
            desired[vid] = calibrated(v, lv, lx - x - lengths.get(lead[2], 4.8), params[vid])
        out[vid] = dict(series=[])
    m = None
    t = ts
    while t <= t_end + 1e-9:
        t = round(t + DT, 1)
        if merge and m is None and t >= merge['T'] - 1e-9:
            m = [merge['u'] * (t - merge['T']), merge['u']]     # it crossed the stop point at T
        acc = {}
        for k, (p, v0, vid) in enumerate(chain):
            x, v = state[vid]
            if k == 0 and (m is None):
                d, w = slowed(v0, p, t, ts, dv)
                acc[vid] = (w - v) / DT
                continue
            if k == 0:
                lx, lv, ll = m[0], m[1], merge['length']
            else:
                lead = chain[k - 1][2]
                lx, lv, ll = state[lead][0], state[lead][1], lengths.get(lead, 4.8)
            acc[vid] = idm(v, lv, lx - x - ll, desired[vid] if k else desired_r(desired, vid, v0), params[vid])
        if m is not None:
            ax, av = (ahead[1] * (t - ahead[0]), ahead[1]) if ahead else (math.inf, merge['cap'])
            free = RUN_UP if m[1] < merge['cap'] else 0.
            follow_a = v3.background_response(m[1], av, ax - m[0] - lengths.get(ahead[2], 4.8) if ahead else 1e9,
                                              max(merge['cap'], .1), params['controlled'])
            am = min(free, follow_a)
            m[1] = max(0., m[1] + am * DT)
            m[0] += m[1] * DT
        for k, (p, v0, vid) in enumerate(chain):
            x, v = state[vid]
            a = acc[vid]
            if k == 0 and m is None:
                d, w = slowed(v0, p, t, ts, dv)
                state[vid] = [-d, w]
            else:
                w = max(0., v + a * DT)
                a = (w - v) / DT
                state[vid] = [x + w * DT, w]
            out[vid]['series'].append((t, state[vid][1], round(a, 3)))
    for vid in out:
        out[vid]['end_x'] = state[vid][0]
    return out


def desired_r(desired, vid, v0):
    """R's desired speed behind the merged car: the calibrated one (from its recorded state behind the car ahead of
    the gap), or its own speed if it had no car ahead."""
    return desired[vid] if desired[vid] is not None else v0


# --------------------------------------------------------------------------- one row

def row_result(job):
    below_normal()
    row, record, entry = job
    data = X.load(X.episode_dir(record))
    params = dict(data['params'])
    params['controlled'] = next(p for vid, p in data['params'].items() if vid.startswith('agent'))
    out = dict(row=row, case=entry['case'], cars={})
    for agent, c in entry['cars'].items():
        st = c['start']
        t0, v0, stop0, cap = st['t'], st['v'], st['stop_m'], st['free_road']
        at_line = math.inf if st['line_cap'] is None else st['line_cap']
        stream = sorted((s['passing_s'], s['speed_m_s'], s['id']) for s in c['stream'])
        ours = {s['id'] for s in c['stream'] if s['driver'] == 'ours'}
        length = data['lengths'].get(agent, 4.8)
        cross_rec = c['crossed']['v3_recorded']
        after = X._allowed(data, agent, round(t0 + cross_rec + 4., 1))
        cap_after = v3.RuleExpert._free_road(dict(allowed_speed=after)) if after else cap
        first = c['first_open']['entry_safe/curve_capped']['T']
        car = dict(start=st, recorded_cross_t=round(t0 + cross_rec, 1), first_open_t=first, cap_after_merge=cap_after,
                   parity=[], plans=[])

        def best(T, b):
            got = approach(v0, stop0, T - t0, cap, b)
            return None if got is None else (min(got[0], at_line),) + got[1:]
        # parity: the stored gap test, no slowdown, at the tool's own best case
        for g in c['gaps']:
            if g['rear'] is None:
                continue
            rp, rv = next((p, v) for p, v, vid in stream if vid == g['rear'])
            behind = rv * (rp - g['T']) - length
            need = SG.needed_speed(rv, behind, params.get(g['rear']), SAFE)
            u = best(g['T'] + .01, SG.BRAKE)        # 0.01 s on: the stored T is rounded, the run-up time is not
            gentle = best(g['T'] + .01, APPROACH['gentle_1.9'])
            car['parity'].append(dict(rear=g['rear'], T=g['T'], behind_m=round(behind, 2), stored_behind_m=g['behind_m'],
                                      needed=need, stored_needed=g['needed']['entry_safe'],
                                      best=None if u is None else u[0], stored_best=g['best']['curve_capped'],
                                      gentle=None if gentle is None else gentle[0],
                                      gentle_ok=bool(gentle and need is not None and need <= gentle[0] + 1e-9)))
        car['first_open_gentle_t'] = next((p['T'] for p in car['parity'] if p['gentle_ok']), c['gaps'][-1]['T'])
        if row not in OPEN_ROWS:
            out['cars'][agent] = car
            continue
        for g in c['gaps']:
            if g['rear'] is None or g['T'] >= first - 1e-9:
                continue
            rear = g['rear']
            if rear not in ours:
                continue
            rp, rv = next((p, v) for p, v, vid in stream if vid == rear)
            plan = dict(ahead=g['ahead'], rear=rear, gap_T=g['T'], rear_speed=rv, rear_passing=rp, by_approach={})
            for name, b in APPROACH.items():
                found = None
                dv = 0.
                while found is None and rv - dv >= M2_SPEED + 1e-9:
                    T = g['T']
                    while True:
                        d, w = slowed(rv, rp, T, t0, dv)
                        behind = d - length
                        if behind <= 0.:
                            break
                        u = best(T, b)
                        if u is not None:
                            need = SG.needed_speed(w, behind, params.get(rear), SAFE)
                            if need is not None and need <= u[0] + 1e-9:
                                found = dict(dv=round(dv, 1), T=round(T, 2), line_speed=u[0], approach_min_speed=u[1],
                                             stopped_s=u[2], behind_m=round(behind, 2), rear_speed_then=round(w, 2),
                                             needed=need)
                                break
                        T = round(T + DT, 2)
                    dv = round(dv + .1, 1)
                if found is None:
                    plan['by_approach'][name] = None
                    continue
                t_end = found['T'] + AFTER_S
                merge = dict(T=found['T'], u=found['line_speed'], cap=cap_after, length=length)
                ref = follow(stream, data['lengths'], params, rear, t0, 0., None, t_end)
                run = follow(stream, data['lengths'], params, rear, t0, found['dv'], merge, t_end)
                cars = {}
                for vid in run:
                    lag = ref[vid]['end_x'] - run[vid]['end_x']
                    v_ref = ref[vid]['series'][-1][1]
                    cars[vid] = dict(driver='ours' if vid in ours else 'SUMO', **movement(run[vid]['series']),
                                     baseline=movement(ref[vid]['series']),
                                     lag_m=round(lag, 1), lag_s=round(lag / max(v_ref, .1), 2))
                found.update(sooner_than_first_open_s=round(first - found['T'], 1),
                             sooner_than_v3_s=round(car['recorded_cross_t'] - found['T'], 1),
                             best_at_first_open=best(first, b)[0] if best(first, b) else None,
                             cars=cars)
                plan['by_approach'][name] = found
            car['plans'].append(plan)
        out['cars'][agent] = car
    return out


def summarize(results):
    lines = []
    for e in results:
        for agent, car in e['cars'].items():
            par = max((abs(p['behind_m'] - p['stored_behind_m']) for p in car['parity']), default=0.)
            lines.append(dict(row=e['row'], agent=agent, recorded_cross_t=car['recorded_cross_t'],
                              first_open_t=car['first_open_t'], first_open_gentle_t=car['first_open_gentle_t'],
                              parity_behind_max_m=round(par, 3),
                              plans=[dict(rear=p['rear'], gap_T=p['gap_T'],
                                          **{n: None if f is None else dict(
                                              dv=f['dv'], T=f['T'], line_speed=f['line_speed'],
                                              approach_min_speed=f['approach_min_speed'],
                                              sooner_than_v3_s=f['sooner_than_v3_s'],
                                              rear=f['cars'][p['rear']],
                                              behind=[dict(id=k, **{x: v[x] for x in ('driver', 'hardest_brake', 'm1',
                                                                                     'below_5_s', 'm4_swings',
                                                                                     'lag_s')},
                                                           baseline_hardest=v['baseline']['hardest_brake'])
                                                      for k, v in f['cars'].items() if k != p['rear']])
                                             for n, f in p['by_approach'].items()})
                                     for p in car['plans']]))
    return lines


def main(root=ROOT):
    below_normal()
    rows = X.source_rows(root)
    data = json.loads(gzip.open(Path(root) / STREAM_GAPS, 'rt', encoding='utf-8').read())
    jobs = [(e['row'], rows[e['row']], e) for e in data if e['row'] in ROWS]
    results = [row_result(j) for j in jobs]
    out = Path(root) / OUT
    out.mkdir(parents=True, exist_ok=True)
    doc = dict(schema=SCHEMA, label=LABEL, settings=dict(slow_m_s2=SLOW_M_S2, approach_m_s2=APPROACH, safe_m_s2=SAFE,
                                                         after_s=AFTER_S),
               summary=summarize(results), rows=results)
    with gzip.open(out / 'gaps.json.gz', 'wt', encoding='utf-8') as handle:
        json.dump(doc, handle, sort_keys=True)
    (out / 'gaps.summary.json').write_text(json.dumps(dict(schema=SCHEMA, label=LABEL, summary=doc['summary']),
                                                      indent=1, sort_keys=True) + '\n', encoding='utf-8', newline='\n')
    return doc


if __name__ == '__main__':
    d = main()
    print(json.dumps(d['summary'], indent=1))

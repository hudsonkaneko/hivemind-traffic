"""Plan v16 Phase 0a: the I-110 merge case, offline. Why expert v3 merges late and slowly, and would v11's scripted
approach (wait 0.7-0.9 m/s under the speed target) change that?

User decision of November 28, 2026: "Yes, run Phase 0" (decision v16-1). From saved SUMO records only: expert v3's
five development rows of `v05-validation-i110-merge` (v15 Phase 2 run 3: rows 0, 14, 28, 42, 56). Nothing is
simulated in SUMO or charged; v15's held-out rows are not used; everything is post hoc.

The road (the case's own network file): the ramp yields at a 2 m junction into an auxiliary lane (lane 0) that runs
173.2 + 2.0 + 193.0 m and ends at n4; the car must move one lane left (lane 1) before then.

1. **The next lane's traffic, rebuilt.** Every car in lane 1 is placed on one axis, x = metres left to the end of
   lane 0 (n4):
   - our cars from their own records (each decision's route distance and measured speed);
   - SUMO's cars from (a) their departure (`routes.rou.xml`: position and speed at t = 0), (b) SUMO's lane-change
     log (position and speed at each change), and (c) every reading of them as the car ahead in some corridor of
     one of our cars (bumper gap and relative speed; overlapping readings are left out). Between these anchors the
     position follows a cubic that matches position and speed at both ends; after the last anchor, constant speed.
   - A car is in lane 1 from its departure or its change into lane 1 until it changes out; during a change (SUMO's
     `lanechange.duration` is 3 s in these runs) it counts in both lanes.
2. **Parity check.** On v3's own recorded drive, v3's lane-change test (`lane_change_ok`: MOBIL's safety on the new
   follower, 1.5 m/s^2, and following headroom to the new leader) is recomputed against the rebuilt lane 1 and
   compared with the verdict v3 logged at each decision (`expert.jsonl`, `safety`).
3. **The replay (open loop).** From the decision the car enters the auxiliary lane, it is driven again at 0.1 s by
   v3's own Level 1 pieces (`free_term`, `idm_interaction` behind its lane-0 leader, the 0.3 m/s^2-per-decision
   rate band, the environment's following bound, v3's lane-end stop at 2.0 m/s^2 with a 6 m margin) with one
   change, the target:
   - **v11 scripted:** 0.8 m/s under the speed of the next car ahead in lane 1 (or the 18 m/s legal speed if none
     within 200 m), at most the legal speed;
   - **match:** the next car's speed exactly (a variant);
   - **steady:** a fixed speed u: 10 m/s for every ramp car, and for the first ramp car of each row a family
     u = 3, 4, ..., 18 m/s.
   The plan's own slowing is held to `PLAN_BRAKE` (1.5 m/s^2, a choice under M1's 2.0); a leader or the lane end
   may still brake it harder. It asks for the lane change at the first decision where v3's test passes against the
   rebuilt lane 1 and, over the 3 s change with our car holding its acceleration and the follower its rebuilt
   motion, the follower would brake at most `MANEUVER_LIMIT` (3.0 m/s^2, the merge gate's neighbour limit) and the
   two never overlap. The merge completes 3 s after the request (as in v3's records: request to completion 3.0 s
   on rows 0 and 28). The environment's v11 merge-speed gate is applied with a proxy target (the lane-1 car's
   speed; the environment's own target cannot be recomputed offline): 40 decisions within 2 m/s of it, or released
   at x <= max(150, 15 v). It is also left out, to show what it costs.
   - **The cars behind ours** in lane 0 when it enters (SUMO's ramp car and our own following ramp cars) would
     queue behind it, so they are left out of both lanes. The pessimistic variant (`keep_behind`, steady family
     only) keeps them changing into lane 1 where and when they did in the records.
   - **Row 0 has three of our ramp cars** in a queue. For the scripted, match and steady-10 plans they are replayed
     in order (agent_6, agent_0, agent_2), each behind the replayed car ahead, and each replayed car joins lane 1
     after its change (then driven toward the legal speed behind its lane-1 leader).
   **Caveat:** the other cars are as recorded and do not react: our mainline cars and SUMO's lane-1 cars would
   answer a car merging ahead of them. The follower's braking is reported over the 3 s change with the follower
   holding its recorded speed (the worst case). Not physics: SUMO records only.

Usage: python experiments/v16_phase0_i110.py   (writes documentation/evidence/v16-phase0/i110.json.gz)
"""
from __future__ import annotations

import bisect
import ctypes
import gzip
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v16_phase0_movement as PM       # noqa: E402
from traffic import v15_movement as M                    # noqa: E402
from traffic import v15_rule_expert as v3                # noqa: E402

SCHEMA = 'highway_merge_v16_phase0_i110_v01'
CASE = 'v05-validation-i110-merge'
ROWS = (0, 14, 28, 42, 56)
OUT = PM.OUT
LABEL = ('offline reading of saved SUMO records (expert v3, v15 Phase 2 run 3, the five development I-110 merge rows) '
         'and an open-loop replay against the traffic rebuilt from them; nothing simulated in SUMO; post hoc')
DT = .1
LENGTH = 4.8                      # every vType in these route files
LEGAL = 18.0                      # the auxiliary lane's legal speed in the records (`legal_speed_m_s`)
CHANGE_S = 3.0                    # SUMO's lanechange.duration in these runs; v3's request-to-completion time
HORIZON = 70.
PLAN_BRAKE = -1.5                 # the plan's own slowing (a choice: under M1's 2.0 m/s^2)
MANEUVER_LIMIT = 3.0              # the merge gate's neighbour limit (v3 `entry_abort_m_s2`), over the 3 s change
S = v3.SETTINGS
LANE = re.compile(r'^(:?)(\w+?)_(\d+)(?:_(\d+))?$')
ADJACENT = {'sb2', 'sb3', ':n3_1'}       # where lane 0 runs beside lane 1


# --------------------------------------------------------------------------- the road

def network(episode):
    root = ET.parse(Path(episode) / 'network.net.xml').getroot()
    lengths = {lane.get('id'): float(lane.get('length')) for lane in root.iter('lane')}
    offset = lengths[':n4_0_0'] + lengths['sb4_0'] + lengths[':n5_0_0'] + lengths['sb5_0']   # n4 to the route end
    to_n4 = {'sb3': 0., ':n3_1': lengths['sb3_1'], 'sb2': lengths['sb3_1'] + lengths[':n3_1_1'],
             ':n2_0': lengths['sb3_1'] + lengths[':n3_1_1'] + lengths['sb2_1'],
             'sb1': lengths['sb3_1'] + lengths[':n3_1_1'] + lengths['sb2_1'] + lengths[':n2_0_1'],
             'mlk_on': lengths['sb3_0'] + lengths[':n3_1_0'] + lengths['sb2_0'] + lengths[':n2_5_0']}
    return dict(lengths=lengths, offset=offset, to_n4=to_n4)


def lane_of(lane_id):
    """(edge, mainline lane index) of a lane id; lanes past n4 are renumbered (sb3 lane i+1 feeds sb4 lane i)."""
    if not lane_id:
        return None, None
    edge, index = lane_id.rsplit('_', 1)
    index = int(index)
    if edge in ('sb4', 'sb5', ':n4_0', ':n5_0'):
        index += 1
    if edge in ('mlk_on', ':n2_5'):
        index = -1                          # the ramp itself, not beside lane 1
    if edge in ('vernon_off', ':n3_0'):
        index = None
    return edge, index


def position(lane_id, distance, net):
    """x, metres left to n4 along the road, from a car's route distance (to the end of lane 0 in lane 0, else to the
    route's end)."""
    edge, index = lane_of(lane_id)
    if index is None:
        return None
    if index <= 0:
        return distance
    return distance - net['offset']


def edge_x(edge, pos, net):
    """x of a position `pos` along `edge` (lanes beside each other have equal lengths here)."""
    lane = 'mlk_on_0' if edge == 'mlk_on' else (f'{edge}_1' if f'{edge}_1' in net['lengths'] else f'{edge}_0')
    return net['to_n4'][edge] + net['lengths'][lane] - pos


# --------------------------------------------------------------------------- the rebuilt traffic

class Track:
    """Anchors (t, x, v) of one car on the road axis; its position between them by a cubic Hermite in time, after the
    last at constant speed. Which lane it is in is kept apart (`Traffic.spans`)."""

    def __init__(self):
        self.anchors = {}

    def add(self, t, x, v):
        t = round(t, 1)
        if t in self.anchors:
            x0, v0, n = self.anchors[t]
            self.anchors[t] = ((x0 * n + x) / (n + 1), (v0 * n + v) / (n + 1), n + 1)
        else:
            self.anchors[t] = (x, v, 1)

    def freeze(self):
        self.times = sorted(self.anchors)
        self.values = [self.anchors[t][:2] for t in self.times]
        return self

    def state(self, t):
        """(x, v, seconds to the nearest anchor), or None before the first anchor."""
        i = bisect.bisect_left(self.times, t - 1e-9)
        if i < len(self.times) and abs(self.times[i] - t) < 1e-9:
            x, v = self.values[i]
            return x, v, 0.
        if i == 0:
            return None
        if i == len(self.times):
            t0 = self.times[-1]
            x, v = self.values[-1]
            return x - v * (t - t0), v, t - t0
        t0, t1 = self.times[i - 1], self.times[i]
        (x0, v0), (x1, v1) = self.values[i - 1], self.values[i]
        h, s = t1 - t0, (t - t0) / (t1 - t0)
        h00, h10, h01, h11 = 2 * s ** 3 - 3 * s ** 2 + 1, s ** 3 - 2 * s ** 2 + s, -2 * s ** 3 + 3 * s ** 2, s ** 3 - s ** 2
        x = h00 * x0 + h10 * h * -v0 + h01 * x1 + h11 * h * -v1
        dh00, dh10, dh01, dh11 = 6 * s ** 2 - 6 * s, 3 * s ** 2 - 4 * s + 1, -6 * s ** 2 + 6 * s, 3 * s ** 2 - 2 * s
        v = -(dh00 * x0 + dh10 * h * -v0 + dh01 * x1 + dh11 * h * -v1) / h
        return x, max(0., v), min(t - t0, t1 - t)


class Traffic:
    """Every car's track and, per lane (0 = the ramp and the auxiliary lane, 1 = the next lane), when it is there."""

    def __init__(self):
        self.tracks, self.spans = {}, {0: {}, 1: {}}

    def track(self, car):
        return self.tracks.setdefault(car, Track())

    def inside(self, lane, car, t):
        return any(a - 1e-9 <= t <= b + 1e-9 for a, b in self.spans[lane].get(car, ()))

    def freeze(self):
        for tr in self.tracks.values():
            tr.freeze()
        return self

    def copy_without(self, cars):
        out = Traffic()
        out.tracks = {c: tr for c, tr in self.tracks.items() if c not in cars}
        out.spans = {lane: {c: sp for c, sp in spans.items() if c not in cars} for lane, spans in self.spans.items()}
        return out


def load(row, record):
    episode = PM.episode_dir(record)
    net = network(episode)
    raw = [json.loads(x) for x in gzip.open(episode / 'actions.jsonl.gz', 'rt', encoding='utf-8') if x.strip()]
    expert = [json.loads(x) for x in open(episode / 'expert.jsonl', encoding='utf-8') if x.strip()]
    routes = ET.parse(episode / 'routes.rou.xml').getroot()
    departs = {v.get('id'): dict(route=v.get('route'), lane=int(v.get('departLane')), speed=float(v.get('departSpeed')),
                                 pos=float(v.get('departPos'))) for v in routes.iter('vehicle')}
    changes = [dict(id=c.get('id'), t=float(c.get('time')), source=c.get('from'), target=c.get('to'),
                    speed=float(c.get('speed')), pos=float(c.get('pos')))
               for c in ET.parse(episode / 'lanechanges.xml').getroot().iter('change')]
    return dict(row=row, episode=episode, net=net, raw=raw, expert=expert, departs=departs, changes=changes)


def own_states(data):
    """{agent: {tau: dict(x, v, lane, edge, a, corridors)}} for our cars: the record at time t holds the state at
    tau = t - 0.1 (its corridors) and the measured speed at t."""
    speed = {}
    for r in data['raw']:
        for agent, a in r['agents'].items():
            speed[(agent, round(r['time'], 1))] = a['v04_reward_audit']['measured_speed_m_s']
    out = {}
    for r in data['raw']:
        tau = round(r['time'] - DT, 1)
        for agent, a in r['agents'].items():
            own = ((a.get('flow_context') or {}).get('corridors') or {}).get('own') or {}
            v = speed.get((agent, tau))
            if v is None or not own.get('lane_id'):
                continue
            x = position(own['lane_id'], own['route']['distance_m'], data['net'])
            if x is None:
                continue
            edge, index = lane_of(own['lane_id'])
            out.setdefault(agent, {})[tau] = dict(x=x, v=v, lane=index, edge=edge, a=a,
                                                  corridors=a['flow_context']['corridors'])
    return out


def runs(times):
    """Contiguous runs of decision instants as (start, end)."""
    out = []
    for t in sorted(times):
        if out and t - out[-1][1] <= DT + 1e-6:
            out[-1][1] = t
        else:
            out.append([t, t])
    return [tuple(x) for x in out]


def rebuild(data, own):
    """The traffic of lanes 0 and 1: our cars exactly (every decision), SUMO's from anchors."""
    net, traffic = data['net'], Traffic()
    changes = sorted(data['changes'], key=lambda c: c['t'])
    for agent, states in own.items():
        for tau, s in states.items():
            traffic.track(agent).add(tau, s['x'], s['v'])
        for lane in (0, 1):
            here = [t for t, s in states.items() if (s['lane'] == lane or (lane == 0 and s['lane'] == -1))]
            spans = runs(here)
            for c in changes:                                  # both lanes during a change
                if c['id'] == agent and lane in (lane_of(c['source'])[1], lane_of(c['target'])[1]):
                    spans.append((c['t'], c['t'] + CHANGE_S))
            if spans:
                traffic.spans[lane][agent] = spans
    sumo = {v for v in data['departs'] if not v.startswith('agent')}
    for v in sumo:
        d = data['departs'][v]
        lane = d['lane'] if d['route'] == 'main' else 0
        edge = 'sb1' if d['route'] == 'main' else 'mlk_on'
        traffic.track(v).add(0., edge_x(edge, d['pos'], net), d['speed'])
        start, spans = 0., []
        for c in changes:
            if c['id'] != v:
                continue
            (_, src), (edge, dst) = lane_of(c['source']), lane_of(c['target'])
            spans.append((src, start, c['t'] + CHANGE_S))
            traffic.track(v).add(c['t'], edge_x(edge, c['pos'], net), c['speed'])
            start, lane = c['t'], dst
        spans.append((lane, start, HORIZON))
        for ln in (0, 1):
            mine = [(a, b) for (x, a, b) in spans if x == ln or (ln == 0 and x == -1)]
            if mine:
                traffic.spans[ln][v] = mine
    for agent, states in own.items():
        for tau, s in states.items():
            for corridor in s['corridors'].values():
                front = (corridor or {}).get('front')
                if front and front['id'] in sumo and front['bumper_gap_m'] > 0.:
                    traffic.track(front['id']).add(tau, s['x'] - front['bumper_gap_m'] - LENGTH,
                                                   s['v'] + front['relative_speed_m_s'])
    return traffic.freeze()


def neighbours(traffic, lane, t, x, skip=()):
    """The nearest car ahead (front) and behind (rear) in `lane` of a car whose front bumper is at x: dict(id,
    bumper_gap_m, speed, far = seconds from the nearest anchor)."""
    front = rear = None
    for car, tr in traffic.tracks.items():
        if car in skip or not traffic.inside(lane, car, t):
            continue
        s = tr.state(t)
        if s is None:
            continue
        xc, vc, far = s
        if xc <= x:                                    # its front bumper at or ahead of ours
            gap = x - xc - LENGTH
            if front is None or gap < front['bumper_gap_m']:
                front = dict(id=car, bumper_gap_m=gap, speed=vc, far=far)
        else:
            gap = xc - x - LENGTH
            if rear is None or gap < rear['bumper_gap_m']:
                rear = dict(id=car, bumper_gap_m=gap, speed=vc, far=far)
    return front, rear


def lane_check(v, front, rear):
    """v3's lane_change_ok against rebuilt neighbours (an overlapping car fails it)."""
    if (front and front['bumper_gap_m'] <= 0.) or (rear and rear['bumper_gap_m'] <= 0.):
        return False, dict(overlap=True)
    f = r = None
    if front and front['bumper_gap_m'] <= 200.:
        f = dict(id=front['id'], bumper_gap_m=front['bumper_gap_m'], relative_speed_m_s=front['speed'] - v)
    if rear and rear['bumper_gap_m'] <= 200.:
        r = dict(id=rear['id'], bumper_gap_m=rear['bumper_gap_m'], relative_speed_m_s=rear['speed'] - v)
    ok, record = v3.lane_change_ok(v, f, r)
    return ok, record


# --------------------------------------------------------------------------- parity

def parity(data, own, agent, tracks):
    """v3's logged lane-change verdicts against the rebuilt lane 1, on its recorded drive."""
    logged = {round(e['t'], 1): e['safety'] for e in data['expert']
              if e['agent'] == agent and e.get('safety') and e['safety'].get('delta') == 1}
    rows = []
    for tau, s in sorted(own[agent].items()):
        if tau not in logged or s['lane'] != 0 or s['edge'] not in ADJACENT:
            continue
        front, rear = neighbours(tracks, 1, tau, s['x'], skip=(agent,))
        ok, rec = lane_check(s['v'], front, rear)
        rows.append(dict(t=tau, logged=bool(logged[tau]['safe']), rebuilt=bool(ok),
                         far=max([n['far'] for n in (front, rear) if n] or [0.])))
    same = sum(r['logged'] == r['rebuilt'] for r in rows)
    return dict(decisions=len(rows), agree=same, logged_safe=sum(r['logged'] for r in rows),
                rebuilt_safe=sum(r['rebuilt'] for r in rows),
                disagreements=[r for r in rows if r['logged'] != r['rebuilt']][:12])


# --------------------------------------------------------------------------- the replay

def maneuver(tracks, t, x, v, a, skip):
    """The worst response of the next lane's follower over a 3 s change starting now: our car holding its
    acceleration (within 0 and the legal speed), the follower its rebuilt motion (it does not react: the worst case).
    -99 if they would overlap."""
    worst = 0.
    for k in range(1, int(CHANGE_S / DT) + 1):
        tk = round(t + k * DT, 1)
        vk = min(LEGAL, max(0., v + a * k * DT))
        xk = x - (v + vk) / 2. * k * DT
        _, rear = neighbours(tracks, 1, tk, xk, skip=skip)
        if rear is None:
            continue
        if rear['bumper_gap_m'] <= 0.:
            return -99.
        worst = min(worst, v3.background_response(rear['speed'], vk, rear['bumper_gap_m'], max(rear['speed'], vk, 1.)))
    return worst


def drive(data, tracks, agent, t0, x0, v0, a0, mode, dwell, lane0_skip=(), speed=None, keep_behind=False):
    """The open-loop replay of one ramp car from (t0, x0, v0) in lane 0. Returns its trace and the lane change."""
    t, x, v, a = t0, x0, v0, a0
    run, trace, request = 0, [], None
    lane = 0
    # the cars behind ours in its own lane (and on the ramp) would queue behind it: left out of both lanes
    behind = {car for car, tr in tracks.tracks.items() if tracks.inside(0, car, t0) and tr.state(t0)
              and tr.state(t0)[0] > x0}
    skip = (agent,) + tuple(lane0_skip) + tuple(sorted(behind))
    # keep_behind: those cars still change into the next lane where and when they did (the pessimistic case)
    skip1 = (agent,) + tuple(lane0_skip) if keep_behind else skip
    while t < HORIZON - 1e-9:
        front0, _ = neighbours(tracks, 0, t, x, skip=skip)
        front1, rear1 = neighbours(tracks, 1, t, x, skip=skip1)
        if lane == 0:
            ref = front1['speed'] if (front1 and front1['bumper_gap_m'] <= 200.) else LEGAL
            target = speed if mode == 'steady' else min(LEGAL, ref - (0.8 if mode == 'scripted' else 0.))
            leader = front0
        else:
            ref, target, leader = None, LEGAL, front1
        wanted = max(PLAN_BRAKE, v3.free_term(v, target))        # the plan slows gently; leaders and the lane end may not
        if leader and leader['bumper_gap_m'] <= S['idm_range_m']:
            wanted = min(wanted, v3.idm_interaction(v, leader['speed'], max(leader['bumper_gap_m'], .1)))
        if lane == 0 and request is None:
            room = x - S['lane_end_margin_m']
            if room <= v * v / (2. * S['lane_end_start_m_s2']) + v * DT:
                wanted = min(wanted, -v * v / (2. * max(room, .1)))
        a = max(a - S['rate_m_s2'], min(a + S['rate_m_s2'], wanted))
        a = max(-4.5, min(2., a))
        v_next = max(0., v + a * DT)
        if leader:                                     # the environment's following bound
            v_next = min(v_next, max(0., v3.bound_speed(v, leader['speed'], leader['bumper_gap_m'])))
        sample = dict(t=round(t, 1), x=round(x, 2), v=v, a=None if not trace else (v - trace[-1]['v']) / DT,
                      lane=lane, front=None if not leader else dict(
                          id=leader['id'], bumper_gap_m=leader['bumper_gap_m'],
                          relative_speed_m_s=leader['speed'] - v))
        trace.append(sample)
        if lane == 0 and request is None and x > 0.:
            matched = ref is not None and abs(v - ref) <= 2.0
            run = run + 1 if matched else 0
            gate = (run >= 40 or x <= max(150., 15. * v)) if dwell else True
            ok, rec = lane_check(v, front1, rear1)
            worst = maneuver(tracks, t, x, v, a, skip1) if ok else None
            if ok and gate and worst >= -MANEUVER_LIMIT:
                request = dict(t=round(t, 1), x=round(x, 1), v=round(v, 2), ref=ref and round(ref, 2),
                               follower=rear1 and rear1['id'], follower_gap_m=rear1 and round(rear1['bumper_gap_m'], 1),
                               response=rec.get('follower_response'), leader=front1 and front1['id'],
                               projected_worst_follower=round(worst, 3))
                lane = 1
        if request is not None and t >= request['t'] + CHANGE_S - 1e-9 and 'merge' not in request:
            request['merge'] = dict(t=round(t, 1), v=round(v, 2), x=round(x, 1),
                                    lane1_speed=front1 and round(front1['speed'], 2))
        if request is not None and 'merge' in request and t > request['merge']['t'] + 15.:
            break
        if lane == 0 and request is None and x <= 0. and v <= .05 and t > t0 + 5:
            break
        t, x, v = round(t + DT, 1), x - (v + v_next) / 2. * DT, v_next
    # the worst follower response over the change, with the follower holding its rebuilt (recorded) motion
    if request is not None:
        worst = None
        for s in trace:
            if request['t'] <= s['t'] <= request['t'] + CHANGE_S:
                _, rear = neighbours(tracks, 1, s['t'], s['x'], skip=skip1)
                if rear and rear['bumper_gap_m'] > 0:
                    r = v3.background_response(rear['speed'], s['v'], rear['bumper_gap_m'],
                                               max(rear['speed'], s['v'], 1.))
                    worst = r if worst is None else min(worst, r)
                elif rear:
                    worst = -99.
        request['worst_follower_response'] = worst
    return trace, request


def movement(trace, request):
    """M1-M4 on a replayed trace up to merge completion."""
    end = request['merge']['t'] if request and 'merge' in request else trace[-1]['t']
    samples = [s for s in trace if s['t'] <= end + 1e-9]
    return M.car_checks(samples, bool(request and 'merge' in request))


def recorded(data, own, agent):
    """v3's recorded drive from its first decision in the auxiliary lane: request, merge, movement."""
    states = own[agent]
    entry = min(t for t, s in states.items() if s['lane'] == 0 and s['edge'] in ADJACENT)
    request = next((t for t, s in sorted(states.items()) if t >= entry and s['a'].get('lane_request')), None)
    merge = next((t for t, s in sorted(states.items()) if s['a'].get('merge_completed')), None)
    samples = []
    for t, s in sorted(states.items()):
        if t < entry or (merge is not None and t > merge):
            continue
        samples.append(dict(t=t, v=s['v'], a=s['a'].get('realized_acceleration'), front=s['corridors']['own'].get('front')))
    checks = M.car_checks(samples, merge is not None)
    req_state = states.get(request) if request is not None else None
    return dict(entry=dict(t=entry, x=round(states[entry]['x'], 1), v=round(states[entry]['v'], 2)),
                request=None if request is None else dict(t=request, x=round(req_state['x'], 1), v=round(req_state['v'], 2)),
                merge=None if merge is None else dict(t=merge, v=round(states[merge]['v'], 2)),
                min_speed=round(min(s['v'] for s in samples), 2), checks=checks)


def lane1_cars(traffic, t0, t1):
    """The cars in lane 1 while the ramp cars are in the auxiliary lane, with the time each passes x = 0 (n4)."""
    out = []
    for car, tr in traffic.tracks.items():
        inside = [t / 10. for t in range(int(t0 * 10), int(t1 * 10) + 1) if traffic.inside(1, car, t / 10.)]
        if not inside:
            continue
        passing, t = None, inside[0]
        while t <= t1 + 30:
            s = tr.state(t)
            if s and s[0] <= 0.:
                passing = round(t, 1)
                break
            t = round(t + DT, 1)
        speeds = [tr.state(t)[1] for t in inside if tr.state(t)]
        out.append(dict(id=car, driver='ours' if car.startswith('agent') else 'SUMO', passes_n4=passing,
                        in_lane_1=[round(inside[0], 1), round(inside[-1], 1)],
                        speed_m_s=round(sum(speeds) / len(speeds), 1) if speeds else None))
    return sorted(out, key=lambda c: (c['passes_n4'] is None, c['passes_n4'] or 0))


def joined(traffic, agent, trace, request):
    """`traffic` with a replayed car added: lane 0 until its change ends, lane 1 from the request on."""
    tr = Track()
    for s in trace:
        tr.add(s['t'], s['x'], s['v'])
    traffic.tracks[agent] = tr.freeze()
    end = trace[-1]['t']
    if request is None:
        traffic.spans[0][agent] = [(trace[0]['t'], end)]
        traffic.spans[1].pop(agent, None)
    else:
        traffic.spans[0][agent] = [(trace[0]['t'], request['t'] + CHANGE_S)]
        traffic.spans[1][agent] = [(request['t'], end + 30.)]
    return traffic


def row_result(job):
    PM.below_normal()
    row, record = job
    data = load(row, record)
    own = own_states(data)
    ramp = [a for a, st in own.items() if any(s['lane'] == 0 and s['edge'] in ADJACENT for s in st.values())]
    ramp = sorted(ramp, key=lambda a: own[a][min(own[a])]['x'])                    # nearest the junction first
    traffic = rebuild(data, own)
    out = dict(row=row, seed=record['fields']['seed'], passed_recorded=record['passed'],
               failures_recorded=record['failures'], ramp_cars=ramp, cars={})
    for agent in ramp:
        rec = recorded(data, own, agent)
        if rec['request']:                    # the same maneuver check on v3's own change (the traffic as recorded)
            st = own[agent][rec['request']['t']]
            rec['request']['projected_worst_follower'] = round(maneuver(
                traffic, rec['request']['t'], st['x'], st['v'], st['a'].get('realized_acceleration') or 0., (agent,)), 3)
        out['cars'][agent] = dict(recorded=rec, parity=parity(data, own, agent, traffic))
    for mode, dwell in (('scripted', True), ('scripted', False), ('match', True), ('steady10', True)):
        live = traffic.copy_without(ramp)
        for agent in ramp:
            e = out['cars'][agent]['recorded']['entry']
            st = own[agent][e['t']]
            trace, request = drive(data, live, agent, e['t'], st['x'], st['v'],
                                   st['a'].get('realized_acceleration') or 0., 'steady' if mode == 'steady10' else mode,
                                   dwell, speed=10. if mode == 'steady10' else None)
            upto = [s for s in trace if not (request and 'merge' in request) or s['t'] <= request['merge']['t']]
            out['cars'][agent][f'{mode}{"" if dwell else "_no_dwell"}'] = dict(
                request=request, checks=movement(trace, request), min_speed=round(min(s['v'] for s in upto), 2),
                trace=[dict(t=s['t'], x=s['x'], v=round(s['v'], 3), lane=s['lane']) for s in upto[::5]])
            live = joined(live, agent, trace, request)
    lead = ramp[0]                       # the steady family: the first ramp car, the others left out
    e = out['cars'][lead]['recorded']['entry']
    st = own[lead][e['t']]
    family = []
    for dwell, keep in ((True, False), (False, False), (True, True)):
        for u in range(3, 19):
            trace, request = drive(data, traffic.copy_without(ramp), lead, e['t'], st['x'], st['v'],
                                   st['a'].get('realized_acceleration') or 0., 'steady', dwell, speed=float(u),
                                   keep_behind=keep)
            checks = movement(trace, request)
            merge = (request or {}).get('merge')
            family.append(dict(speed=u, dwell=dwell, keep_behind=keep, request_t=(request or {}).get('t'), request_v=(request or {}).get('v'),
                               request_x=(request or {}).get('x'), merge_t=merge and merge['t'], merge_v=merge and merge['v'],
                               lane1_speed=merge and merge['lane1_speed'],
                               worst_follower=(request or {}).get('worst_follower_response'),
                               m1=checks['m1_brake_run'], m2=checks['m2_crawl_s'], m4=checks['m4_reversals'],
                               fails=checks['fails']))
    out['steady'] = dict(agent=lead, plans=family)
    first = min(c['recorded']['entry']['t'] for c in out['cars'].values())
    last = max((c['recorded']['merge'] or {}).get('t', HORIZON) for c in out['cars'].values())
    out['lane1'] = lane1_cars(traffic, first, last)
    return out


def main(root=ROOT):
    PM.below_normal()
    recs = PM.records(root)
    jobs = [(row, recs[row]) for row in ROWS]
    assert all(recs[r]['fields']['case'] == CASE for r in ROWS)
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(max_workers=len(jobs)) as pool:
        results = list(pool.map(row_result, jobs))
    out = root / OUT
    out.mkdir(parents=True, exist_ok=True)
    with gzip.open(out / 'i110.json.gz', 'wt', encoding='utf-8') as handle:
        json.dump(dict(schema=SCHEMA, label=LABEL, rows=results), handle, sort_keys=True, default=str)
    return results


if __name__ == '__main__':
    for e in main():
        print('== row', e['row'], 'seed', e['seed'], 'recorded pass', e['passed_recorded'], e['ramp_cars'])
        print('   lane 1:', [(c['id'], c['passes_n4'], c['speed_m_s']) for c in e['lane1']])
        for agent, c in e['cars'].items():
            r = c['recorded']
            p = c['parity']
            print(f"   {agent} parity {p['agree']}/{p['decisions']} (logged safe {p['logged_safe']}, rebuilt {p['rebuilt_safe']})")
            print(f"     v3 recorded: entry {r['entry']} request {r['request']} merge {r['merge']} min {r['min_speed']} "
                  f"M1 {r['checks']['m1_brake_run']} M2 {r['checks']['m2_crawl_s']} M4 {r['checks']['m4_reversals']}")
            for k in ('scripted', 'scripted_no_dwell', 'match'):
                x = c[k]
                q = x['request'] or {}
                print(f"     {k}: request t {q.get('t')} x {q.get('x')} v {q.get('v')} follower {q.get('follower')} "
                      f"gap {q.get('follower_gap_m')} worst {q.get('worst_follower_response') and round(q['worst_follower_response'], 2)} "
                      f"merge {q.get('merge')} min {x['min_speed']} M1 {x['checks']['m1_brake_run']} "
                      f"M2 {x['checks']['m2_crawl_s']} M4 {x['checks']['m4_reversals']}")

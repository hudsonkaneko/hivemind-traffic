"""Following on the link: a hivemind car behind a hivemind car takes its leader's acceleration and corrects the gap
(December 12, 2026).

The user: "why is hard breaking increase when it should all just be based off the lead driver?" With the short time
gap alone (traffic/sumo_follow.py) the car still drives on SUMO's IDM, which reacts to the gap and the speed
difference and knows nothing of what the leader is doing. At 0.4 s it brakes harder than its leader did and the line
passes that back: 92% of the hard-braking steps of the tight arm (traffic/sumo_brake_probe.py).

Here the follower's acceleration each step is
    a = a_leader + k_gap * (gap - (min_gap + tau * v)) + k_speed * (v_leader - v)
with a_leader what the leader did in the last step (the link's message, 0.1 s old), limited to the car's own
acceleration and to full braking, and its speed to the lane's limit for this car. It is sent as a speed for one step.

When it applies: the car's time gap has been brought to the short gap by close following (its tau is under
`armed_tau_s`), its leader is a hivemind car on the same road, within `engage_s` seconds of gap, and both move.
While it applies, SUMO's own leader-following check is off for the car (otherwise the IDM overrides every command
that brakes less than it would) and its braking is not held to the comfortable value. Everything else stays on.
The car is handed back to SUMO the step any of this stops holding, and at once when the gap falls under
`floor_s` seconds or `floor_m` metres: SUMO then brakes for the gap by itself.

Stack after close following: UniformAV+traffic.sumo_follow:TightFollow+traffic.sumo_link:LinkFollow+...
`LinkFollowSilent` counts and commands nothing. Layer interface: Class(env, legs, seed), tick(), counts, release().
"""
from __future__ import annotations

import json
import os
from collections import defaultdict, deque

DT = .1
SAFE_SPEED_BIT, MAX_DECEL_BIT = 1, 4
WANTS = {1: 1 << 1, -1: 1 << 2}          # SUMO lane-change state: wants left, wants right
STRATEGIC = 1 << 3                       # ... because its route needs the lane
SETTINGS = dict(
    armed_tau_s=1.0,     # close following has brought the car's time gap under this
    engage_s=1.5,        # the leader is at most this many seconds of gap ahead ...
    engage_m=45.,        # ... and this many metres
    k_gap=1.0,           # 1/s^2 per metre of gap error
    k_speed=0.3,         # 1/s per m/s of speed difference
    ff_s=0.4,            # the leader's acceleration is smoothed over this many seconds (the time gap: with it a
    #                      line of 8 passes a 6 m/s^2 stop back as 6.1 ... 5.6; without, as 6.2 ... 7.9)
    floor_s=0.15, floor_m=1.5,   # under this gap the car is SUMO's again
    min_speed=2.,        # both cars at least this fast (queues are SUMO's)
    join_dv=3.,          # the car takes the link only while it closes on its leader slower than this (m/s): a
    #                      fast approach is SUMO's to brake for (the first version took over at 14 m/s of closing
    #                      speed and 43 m, sped up for the gap, and hit the leader: 60 collisions in 13 minutes)
    stop_m=2.,           # ... and never lets the gap it would need to stop the closing fall under this
    full_brake=9.,
    look_m=60.,
    gap_brake=9.,        # the gap correction alone brakes no harder than this (v01: unlimited; a car that cut in at
    #                      5 m made its new follower brake at 7 m/s^2 for the gap with nothing closing)
    slow_keep_dv=99.,    # under `min_speed` a linked car that still closes faster than this stays linked until it
    #                      does not (v01 handed it to SUMO at once: the one collision of the first run was at 4.9
    #                      on 2.5 m/s, just as the leader fell under `min_speed`; not reproduced, so a likely cause)
    keep_brake=1.5,
    no_changes=False,    # a linked car changes no lane: SUMO checks a lane change against the speed its own model
    #                      would drive next, and a linked car is not on that model (v4-dense-fix, 2,000 cars: 5 of 6
    #                      collisions were a linked car, being accelerated, changing to 0.3-2 m behind a slow car).
    #                      A car whose route needs a lane is handed back first (`yield_changes`) and changes as
    #                      SUMO's car; a linked car does not overtake.
    floor_keep=False,    # under the floor a linked car that still closes stays linked and brakes for it at up to
    #                      full braking (v4-dense, 2,000 cars, seed 2, 103.3 s: a linked car changed lane to 4 m
    #                      behind a near-standing car, was handed to SUMO at the floor, and SUMO, braking for it
    #                      from 3.8 m/s, ran into it: the one collision of 9 cells)
    yield_changes=False,  # a car whose route needs another lane is SUMO's until it has changed (a commanded speed
    #                      keeps SUMO's lane-change model from adjusting the car to a hole)
)


class LinkFollow:
    name = 'sumo-link-follow-v01'
    act = True

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.speed = {}                  # car -> its speed one step ago
        self.held = {}                   # car -> its speed mode before
        self.lane_mode = {}              # car -> its lane-change mode before (`no_changes`)
        self.car = {}                    # car -> dict(min_gap, accel)
        self.limit = {}                  # car -> (allowed speed, step it was read)
        self.ff = {}                     # car -> the smoothed acceleration of its leader
        self.trace_to = os.environ.get('LINK_TRACE')      # a file: the last 4 s of every hivemind car in a collision
        self.trace = defaultdict(lambda: deque(maxlen=40))
        self.counts = defaultdict(int)
        self.steps = 0

    def _let_go(self, car, why):
        self._note(car, self.steps, 'sumo:' + why, v=round(self.speed.get(car, -1.), 2), was_held=car in self.held)
        mode = self.held.pop(car, None)
        if mode is None:
            return
        try:
            self.v.setSpeed(car, -1)
            self.v.setSpeedMode(car, mode)
        except Exception:
            pass
        lanes = self.lane_mode.pop(car, None)
        if lanes is not None:
            try:
                self.v.setLaneChangeMode(car, lanes)
            except Exception:
                pass
        self.counts[f'let_go_{why}'] += 1

    def _note(self, car, step, what, **more):
        if self.trace_to:
            self.trace[car].append(dict(t=round(step * DT, 1), what=what, **more))

    def _dump(self, step):
        try:
            hits = self.env.conn.simulation.getCollisions()
        except Exception:
            return
        for hit in hits:
            with open(self.trace_to, 'a', encoding='utf-8') as f:
                f.write(json.dumps(dict(t=round(step * DT, 1), collider=hit.collider, victim=hit.victim, lane=hit.lane,
                                        type=hit.type, collider_trace=list(self.trace.get(hit.collider, ())),
                                        victim_trace=list(self.trace.get(hit.victim, ())))) + '\n')

    def tick(self):
        s, c, states = self.s, self.counts, self.env.states
        if self.trace_to:
            self._dump(self.steps)
        step = self.steps
        self.steps += 1
        before, now = self.speed, {car: st['speed'] for car, st in states.items()}
        self.speed = now
        for car in self.hive:
            st = states.get(car)
            if st is None:
                self.held.pop(car, None)
                self.lane_mode.pop(car, None)
                continue
            v = st['speed']
            try:
                lead = self.v.getLeader(car, s['look_m'])
                if not lead or lead[0] not in self.hive or lead[0] not in states:
                    self._let_go(car, 'leader')
                    continue
                if self.v.getTau(car) > s['armed_tau_s']:
                    self._let_go(car, 'gap_not_short')
                    continue
                info = self.car.get(car)
                if info is None:
                    info = self.car[car] = dict(min_gap=self.v.getMinGap(car), accel=self.v.getAccel(car))
                tau = self.v.getTau(car)
            except Exception:
                self._let_go(car, 'error')
                continue
            other = states[lead[0]]
            gap = lead[1] + info['min_gap']               # bumper to bumper
            v_lead = other['speed']
            same_road = st['lane_id'].rpartition('_')[0] == other['lane_id'].rpartition('_')[0]
            if not same_road or st['lane_id'].startswith(':'):
                self._let_go(car, 'junction')
                continue
            # a linked car that must brake for its leader now (more than `keep_brake`) is not handed over mid-braking
            hazard = (s['floor_keep'] and car in self.held and v > v_lead
                      and (v - v_lead) ** 2 / (2. * max(gap - s['stop_m'], .1)) > s['keep_brake'])
            if hazard:
                c['kept_while_braking_steps'] += 1
            if min(v, v_lead) < s['min_speed'] and not hazard and not (car in self.held
                                                                        and v - v_lead > s['slow_keep_dv']):
                self._let_go(car, 'slow')
                continue
            if gap > max(s['engage_s'] * v, 0.) or gap > s['engage_m']:
                self._let_go(car, 'far')
                continue
            if (gap < s['floor_m'] or gap < s['floor_s'] * v) and not (s['floor_keep'] and car in self.held
                                                                        and v > v_lead) and not hazard:
                self._let_go(car, 'floor')
                c['floor_steps'] += 1
                continue
            if car not in self.held and v - v_lead > s['join_dv']:
                c['fast_approach_steps'] += 1
                self._note(car, step, 'sumo:fast_approach', v=round(v, 2), gap=round(gap, 2), v_lead=round(v_lead, 2))
                continue
            if s['yield_changes']:
                try:
                    need = STRATEGIC
                    wants = any(self.v.getLaneChangeState(car, side)[0] & (WANTS[side] | need)
                                == (WANTS[side] | need) for side in (1, -1))
                except Exception:
                    wants = False
                if wants and not hazard:
                    c['wants_lane_steps'] += 1
                    self._let_go(car, 'wants_lane')
                    continue
            c['linked_car_steps'] += 1
            if not self.act:
                continue
            a_lead = (v_lead - before[lead[0]]) / DT if lead[0] in before else 0.
            if s['ff_s'] > 0.:
                was = self.ff.get(car, 0.) if car in self.held else 0.
                a_lead = self.ff[car] = was + min(1., DT / s['ff_s']) * (a_lead - was)
            a = (a_lead + max(-s['gap_brake'], s['k_gap'] * (gap - (info['min_gap'] + tau * v)))
                 + s['k_speed'] * (v_lead - v))
            if v > v_lead:                                # the braking that stops the closing `stop_m` short
                raw = (v_lead - before[lead[0]]) / DT if lead[0] in before else 0.
                need = min(0., raw) - (v - v_lead) ** 2 / (2. * max(gap - s['stop_m'], .1))
                if need < a:
                    a = need
                    c['closing_brake_steps'] += 1
            a = max(-s['full_brake'], min(info['accel'], a))
            limit = self.limit.get(car)
            if limit is None or step - limit[1] >= 10:
                try:
                    limit = self.limit[car] = (self.v.getAllowedSpeed(car), step)
                except Exception:
                    limit = (v, step)
            target = max(0., min(limit[0], v + a * DT))
            try:
                if car not in self.held:
                    mode = self.v.getSpeedMode(car)
                    self.held[car] = mode
                    self.v.setSpeedMode(car, mode & ~SAFE_SPEED_BIT & ~MAX_DECEL_BIT)
                    if s['no_changes']:
                        self.lane_mode[car] = self.v.getLaneChangeMode(car)
                        self.v.setLaneChangeMode(car, 0)
                    c['engaged'] += 1
                self.v.setSpeed(car, target)
                self._note(car, step, 'link', lead=lead[0], gap=round(gap, 2), v=round(v, 2), v_lead=round(v_lead, 2),
                           a=round(a, 2), target=round(target, 2), lane=st['lane_id'])
            except Exception:
                self._let_go(car, 'error')

    def release(self):
        for car in list(self.held):
            self._let_go(car, 'release')


class LinkFollowSilent(LinkFollow):
    name = 'sumo-link-follow-v01-silent'
    act = False


class LinkFollowV2(LinkFollow):
    """v02 (December 13): the gap correction brakes at most comfortably, and a car whose route needs another lane
    is handed back to SUMO until it has changed."""
    name = 'sumo-link-follow-v02'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(dict(gap_brake=2., yield_changes=True, slow_keep_dv=.5, floor_keep=True, no_changes=True), **(settings or {})))


class LinkBrake:
    """The layer between the link and SUMO's driver (December 13, 2026). The user: "is it possible to maybe have like
    another layer thats kinda inbetween the link handoff and the base sumo driver? that has like medium braking range
    and reactions?"

    Every collision of `LinkFollow` came where the controller had SUMO's safe-speed check off and the pairing broke
    (a lane change, a hand-over, a cut-in). Here the check is never off and nothing is handed over: the car drives on
    SUMO's own model (close following's short time gap), and the link can only make it brake EARLIER. Each step, for
    a hivemind car behind a hivemind car on the same road within `engage_s` / `engage_m`:
        need = min(0, a_leader) - (v - v_leader)^2 / (2 (gap - stop_m))      (the second term only while closing)
    with a_leader what the leader did in the last step (the link's message). If `need` is under `-act_brake` the car
    is sent the speed v + need * dt for this step, limited to `full_brake`; SUMO still takes the lower of that and
    its own safe speed. Otherwise the car is SUMO's alone. The link never speeds a car up, so SUMO's lane-change and
    following checks hold as for any car.

    Stack after close following: UniformAV+traffic.sumo_follow:TightFollow+...+traffic.sumo_link:LinkBrake.
    `LinkBrakeSilent` counts and commands nothing."""
    name = 'sumo-link-brake-v01'
    act = True
    # stop_m is beyond the car's minimum gap (2.5 m). Under min_speed the car is SUMO's alone: in a crawling queue the
    # gaps are a metre or two and the closing term asked for 5 m/s^2 at 1 m/s of closing (first smoke test: hard
    # braking up by half).
    SETTINGS = dict(engage_s=1.5, engage_m=45., look_m=60., stop_m=0., least_m=1.5, act_brake=0.8, full_brake=9.,
                    min_speed=5.)

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(self.SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.speed = {}
        self.held = {}                   # car -> its speed mode before
        self.counts = defaultdict(int)

    def _free(self, car):
        mode = self.held.pop(car, None)
        if mode is None:
            return
        try:
            self.v.setSpeed(car, -1)
            self.v.setSpeedMode(car, mode)
        except Exception:
            pass

    depth = 1                            # how many cars ahead in its line a car hears (1: its leader only)

    def tick(self):
        s, c, states = self.s, self.counts, self.env.states
        before, now = self.speed, {car: st['speed'] for car, st in states.items()}
        self.speed = now
        link = {}                        # car -> (its hivemind leader in range, gap, the leader's speed)
        for car in self.hive:
            st = states.get(car)
            if st is None:
                self.held.pop(car, None)
                continue
            v = st['speed']
            try:
                lead = self.v.getLeader(car, s['look_m']) if v > s['min_speed'] else None
            except Exception:
                lead = None
            if lead and lead[0] in self.hive and lead[0] in states and lead[0] in before:
                other = states[lead[0]]
                same_road = st['lane_id'].rpartition('_')[0] == other['lane_id'].rpartition('_')[0]
                gap = max(lead[1], 0.)                       # beyond the car's minimum gap
                if same_road and gap <= min(s['engage_m'], s['engage_s'] * v):
                    link[car] = (lead[0], gap, other['speed'])
        for car in self.hive:
            st = states.get(car)
            if st is None:
                continue
            v = st['speed']
            need = 0.
            if car in link:
                c['linked_car_steps'] += 1
                lead, gap, v_lead = link[car]
                need = min(0., (v_lead - before[lead]) / DT)
                at, n = lead, 1
                while n < self.depth and at in link:         # the cars further ahead in the line: the strongest
                    at, n = link[at][0], n + 1               # braking any of them did in the last step
                    heard = (now[at] - before[at]) / DT if at in before and at in now else 0.
                    if heard < need:
                        need = heard
                        c['heard_from_further_ahead_steps'] += 1
                if v > v_lead:
                    need -= (v - v_lead) ** 2 / (2. * max(gap - s['stop_m'], s['least_m']))
            if need >= -s['act_brake']:
                self._free(car)
                continue
            c['brake_steps'] += 1
            if need < -3.:
                c['brake_steps_over_3'] += 1
            if not self.act:
                continue
            try:
                if car not in self.held:
                    mode = self.v.getSpeedMode(car)
                    self.held[car] = mode
                    self.v.setSpeedMode(car, mode & ~MAX_DECEL_BIT)      # the safe-speed check stays on
                    c['engaged'] += 1
                self.v.setSpeed(car, max(0., v + max(need, -s['full_brake']) * DT))
            except Exception:
                self._free(car)

    def release(self):
        for car in list(self.held):
            self._free(car)


class LinkBrakeSilent(LinkBrake):
    name = 'sumo-link-brake-v01-silent'
    act = False


class LinkBroadcast(LinkBrake):
    """The whole line hears braking at once (December 13, 2026). The user: "i feel like the link should tell all
    vehicles when someone is accelerating or braking. thats the whole point of hivemind". As `LinkBrake`, but a car
    takes the strongest braking that any of the `depth` hivemind cars ahead of it in its line did in the last step,
    not only its own leader's. SUMO's checks stay on; the link still only brakes earlier.

    Acceleration is not shared here: with SUMO's safe-speed check on, a commanded speed above what SUMO's model
    would drive is cut back to the model's, so sharing acceleration cannot make a car pull away sooner (and the
    launch-matching test of December 12 found no gain from it: 1,670 against 1,750 goals)."""
    name = 'sumo-link-broadcast-v01'
    depth = 8


class LinkBrakeSmooth(LinkBrake):
    """LinkBrake + a slow close-up (December 14, 2026; the user: "why arent they able to just be very close and mimick
    the braking pressure and magnitude of the leader?"). The trace showed waves start where a hivemind car is still
    closing on its hivemind leader (~2.5 m/s at ~10 m) when that leader brakes: copying the leader's braking is then
    not enough. Here a linked car may close on its leader only as fast as it could stop closing at `close_brake`
    (1 m/s^2) before reaching the tight gap: speed cap = v_leader + sqrt(2 * close_brake * (gap - tau * v_leader)).
    Above the cap the car is sent v - `ease` * dt (gentle), never a speed above its own. Safe-speed check stays on."""
    name = 'sumo-link-brake-smooth-v01'
    SETTINGS = dict(LinkBrake.SETTINGS, close_brake=1., ease=1.5, cap_min_speed=3., tight_tau=.4)

    def tick(self):
        real, sent = self.v, {}

        class _Rec:                      # remember what LinkBrake sends this step, so the cap only ever goes lower
            def __getattr__(_, k): return getattr(real, k)
            def setSpeed(_, car, x):
                if x >= 0: sent[car] = x
                real.setSpeed(car, x)
        self.v = _Rec()
        try:
            super().tick()
        finally:
            self.v = real
        if not self.act:
            return
        s, c, states = self.s, self.counts, self.env.states
        for car in self.hive:
            st = states.get(car)
            if st is None:
                continue
            v = st['speed']
            if v < s['cap_min_speed']:
                continue
            try:
                lead = self.v.getLeader(car, s['look_m'])
            except Exception:
                continue
            if not lead or lead[0] not in self.hive or lead[0] not in states:
                continue
            other = states[lead[0]]
            if st['lane_id'].rpartition('_')[0] != other['lane_id'].rpartition('_')[0]:
                continue
            gap, v_lead = max(lead[1], 0.), other['speed']
            if gap > min(s['engage_m'], 3. * v + 5.) or v <= v_lead:
                continue
            cap = v_lead + (2. * s['close_brake'] * max(gap - s['tight_tau'] * v_lead, 0.)) ** .5
            if v <= cap:
                continue
            want = max(cap, v - s['ease'] * DT)
            if car in sent and sent[car] <= want:
                continue
            try:
                if car not in self.held:
                    mode = self.v.getSpeedMode(car)
                    self.held[car] = mode
                    self.v.setSpeedMode(car, mode & ~MAX_DECEL_BIT)
                    c['engaged'] += 1
                self.v.setSpeed(car, max(0., want))
                c['close_cap_steps'] += 1
            except Exception:
                self._free(car)

"""Launch matching on SUMO's driver: a hivemind car pulls away with the car ahead instead of after it
(December 12, 2026).

The user, watching close following at the lane drop: "it looks like the hivemind cars still lag behind others when
they accelerate ... the leader should be able to communicate that it's accelerating at x speed then the others can
match it".

Why SUMO's car lags: its car-following (IDM) accelerates only as the gap ahead opens. From a standing queue each car
waits for the one ahead to move away, so the start travels back through the queue car by car. A car that knows what
the car ahead is doing can start with it.

The layer. A hivemind car at low speed (under `until_m_s`) close behind a hivemind car (within `near_m`, same normal
lane, not in the last `end_m` of the lane) that is pulling away is steered by this rule instead of SUMO's following:

    speed = (speed of the car ahead, as known) + k_gap x (gap - wanted gap),   wanted gap = minGap + gap_s x speed

limited to the car's own acceleration and comfortable braking, and never above a bound that keeps it able to stop
behind the car ahead (`stop_m_s2`). For those steps SUMO's safe-speed bit is off for this one car (otherwise SUMO
caps the command at its own following speed and nothing changes); junction right-of-way stays on. The car is handed
back to SUMO at once when the gap gets short (`bail_s`), the leader changes, brakes, or is no longer a hivemind car
in the same lane, near the lane's end, or above `until_m_s`.

"As known" is the point of the experiment:
  LaunchMatch   the leader's speed arrives over the link, `link_s` (0.1 s) old.
  LaunchSense   the control: the same rule on what the car's own sensors give, `sense_s` (0.5 s) old. No link.
If LaunchMatch does no better than LaunchSense, the gain (if any) is the rule, not the communication.

Stack after close following: UniformAV+traffic.sumo_follow:CloseFollow+traffic.sumo_launch:LaunchMatch.
Layer interface: Class(env, legs, seed), tick(), counts, release().
"""
from __future__ import annotations

import math
from collections import defaultdict, deque

DT = .1
SAFE_SPEED_BIT, MAX_DECEL_BIT = 0b1, 0b100
SETTINGS = dict(
    decide_s=0.3,        # how often cars not yet matched are looked at
    until_m_s=15.,       # the launch ends at this speed (34 mph): above it close following does the work
    start_m_s=8.,        # ...and starts only for a car slower than this
    near_m=20.,          # the car ahead is this near (bumper gap)
    lead_accel_m_s2=.3,  # ...and pulling away: gaining at least this, or already this much faster (lead_dv_m_s)
    lead_dv_m_s=.5,
    end_m=25.,           # not in the last metres of a lane (junction ahead: SUMO's own rules decide there)
    gap_s=0.8,           # the wanted time gap (close following's)
    k_gap=0.4,           # 1/s: how strongly a gap error moves the speed
    stop_m_s2=3.0,       # it must always be able to stop behind the car ahead braking at its hardest, at this rate
    lead_brake_m_s2=9.0,
    bail_s=0.35,         # gap under minGap + this x speed: back to SUMO at once
    link_s=0.1, sense_s=0.5,
)


class LaunchMatch:
    name = 'sumo-launch-v01-link'
    comm = True
    linked = True

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.lag = max(1, int(round((self.s['link_s'] if self.linked else self.s['sense_s']) / DT)))
        self.past = deque(maxlen=self.lag + 1)      # speeds of every car, one dict per step
        self.steps = 0
        self.on = {}                                # car -> dict(lead, mode, accel, decel, min_gap)
        self.counts = defaultdict(int)

    # -- helpers ----------------------------------------------------------------------------------------------------
    def _known(self, lead, now):
        """The leader's speed as this car knows it: `lag` steps old."""
        old = self.past[0] if len(self.past) > self.lag else None
        return now if old is None else old.get(lead, now)

    def _room(self, st):
        try:
            return self.env.graph.lanes[st['lane_id']]['length'] - st['lane_position']
        except Exception:
            return 0.

    def _stop(self, car, why):
        r = self.on.pop(car, None)
        if r is None:
            return
        try:
            self.v.setSpeed(car, -1)
            self.v.setSpeedMode(car, r['mode'])
        except Exception:
            pass
        self.counts[f'ended_{why}'] += 1

    def _look(self, states):
        s = self.s
        for car in self.hive:
            if car in self.on:
                continue
            st = states.get(car)
            if st is None or st['speed'] >= s['start_m_s'] or st['lane_id'].startswith(':') \
                    or self._room(st) < s['end_m']:
                continue
            if (self.env.__dict__.get('speed_claims') or {}).get(car):
                continue
            try:
                lead = self.v.getLeader(car, s['near_m'] + 5.)
            except Exception:
                continue
            if not lead or lead[0] not in self.hive or lead[1] > s['near_m']:
                continue
            ls = states.get(lead[0])
            if ls is None or ls['lane_id'] != st['lane_id']:
                continue
            known = self._known(lead[0], ls['speed'])
            older = self.past[0].get(lead[0], known) if self.past else known
            gaining = (ls['speed'] - older) / max(DT, (len(self.past) - 1) * DT) if len(self.past) > 1 else 0.
            if not (gaining >= s['lead_accel_m_s2'] or known - st['speed'] >= s['lead_dv_m_s']):
                continue
            self.counts['looked_ok'] += 1
            if not self.comm:
                continue
            try:
                mode = self.v.getSpeedMode(car)
                self.on[car] = dict(lead=lead[0], mode=mode, accel=self.v.getAccel(car),
                                    decel=self.v.getDecel(car), min_gap=self.v.getMinGap(car))
                self.v.setSpeedMode(car, mode & ~SAFE_SPEED_BIT & ~MAX_DECEL_BIT)
            except Exception:
                self.on.pop(car, None)
                continue
            self.counts['launches'] += 1

    def _steer(self, states):
        s = self.s
        for car, r in list(self.on.items()):
            st = states.get(car)
            if st is None:
                self.on.pop(car, None)
                continue
            if st['speed'] >= s['until_m_s']:
                self._stop(car, 'fast')
                continue
            if st['lane_id'].startswith(':') or self._room(st) < s['end_m']:
                self._stop(car, 'lane_end')
                continue
            try:
                lead = self.v.getLeader(car, s['near_m'] + 30.)
            except Exception:
                lead = None
            ls = states.get(r['lead'])
            if not lead or lead[0] != r['lead'] or ls is None or ls['lane_id'] != st['lane_id']:
                self._stop(car, 'leader_changed')
                continue
            gap, v = lead[1], st['speed']                 # getLeader's gap leaves minGap out
            if gap < s['bail_s'] * v:
                self._stop(car, 'gap_short')
                continue
            known = self._known(r['lead'], ls['speed'])
            if known < v - 1.0 and gap < s['gap_s'] * v:  # the car ahead is slowing and near: SUMO's following
                self._stop(car, 'leader_slows')
                continue
            want = known + s['k_gap'] * (gap - s['gap_s'] * v)
            # able to stop behind the car ahead if it brakes at its hardest from the speed known
            bound = math.sqrt(max(0., 2. * s['stop_m_s2'] * (gap + known * known / (2. * s['lead_brake_m_s2']))))
            cmd = min(want, bound, v + r['accel'] * DT, st.get('allowed_speed', want))
            cmd = max(cmd, v - r['decel'] * DT, 0.)
            try:
                self.v.setSpeed(car, cmd)
            except Exception:
                self._stop(car, 'error')
                continue
            self.counts['steps'] += 1

    def tick(self):
        states = self.env.states
        self.past.append({car: st['speed'] for car, st in states.items()})
        if self.steps % self.every == 0:
            self._look(states)
        if self.on:
            self._steer(states)
        self.steps += 1

    def release(self):
        for car in list(self.on):
            self._stop(car, 'released')


class LaunchSense(LaunchMatch):
    """The control: the same rule on the car's own sensing of the car ahead (0.5 s old), no link."""
    name = 'sumo-launch-v01-sensors'
    linked = False


class LaunchSilent(LaunchMatch):
    """Changes nothing; counts the launches there would have been."""
    name = 'sumo-launch-v01-silent'
    comm = False

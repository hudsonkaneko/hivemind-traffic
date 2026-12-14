"""Room for a regular car that wants into a line of linked cars (December 12, 2026).

The user: "if a regular car wants to merge into like a linked lane, do they make space fo rit?" At a 0.3 to 0.5 s time
gap a human car cannot fit between two hivemind cars. A regular car has no link, so what the hivemind car acts on is
what it could see: the car beside it indicating. Here that is SUMO's own lane-change state of the regular car: it
wants the lane to its left or right and is blocked.

The layer: every `decide_s`, for each regular car that wants a lane and is blocked, the nearest car behind it on that
lane (within `near_m`), if it is a hivemind car, opens its time gap towards `open_tau_s` by `step_s` per decision and
keeps it there until `hold_s` after the last time the regular car asked; then close following takes the gap back
(traffic/sumo_follow.py reads `env.tau_holds`). Only the time gap is changed, never a speed command. The regular car
does its own lane change with SUMO's own checks.

Stack with close following: UniformAV+traffic.sumo_follow:TightFollow+...+traffic.sumo_room:MergeRoom.
`MergeRoomSilent` counts and changes nothing. Layer interface: Class(env, legs, seed), tick(), counts, release().
"""
from __future__ import annotations

from collections import defaultdict

DT = .1
WANTS = {1: 1 << 1, -1: 1 << 2}                     # SUMO lane-change state: wants left, wants right
BLOCKED = sum(1 << b for b in range(9, 15))         # blocked by a leader or follower on either side, overlap, no space
SETTINGS = dict(
    decide_s=0.5,
    near_m=40.,          # the hivemind car behind on the wanted lane is at most this far back
    open_tau_s=1.5,      # the time gap it opens to
    step_s=0.2,          # per decision (0.4 s of gap per second)
    hold_s=6.,           # kept this long after the regular car last asked
    min_speed=0.,        # also in queues
)


class MergeRoom:
    name = 'sumo-merge-room-v01'
    act = True

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.regular = self._askers(legs)
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.open = {}                   # hivemind car -> dict(tau, until)
        self.counts = defaultdict(int)

    need = 0                             # further bits the asking car's lane-change state must have

    def _askers(self, legs):
        return sorted(set(getattr(legs, 'all_cars', ())) - self.hive)

    def _holds(self):
        holds = self.env.__dict__.get('tau_holds')
        if holds is None:
            holds = self.env.tau_holds = {}
        return holds

    def _decide(self, states, t):
        s, c = self.s, self.counts
        for car in self.regular:
            if car not in states:
                continue
            for side in (1, -1):
                try:
                    wish = self.v.getLaneChangeState(car, side)[0]
                    if not (wish & WANTS[side] and wish & BLOCKED and wish & self.need == self.need):
                        continue
                    behind = self.v.getNeighbors(car, 1 if side == 1 else 0)      # followers on that side
                except Exception:
                    continue
                c['asks'] += 1
                near = [(d, other) for other, d in behind if other in self.hive and d <= s['near_m']]
                if not near:
                    c['asks_no_hivemind_behind'] += 1
                    continue
                helper = min(near)[1]
                if not self.act:
                    continue
                if helper not in self.open:
                    try:
                        self.open[helper] = dict(tau=self.v.getTau(helper), until=0.)
                    except Exception:
                        continue
                    c['opened'] += 1
                self.open[helper]['until'] = t + s['hold_s']
        holds = self._holds()
        for helper, r in list(self.open.items()):
            if t >= r['until'] or helper not in states:
                self.open.pop(helper)
                holds.pop(helper, None)             # close following goes on from the value it last saw
                continue
            if r['tau'] < s['open_tau_s']:
                r['tau'] = min(s['open_tau_s'], r['tau'] + s['step_s'])
                try:
                    self.v.setTau(helper, r['tau'])
                except Exception:
                    pass
            holds[helper] = r['tau']
            c['open_car_s'] += s['decide_s']

    def tick(self):
        if self.steps % self.every == 0:
            self._decide(self.env.states, self.env.time)
        self.steps += 1

    def release(self):
        holds = self._holds()
        for helper in self.open:
            holds.pop(helper, None)
        self.open.clear()


class MergeRoomQueue(MergeRoom):
    """... and in a queue (December 13, 2026). The extra missed splits of human cars under tight following are at two
    short edges with a standing queue (the ends of w969805084 and w519326495: 92 of 93 extra missed legs, 3 seeds at
    2,000 cars): a human car beside the queue cannot get into it. A time gap opens nothing between standing cars,
    so here a helper under `queue_speed` also takes a standstill gap of `queue_gap_m` for as long as it is open:
    it lets the queue ahead move off by one car length and the asking car has a hole. SUMO's checks stay on."""
    name = 'sumo-merge-room-queue-v01'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(dict(queue_speed=5., queue_gap_m=8.), **(settings or {})))
        self.gap = {}                    # helper -> its own minimum gap

    def _decide(self, states, t):
        super()._decide(states, t)
        s, c = self.s, self.counts
        if not self.act:
            return
        for helper in self.open:
            st = states.get(helper)
            if st is None or helper in self.gap or st['speed'] > s['queue_speed']:
                continue
            try:
                self.gap[helper] = self.v.getMinGap(helper)
                self.v.setMinGap(helper, s['queue_gap_m'])
                c['queue_gaps_opened'] += 1
            except Exception:
                self.gap.pop(helper, None)
        for helper in [h for h in self.gap if h not in self.open]:
            try:
                self.v.setMinGap(helper, self.gap.pop(helper))
            except Exception:
                pass

    def release(self):
        super().release()
        for helper, own in self.gap.items():
            try:
                self.v.setMinGap(helper, own)
            except Exception:
                pass
        self.gap.clear()


class MergeRoomQueueAll(MergeRoomQueue):
    """... asked by every car beside the queue, hivemind cars too (they miss splits at the same two places)."""
    name = 'sumo-merge-room-queue-all-v01'

    def _askers(self, legs):
        return sorted(getattr(legs, 'all_cars', ()))


class LineRoom(MergeRoom):
    """Room for a hivemind car whose route needs a lane that a tight line holds (December 13): the same opening, asked
    by hivemind cars, and only for a change the route needs (SUMO's `strategic`), not for overtaking. In the link
    controller's first run in traffic the missed splits went from 71 to 164: a line at 0.5 s has no hole."""
    name = 'sumo-line-room-v01'
    need = 1 << 3

    def _askers(self, legs):
        return sorted(self.hive)


class LineRoomAll(LineRoom):
    """... and for regular cars too."""
    name = 'sumo-line-room-all-v01'

    def _askers(self, legs):
        return sorted(getattr(legs, 'all_cars', ()))


class MergeRoomSilent(MergeRoom):
    name = 'sumo-merge-room-v01-silent'
    act = False


class LineCap:
    """A line of hivemind cars is at most `cap` cars long, with the normal gap before the next line (December 13,
    2026). The user: "wouldn't it kinda be bad if like a reviewer looks at it and is like 'how are regular cars
    gonna get through'" and "i like the line length cap". With tight following alone a lane of hivemind cars is one
    unbroken line at 0.5 s, and human cars missed about 156 splits against 117 under the 0.8 s arm.

    Every `decide_s`: each hivemind car's place in its line is its hivemind leader's place plus one, where the leader
    counts if it is within `member_s` seconds or `member_m` metres of gap (wider than the normal gap, so a car that
    has opened still counts as behind its leader and the cars behind it count from it). The car that would be
    number `cap` starts a new line: its time gap is opened to `open_tau_s` (the automated car's own 1.5 s) by
    `step_s` per decision and held there (`env.tau_holds`, which close following honours) for as long as that
    holds. Only the time gap is changed, never a speed command.

    Stack after close following: ...+traffic.sumo_follow:TightFollow+...+traffic.sumo_room:LineCap6."""
    name = 'sumo-line-cap-v01'
    act = True
    SETTINGS = dict(cap=6, decide_s=0.5, open_tau_s=1.5, step_s=0.2, member_s=1.9, member_m=12., look_m=70.)

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(self.SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.open = {}                   # head of a new line -> the time gap it has been opened to
        self.counts = defaultdict(int)

    def _holds(self):
        return self.env.__dict__.setdefault('tau_holds', {})

    def _decide(self, states):
        s, c = self.s, self.counts
        lead = {}
        for car in self.hive:
            st = states.get(car)
            if st is None:
                continue
            try:
                ahead = self.v.getLeader(car, s['look_m'])
            except Exception:
                continue
            if ahead and ahead[0] in self.hive and ahead[0] in states:
                if ahead[1] <= max(s['member_m'], s['member_s'] * st['speed']):
                    lead[car] = ahead[0]
        place, heads = {}, set()
        for car in lead:
            chain, at = [], car
            while at in lead and at not in place and len(chain) < 400:
                chain.append(at)
                at = lead[at]
            n = place.get(at, 0)
            for member in reversed(chain):
                n += 1
                if n >= s['cap']:
                    n = 0
                    heads.add(member)
                place[member] = n
        c['line_member_car_s'] += len(lead) * s['decide_s']
        c['line_break_car_s'] += len(heads) * s['decide_s']
        if not self.act:
            return
        holds = self._holds()
        for car in list(self.open):
            if car not in heads:
                self.open.pop(car)
                holds.pop(car, None)               # close following closes the gap again from here
        for car in heads:
            tau = self.open.get(car)
            if tau is None:
                try:
                    tau = self.v.getTau(car)
                except Exception:
                    continue
                c['breaks_opened'] += 1
            if tau < s['open_tau_s']:
                tau = min(s['open_tau_s'], tau + s['step_s'])
                try:
                    self.v.setTau(car, tau)
                except Exception:
                    continue
            self.open[car] = tau
            if holds.get(car, 0.) < tau:          # another layer (merge room) may hold the same car open already
                holds[car] = tau

    def tick(self):
        if self.steps % self.every == 0:
            self._decide(self.env.states)
        self.steps += 1

    def release(self):
        holds = self._holds()
        for car in self.open:
            holds.pop(car, None)
        self.open.clear()


class LineCap4(LineCap):
    name = 'sumo-line-cap-4-v01'
    SETTINGS = dict(LineCap.SETTINGS, cap=4)


class LineCap6(LineCap):
    name = 'sumo-line-cap-6-v01'


class LineCap8(LineCap):
    name = 'sumo-line-cap-8-v01'
    SETTINGS = dict(LineCap.SETTINGS, cap=8)


class LineCapSilent(LineCap):
    name = 'sumo-line-cap-v01-silent'
    act = False

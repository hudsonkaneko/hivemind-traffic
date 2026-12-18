"""Merging while moving: two hivemind rules on SUMO's driver (release v8 candidate, December 17, 2026).

The user, watching the live view: "why do the hivemind cars like completely stop to wait for a merge instead of
slowly going ... these things should be happening like during movement not stopped", and "hivemind cars should not be
allowed to just completely stop to try and merge somewhere".

Where the stops came from (600 cars, 50% share, release v7, 20 minutes; documentation/moving-merge-v8.md):

- A lane change into a full lane. SUMO lets a car move in front of another only if the road behind it is at least the
  FOLLOWER's time gap x its speed at that instant (measured at 45 mph: 8 m behind a car at the 0.4 s link gap, 29.5 m
  behind a car at 1.5 s), plus more while the follower is closing. A car whose lane does not lead on slows for the
  lane's end, the car behind it in the lane it wants slows with it and keeps closing, and the change only becomes
  legal when both stand. 36 of 44 full stops were this, at one ramp.
- A zipper merge. SUMO ranks single cars by arrival time and makes the later one fall in behind, from about 3 s
  before the merge point. A line at the 0.4 s link gap has no slot: the line car braked at 4.7 m/s^2 to 6 mph and the
  cars behind it stopped.

Neither is a hivemind rule; release v7 had no hivemind rule for merging. The two here settle the order earlier, by
what the link gives: each car's position, speed and wish to change lane.

`MergePact`   A hivemind car whose route needs a lane and is blocked (SUMO's own lane-change state), with a hivemind
              car behind it on that lane: that follower takes the link gap towards it at once (it is about to be its
              link leader) and eases back, never faster than `ease_m_s2`, until the road behind the asking car is the
              link gap plus `room_m`, and does not close on it while it waits. Blocked by a hivemind car AHEAD on the
              wanted lane: the asking car takes the link gap towards that car, if its own leader is a hivemind car
              or far away.
`ZipperSlots` Before a merge of two roads (the sandbox network's 10), the cars on both roads in the order they will
              arrive. A hivemind car that would arrive too soon behind a car from the OTHER road eases off early
              (at most `ease_m_s2`, from `range_m` out) so that it arrives a link gap, or behind a regular car
              `regular_gap_s`, after it. The cars behind it in its line follow by SUMO's car-following and the link.

What neither does: command a lane change, speed a car up, or switch off a check. Every speed here is a wish to go
SLOWER, left in `env.speed_wishes` for this step; `traffic.sumo_link:LinkBrakeWish` sends the lowest of the link's
braking and the wishes, with SUMO's safe speed still on top. The time gap is the only other thing changed
(`env.tau_holds`, which close following reads). SUMO's lane-change checks and junction rules decide every manoeuvre.

Stack: UniformAV+traffic.sumo_follow:TightFollow+...+traffic.sumo_merge:MergePact+traffic.sumo_merge:ZipperSlots
+traffic.sumo_link:LinkBrakeWish+traffic.sumo_room:MergeRoom. Without LinkBrakeWish after them in the stack the
wishes are dropped. `MergePactSilent` / `ZipperSlotsSilent` count and change nothing.
Layer interface: Class(env, legs, seed), tick(), counts, release().
"""
from __future__ import annotations

from collections import defaultdict

from traffic.sumo_zipper import approaches, merges_of

DT = .1
LEFT, RIGHT = 1, -1
WANTS = {LEFT: 1 << 1, RIGHT: 1 << 2}               # SUMO lane-change state: wants left, wants right
STRATEGIC = 1 << 3                                   # ...for its route
BLOCKED_BY_LEADER = {LEFT: 1 << 9, RIGHT: 1 << 11}
BLOCKED_BY_FOLLOWER = {LEFT: 1 << 10, RIGHT: 1 << 12}
OVERLAP = 1 << 13
CAR_M = 4.8                                          # traffic/highway_v05_demand.LENGTH: every car of the scene


def wishes_of(env):
    """{car: speed} for this step: wishes to go slower, sent by traffic.sumo_link:LinkBrakeWish (the lowest wins)."""
    wishes = env.__dict__.get('speed_wishes')
    if wishes is None:
        wishes = env.speed_wishes = {}
    return wishes


def wish(env, car, speed):
    wishes = wishes_of(env)
    if car not in wishes or speed < wishes[car]:
        wishes[car] = speed


def holds_of(env):
    holds = env.__dict__.get('tau_holds')
    if holds is None:
        holds = env.tau_holds = {}
    return holds


# ------------------------------------------------------------------------------------------- the lane change
PACT = dict(
    decide_s=0.3,
    link_tau_s=0.4,      # the time gap a hivemind car keeps to a hivemind car that is moving in front of it
    room_m=3.5,          # road behind the asking car beyond link_tau_s x speed (SUMO wants its 2.5 m at a standstill)
    gain=0.5,            # the follower drops back at this many m/s per metre still missing...
    max_dv_m_s=3.,       # ...at most this much slower than the asking car
    ease_m_s2=1.5,       # and never braking harder than this for the pact
    floor_m_s=3.,        # a wish is never under this: the pact does not stop a car (SUMO still may)
    near_m=40.,          # the follower is at most this far behind the asking car
    hold_s=1.5,          # kept this long after the asking car last asked (a change takes 3 s once begun)
    own_leader_far_s=2.,  # the asking car takes the link gap only if its own leader is a hivemind car or this far
    for_regular=False,   # also ease back for a REGULAR car that asks (its time gap is left to sumo_room:MergeRoom)
)


class MergePact:
    name = 'sumo-merge-pact-v01'
    act = True

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(PACT, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.regular = sorted(set(getattr(legs, 'all_cars', ())) - self.hive) if self.s['for_regular'] else []
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.pacts = {}                  # follower -> dict(asker, until, gap, linked)
        self.tight = {}                  # asking car -> until: it holds the link gap towards a hivemind car ahead
        self.mine = set()                # cars whose time gap this layer holds
        self.helping = {}                # for the view's role colours: follower -> asking car
        self.jobs = {}                   # asking car -> True
        self.counts = defaultdict(int)

    # -- who asks whom -------------------------------------------------------------------------------------------
    def _decide(self, states, t):
        s, c, v = self.s, self.counts, self.v
        holds = holds_of(self.env)
        asked = {}
        for car in list(self.hive) + self.regular:
            st = states.get(car)
            if st is None or st['lane_id'].startswith(':'):
                continue
            for side in (LEFT, RIGHT):
                try:
                    state = v.getLaneChangeState(car, side)[0]
                except Exception:
                    continue
                if not (state & WANTS[side] and state & STRATEGIC):
                    continue
                by_follower = state & (BLOCKED_BY_FOLLOWER[side] | OVERLAP)
                by_leader = state & BLOCKED_BY_LEADER[side]
                if not (by_follower or by_leader):
                    continue
                c['pact_asks'] += 1
                linked = car in self.hive
                if by_follower:
                    try:
                        behind = v.getNeighbors(car, 1 if side == LEFT else 0)
                    except Exception:
                        behind = ()
                    near = [(d, other) for other, d in behind if other in self.hive and other in states
                            and d <= s['near_m']]
                    if near:
                        gap, helper = min(near)
                        if helper not in asked or gap < asked[helper][1]:
                            asked[helper] = (car, gap, linked)
                    else:
                        c['pact_asks_no_hivemind_behind'] += 1
                if by_leader and linked and self.act:
                    try:
                        ahead = v.getNeighbors(car, (1 if side == LEFT else 0) | 2)
                        own = v.getLeader(car, 100.)
                    except Exception:
                        continue
                    first = min(((d, other) for other, d in ahead), default=None)
                    if first is None or first[1] not in self.hive:
                        continue
                    far = s['own_leader_far_s'] * st['speed'] + 5.
                    if own and own[0] and own[0] not in self.hive and own[1] < far:
                        c['pact_tight_refused_own_leader'] += 1
                        continue
                    if car in holds and car not in self.mine:
                        continue                               # another layer holds its time gap
                    self.tight[car] = t + s['hold_s']
        for helper, (asker, gap, linked) in asked.items():
            pact = self.pacts.get(helper)
            if pact is None or pact['asker'] != asker:
                pact = self.pacts[helper] = dict(asker=asker, gap=gap, linked=linked)
                c['pacts'] += 1
            pact['gap'], pact['until'] = gap, t + s['hold_s']
        # the time gaps this layer holds
        want = {}
        for helper, pact in list(self.pacts.items()):
            if t >= pact['until'] or helper not in states or pact['asker'] not in states:
                self.pacts.pop(helper)
                continue
            if pact['linked']:
                want[helper] = s['link_tau_s']
        for car, until in list(self.tight.items()):
            if t >= until or car not in states:
                self.tight.pop(car)
                continue
            want[car] = s['link_tau_s']
        if self.act:
            for car, tau in want.items():
                if car in holds and car not in self.mine:
                    continue                                   # e.g. opening for a regular car: that comes first
                try:
                    if v.getTau(car) > tau:
                        v.setTau(car, tau)
                except Exception:
                    continue
                holds[car] = tau
                self.mine.add(car)
            for car in [x for x in self.mine if x not in want]:
                holds.pop(car, None)                           # close following goes on from the value it last saw
                self.mine.discard(car)
        self.helping = {helper: pact['asker'] for helper, pact in self.pacts.items()}
        self.jobs = {pact['asker']: True for pact in self.pacts.values()}

    # -- the follower eases back ---------------------------------------------------------------------------------
    def _ease(self, states):
        s, c = self.s, self.counts
        for helper, pact in self.pacts.items():
            me, other = states.get(helper), states.get(pact['asker'])
            if me is None or other is None:
                continue
            mine, theirs = me['lane_id'], other['lane_id']
            if mine.rpartition('_')[0] == theirs.rpartition('_')[0] and not mine.startswith(':'):
                gap = other['lane_position'] - CAR_M - me['lane_position']      # bumper to bumper, along the road
            else:
                gap = pact['gap'] + (other['speed'] - me['speed']) * DT          # across a junction: carried on
            pact['gap'] = gap
            if mine == theirs and gap > 0.:
                continue                                       # it is in: SUMO's car-following has the pair now
            tau = s['link_tau_s'] if pact['linked'] else self._tau(helper)
            missing = tau * me['speed'] + s['room_m'] - gap
            target = other['speed'] - min(max(s['gain'] * missing, 0.), s['max_dv_m_s'])
            if me['speed'] <= target or me['speed'] <= s['floor_m_s']:
                continue
            c['pact_ease_steps'] += 1
            if self.act:
                wish(self.env, helper, max(target, me['speed'] - s['ease_m_s2'] * DT, s['floor_m_s']))

    def _tau(self, car):
        try:
            return self.v.getTau(car)
        except Exception:
            return 1.5

    def tick(self):
        if self.steps % self.every == 0:
            self._decide(self.env.states, self.env.time)
        self.steps += 1
        self._ease(self.env.states)

    def release(self):
        holds = holds_of(self.env)
        for car in self.mine:
            holds.pop(car, None)
        self.mine.clear()
        self.pacts.clear()
        self.tight.clear()
        self.helping, self.jobs = {}, {}


class MergePactAll(MergePact):
    """...and the follower also eases back for a regular car that asks (the gap it needs is the follower's own time
    gap, which sumo_room:MergeRoom opens; no link gap towards a car without the link)."""
    name = 'sumo-merge-pact-all-v01'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, for_regular=True))


class MergePactSilent(MergePact):
    name = 'sumo-merge-pact-v01-silent'
    act = False


# ------------------------------------------------------------------------------------------------- the zipper
SLOTS = dict(
    decide_s=0.3,
    range_m=250.,        # cars this far before the merge point are planned
    near_m=12.,          # nearer than this the junction is SUMO's alone
    link_gap_s=0.5,      # behind a hivemind car from the other road: the link gap and a margin
    regular_gap_s=1.0,   # behind a regular car from the other road
    min_gap_m=2.5,
    ease_m_s2=1.5,       # a car eases off at most this fast for its slot...
    floor_m_s=4.,        # ...and is never asked to go slower than this
    min_speed_m_s=3.,    # arrival times are worked out at this speed at least (a queue)
    accel_m_s2=1.5,      # a car under its lane's limit is taken to speed up at this rate (SUMO ranks them so)
)


def eta(distance, speed, limit, accel, floor=3.):
    """Seconds to cover `distance` from `speed`, speeding up at `accel` to `limit`: how SUMO's zipper ranks cars."""
    speed = max(speed, floor)
    limit = max(limit, speed)
    if accel <= 0. or limit - speed < 1e-6:
        return distance / speed
    t_up = (limit - speed) / accel
    d_up = speed * t_up + .5 * accel * t_up * t_up
    if d_up >= distance:
        return (-speed + (speed * speed + 2. * accel * distance) ** .5) / accel
    return t_up + (distance - d_up) / limit


def slots(arrivals, hive, s=SLOTS):
    """`arrivals`: (eta s, distance m, car, branch, speed) in any order. {car: (target eta, the car it follows)} for
    the hivemind cars that would arrive too soon behind a car from the other road."""
    out, last = {}, None                             # last: (eta, branch, car)
    for when, distance, car, branch, speed in sorted(arrivals):
        mine = when
        if last is not None and branch != last[1]:
            gap_s = s['link_gap_s'] if last[2] in hive else s['regular_gap_s']
            headway = (CAR_M + s['min_gap_m']) / max(speed, s['min_speed_m_s']) + gap_s
            if when - last[0] < headway:
                if car in hive and distance >= s['near_m'] and speed > s['floor_m_s']:
                    mine = last[0] + headway
                    out[car] = (mine, last[2])
        last = (max(mine, when), branch, car)
    return out


class ZipperSlots:
    name = 'sumo-zipper-slots-v01'
    act = True

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SLOTS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        graph = env.graph
        self.merges = merges_of(graph)
        self.table = {m: approaches(graph, srcs, self.s['range_m']) for m, srcs in self.merges.items()}
        self.lane_merge = defaultdict(list)          # lane -> [(merge, branch, metres after the lane's end)]
        for m, table in self.table.items():
            for lane, (branch, after) in table.items():
                self.lane_merge[lane].append((m, branch, after))
        self.lengths = {lane: graph.lanes[lane]['length'] for lane in self.lane_merge}
        self.merge_edge = {m: graph.lanes[m]['edge'] for m in self.merges}
        self.limits = {}
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.plans = {}                              # car -> (the speed for its slot, the car it follows)
        self.helping = {}
        self.counts = defaultdict(int)

    def _limit(self, lane):
        limit = self.limits.get(lane)
        if limit is None:
            try:
                limit = self.env.conn.lane.getMaxSpeed(lane)
            except Exception:
                limit = 30.
            self.limits[lane] = limit
        return limit

    def _heading(self, car, options):
        if len(options) == 1 and len(self.table[options[0][0]]) <= 2:
            return options[0]
        try:
            route, index = self.v.getRoute(car), self.v.getRouteIndex(car)
        except Exception:
            return options[0]
        ahead = set(route[index:index + 8])
        for option in options:
            if self.merge_edge[option[0]] in ahead:
                return option
        return None

    def _decide(self, states):
        s, c = self.s, self.counts
        by_merge, seen = defaultdict(list), {}
        for car, st in states.items():
            options = self.lane_merge.get(st['lane_id'])
            if not options:
                continue
            option = self._heading(car, options)
            if option is None:
                continue
            m, branch, after = option
            distance = after + self.lengths[st['lane_id']] - st['lane_position']
            if distance > s['range_m']:
                continue
            seen[car] = distance
            when = eta(distance, st['speed'], self._limit(st['lane_id']), s['accel_m_s2'], s['min_speed_m_s'])
            by_merge[m].append((when, distance, car, branch, st['speed']))
        plans = {}
        for m, arrivals in by_merge.items():
            if len({a[3] for a in arrivals}) < 2:
                continue
            for car, (when, ahead) in slots(arrivals, self.hive, s).items():
                plans[car] = (max(s['floor_m_s'], seen[car] / when), ahead)
                c['slot_decisions'] += 1
        for car in plans:
            if car not in self.plans:
                c['slots_made'] += 1
        self.plans = plans
        self.helping = {car: ahead for car, (_speed, ahead) in plans.items()}

    def tick(self):
        states = self.env.states
        if self.steps % self.every == 0:
            self._decide(states)
        self.steps += 1
        s = self.s
        for car, (target, _ahead) in self.plans.items():
            st = states.get(car)
            if st is None or st['speed'] <= target:
                continue
            self.counts['slot_ease_steps'] += 1
            if self.act:
                wish(self.env, car, max(target, st['speed'] - s['ease_m_s2'] * DT))

    def release(self):
        self.plans, self.helping = {}, {}


class ZipperSlotsSilent(ZipperSlots):
    name = 'sumo-zipper-slots-v01-silent'
    act = False

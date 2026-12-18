"""Merging while moving: two hivemind rules on SUMO's driver (release v8, December 17, 2026).

What was seen in the live view of release v7: hivemind cars came to a complete stop to merge, and the car letting
them in stopped too. Where the stops came from (600 cars, 50% share, 20 minutes; documentation/moving-merge-v8.md):

- A lane change into a full lane. SUMO lets a car move in front of another only if the road behind it is at least
      follower's time gap x its speed + its speed x (its speed - the merging car's) / (2 sqrt(accel x decel))
  (measured: 8 m behind a car at the 0.4 s link gap and 29.5 m behind one at 1.5 s, both at 45 mph and equal speeds;
  104 m behind a car at 62 mph for a car at 37 mph). A car whose lane does not lead on is slowed by SUMO so that it
  could stop at the lane's end, and slowed again to let a faster car behind it go by; the slower it gets, the more
  road it needs, and in the end the change is only legal with both cars standing. 36 of 44 full stops were this, at
  one ramp.
- A zipper merge. SUMO ranks single cars by arrival time and makes the later one fall in behind, from about 3 s
  before the merge point. A line at the 0.4 s link gap has no slot: the line car braked at 4.7 m/s^2 to 6 mph and the
  cars behind it stopped.

Neither is a hivemind rule; release v7 had no hivemind rule for merging. The two here settle the order earlier, by
what the link gives: each car's position, speed and wish to change lane.

`MergePact`   A hivemind car whose route needs a lane and is blocked (SUMO's own lane-change state). Each hivemind
              car within `reach_m` behind it on that lane is decided once: if, easing off at `ease_m_s2`, it can be
              down to the LEGAL SPEED (the fastest it may go for SUMO to let the asking car in front of it, by the
              rule above) before it is beside the asking car, it YIELDS and keeps to that speed: far back a few mph
              off, close behind the asking car's own speed. If it cannot, it GOES BY FIRST at its own speed, and
              the cars behind it make the room (slowing a car that ends up beside the asking car blocks it for
              longer, and makes SUMO slow the asking car more). A car that yields within `hold_m` takes the link
              gap towards the asking car at once (it is about to be its link leader), if that cannot bring it
              close to a regular car. When the route needs two lanes, the cars on the lane beyond start as soon
              as the asking car appears. Nobody is sent under `floor_m_s`. Blocked by a hivemind car AHEAD on the
              wanted lane: the asking car takes the link gap towards that car, on the same condition.
`MergePactAll`  ...and for a regular car that asks, by the helpers' own time gap (release v8's arm).
`ZipperSlots` Before a merge of two roads (the sandbox network's 10), the cars on both roads in the order they will
              arrive. A hivemind car that would arrive too soon behind a car from the OTHER road eases off early
              (at most `ease_m_s2`, from `range_m` out) so that it arrives a link gap, or behind a regular car
              `regular_gap_s`, after it. The cars behind it in its line follow by SUMO's car-following and the link.

What neither does: command a lane change, speed a car up, or switch off a check. Every speed here is a wish to go
SLOWER, left in `env.speed_wishes` for this step; `traffic.sumo_link:LinkBrakeWish` sends the lowest of the link's
braking and the wishes, with SUMO's safe speed still on top (a command to go faster would do nothing: SUMO takes the
lower of a commanded speed and its own). The time gap is the only other thing changed (`env.tau_holds`, which close
following reads). SUMO's lane-change checks and junction rules decide every manoeuvre.

Stack (arm av-v8): UniformAV+traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo
+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactAll+traffic.sumo_merge:ZipperSlots
+traffic.sumo_link:LinkBrakeWish+traffic.sumo_room:MergeRoom. Without LinkBrakeWish after them in the stack the
wishes are dropped. `MergePactSilent` / `ZipperSlotsSilent` count and change nothing.
Layer interface: Class(env, legs, seed), tick(), counts, jobs / helping (the view's role colours), release().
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
    room_m=3.5,          # road behind the asking car beyond SUMO's own figure (it wants 2.5 m at a standstill)
    reach_m=120.,        # hivemind cars this far behind the asking car on the lane it wants keep to the legal speed
    hold_m=60.,          # ...and those this near take the link gap towards it
    lanes_over=2,        # ...and on the lane beyond it, when the asking car's route needs that lane too
    gain=0.5,            # a car too close at the same speed drops back at this many m/s per metre still missing...
    max_dv_m_s=3.,       # ...at most this much slower than the asking car
    ease_m_s2=2.0,       # nobody brakes harder than this for the pact (the hivemind car type's own braking)
    floor_m_s=3.,        # a wish is never under this: the pact does not stop a car (SUMO still may)
    hold_s=1.5,          # kept this long after the asking car last asked (a change takes 3 s once begun)
    own_leader_far_s=2.,  # a car takes the link gap only if its own leader is a hivemind car or this far ahead
    two_root_ab=2. * (1.5 * 2.0) ** .5,   # 2 x sqrt(accel x decel) of the hivemind car type (driver_traits.AV)
    for_regular=False,   # also keep to the legal speed behind a REGULAR car that asks (own time gap, no link gap)
)


def legal_speed(gap, lead_speed, tau, s=PACT):
    """The fastest a car `gap` metres (bumper to bumper) behind a car that wants its lane may go for SUMO to let
    that car in front of it: gap >= tau x v + v x (v - lead_speed) / (2 sqrt(a b)) (+ `room_m`), SUMO's own rule for
    its IDM drivers (measured, documentation/moving-merge-v8.md: 8 m at 0.4 s and 29.5 m at 1.5 s at 45 mph with equal
    speeds; 104 m for a car at 62 mph behind one at 37 mph)."""
    free = gap - s['room_m']
    if free <= 0.:
        return 0.
    if free / tau <= lead_speed:
        return free / tau                                    # slower than the car ahead: only the time gap counts
    k = s['two_root_ab']
    b = lead_speed / k - tau
    return .5 * k * (b + (b * b + 4. * free / k) ** .5)


def can_yield(gap, speed, lead_speed, tau, s=PACT, step=.2):
    """Whether a car `gap` metres behind the asking car, easing off at `ease_m_s2` from now, is down to the legal
    speed before it is beside it (the asking car taken to keep its speed). A car that cannot goes by first, at its
    own speed: slowing it would only keep it beside the asking car for longer."""
    ease = s['ease_m_s2']
    while speed > lead_speed:
        if speed <= legal_speed(gap, lead_speed, tau, s):
            return True
        gap -= (speed - lead_speed) * step
        if gap <= s['room_m']:
            return False
        speed -= ease * step
    return True                                              # no faster than the asking car: it can drop back


class MergePact:
    name = 'sumo-merge-pact-v03'
    act = True

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(PACT, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.regular = sorted(set(getattr(legs, 'all_cars', ())) - self.hive) if self.s['for_regular'] else []
        graph = env.graph
        self.length = {lane: d['length'] for lane, d in graph.lanes.items()}
        self.feeds = defaultdict(list)               # lane -> [(junction lane or None, the lane before it)]
        via_of = {}
        for via, (before, after) in getattr(graph, 'bindings', {}).items():
            self.feeds[after].append((via, before))
            via_of[(before, after)] = via
        for lane, outs in graph.links.items():
            for out in outs:
                if (lane, out) not in via_of:
                    self.feeds[out].append((None, lane))
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.pacts = {}                  # follower -> dict(asker, gap, until, linked, tau)
        self.tight = {}                  # asking car -> until: it holds the link gap towards a hivemind car ahead
        self.mine = {}                   # cars whose time gap this layer holds -> held at least until
        self.helping = {}                # for the view's role colours: follower -> asking car
        self.jobs = {}                   # asking car -> True
        self.counts = defaultdict(int)

    # -- who is behind an asking car on the lane it wants ------------------------------------------------------------
    def _behind(self, by_lane, lane, position, reach):
        """(gap, car), bumper to bumper, for the cars behind `position` on `lane` and on the lanes and junction lanes
        that lead into it, within `reach`."""
        out = [(position - pos - CAR_M, car) for pos, car in by_lane.get(lane, ())
               if pos < position and position - pos - CAR_M <= reach]
        stack, seen = [(lane, position)], set()          # (a lane, the road from its START to the asking car)
        while stack:
            at, road = stack.pop()
            if at in seen or road >= reach:
                continue
            seen.add(at)
            for via, before in self.feeds.get(at, ()):
                after = road                                 # the road from the end of `before` to the asking car
                if via is not None:
                    after += self.length.get(via, 0.)
                    out.extend((road + self.length.get(via, 0.) - pos - CAR_M, car) for pos, car in by_lane.get(via, ()))
                length = self.length.get(before, 0.)
                out.extend((after + length - pos - CAR_M, car) for pos, car in by_lane.get(before, ()))
                stack.append((before, after + length))
        return [(gap, car) for gap, car in out if gap <= reach]

    def _lanes_needed(self, car, lane, side):
        """How many lanes to that side the car's route needs from here (SUMO's best lanes), at most `lanes_over`."""
        if self.s['lanes_over'] < 2:
            return 1
        try:
            for lane_id, _length, _occupied, offset, _goes_on, _next in self.v.getBestLanes(car):
                if lane_id == lane:
                    return max(1, min(int(offset) * side, self.s['lanes_over']))
        except Exception:
            pass
        return 1

    def _own_leader_allows(self, car, speed):
        """A car may take the link gap only while that cannot bring it close to a regular car ahead of it."""
        try:
            own = self.v.getLeader(car, 100.)
        except Exception:
            return False
        return not (own and own[0] and own[0] not in self.hive
                    and own[1] < self.s['own_leader_far_s'] * speed + 5.)

    # -- who asks whom -------------------------------------------------------------------------------------------
    def _decide(self, states, t):
        s, c, v = self.s, self.counts, self.v
        holds = holds_of(self.env)
        by_lane = defaultdict(list)
        for car, st in states.items():
            by_lane[st['lane_id']].append((st['lane_position'], car))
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
                lanes = self._lanes_needed(car, st['lane_id'], side)
                if not (by_follower or by_leader or lanes > 1):
                    continue
                c['pact_asks'] += 1
                linked = car in self.hive
                edge, _, index = st['lane_id'].rpartition('_')
                wanted = f'{edge}_{int(index) + side}'
                if wanted not in self.length:
                    continue
                for n in range(1, lanes + 1):
                    lane = f'{edge}_{int(index) + n * side}'
                    if lane not in self.length or (n == 1 and not (by_follower or by_leader)):
                        continue                               # the lane next to it is free: only the one beyond
                    c['pact_asks_lane_beyond'] += n > 1
                    for gap, helper in self._behind(by_lane, lane, st['lane_position'], s['reach_m']):
                        if helper in self.hive and (helper not in asked or gap < asked[helper][1]):
                            asked[helper] = (car, gap, linked)
                if by_leader and linked and self.act:
                    ahead = [(pos, other) for pos, other in by_lane.get(wanted, ()) if pos >= st['lane_position']]
                    if not ahead or min(ahead)[1] not in self.hive:
                        continue
                    if not self._own_leader_allows(car, st['speed']):
                        c['pact_tight_refused_own_leader'] += 1
                        continue
                    if car in holds and car not in self.mine:
                        continue                               # another layer holds its time gap
                    self.tight[car] = t + s['hold_s']
        for helper, (asker, gap, linked) in asked.items():
            pact = self.pacts.get(helper)
            if pact is None or pact['asker'] != asker:
                pact = self.pacts[helper] = dict(asker=asker, linked=linked, tau=None, yields=None)
                c['pacts'] += 1
            pact['gap'], pact['until'] = gap, t + s['hold_s']
        # the time gaps this layer holds
        want = {}
        for helper, pact in list(self.pacts.items()):
            me = states.get(helper)
            if t >= pact['until'] or me is None or pact['asker'] not in states:
                self.pacts.pop(helper)
                continue
            pact['tau'] = None
            if pact['linked'] and pact['gap'] <= s['hold_m'] and (helper in self.mine or helper not in holds) \
                    and self._own_leader_allows(helper, me['speed']):
                pact['tau'] = s['link_tau_s']
            else:
                try:
                    pact['tau'] = max(v.getTau(helper), s['link_tau_s'])
                except Exception:
                    pact['tau'] = 1.5
            if not pact['yields']:                             # decided once it can; a car that yields goes on yielding
                was = pact['yields']
                pact['yields'] = can_yield(pact['gap'], me['speed'], states[pact['asker']]['speed'], pact['tau'], s)
                if was is None:
                    c['pact_yields' if pact['yields'] else 'pact_goes_by_first'] += 1
            if pact['yields'] and pact['tau'] == s['link_tau_s'] and pact['linked'] and pact['gap'] <= s['hold_m']:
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
                self.mine[car] = t + s['hold_s']
            # A hold is kept `hold_s` after it was last wanted: close following (traffic/sumo_follow.py, a decision
            # every 0.5 s) must have seen it, or it would go on from a time gap the car no longer has and never open
            # it again behind a regular car. Once it has, it opens the gap by its own gentle steps.
            for car in [x for x, until in self.mine.items() if x not in want and (t >= until or x not in states)]:
                holds.pop(car, None)
                self.mine.pop(car, None)
        self.helping = {helper: pact['asker'] for helper, pact in self.pacts.items() if pact['yields']}
        self.jobs = {pact['asker']: True for pact in self.pacts.values()}

    # -- the cars behind keep to the legal speed ------------------------------------------------------------------
    def _ease(self, states):
        s, c = self.s, self.counts
        for helper, pact in self.pacts.items():
            me, other = states.get(helper), states.get(pact['asker'])
            if me is None or other is None:
                continue
            mine, theirs = me['lane_id'], other['lane_id']
            if mine == theirs:
                if other['lane_position'] > me['lane_position']:
                    continue                                   # it is in: SUMO's car-following has the pair now
            gap = pact['gap'] = pact['gap'] + (other['speed'] - me['speed']) * DT    # exact again at the next decision
            v_me, v_other = me['speed'], other['speed']
            if not pact['yields']:
                c['pact_pass_steps'] += 1
                continue                                       # it goes by first; the cars behind it make the room
            tau = pact['tau'] or 1.5
            target = legal_speed(gap, v_other, tau, s)
            if target < v_other:                               # too close even at the same speed: drop back
                missing = tau * v_other + s['room_m'] - gap
                target = v_other - min(max(s['gain'] * missing, 0.), s['max_dv_m_s'])
            if v_me <= target or v_me <= s['floor_m_s']:
                continue
            c['pact_ease_steps'] += 1
            if self.act:
                wish(self.env, helper, max(target, v_me - s['ease_m_s2'] * DT, s['floor_m_s']))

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
    """...and the cars behind also keep to the legal speed for a regular car that asks (by their own time gap, which
    sumo_room:MergeRoom opens; no link gap towards a car without the link)."""
    name = 'sumo-merge-pact-all-v03'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, for_regular=True))


class MergePactSilent(MergePact):
    name = 'sumo-merge-pact-v03-silent'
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

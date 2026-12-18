"""Merging while moving: two hivemind rules on SUMO's driver (release v8, December 18, 2026).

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
`MergePactAll`  ...and for a regular car that asks, by the helpers' own time gap. The pact as it was checked first
              (arm av-v8-first): over thirty seeds of the 3D view's traffic it took the full stops from 1,705 to 618,
              and hivemind cars still halted at merges with the road ahead open. Three causes were traced, each
              with a test, and release v8's pact is this one with the three corrections:
`MergePactOwn`  RELEASE v8's pact (arm av-v8; documentation/moving-merge-v8.md, section 9).
              ROOM: a regular car that asks gets `regular_margin` more road than SUMO's rule. A regular driver of
              the sandbox wants up to 1 / 0.8 of it (its lcAssertive), and at SUMO's own figure it never took the
              gap that was held open for it.
              AHEAD OF TIME: on every road that ends within `early_m` before the end of a lane that leads nowhere
              (`lane_ends`), a car asks for each lane its route needs from the moment it is on that road, blocked
              or not. A car from a ramp with two lanes to cross makes the first change for 3 s, and for those 3 s
              SUMO's lane-change state does not say that it wants the second: the car in that lane was asked 3 s
              late, 35 m behind and 17 mph faster, eased off at the pact's 2 m/s^2 while SUMO slowed the asking
              car at the same rate to let it by, and the two stayed beside each other down to a standstill. The
              cars asked still only keep to the legal speed, which is their own speed when the road behind the
              asking car is enough already.
              THE CAR'S OWN FIGURE: the legal speed is worked out with the 2 sqrt(accel x decel) that SUMO has for
              the car behind, which is that of the driver type the car was MADE with and not the hivemind car
              type's (`_own_k`). With the type's figure the legal speed was too fast for five cars in six, SUMO
              went on saying blocked, and the asking car stood at its lane's end with a hivemind car beside it.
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
+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactOwn+traffic.sumo_merge:ZipperSlots
+traffic.sumo_link:LinkBrakeWish+traffic.sumo_room:MergeRoom. Without LinkBrakeWish after them in the stack the
wishes are dropped. `MergePactSilent` / `ZipperSlotsSilent` count and change nothing.

NOT IN THE RELEASE (December 18, 2026). Classes that were measured against the ones above on the same seeds
(documentation/moving-merge-v8.md, sections 8 and 9), each an arm of its own so that the tables can be run again:

`MergePactRoom`, `MergePactAhead`  the steps from the pact checked first to release v8's: the room alone, and the
              room with asking ahead of time (arms av-v8-room, av-v8-ahead).
`MergePactPace`, `MergePactOwnPace`  another rule for the third cause, without and with the car's own figure: a car
              that yields within `pace_m` behind the asking car goes no faster than it (arms av-v8-pace,
              av-v8-own-pace). Not shown to be better than the car's own figure alone.
`MergePactDropBack`  five corrections at once (arm av-v8-next, with the two classes below): the room, and four
              that thirty seeds did not bear out, each alone no different from the pact checked first.
              The asking car DROPS BACK when the cars in its way are ones the pact cannot move: a regular car that
              paces it on the wanted lane (seen for 75 s and 1.8 km on a five-lane road, the car then stood at
              the road's end), or a hivemind car that was to go by and is not going by. After `back_after_s` of
              that it eases off (at most `back_ease_m_s2`) to `back_dv_m_s` under the slowest of them, never
              under `back_floor_m_s`, until they are past; then it keeps to the speed of the regular car it will
              be behind until SUMO lets it in. Only while SUMO does not call the change urgent: near the lane's
              end SUMO slows the regular car behind for the asking car, and an asking car that eased off for it
              at the same time ended with both standing, the regular car in the only lane that went on (seen
              once, a queue of 50 cars).
              A car that yields and is still beside the asking car and the faster of the two after `beside_s`
              (SUMO slowed the asking car as fast as it eased off) GOES BY after all.
`ZipperSlotsLanes`  `ZipperSlots` also where two lanes of one road zip into a lane (the network's 2, at n129).
`traffic.sumo_link:LinkBrakeWishShort`  the link with a bounded let-off after copied emergency braking.

Layer interface: Class(env, legs, seed), tick(), counts, jobs / helping (the view's role colours), release().
"""
from __future__ import annotations

from collections import defaultdict

from traffic.sumo_zipper import approaches, merges_of

DT = .1
LEFT, RIGHT = 1, -1
WANTS = {LEFT: 1 << 1, RIGHT: 1 << 2}               # SUMO lane-change state: wants left, wants right
STRATEGIC = 1 << 3                                   # ...for its route
URGENT = 1 << 8                                      # ...and the road left for the change is running out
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
    # what the classes after `MergePactAll` switch on (these values are the pact as it was checked first)
    regular_margin=1.,   # ...with this much more road than SUMO's rule (a regular driver may want up to 1 / 0.8 of it)
    back_after_s=None,   # an asking hivemind car blocked this long by cars the pact cannot move DROPS BACK...
    back_dv_m_s=2.5,     # ...this much slower than the slowest of them, until they are past it
    back_ease_m_s2=1.5,  # ...easing off at most this fast
    back_floor_m_s=8.,   # ...and never under this: in a queue the order is SUMO's
    regular_tau_s=1.5,   # the time gap taken for a regular car behind (the link does not know its own)
    beside_s=None,       # a car that yields but has been beside the asking car this long, still faster, goes by
    early_m=None,        # on every road that ends this far before the end of a lane that leads nowhere
                         # (`lane_ends`), a car asks for each lane its route needs from the moment it is on that
                         # road, also while SUMO's lane-change state does not say so (`MergePactAhead`)
    own_k=False,         # the legal speed by each car's OWN 2 x sqrt(accel x decel), as SUMO has it: that of the
                         # driver type the car was made with, not the AV type's (`_own_k`, `MergePactOwn`)
    pace_m=None,         # a car that yields this near behind the asking car goes no faster than it: the room it
                         # holds does not shrink while something else still blocks the asking car (`MergePactPace`)
    pace_from_m_s=8.,    # ...while the asking car does at least this; in a queue the legal speed alone holds
)
CORRECTIONS = dict(regular_margin=1.3, back_after_s=2., beside_s=1.)
ROOM = dict(regular_margin=CORRECTIONS['regular_margin'])      # the one of the five that thirty seeds bore out
# release v8's pact is OWN: the room, asking ahead of time, each car's own figure in the legal speed
AHEAD = dict(ROOM, early_m=300.)
OWN = dict(AHEAD, own_k=True)
PACE = dict(AHEAD, pace_m=PACT['hold_m'])
OWN_PACE = dict(OWN, pace_m=PACT['hold_m'])


def legal_speed(gap, lead_speed, tau, s=PACT, k=None):
    """The fastest a car `gap` metres (bumper to bumper) behind a car that wants its lane may go for SUMO to let
    that car in front of it: gap >= tau x v + v x (v - lead_speed) / (2 sqrt(a b)) (+ `room_m`), SUMO's own rule for
    its IDM drivers (measured, documentation/moving-merge-v8.md: 8 m at 0.4 s and 29.5 m at 1.5 s at 45 mph with equal
    speeds; 104 m for a car at 62 mph behind one at 37 mph)."""
    free = gap - s['room_m']
    if free <= 0.:
        return 0.
    if free / tau <= lead_speed:
        return free / tau                                    # slower than the car ahead: only the time gap counts
    k = k or s['two_root_ab']                               # the car's own figure when it is known (`own_k`)
    b = lead_speed / k - tau
    return .5 * k * (b + (b * b + 4. * free / k) ** .5)


def can_yield(gap, speed, lead_speed, tau, s=PACT, step=.2, k=None):
    """Whether a car `gap` metres behind the asking car, easing off at `ease_m_s2` from now, is down to the legal
    speed before it is beside it (the asking car taken to keep its speed). A car that cannot goes by first, at its
    own speed: slowing it would only keep it beside the asking car for longer."""
    ease = s['ease_m_s2']
    while speed > lead_speed:
        if speed <= legal_speed(gap, lead_speed, tau, s, k):
            return True
        gap -= (speed - lead_speed) * step
        if gap <= s['room_m']:
            return False
        speed -= ease * step
    return True                                              # no faster than the asking car: it can drop back


def lane_ends(graph, end_m=500., more_m=600., cap=5000.):
    """{ending lane: the lane beside it that goes on} for the lanes that lead nowhere (no lane after them within
    `end_m`, by links alone) beside a lane of the same road that goes on at least `more_m` further: an exit that
    leaves the model, a lane that stops. Only the last lane of such a chain (the lanes before it lead into it)."""
    lanes = {lane: d for lane, d in graph.lanes.items() if not d.get('internal', lane.startswith(':'))}
    outs = {lane: [out for out in graph.links.get(lane, ()) if out in lanes] for lane in lanes}
    onward = dict.fromkeys(lanes, 0.)
    for _ in range(len(lanes)):
        changed = False
        for lane in lanes:
            best = max((min(cap, lanes[out]['length'] + onward[out]) for out in outs[lane]), default=0.)
            if best > onward[lane] + 1e-6:
                onward[lane], changed = best, True
        if not changed:
            break
    place = {}
    for lane, d in lanes.items():
        place[(d['edge'], int(d.get('index', lane.rsplit('_', 1)[1])))] = lane

    def beside(lane):
        if onward[lane] >= end_m:
            return None
        edge, index = lanes[lane]['edge'], int(lanes[lane].get('index', lane.rsplit('_', 1)[1]))
        found = [x for x in (place.get((edge, index + 1)), place.get((edge, index - 1)))
                 if x and onward[x] >= onward[lane] + more_m and not set(outs[x]) & set(outs[lane])]
        return max(found, key=lambda x: onward[x]) if found else None

    return {lane: on for lane in sorted(lanes) for on in [beside(lane)]
            if on is not None and not any(beside(out) for out in outs[lane])}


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
        self.early = set()               # the roads before a lane that ends: a car there asks ahead of time
        if self.s['early_m'] is not None:
            for ending in lane_ends(graph):
                self.early.update(graph.lanes[lane]['edge'] for lane in approaches(graph, [ending], self.s['early_m']))
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.pacts = {}                  # follower -> dict(asker, gap, until, linked, tau)
        self.tight = {}                  # asking car -> until: it holds the link gap towards a hivemind car ahead
        self.mine = {}                   # cars whose time gap this layer holds -> held at least until
        self.blocked = {}                # asking hivemind car -> since when SUMO has called its change blocked
        self.back = {}                   # asking hivemind car -> dict(speed, until): it lets cars go by, or follows
        self.k_of = {}                   # car -> its own 2 sqrt(a b) as SUMO has it, None when unknown (`_own_k`)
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

    def _own_k(self, car):
        """The car's 2 x sqrt(accel x decel) as SUMO's IDM has it, or None for the AV type's (`own_k` off, or the
        type not found). SUMO 1.27.1 works the figure out once, when a driver type is made
        (MSCFModel_IDM: `const double myTwoSqrtAccelDecel`); `setAccel` and `setDecel` on a car change what `getAccel`
        and `getDecel` report and leave it alone. A hivemind car is made with a regular driver's draw and given the
        AV type's values afterwards (driver_traits.apply_av), so SUMO's lane-change rule for the road behind an
        asking car still uses the draw: measured in SUMO itself, a car made with 1.2 / 1.8 m/s2 and set to 1.5 / 2.0
        wants 84.9 m where the AV type's figure says 73.8 (62 mph behind 37 mph at 0.4 s). The type a car was made
        with is the part of its type's name before '@'."""
        if not self.s['own_k']:
            return None
        if car not in self.k_of:
            k = None
            try:
                made = self.v.getTypeID(car).split('@')[0]
                kinds = self.env.conn.vehicletype
                a, b = kinds.getAccel(made), kinds.getDecel(made)
                if a > 0. and b > 0.:
                    k = 2. * (a * b) ** .5
            except Exception:
                pass
            self.counts['pact_own_k_found' if k else 'pact_own_k_unknown'] += 1
            self.k_of[car] = k
        return self.k_of[car]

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

    def _route_lanes(self, car, lane, side):
        """How many lanes to that side the car's route needs from `lane` (0: none, or the other side)."""
        try:
            for lane_id, _length, _occupied, offset, _goes_on, _next in self.v.getBestLanes(car):
                if lane_id == lane:
                    return max(0, min(int(offset) * side, self.s['lanes_over']))
        except Exception:
            pass
        return 0

    def _own_leader_allows(self, car, speed):
        """A car may take the link gap only while that cannot bring it close to a regular car ahead of it."""
        try:
            own = self.v.getLeader(car, 100.)
        except Exception:
            return False
        return not (own and own[0] and own[0] not in self.hive
                    and own[1] < self.s['own_leader_far_s'] * speed + 5.)

    def _in_the_way(self, car, st, wanted, by_lane, states):
        """The cars on the lane `car` wants that the pact cannot move and that are too near for SUMO to let it in
        even at their own speed: regular cars (behind: by `regular_tau_s`; ahead: by the asking car's own time gap)
        and hivemind cars that were to go by first but are not going by. (their lowest speed or None, the speed of
        the nearest regular car ahead within the asking car's time gap and 20 m, or None.)"""
        s, hive = self.s, self.hive
        pos, mine = st['lane_position'], st['speed']
        try:
            tau = self.v.getTau(car)
        except Exception:
            tau = 1.5
        slowest, ahead = None, None
        for p, other in by_lane.get(wanted, ()):
            speed = states[other]['speed']
            pact = self.pacts.get(other)
            if other in hive and pact is not None and pact['asker'] == car and pact['yields']:
                continue                                       # it makes the room itself
            if p < pos:
                if other in hive and speed > mine + 1.:
                    continue                                   # it is going by
                need = (s['link_tau_s'] if other in hive else s['regular_tau_s']) * speed + s['room_m']
                gap = pos - p - CAR_M
            else:
                if other in hive:
                    continue                                   # a hivemind car ahead: the link gap (self.tight)
                gap = p - pos - CAR_M
                level = min(mine, speed)                       # ...once the asking car is no faster than it
                need = tau * level + s['room_m']
                if gap < need + 20. and (ahead is None or gap < ahead[0]):
                    ahead = (gap, speed)
            if gap < need:
                slowest = speed if slowest is None else min(slowest, speed)
        return slowest, (ahead[1] if ahead else None)

    # -- who asks whom -------------------------------------------------------------------------------------------
    def _decide(self, states, t):
        s, c, v = self.s, self.counts, self.v
        holds = holds_of(self.env)
        by_lane = defaultdict(list)
        for car, st in states.items():
            by_lane[st['lane_id']].append((st['lane_position'], car))
        asked, still = {}, set()
        for car in list(self.hive) + self.regular:
            st = states.get(car)
            if st is None or st['lane_id'].startswith(':'):
                continue
            for side in (LEFT, RIGHT):
                try:
                    state = v.getLaneChangeState(car, side)[0]
                except Exception:
                    continue
                ahead_of_time = False
                if state & WANTS[side] and state & STRATEGIC:
                    by_follower = state & (BLOCKED_BY_FOLLOWER[side] | OVERLAP)
                    by_leader = state & BLOCKED_BY_LEADER[side]
                    lanes = self._lanes_needed(car, st['lane_id'], side)
                    ahead_of_time = st['lane_id'].rpartition('_')[0] in self.early
                elif st['lane_id'].rpartition('_')[0] in self.early:
                    # Before a lane that ends, SUMO's state is no guide: while a car makes the first of two lane
                    # changes (3 s) it does not say that the car wants the second, and the cars in that lane are
                    # asked 3 s late. The route says it all along.
                    by_follower = by_leader = 0
                    lanes = self._route_lanes(car, st['lane_id'], side)
                    if not lanes:
                        continue
                    ahead_of_time = True
                    c['pact_asks_ahead_of_time'] += 1
                else:
                    continue
                if not (by_follower or by_leader or lanes > 1 or ahead_of_time):
                    continue
                c['pact_asks'] += 1
                linked = car in self.hive
                edge, _, index = st['lane_id'].rpartition('_')
                wanted = f'{edge}_{int(index) + side}'
                if wanted not in self.length:
                    continue
                if linked and (by_follower or by_leader) and s['back_after_s'] is not None and not state & URGENT:
                    still.add(car)
                    since = self.blocked.setdefault(car, t)
                    slowest, ahead = self._in_the_way(car, st, wanted, by_lane, states)
                    if slowest is not None and t - since >= s['back_after_s']:
                        if car not in self.back:
                            c['pact_drops_back'] += 1
                        self.back[car] = dict(speed=slowest - s['back_dv_m_s'], until=t + s['hold_s'])
                    elif car in self.back and ahead is not None:
                        # they are past: no faster than the car it will be behind, until SUMO lets it in
                        self.back[car] = dict(speed=ahead, until=t + s['hold_s'])
                for n in range(1, lanes + 1):
                    lane = f'{edge}_{int(index) + n * side}'
                    if lane not in self.length or (n == 1 and not (by_follower or by_leader or ahead_of_time)):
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
        for car in [x for x in self.blocked if x not in still]:
            self.blocked.pop(car)
        for car in [x for x, b in self.back.items() if t >= b['until'] or x not in states]:
            self.back.pop(car)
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
                room = pact['gap'] if pact['linked'] else pact['gap'] / s['regular_margin']
                pact['yields'] = can_yield(room, me['speed'], states[pact['asker']]['speed'], pact['tau'], s,
                                           k=self._own_k(helper))
                if was is None:
                    c['pact_yields' if pact['yields'] else 'pact_goes_by_first'] += 1
            elif s['beside_s'] is None:
                pass
            elif pact['gap'] <= s['room_m'] and me['speed'] > states[pact['asker']]['speed']:
                # ...unless the yield has failed: it has been beside the asking car for `beside_s` and is still
                # the faster of the two (SUMO slowed the asking car, to let it by, while it eased off to let the
                # asking car in: seen at the I-10 lane drop, both slowing for each other until they stood). It
                # goes by. A car that is about to be the slower one is beside it only for a moment.
                if t - pact.setdefault('beside', t) >= s['beside_s']:
                    pact['yields'] = False
                    pact.pop('beside')
                    c['pact_yields_given_up'] += 1
            else:
                pact.pop('beside', None)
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
            near = s['pace_m'] is not None and gap <= s['pace_m']
            if not pact['linked']:
                gap /= s['regular_margin']                     # a regular driver may want more than SUMO's rule
            target = legal_speed(gap, v_other, tau, s, self._own_k(helper))
            if target < v_other:                               # too close even at the same speed: drop back
                missing = tau * v_other + s['room_m'] - gap
                target = v_other - min(max(s['gain'] * missing, 0.), s['max_dv_m_s'])
            elif near and v_other >= s['pace_from_m_s']:
                # The legal speed is the EDGE of what SUMO allows: a car that keeps to it closes on the asking car
                # until the room is the least SUMO takes, with `room_m` to spare, and that least is only right
                # when the braking figure in it is SUMO's for this car (`_own_k`; with the AV type's figure it is
                # too little for five cars in six). If the asking car is not in by then and SUMO slows it for the
                # end of its lane, the two slow each other to a stand (the last hivemind stops at the I-10 lane
                # end). Near the asking car, no faster than it: the room stays what it was, and the part of
                # SUMO's rule that the braking figure is in (speed x speed difference) is nought.
                if v_me > v_other:
                    c['pact_pace_steps'] += 1
                target = v_other
            if v_me <= target or v_me <= s['floor_m_s']:
                continue
            c['pact_ease_steps'] += 1
            if self.act:
                wish(self.env, helper, max(target, v_me - s['ease_m_s2'] * DT, s['floor_m_s']))
        for car, back in self.back.items():                    # the asking car lets them by, then follows
            me = states.get(car)
            target = max(back['speed'], s['back_floor_m_s'])
            if me is None or me['speed'] <= target:
                continue
            c['pact_drop_back_steps'] += 1
            if self.act:
                wish(self.env, car, max(target, me['speed'] - s['back_ease_m_s2'] * DT))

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
        self.blocked.clear()
        self.back.clear()
        self.helping, self.jobs = {}, {}


class MergePactAll(MergePact):
    """...and the cars behind also keep to the legal speed for a regular car that asks (by their own time gap, which
    sumo_room:MergeRoom opens; no link gap towards a car without the link)."""
    name = 'sumo-merge-pact-all-v03'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, for_regular=True))


class MergePactDropBack(MergePactAll):
    """...with the three corrections of December 18 (the module's text): an asking car blocked by cars the pact cannot
    move drops back, a regular car that asks gets more road than SUMO's rule, and a car whose yield has failed goes
    by. Not in the release (arm av-v8-next): only the second of the three was borne out."""
    name = 'sumo-merge-pact-all-v04'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(CORRECTIONS, **(settings or {})))


class MergePactRoom(MergePactAll):
    """The pact checked first with the first of release v8's three corrections and nothing else: a regular car that
    asks gets `regular_margin` more road than SUMO's rule. A step to release v8's pact (arm av-v8-room)."""
    name = 'sumo-merge-pact-room-v01'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(ROOM, **(settings or {})))


class MergePactAhead(MergePactAll):
    """...and before a lane that ends, a car asks for every lane its route needs from the moment it is on a road
    that ends within `early_m` of it (the module's text). A step to release v8's pact (arm av-v8-ahead)."""
    name = 'sumo-merge-pact-ahead-v01'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(AHEAD, **(settings or {})))


class MergePactOwn(MergePactAll):
    """...and the legal speed is worked out with each car's own 2 x sqrt(accel x decel), the one SUMO uses for it
    (`_own_k`). RELEASE v8's pact (arm av-v8)."""
    name = 'sumo-merge-pact-own-v01'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(OWN, **(settings or {})))


class MergePactPace(MergePactAll):
    """...and a car that yields within `pace_m` behind the asking car goes no faster than it (`_ease`): a rule
    that does not need the car's braking figure. Not in the release (arm av-v8-pace)."""
    name = 'sumo-merge-pact-pace-v01'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(PACE, **(settings or {})))


class MergePactOwnPace(MergePactAll):
    """...both: the car's own figure in the legal speed, and near the asking car no faster than it. Not in the
    release (arm av-v8-own-pace)."""
    name = 'sumo-merge-pact-own-pace-v01'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(OWN_PACE, **(settings or {})))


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


def same_road_zippers(graph, lane_api):
    """{merge lane: [source lanes]} where two lanes of ONE road zip into a lane (SUMO link state 'Z': it ranks the
    two lanes' cars by arrival, as where two roads meet). `merges_of` wants two roads; a pair of one road with a
    minor link is a lane that ends, which is the pact's. Asked of SUMO once (`lane.getLinks`): the graph does not
    keep link states."""
    into = defaultdict(set)
    for lane, outs in graph.links.items():
        if graph.lanes[lane]['internal']:
            continue
        for out in outs:
            if not graph.lanes[out]['internal']:
                into[out].add(lane)
    found = {}
    for merge, sources in into.items():
        if len(sources) < 2 or len({graph.lanes[x]['edge'] for x in sources}) != 1:
            continue
        try:
            states = [link[5] for x in sources for link in lane_api.getLinks(x) if link[0] == merge]
        except Exception:
            continue
        if len(states) == len(sources) and all(state == 'Z' for state in states):
            found[merge] = sorted(sources)
    return found


class ZipperSlots:
    name = 'sumo-zipper-slots-v01'
    act = True
    same_road = False                    # also where two lanes of ONE road zip into a lane (ZipperSlotsLanes)

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SLOTS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        graph = env.graph
        self.merges = dict(merges_of(graph))
        if self.same_road:
            self.merges.update(same_road_zippers(graph, getattr(env.conn, 'lane', None)))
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


class ZipperSlotsLanes(ZipperSlots):
    """...and where two lanes of one road zip into a lane (the sandbox network's 2, at n129). Not in the
    release (arm av-v8-next)."""
    name = 'sumo-zipper-slots-v02'
    same_road = True


class ZipperSlotsSilent(ZipperSlots):
    name = 'sumo-zipper-slots-v01-silent'
    act = False

"""Chain forming on SUMO's driver: a hivemind car catches up with the hivemind car ahead and stays with it
(December 12, 2026).

The user: "i think they should be actively trying to form the chain for hivemind". Close following
(traffic/sumo_follow.py) only lowers the time gap of a car that is already within 80 m of a hivemind leader, and on
free-flowing road that almost never happens: more than half of the paired time was in queues under 10 mph.

Why pairs do not form at speed. Every automated car wants the same speed (the limit). SUMO's IDM accelerates by
a x [1 - (v / v0)^4 - (s* / s)^2]: when the car already drives its wished speed v0, the first two terms cancel and
ANY gap s leaves it braking a little, so it drifts back until the gap is very large. A car can only sit at a short
gap behind a leader that drives clearly slower than the car's own wished speed. That is true in a queue and false
on open road. So forming a chain at speed needs two things, and both are done here through the car's wished speed
(its speed factor), never through a speed command:

  catching up  a hivemind car whose leader is a hivemind car within `range_m`, routes shared for long enough, both
               at free speed: its wished speed rises to `chase_factor` x the limit (1.08: 5 mph over a 65 mph
               limit, inside the spread of the human drivers, whose factors run 0.8 to 1.2).
  staying      as the gap shrinks the wished speed rises further (`hold_factor` at `near_s`). The car cannot use
               it, the leader is in the way; it only takes the IDM's free-road term out, so close following's 0.8 s
               time gap is the gap the car really settles near.
  `ease_factor` below 1 (ChainFormEase) is the other way to close a gap: the head of the chain being chased drops
               a few mph for a while and nobody exceeds the limit ... except that staying still needs the
               follower's wished speed above the leader's speed, so the follower's factor rises all the same once
               it is near (its real speed stays the leader's).

While a car is catching up or staying, SUMO's speed-gain lane changes are off for it (otherwise a car that wants
to go faster than its leader overtakes it, which is the opposite of joining). Strategic changes (its route),
cooperative changes, keep-right and every safety check stay on, and so does SUMO's car-following: nothing here
commands a speed, so the setSpeed traps (comfortable-braking limit, jumps) do not apply. A car leaves the role the
next decision after its leader changes, stops being a hivemind car ahead in range, or the traffic slows below
`open_frac` of the limit; in a queue the plain close following does the work.

Stack after close following: UniformAV+traffic.sumo_follow:CloseFollow+...+traffic.sumo_chain:ChainForm.
`ChainMeter` changes nothing and measures chains the same way in every arm (stack it on av-off too).
Layer interface: Class(env, legs, seed), tick(), counts, release().
"""
from __future__ import annotations

from collections import defaultdict

DT = .1
SPEED_GAIN_BITS = 0b110000        # laneChangeMode bits 4-5: changes to gain speed
SETTINGS = dict(
    decide_s=0.5,
    range_m=300.,        # a hivemind car's position is known this far back (bumper gap to the car ahead)
    chase_factor=1.08,   # wished speed while catching up, times the limit
    hold_factor=1.5,     # wished speed once near (never reached: the leader is in the way)
    far_s=2.0,           # time gap above which the car is catching up (chase_factor) ...
    near_s=1.2,          # ... and below which it is staying (hold_factor); linear in between
    open_frac=0.75,      # only in traffic at this share of the limit or faster (car and leader)
    share_m=800.,        # routes must be shared for the catch plus this
    stall_s=40., stall_m=10.,   # a catch that has not closed stall_m in stall_s is given up ...
    rest_s=60.,          # ... and that leader is not tried again for this long
    max_chain=8,         # no catching up with a line already this long
    ease_factor=1.0,     # the chased chain's head slows to this share of its wished speed (1 = never)
    ease_max_s=45.,      # ... for at most this long, then not again for ease_rest_s
    ease_rest_s=120.,
    wind_m_s2=1.0,       # a released car that is above its own wished speed slows to it at this rate
)


def catch_factor(gap_s, s):
    """The wished-speed factor of a car `gap_s` seconds behind its hivemind leader."""
    if gap_s >= s['far_s']:
        return s['chase_factor']
    if gap_s <= s['near_s']:
        return s['hold_factor']
    w = (s['far_s'] - gap_s) / (s['far_s'] - s['near_s'])
    return s['chase_factor'] + w * (s['hold_factor'] - s['chase_factor'])


def shared_m(route, at, lead_route, lead_at, length):
    """Metres of road the two routes share from the leader's edge on (0 if the leader's edge is not ahead on the
    car's route). `route`/`at`: the car's edges and the index it is on; `length(edge)` in metres."""
    if at < 0 or lead_at < 0 or lead_at >= len(lead_route):
        return 0.
    try:
        j = route.index(lead_route[lead_at], at)
    except ValueError:
        return 0.
    total, i = 0., lead_at
    while j < len(route) and i < len(lead_route) and route[j] == lead_route[i]:
        total += length(route[j])
        j += 1
        i += 1
    return total


class ChainForm:
    name = 'sumo-chain-v01'
    comm = True

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SETTINGS, **(settings or {}))
        self.v, self.lane = env.conn.vehicle, env.conn.lane
        self.hive = frozenset(legs.hive)
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.saved = {}        # car -> (speed factor, top speed, lane-change mode) as they were
        self.leaving = {}      # car -> the same, while a released car slows to its own wished speed
        self.set = {}          # car -> the factor it has now
        self.catch = {}        # car -> [leader, since, best gap, time of best gap]
        self.rest = {}         # car -> (leader, until)
        self.eased = {}        # head -> [seconds eased, rest until]
        self._limit, self._len = {}, {}
        self.counts = defaultdict(int)
        env.__dict__['chain_factor'] = self.set     # for recorders: car -> its factor while catching up or staying

    # -- helpers ----------------------------------------------------------------------------------------------------
    def limit(self, lane_id):
        if lane_id not in self._limit:
            try:
                self._limit[lane_id] = self.lane.getMaxSpeed(lane_id)
            except Exception:
                self._limit[lane_id] = 0.
        return self._limit[lane_id]

    def length(self, edge):
        if edge not in self._len:
            try:
                self._len[edge] = self.lane.getLength(edge + '_0')
            except Exception:
                self._len[edge] = 0.
        return self._len[edge]

    def _open(self, st):
        lane = st['lane_id']
        if lane.startswith(':'):
            return st['speed'] >= 15.           # inside a junction: no limit of its own worth reading
        return st['speed'] >= self.s['open_frac'] * self.limit(lane)

    def _take(self, car, factor):
        if car in self.leaving:                    # back in a role before it had slowed to its own speed
            self.saved[car] = self.leaving.pop(car)
            try:
                self.v.setLaneChangeMode(car, self.saved[car][2] & ~SPEED_GAIN_BITS)
            except Exception:
                pass
        if car not in self.saved:
            try:
                saved = (self.v.getSpeedFactor(car), self.v.getMaxSpeed(car), self.v.getLaneChangeMode(car))
                self.v.setMaxSpeed(car, saved[1] * max(self.s['hold_factor'], 1.))
                self.v.setLaneChangeMode(car, saved[2] & ~SPEED_GAIN_BITS)
            except Exception:
                return
            self.saved[car] = saved
        if abs(self.set.get(car, -1.) - factor) > .004:
            try:
                self.v.setSpeedFactor(car, self.saved[car][0] * factor)
            except Exception:
                return
            self.set[car] = factor

    def _give_back(self, car, at_once=False):
        """The car's own wished speed, top speed and lane-change mode again. SUMO cuts a car that is above its
        wished speed down to it in ONE step (a car released at 70 mph on a 65 mph lane lost 2 m/s in 0.1 s: logged
        as braking at 9 m/s^2, ten times the hard brakes of close following alone). So a car that is faster than
        its own wished speed keeps a wished speed just under its current speed, lowered every step at
        `wind_m_s2`, until it is back at its own."""
        saved = self.saved.pop(car, None)
        self.set.pop(car, None)
        if saved is None:
            return
        try:
            self.v.setLaneChangeMode(car, saved[2])
            if not at_once and self._wind(car, saved):
                self.leaving[car] = saved
                return
            self.v.setSpeedFactor(car, saved[0])
            self.v.setMaxSpeed(car, saved[1])
        except Exception:
            pass

    def _wind(self, car, saved):
        """One step of slowing a released car to its own wished speed. False once it is there (or gone)."""
        st = self.env.states.get(car)
        if st is None:
            return False
        limit = self.limit(st['lane_id'])
        own = min(limit * saved[0], saved[1])
        target = st['speed'] - self.s['wind_m_s2'] * DT
        if limit <= 0. or target <= own:
            return False
        self.v.setSpeedFactor(car, target / limit)
        return True

    def _shared(self, car, lead):
        try:
            return shared_m(self.v.getRoute(car), self.v.getRouteIndex(car),
                            self.v.getRoute(lead), self.v.getRouteIndex(lead), self.length)
        except Exception:
            return 0.

    # -- one decision -----------------------------------------------------------------------------------------------
    def _decide(self, states, t):
        s, c = self.s, self.counts
        ahead = {}                                 # hivemind car -> (hivemind leader, gap m, gap s) when both at speed
        for car in self.hive:
            st = states.get(car)
            if st is None or not self._open(st):
                continue
            try:
                lead = self.v.getLeader(car, s['range_m'])
            except Exception:
                continue
            if not lead or lead[0] not in self.hive:
                continue
            ls = states.get(lead[0])
            if ls is None or not self._open(ls):
                continue
            ahead[car] = (lead[0], lead[1], lead[1] / max(st['speed'], 1.))

        def line_ahead(car):                       # the cars already in line in front of `car`, and its head
            n, head = 0, car
            while head in ahead and ahead[head][2] <= s['near_s'] and n < 2 * s['max_chain']:
                head = ahead[head][0]
                n += 1
            return n, head

        want, heads = {}, defaultdict(int)
        for car, (lead, gap, gap_s) in ahead.items():
            if gap_s > s['near_s']:                # still to catch: is it worth it?
                r = self.rest.get(car)
                if r and r[0] == lead and t < r[1]:
                    self.catch.pop(car, None)
                    continue
                k = self.catch.get(car)
                if k is None or k[0] != lead:
                    n, _ = line_ahead(lead)
                    if n + 1 >= s['max_chain']:
                        c['skipped_line_full'] += 1
                        continue
                    closing = max(s['chase_factor'] - 1., 0.) + max(1. - s['ease_factor'], 0.)
                    if closing <= 0. and gap_s > s['far_s']:
                        continue                   # nothing closes the gap (the staying-only control)
                    need = (gap - s['near_s'] * states[car]['speed']) / max(closing, .01)
                    if closing > 0. and self._shared(car, lead) < need + s['share_m']:
                        c['skipped_routes_part'] += 1
                        self.rest[car] = (lead, t + 10.)
                        continue
                    k = self.catch[car] = [lead, t, gap, t]
                    c['catches_started'] += 1
                elif gap < k[2] - s['stall_m'] or lead in self.catch:    # a leader that is itself catching up: wait
                    k[2], k[3] = min(gap, k[2]), t
                elif t - k[3] > s['stall_s']:
                    c['catches_given_up'] += 1
                    self.catch.pop(car)
                    self.rest[car] = (lead, t + s['rest_s'])
                    continue
                c['catching_car_s'] += s['decide_s']
                if s['ease_factor'] < 1.:
                    heads[line_ahead(lead)[1]] += 1
            else:
                if self.catch.pop(car, None) is not None:
                    c['catches_joined'] += 1
                c['staying_car_s'] += s['decide_s']
            want[car] = catch_factor(gap_s, s)
        for car in [x for x in self.catch if x not in want]:
            self.catch.pop(car)
            c['catches_lost'] += 1
        for head in heads:                         # the chased line's head eases off, within its budget
            if head in want or head not in states:
                continue
            e = self.eased.setdefault(head, [0., 0.])
            if t < e[1]:
                continue
            e[0] += s['decide_s']
            if e[0] >= s['ease_max_s']:
                e[0], e[1] = 0., t + s['ease_rest_s']
            want[head] = s['ease_factor']
            c['easing_car_s'] += s['decide_s']
        if not self.comm:
            return
        for car in [x for x in self.saved if x not in want]:
            self._give_back(car)
        for car, factor in want.items():
            self._take(car, factor)

    def tick(self):
        for car in list(self.leaving):
            saved = self.leaving[car]
            try:
                if not self._wind(car, saved):
                    self.leaving.pop(car)
                    self.v.setSpeedFactor(car, saved[0])
                    self.v.setMaxSpeed(car, saved[1])
            except Exception:
                self.leaving.pop(car, None)
        if self.steps % self.every == 0:
            self._decide(self.env.states, round(self.env.time - getattr(self.env, 'start_time', 0.), 1))
        self.steps += 1

    def release(self):
        for car in list(self.saved):
            self._give_back(car, at_once=True)
        for car, saved in list(self.leaving.items()):
            try:
                self.v.setSpeedFactor(car, saved[0])
                self.v.setMaxSpeed(car, saved[1])
            except Exception:
                pass
        self.leaving.clear()
        self.catch.clear()


class ChainFormSilent(ChainForm):
    """Changes nothing; counts the catches there would have been."""
    name = 'sumo-chain-v01-silent'
    comm = False


class ChainFormEase(ChainForm):
    """Nobody is asked to drive over the limit to catch up: the head of the chased line drops to 92% of its speed
    (5 mph at 65) for up to 45 s and the car behind closes at the limit."""
    name = 'sumo-chain-v01-ease'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(dict(chase_factor=1.0, ease_factor=.92), **(settings or {})))


class ChainFormBoth(ChainForm):
    """Both: the car behind at +5 mph and the head easing 5 mph."""
    name = 'sumo-chain-v01-both'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(dict(ease_factor=.92), **(settings or {})))


class ChainFormHold(ChainForm):
    """Control: no catching up. Only the staying part: a car that happens to come within `far_s` of a hivemind
    leader at speed gets the raised wished speed, so it can settle at the short gap. Nobody exceeds the limit to
    close a gap. Separates "cars drive 5 mph faster" from "cars hold the short gap at speed"."""
    name = 'sumo-chain-v01-hold-only'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(dict(chase_factor=1.0), **(settings or {})))


class FasterAlways:
    """Control: no chains at all. Every hivemind car's wished speed is `chase_factor` x the limit all the time
    (what a catching car is allowed). If this does as well as ChainForm, the gain was the speeding."""
    name = 'sumo-chain-v01-faster-always'

    def __init__(self, env, legs, seed, settings=None):
        f = dict(SETTINGS, **(settings or {}))['chase_factor']
        v = env.conn.vehicle
        self.counts = dict(cars=0)
        for car in sorted(legs.hive):
            v.setMaxSpeed(car, v.getMaxSpeed(car) * f)
            v.setSpeedFactor(car, v.getSpeedFactor(car) * f)
            self.counts['cars'] += 1

    def tick(self):
        pass


# ----------------------------------------------------------------------------------------------------- the measure
GAP_EDGES = (0.8, 1.0, 1.2, 1.5, 2.0, 3.0)      # seconds of time gap (bumper gap less the standstill gap, over speed)
OPEN_M_S, QUEUE_M_S = 22., 4.5                  # "open road": 22 m/s (49 mph) or faster; a queue: under 10 mph
LINK_S = 1.2                                    # two hivemind cars are linked at this time gap or less


class ChainMeter:
    """Counts, every second after the warm-up, where each hivemind car is relative to a hivemind leader. Changes
    nothing, so the same numbers exist for every arm.

    counts (car-seconds): `<band>_car_s` (band: open, mid, queue by the car's own speed), `<band>_hive_lead_car_s`
    (the leader within 300 m is a hivemind car), `<band>_gap_le_<x>` (that leader is within x seconds, cumulative),
    `<band>_linked_car_s` (in a chain: linked ahead or behind at LINK_S or less), `open_line_<n>_car_s` (in a line
    of n cars, 5 = five or more), `open_gap_s_sum_x100` over cars with a hivemind leader within 3 s (mean gap).
    """
    name = 'chain-meter-v01'

    def __init__(self, env, legs, seed, settings=None):
        self.env = env
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.warmup_s = float(getattr(legs, 'warmup_s', 0.) or 0.)
        self.every = int(round(1. / DT))
        self.steps = 0
        self.counts = defaultdict(int)

    def tick(self):
        self.steps += 1
        if self.steps % self.every:
            return
        t = self.env.time - getattr(self.env, 'start_time', 0.)
        if t <= self.warmup_s:
            return
        self.measure(self.env.states)

    def measure(self, states):
        c = self.counts
        link, band_of = {}, {}
        for car in self.hive:
            st = states.get(car)
            if st is None:
                continue
            v = st['speed']
            band = 'open' if v >= OPEN_M_S else 'queue' if v < QUEUE_M_S else 'mid'
            band_of[car] = band
            c[f'{band}_car_s'] += 1
            try:
                lead = self.v.getLeader(car, 300.)
            except Exception:
                continue
            if not lead or lead[0] not in self.hive:
                continue
            c[f'{band}_hive_lead_car_s'] += 1
            gap_s = lead[1] / max(v, 1.)
            for edge in GAP_EDGES:
                if gap_s <= edge:
                    c[f'{band}_gap_le_{edge}'] += 1
            if gap_s <= GAP_EDGES[-1] and band == 'open':
                c['open_gap_n'] += 1
                c['open_gap_s_sum_x100'] += int(round(100. * gap_s))
            if gap_s <= LINK_S:
                link[car] = lead[0]
        behind = {lead: car for car, lead in link.items()}
        for car, band in band_of.items():
            if car in link or car in behind:
                c[f'{band}_linked_car_s'] += 1
                if band == 'open':
                    n, x = 1, car
                    while x in link and n < 50:
                        x, n = link[x], n + 1
                    x = car
                    while x in behind and n < 50:
                        x, n = behind[x], n + 1
                    c[f'open_line_{min(n, 5)}_car_s'] += 1

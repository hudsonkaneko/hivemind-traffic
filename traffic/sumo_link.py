"""The link as earlier braking only (release v5, December 13, 2026).

`LinkBrake` sits between the link and SUMO's driver: SUMO's model and all its checks stay in charge of every car, and
the link can only send a hivemind car a LOWER speed, the step its hivemind leader brakes. Nothing is handed over.

The full link controller that took the leader's acceleration and drove the car itself (`LinkFollow`, `LinkFollowV2`)
is not in this file: it had low-speed rear-end collisions in three versions because SUMO's safe-speed check had to be
off for the car it drove. It stays on branch `tight-link-following-v4` (documentation/tight-following-v4.md).
Layer interface: Class(env, legs, seed), tick(), counts, release().
"""
from __future__ import annotations

from collections import defaultdict

DT = .1
MAX_DECEL_BIT = 4                        # SUMO speed mode bit: braking held to the comfortable value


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

    def tick(self):
        s, c, states = self.s, self.counts, self.env.states
        before, now = self.speed, {car: st['speed'] for car, st in states.items()}
        self.speed = now
        for car in self.hive:
            st = states.get(car)
            if st is None:
                self.held.pop(car, None)
                continue
            v = st['speed']
            need = 0.
            try:
                lead = self.v.getLeader(car, s['look_m']) if v > s['min_speed'] else None
            except Exception:
                lead = None
            if lead and lead[0] in self.hive and lead[0] in states and lead[0] in before:
                other = states[lead[0]]
                same_road = st['lane_id'].rpartition('_')[0] == other['lane_id'].rpartition('_')[0]
                gap = max(lead[1], 0.)                       # beyond the car's minimum gap
                if same_road and gap <= min(s['engage_m'], s['engage_s'] * v):
                    c['linked_car_steps'] += 1
                    v_lead = other['speed']
                    need = min(0., (v_lead - before[lead[0]]) / DT)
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


class LinkBrakeSmooth(LinkBrake):
    """Release v6: LinkBrake + a slow close-up (December 14, 2026; the user: "why arent they able to just be very close
    and mimick the braking pressure and magnitude of the leader?"). A trace of v5's hard brakes found the waves start
    in the middle of a line, where a hivemind car is still closing on its hivemind leader (about 2.5 m/s at about
    10 m) when that leader brakes: copying the leader's braking is then not enough. Here a linked car may close on its
    leader only as fast as it could stop closing at `close_brake` (1 m/s^2) before reaching the tight gap:
        speed cap = v_leader + sqrt(2 * close_brake * (gap - tight_tau * v_leader))
    Above the cap the car is sent v - `ease` * dt (gentle). Like LinkBrake it can only slow a car, SUMO's safe-speed
    check stays on, and nothing is handed over. Measured on the release build (2,000 cars, 80%, 3 seeds): hard brakes -13%
    against v5 in every seed, same distance and gap; at 1,400 cars mixed. 0 collisions."""
    name = 'sumo-link-brake-smooth-v01'
    SETTINGS = dict(LinkBrake.SETTINGS, close_brake=1., ease=1.5, cap_min_speed=3., tight_tau=.4)

    def tick(self):
        real, sent = self.v, {}

        class _Rec:                      # what LinkBrake sends this step, so the cap only ever goes lower
            def __getattr__(_, k):
                return getattr(real, k)

            def setSpeed(_, car, x):
                if x >= 0:
                    sent[car] = x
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
                    self.v.setSpeedMode(car, mode & ~MAX_DECEL_BIT)      # the safe-speed check stays on
                    c['engaged'] += 1
                self.v.setSpeed(car, max(0., want))
                c['close_cap_steps'] += 1
            except Exception:
                self._free(car)


class LinkBrakeEase(LinkBrakeSmooth):
    """Release v7 (arm av-v7): v6's link with an eased let-off. When the link stops braking a
    car, the car is not handed straight back to SUMO in one step (braking at, say, 3 m/s^2 one step and SUMO's own
    acceleration the next: the sawtooth seen in merge queues). Instead its braking is wound down at `let_off_jerk`
    (m/s^3) over the next steps, and the car is handed back once the eased braking reaches 0. Like LinkBrake, it can only
    send a lower speed than SUMO's own, with the safe-speed check on."""
    name = 'sumo-link-brake-ease-v01'
    SETTINGS = dict(LinkBrakeSmooth.SETTINGS, let_off_jerk=4.)

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, settings)
        self.cmd_a = {}                  # car -> the braking (m/s^2, < 0) it was sent last step

    def _let_off_jerk(self, car, a):
        """How fast (m/s^3) the braking `a` of a car the link has let go is wound down this step."""
        return self.s['let_off_jerk']

    def tick(self):
        real, sent, freed = self.v, {}, []

        class _Rec:
            def __getattr__(_, k):
                return getattr(real, k)

            def setSpeed(_, car, x):
                if x >= 0:
                    sent[car] = x
                else:
                    freed.append(car)
                real.setSpeed(car, x)
        states = self.env.states
        self.v = _Rec()
        try:
            super().tick()
        finally:
            self.v = real
        s, c = self.s, self.counts
        nxt = {}
        for car, x in sent.items():
            st = states.get(car)
            if st is not None:
                nxt[car] = min(0., (x - st['speed']) / DT)
        if self.act:
            for car in freed:
                a = self.cmd_a.get(car)
                st = states.get(car)
                if a is None or a >= 0 or st is None or car in sent:
                    continue
                a = min(0., a + self._let_off_jerk(car, a) * DT)
                if a >= -1e-6:
                    continue
                try:
                    mode = self.v.getSpeedMode(car)
                    self.held[car] = mode
                    self.v.setSpeedMode(car, mode & ~MAX_DECEL_BIT)
                    self.v.setSpeed(car, max(0., st['speed'] + a * DT))
                    nxt[car] = a
                    c['eased_steps'] += 1
                except Exception:
                    self._free(car)
        self.cmd_a = nxt


class LinkBrakeWish(LinkBrakeEase):
    """Release v8 candidate: v7's link, which also sends the wishes to go slower that the merging rules leave in
    `env.speed_wishes` each step (traffic/sumo_merge.py: a follower easing back for a hivemind car that needs its lane,
    a line opening a slot before a zipper merge). Per car the LOWEST of the link's braking and the wishes is sent; a
    wish above the car's speed is dropped (it would be a command to speed up). When a wish ends the car is let off
    as after link braking (`let_off_jerk`). SUMO's safe speed stays on top, as for every command of this file."""
    name = 'sumo-link-brake-wish-v01'

    def tick(self):
        wishes = self.env.__dict__.get('speed_wishes')
        if not wishes or not self.act:
            super().tick()
            if wishes:
                wishes.clear()
            return
        real, sent = self.v, {}

        class _Rec:                      # what the link sends this step: a wish only ever goes lower
            def __getattr__(_, k):
                return getattr(real, k)

            def setSpeed(_, car, x):
                if x >= 0:
                    sent[car] = x
                else:
                    sent.pop(car, None)
                real.setSpeed(car, x)
        states = self.env.states
        self.v = _Rec()
        try:
            super().tick()
        finally:
            self.v = real
        c = self.counts
        for car, want in wishes.items():
            st = states.get(car)
            if st is None or car not in self.hive or want > st['speed'] + 1e-9:
                continue
            if car in sent and sent[car] <= want:
                continue
            try:
                if car not in self.held:
                    mode = self.v.getSpeedMode(car)
                    self.held[car] = mode
                    self.v.setSpeedMode(car, mode & ~MAX_DECEL_BIT)      # the safe-speed check stays on
                self.v.setSpeed(car, max(0., want))
                self.cmd_a[car] = min(0., (want - st['speed']) / DT)
                c['wish_steps'] += 1
            except Exception:
                self._free(car)
        wishes.clear()


class LinkBrakeWishShort(LinkBrakeWish):
    """...with a bounded let-off. A candidate (arm av-v8-next), not release v8's link. v7 winds any braking down at
    4 m/s^3. After braking of up to 3.5 m/s^2 that takes at most 1.5 m/s more off the car. After a copy of SUMO's
    emergency braking (9 m/s^2: a leader that a zipper or a lane change stopped short for a step or two) it took
    2.3 s and another 10 m/s: the follower came to a halt on an open road, its leader long gone (two full stops of
    release v8 in the 3D view's traffic were traced to this). A let-off here takes at most `let_off_dv` m/s off: its
    rate is set when it starts, to braking^2 / (2 x let_off_dv) if that is more than `let_off_jerk`. Braking under
    3.5 m/s^2 is let off as in v7."""
    name = 'sumo-link-brake-wish-v02'
    SETTINGS = dict(LinkBrakeWish.SETTINGS, let_off_dv=1.5)

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, settings)
        self.letting = {}                # car -> (the rate of its let-off, the braking it will have next step)

    def _let_off_jerk(self, car, a):
        jerk, expected = self.letting.get(car, (None, None))
        if jerk is None or abs(a - expected) > 1e-6:           # a new let-off: one rate for all of it
            jerk = max(self.s['let_off_jerk'], a * a / (2. * self.s['let_off_dv']))
            if jerk > self.s['let_off_jerk']:
                self.counts['let_offs_shortened'] += 1
        self.letting[car] = (jerk, min(0., a + jerk * DT))
        return jerk

    def release(self):
        super().release()
        self.letting.clear()

"""Close following on SUMO's driver: a hivemind car keeps a short time gap behind another hivemind car
(December 11, 2026).

Why this exists: the control run for queue discharge. With every automated car at a 0.8 s time gap all the time
and no hivemind logic (`traffic.sumo_queue:ShortGapAlways`), 1,000 cars at 100% share completed 26% more goals
than with the layers off (two seeds, 20 minutes), more than queue discharge alone (+7%, +16%) and more than all the
layers stacked (+11%, +17%). The gain is the following gap. The gap a lone automated car can hold is limited by
what it can sense; behind a car that shares its braking it can be shorter. So the rule here is the connected one:
the short gap only behind a hivemind leader, the car's own gap behind anyone else.

The layer: every `decide_s` each hivemind car looks at its leader (within `look_m`). Leader is a hivemind car: its
time gap moves towards `tau_s`. Otherwise (regular leader, no leader): back towards its own. The time gap moves by
at most `step_s` per decision, so a car whose leader changes to a regular car opens the gap over about
(own - tau_s) / step_s decisions instead of braking for it at once. SUMO's car-following, safe speed and
lane-change checks stay on throughout; nothing here can make a car drive closer than SUMO's own safe gap.

`CloseFollowSilent` changes nothing and counts. Layer interface: Class(env, legs, seed), tick(), counts, release().
Do not stack with `QueueDischarge` (this includes it: a queue of hivemind cars already has the short gap).
"""
from __future__ import annotations

from collections import defaultdict

DT = .1
SETTINGS = dict(
    decide_s=0.5,
    look_m=80.,      # a leader further than this is no leader
    tau_s=0.8,       # the time gap behind a hivemind leader
    step_s=0.05,     # the time gap moves this much per decision at most (0.1 s of gap per second)
    # The link can fail (for the fallback's cost, `CloseFollowLink10` / `CloseFollowLink30`): time is cut into blocks
    # of `link_block_s`, and in each block a car's link to the car ahead is down with probability `link_down`. With
    # the link down the car falls back to its own time gap, as behind a regular car.
    link_down=0., link_block_s=10.,
    # Closing the gap again can be quicker than opening it (None: the same `step_s`). Opening stays gentle because it
    # asks the car to drop back; closing only lets it catch up. `CloseFollowLink10Fast` / `30Fast` use 0.2 per
    # decision (0.4 s of gap per second: 1.5 -> 0.8 s in under 2 s instead of 7).
    close_step_s=None,
)


class CloseFollow:
    name = 'sumo-follow-v01'
    comm = True

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.own, self.now = {}, {}       # car -> its own time gap, the one it has now
        self.counts = defaultdict(int)

    def _decide(self, states):
        s, c = self.s, self.counts
        for car in self.hive:
            if car not in states:
                continue
            try:
                if car not in self.own:
                    self.own[car] = self.now[car] = self.v.getTau(car)
                lead = self.v.getLeader(car, s['look_m'])
            except Exception:
                continue
            own = self.own[car]
            held = (self.env.__dict__.get('tau_holds') or {}).get(car)
            if held is not None:          # another layer holds this car's time gap for now (traffic/sumo_gap.py):
                self.now[car] = held      # leave it, and go on from that value once it lets go
                c['held_car_s'] += s['decide_s']
                continue
            behind_hive = bool(lead and lead[0] in self.hive)
            if behind_hive and s['link_down'] > 0. and self._down(car):
                behind_hive = False
                c['link_down_car_s'] += s['decide_s']
            c['behind_hive_car_s' if behind_hive else 'behind_other_car_s'] += s['decide_s']
            if not self.comm or own <= s['tau_s']:
                continue
            goal = self._tight(states[car]['speed']) if behind_hive else own
            now = self.now[car]
            if abs(goal - now) < 1e-6:
                continue
            new = min(goal, now + s['step_s']) if goal > now else max(goal, now - (s['close_step_s'] or s['step_s']))
            try:
                self.v.setTau(car, new)
            except Exception:
                continue
            self.now[car] = new
            if new == s['tau_s']:
                c['short_gap_reached'] += 1

    def _tight(self, v):
        return self.s['tau_s']

    def _down(self, car):
        import random
        block = int(self.env.time // self.s['link_block_s'])
        return random.Random(f'{self.seed}:{car}:{block}').random() < self.s['link_down']

    def tick(self):
        if self.steps % self.every == 0:
            self._decide(self.env.states)
        self.steps += 1

    def release(self):
        for car, own in self.own.items():
            try:
                self.v.setTau(car, own)
            except Exception:
                pass
        self.own.clear()
        self.now.clear()


class CloseFollowSilent(CloseFollow):
    """Changes nothing; counts the time behind hivemind and other leaders."""
    name = 'sumo-follow-v01-silent'
    comm = False


class CloseFollowLink10(CloseFollow):
    """Close following with each car's link down 10% of the time (10 s blocks): the fallback's cost."""
    name = 'sumo-follow-v01-link10'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, link_down=.1))


class CloseFollowLink30(CloseFollow):
    """...down 30% of the time."""
    name = 'sumo-follow-v01-link30'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, link_down=.3))


class CloseFollowLink10Fast(CloseFollow):
    """Link down 10% of the time, the gap closed again four times quicker once the link is back."""
    name = 'sumo-follow-v01-link10-fast'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, link_down=.1, close_step_s=.2))


class CloseFollowLink30Fast(CloseFollow):
    """...down 30% of the time."""
    name = 'sumo-follow-v01-link30-fast'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, link_down=.3, close_step_s=.2))


class CloseFollowFast(CloseFollow):
    """Link always up, the quicker closing alone (the reference for the two above)."""
    name = 'sumo-follow-v01-fast'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, close_step_s=.2))


# Much closer following over the link (the user, December 12, 2026: "THEY CAN LITERALLY KNOW WHEN ANYONE IN THE LINK IS
# GOING TO BRAKE OR ACCELERATE THEY SHOUL DBE ABLE TO RIGHT UP ON EACH OHTER"). The same rule as `CloseFollow` with a
# time gap of 0.3 to 0.5 s behind a hivemind leader. SUMO's cars already react to their leader within one 0.1 s step
# with exact knowledge, which is what a car on the link has and a car on its own sensors has not: in the braking
# model (experiments/shared_brake_test.py, 29 m/s, equal brakes) a 0.3 to 0.5 s gap is safe with the link at every
# lag tried and crashes on sensors alone from a 0.5 s lag on; with a follower that brakes weaker than its leader it
# crashes even with the link. The gap opens twice as fast as `CloseFollow`'s when the leader stops being a hivemind
# car or the link is down (0.2 s of gap per second), and closes at 0.4 s per second.
class TightFollow(CloseFollow):
    name = 'sumo-follow-tight-04'
    tight_s = .4

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(dict(tau_s=self.tight_s, step_s=.1, close_step_s=.2), **(settings or {})))


class TightFollow03(TightFollow):
    name = 'sumo-follow-tight-03'
    tight_s = .3


class TightFollow05(TightFollow):
    name = 'sumo-follow-tight-05'
    tight_s = .5


class TightFollowLink10(TightFollow):
    """...with the link down 10% of the time (10 s blocks): the car opens to its own gap and closes again."""
    name = 'sumo-follow-tight-04-link10'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, link_down=.1))


class TightFollowSpeed(TightFollow):
    """Tight gap only at speed (December 14, 2026; hard-brake trace: 70% of v5's hard brakes are at 11-34 mph inside
    queues, where a 0.4 s gap leaves no room to match a braking leader gently). Time gap 0.4 s at or above 35 mph,
    0.8 s (close following, v3) at or under 20 mph, straight line between."""
    name = 'sumo-follow-tight-04-speed'
    slow_ms, fast_ms, slow_tau = 8.94, 15.65, .8

    def _tight(self, v):
        f = min(1., max(0., (v - self.slow_ms) / (self.fast_ms - self.slow_ms)))
        return round(self.slow_tau + f * (self.s['tau_s'] - self.slow_tau), 2)

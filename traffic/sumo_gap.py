"""A gap on request in a hivemind platoon, on SUMO's driver (December 12, 2026).

The user: "hivemind cars can request a gap in the line and they'll make it fast bc they can all accelerate/brake".
The need for it was measured the same day: cars 0.8 s apart leave no hole, and launch matching, which packed the
line tighter, raised missed exits from 122 to 172 (1,000 cars, 80% share, 20 min, seed 1).

What went wrong before, and what this does instead:
  - v01 (`IntentCoop`/`SumoHive`) and the upstream helpers (`IntentAhead`) opened holes with speed commands. Speed
    commands made SUMO brake hard, slowed the asking car, and (until `send_wish`) stopped the commanded car from
    emergency braking: collisions in the stacked arm.
  - Here nobody gets a speed command and no SUMO check is switched off. The car that would be the new follower (a
    hivemind car in the wanted lane, just behind the asking car's position) is given a longer following distance
    behind ITS leader for a few seconds: its time gap rises to `open_tau_s` and its standstill gap to `open_gap_m`,
    in small steps. SUMO's own car-following then drops it back smoothly, the cars behind it follow (they are at
    0.8 s behind it), and a hole opens in front of it, beside the asking car. The asking car is never slowed; it
    changes as soon as the hole is a platoon-sized one (0.8 s either side: the pair is linked), by the same early
    lane-change request as `IntentAhead`. If it sits too close behind the car that will be its leader it eases off a
    little (at most 1.5 m/s under its speed, at 0.5 m/s^2) to line up with the hole. When the change is done, or after `hold_s`, the helper's distances go
    back, and close following closes it up behind its new leader.

Arms:
  PlatoonGap        the request goes over the link: the helper starts on the next decision.
  PlatoonGapSense   the control: no link. The helper acts only once it could have seen the indicator: the asking car
                    within `see_m` beside or ahead of it, and `sense_s` later.
  PlatoonGapSilent  nobody opens anything; the early lane change alone (what `IntentAheadSilent` is).

Stack after close following: UniformAV+traffic.sumo_follow:CloseFollow+traffic.sumo_gap:PlatoonGap.
"""
from __future__ import annotations

from traffic.sumo_hive import IntentAhead, send_wish

GAP = dict(
    # a hole between two linked cars may be platoon-sized
    front_s=0.8, rear_s=0.8, min_m=3.,
    pin_s=0.,
    help_from_s=120., help_until_s=-1e9,   # from first need until the change is done (no speed command is involved)
    blocked_for_s=1.0,
    hold_s=15., rest_s=5.,
    open_tau_s=2.0,        # the helper's time gap while it opens the hole (two platoon gaps and the car between)
    open_gap_m=9.,         # ...and its standstill gap (so a hole opens in a creeping queue too)
    tau_step_s=0.15,       # per decision (0.5 s): 0.8 -> 2.0 s in 4 s
    gap_step_m=1.0,
    see_m=30., sense_s=1.0,
    # The asking car lines up with the hole: while the hole is still short AHEAD of it (it sits too close behind the
    # car that will be its leader), it eases off, by at most `ease_under_m_s` under the speed it had and no faster
    # than `ease_m_s2`. Without this the helper drops back and the asking car stays level with the wrong end of the
    # hole: 302 of 483 helps timed out in the first smoke run (600 cars, 3 min).
    ease_under_m_s=1.5, ease_m_s2=0.5,
    # After the help the helper's time gap goes back to what it was. close_step_s None: close following does it at
    # its own pace (0.05 s per decision: 2.0 -> 0.8 s takes 12 s). A number: this layer does it, that much per
    # decision (`PlatoonGapFast`: 0.3, about 2 s).
    close_step_s=None,
    ease=True,             # the asking car may ease off to line up with the hole
    queue_m_s=5.,          # counters only: a request from a car slower than this counts as "in a queue"
)


class PlatoonGap(IntentAhead):
    name = 'platoon-gap-v01-link'
    linked = True

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(GAP, **(settings or {})))
        self.open = {}         # helper -> dict(tau0, gap0, tau, gap, from)
        self.closing = {}      # helper -> dict(tau, to)

    def _holds(self):
        return self.env.__dict__.setdefault('tau_holds', {})

    def _helper_refusal(self, car, w, rear, states, t):
        if rear is None or rear not in self.hive:
            return 'no_hivemind_follower'
        h = states.get(rear)
        if h is None:
            return 'gone'
        if rear in self.helping or rear in self.jobs:
            return 'busy'
        if t < self.rest.get(rear, -1.):
            return 'resting'
        if h['lane_id'].startswith(':'):
            return 'junction'
        own = self.windows.get(rear)
        if own is not None and own['slack'] < w['slack'] + self.a['own_margin_s']:
            return 'own_intent'
        if not self._hears(car, rear, states):
            return 'far'
        return None

    def _ready(self, job, states, t):
        """May the helper act yet? Over the link: at once."""
        return True

    def _end(self, asker, why):
        job = self.jobs.get(asker)
        helper = job['rear'] if job else None
        if job and job.get('where'):
            self.counts[f"ended_{why}_{job['where']}"] += 1
        if job and job.get('eased'):
            try:
                send_wish(self.v, asker, None)
            except Exception:
                pass
        super()._end(asker, why)
        r = self.open.pop(helper, None) if helper is not None else None
        if r is not None:
            try:
                self.v.setMinGap(helper, r['gap0'])
                self.v.setTau(helper, r['tau'])        # close following takes it from here (it reads tau_holds)
            except Exception:
                pass
            if self.a['close_step_s'] and r['tau'] > r['tau0']:
                self.closing[helper] = dict(tau=r['tau'], to=r['tau0'])      # still held: closed by `_close`
            else:
                self._holds().pop(helper, None)

    def _close(self):
        step = self.a['close_step_s']
        for helper, r in list(self.closing.items()):
            if helper in self.open:                # helping again already
                self.closing.pop(helper)
                continue
            r['tau'] = max(r['to'], r['tau'] - step)
            try:
                self.v.setTau(helper, r['tau'])
            except Exception:
                r['tau'] = r['to']
            self._holds()[helper] = r['tau']
            self.counts['closing_car_s'] += self.a['decide_s']
            if r['tau'] <= r['to']:
                self.closing.pop(helper)
                self._holds().pop(helper, None)

    def tick(self):
        states, a = self.env.states, self.a
        self._motion(states)
        decide = self.steps % self.every == 0
        if decide:
            self._decide(states)
            if self.relaxed:
                self._restore(self.env.time)
        self.steps += 1
        if self.steps % 300 == 0:
            self.write()
        if not decide:
            return
        t = self.env.time
        if self.closing:
            self._close()
        for asker, job in list(self.jobs.items()):
            helper = job['rear']
            if asker not in states or helper not in states:
                self._end(asker, 'gone')
                continue
            if not self._ready(job, states, t):
                self.counts['waiting_to_see'] += 1
                continue
            r = self.open.get(helper)
            try:
                if r is None:
                    was = self.closing.pop(helper, None)
                    tau0, gap0 = self.v.getTau(helper), self.v.getMinGap(helper)
                    if was is not None:
                        tau0 = was['to']
                    r = self.open[helper] = dict(tau0=tau0, gap0=gap0, tau=self.v.getTau(helper), gap=gap0)
                    self.counts['opened'] += 1
                    job['where'] = 'queue' if states[asker]['speed'] < a['queue_m_s'] else 'moving'
                    self.counts[f"opened_{job['where']}"] += 1
                r['tau'] = min(max(a['open_tau_s'], r['tau0']), r['tau'] + a['tau_step_s'])
                r['gap'] = min(max(a['open_gap_m'], r['gap0']), r['gap'] + a['gap_step_m'])
                self.v.setTau(helper, r['tau'])
                self.v.setMinGap(helper, r['gap'])
                self._holds()[helper] = r['tau']
                self.counts['open_car_s'] += a['decide_s']
            except Exception:
                self._end(asker, 'error')
                continue
            try:
                short_front, _, _ = self._room(asker, job['delta'], states)
                v = states[asker]['speed']
                v0 = job.setdefault('asker_v0', v)
                if a['ease'] and short_front > 0. and v > max(0., v0 - a['ease_under_m_s']):
                    send_wish(self.v, asker, max(v0 - a['ease_under_m_s'], v - a['ease_m_s2'] * a['decide_s'], 0.))
                    job['eased'] = True
                    self.counts['asker_eased_car_s'] += a['decide_s']
                elif job.get('eased') and short_front <= 0.:
                    send_wish(self.v, asker, None)
                    job['eased'] = False
            except Exception:
                pass

    def release(self):
        for asker in list(self.jobs):
            self._end(asker, 'released')
        super().release()


class PlatoonGapSense(PlatoonGap):
    """The control: the helper acts on the indicator it sees, not on a message."""
    name = 'platoon-gap-v01-sensors'
    linked = False

    def _ready(self, job, states, t):
        a = self.a
        if 'seen' not in job:
            me, it = states[job['rear']], states[job['asker']]
            import math
            if math.hypot(me['x'] - it['x'], me['y'] - it['y']) > a['see_m']:
                return False
            job['seen'] = t
        return t - job['seen'] >= a['sense_s']


class PlatoonGapSilent(PlatoonGap):
    """Nobody opens a hole: the early lane change alone."""
    name = 'platoon-gap-v01-silent'
    comm = False


class PlatoonGapLate(PlatoonGap):
    """Requests only in the last 30 s of slack, after 3 s blocked: few helps, for the cars that would otherwise
    miss. (The first version asked from 120 s out after 1 s: 5,387 helps in 20 minutes at 1,000 cars, 60 helpers
    at a long gap at any moment, goals -14% and lane-drop flow -26% against close following alone.)"""
    name = 'platoon-gap-v01-late'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, help_from_s=30., blocked_for_s=3., hold_s=10.))


class PlatoonGapFast(PlatoonGap):
    """The hole is closed again in about 2 s instead of 12 (the suspected flaw of the first version)."""
    name = 'platoon-gap-v01-fast'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, close_step_s=.3))


class PlatoonGapFastNoEase(PlatoonGap):
    """...and the asking car is never eased off (to see what the easing costs)."""
    name = 'platoon-gap-v01-fast-noease'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, close_step_s=.3, ease=False))


class PlatoonGapFastShort(PlatoonGap):
    """...and a help lasts at most 8 s instead of 15."""
    name = 'platoon-gap-v01-fast-short'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, close_step_s=.3, hold_s=8.))

"""Wave smoothing for hivemind cars: a speed-target cap (design: Claude Doc "Hivemind wave smoothing: design plan v01").

Pure arithmetic, no SUMO and no environment import, so it can be tested alone. The driver applies `Smoother.cap`
to its own speed target in `RuleExpert._target`; `compose`'s safety terms (IDM, following bound) stay in the minimum,
so the cap can only lower a target, never override a safety term.

Two modes:
- 'horizon' (radio): the nearest slow zone ahead on the car's route, from the road reports (`Horizon`). The car eases
  at `b_s` so it meets the zone at the zone's MEAN speed (not its minimum): it drives through at a steady speed and
  its gap absorbs the oscillation.
- 'local' (radio off): PI with saturation (Stern et al. 2018, experiment C): the car's own mean speed over the last
  `window_s` plus a catch-up term from its gap, with the gap limits scaled to highway speed.

Limits in both: the capped target moves by at most `rate_m_s2` per second; above the gap ceiling the cap is lifted
(an open gap invites cut-ins) until the gap is back under `reclose_s`; a stale horizon releases the cap at the rate
limit.
"""
from __future__ import annotations

import collections
import math

SETTINGS = dict(
    mode='off',              # 'off', 'local' or 'horizon'
    b_s=.5,                  # easing toward a zone, m/s^2
    b_near=1.,               # ...when the zone is within near_m
    near_m=150.,
    d0_m=30.,                # meet the zone this far before it
    wave_speed=-4.5,         # a moving wave's speed along the road, m/s (upstream)
    rate_m_s2=.5,            # how fast the capped target may move
    gain_per_s=0.,           # > 0: the cap closes on its goal at gain x (what is left) per second, at most the rate
    ceiling_s=3., ceiling_m=60.,   # gap ceiling: max(ceiling_s * v, ceiling_m)
    reclose_s=2.,            # the cap returns once the gap is under reclose_s * v
    stale_s=3.,              # a horizon older than this releases the cap
    window_s=30.,            # local mode: own mean speed window
    v_catch=1.,              # local mode: catch-up term
    gl_s=1., gl_m=5., gu_s=2.5, gu_m=10.,   # local mode: g_l = gl_s v + gl_m, g_u = gu_s v + gu_m
    slow_share=.7,           # a bin is slow under this share of the lane limit
    bin_m=100.,              # road-report bin length
    max_age_s=10.,           # road-report rows older than this are dropped
    reach_ahead_m=2000.,     # rows relayed this far ahead of the sender
    moving_m_s=2.,           # a zone whose upstream edge moves back faster than this is a moving wave
)


def meet_speed(v, v_z, D, *, moving, s=SETTINGS):
    """The highest speed from which easing at b_s reaches v_z by the meeting point (m/s). v: own speed; D: metres
    to the zone's upstream edge along the route."""
    b = s['b_near'] if D <= s['near_m'] else s['b_s']
    c = abs(s['wave_speed']) if moving else 0.
    closing = max(v - v_z + c, 1e-6)
    d_eff = D - c * D / closing if c else D
    return math.sqrt(v_z ** 2 + 2. * b * max(d_eff - s['d0_m'], 0.))


def pi_target(mean_speed, gap, v, s=SETTINGS):
    """Local mode's target: own mean speed plus a saturated catch-up term on the gap (m)."""
    gl, gu = s['gl_s'] * v + s['gl_m'], s['gu_s'] * v + s['gu_m']
    return mean_speed + s['v_catch'] * min(max((gap - gl) / (gu - gl), 0.), 1.)


class Smoother:
    """One car's cap state. `cap(t, target, v, gap, zone=None, horizon_t=None)` returns the capped target and why."""

    def __init__(self, s=None):
        self.s = dict(SETTINGS, **(s or {}))
        self.last = None             # (t, capped target)
        self.lifted = False          # gap ceiling active
        self.speeds = collections.deque()   # (t, v) for local mode

    def cap(self, t, target, v, gap=None, *, zone=None, horizon_t=None, lane_limit=None):
        """(capped target, reason or None). Active only while it is below the driver's own target: it starts at
        min(target, v + 1), moves by at most rate_m_s2 per second, and once released it rises at that rate until it
        is no longer below min(target, v + 1), when it is off again."""
        s = self.s
        if s['mode'] == 'off':
            return target, None
        self.speeds.append((t, v))
        while self.speeds and self.speeds[0][0] < t - s['window_s']:
            self.speeds.popleft()
        if gap is not None:
            if gap > max(s['ceiling_s'] * v, s['ceiling_m']):
                self.lifted = True
            elif gap < s['reclose_s'] * v:
                self.lifted = False
        want, why = None, None
        if not self.lifted:
            if s['mode'] == 'horizon':
                fresh = horizon_t is not None and t - horizon_t <= s['stale_s']
                if zone is not None and fresh:
                    want, why = meet_speed(v, zone['speed'], zone['dist_m'], moving=zone['moving'], s=s), 'zone'
            elif s['mode'] == 'local' and gap is not None and t - self.speeds[0][0] >= .5 * s['window_s']:
                mean = sum(x for _, x in self.speeds) / len(self.speeds)
                want, why = pi_target(mean, gap, v, s), 'pi'
        if lane_limit is not None and want is not None:
            want = min(want, lane_limit)
        top = min(target, v + 1.)
        if self.last is None:
            if want is None or want >= top:
                return target, None
            base, dt = top, 0.
        else:
            base, dt = self.last[1], max(t - self.last[0], 0.)
        step = s['rate_m_s2'] * dt
        if want is not None and s['gain_per_s'] > 0.:
            step = min(step, s['gain_per_s'] * abs(want - base) * dt)   # no bang-bang about the goal
        cap = base + step if want is None else min(max(want, base - step), base + step)
        if cap >= top - 1e-9 and (want is None or want >= top):
            self.last = None
            return target, None
        cap = min(cap, target)
        self.last = (t, cap)
        return cap, why or 'release'


class Horizon:
    """A car's table of road-report rows: (edge, lane, bin) -> dict(mean, low, n, t, hops). Newest row per bin wins."""

    def __init__(self, s=None):
        self.s = dict(SETTINGS, **(s or {}))
        self.rows = {}
        self.updated = None
        self._edges = collections.defaultdict(list)   # (edge, lane) -> [(t, upstream edge position of slow run)]

    def observe(self, t, edge, lane, pos, speed, hops=0):
        key = (edge, lane, int(pos // self.s['bin_m']))
        old = self.rows.get(key)
        if old is not None and abs(old['t'] - t) < 1e-9:
            n = old['n'] + 1
            self.rows[key] = dict(old, mean=old['mean'] + (speed - old['mean']) / n, low=min(old['low'], speed), n=n)
        elif old is None or t > old['t']:
            self.rows[key] = dict(mean=speed, low=speed, n=1, t=t, hops=hops)
        self.updated = t if self.updated is None else max(self.updated, t)

    def merge(self, rows, hops_add=1):
        for key, row in rows.items():
            old = self.rows.get(key)
            if old is None or row['t'] > old['t']:
                self.rows[key] = dict(row, hops=row['hops'] + hops_add)
                self.updated = row['t'] if self.updated is None else max(self.updated, row['t'])

    def expire(self, t):
        self.rows = {k: r for k, r in self.rows.items() if t - r['t'] <= self.s['max_age_s']}

    def zone(self, t, route, lane_limit):
        """The nearest slow zone ahead. route: [(edge, lane, start_m, end_m, metres from the car to start_m)] in
        driving order (the car's own lane on each edge). Returns dict(dist_m, speed, moving) or None."""
        b = self.s['bin_m']
        run, ended = [], False
        for edge, lane, start, end, ahead in route:
            for i in range(int(start // b), int(math.ceil(end / b))):
                row = self.rows.get((edge, lane, i))
                slow = row is not None and t - row['t'] <= self.s['max_age_s'] and \
                    row['mean'] < self.s['slow_share'] * lane_limit
                if slow:
                    run.append((max(ahead + i * b - start, 0.), row['mean'], edge, lane, i * b))
                elif run:
                    ended = True
                    break
            if ended:
                break
        if not run:
            return None
        key = (run[0][2], run[0][3])
        hist = self._edges[key]
        hist.append((t, run[0][4]))
        del hist[:-3]
        moving = len(hist) == 3 and hist[-1][0] > hist[0][0] and \
            (hist[0][1] - hist[-1][1]) / (hist[-1][0] - hist[0][0]) > self.s['moving_m_s']
        return dict(dist_m=run[0][0], speed=sum(r[1] for r in run) / len(run), moving=moving)

    def report(self, t, own_edges):
        """Rows to send: those on edges ahead of the sender (own_edges, within reach_ahead_m) and fresh."""
        self.expire(t)
        return {k: r for k, r in self.rows.items() if k[0] in own_edges}

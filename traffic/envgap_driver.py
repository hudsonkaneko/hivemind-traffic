"""Expert v12 with our own main-road cars opening the gap the environment picks (driver `rule:expert-v12-envgap`).

The user, December 6, 2026, on the la-sections-01 competency rows (goal: 98% of the merge rows): "Build on expert v12",
the option "fix its 8 failing rows, where the first ramp car waits at the line for our own main-road cars. In those
rows our main-road cars would open the gap the environment picks".

Why (step ls-01, expert v12, graded with option 1). Six of v12's eight failing rows are Pasadena rows (56, 58, 59, 64,
66, 67) where the first ramp car fails the speed match, 0.83 to 0.89 of the window. On row 64 agent_8 holds 1.32 m/s
eight metres before its line from 10 s to 15 s, while v12's gap test waits for agent_7 and agent_6 (both ours) and the
environment's own road target is 15.1 m/s: the merge gate's band runs 7 to 15 m/s over those seconds and every sample
is missed. The environment's plan says go; v12 waits for cars that are ours.

The change, at a yield line only. Everything else is expert v12's, decision for decision.
1. **The ramp car goes.** When v12's own gap test waits (`waited_for`) only for cars of ours, the merge gate's band
   (the follow gate's reference and road target) is more than `go_margin_m_s` above the car's speed, and the
   environment's gap plan crosses the line, the car commits as v12 does when its test passes. Before it does, it checks
   that every car it was waiting for can be the environment's following gap behind it (`guard_gap` plus
   `margin_m`, from the moment it crosses its line through `window_s`) by braking steadily at no more than
   `enter_m_s2` (`hold_m_s2` once it has gone), down to `floor_m_s` at the least, and that it stays that gap behind
   every car ahead of it in projection at that car's present speed. Its own motion in that check is the
   environment's plan (its target and horizon), at no more than `ramp_m_s2`, and a car first goes only when that
   motion crosses its line within `go_within_s`. A car whose check fails is v12's again:
   it waits, or v12's dilemma rule commits it.
2. **Our main-road cars yield.** Each car the ramp car counts on brakes at `lead` times the steady braking that
   check found for it (re-checked every decision), never harder than `hold_m_s2`, and never speeds up while the
   ramp car is going (an `envgap` term of 0 at most). A ramp car that v12's dilemma rule commits after it had gone
   keeps its yielders at `hold_m_s2`.

**Result: not adopted** (documentation/la-sections-competency-v01.md, "expert v12 with our main-road cars opening the
environment's gap"). Uncharged development checks: 42 of the 48 seed 1-4 merge rows of la-sections-01 (v12: 40), but 37
of the other 48 (v12: 48) with collisions in row 71; 79 of 96 merge rows against v12's 88. A go is dropped when a car it
counts on is not where the check put it (7 of 12 goes on the seed 1-4 rows), and a dropped go can end in a junction
collision. The settings below are code check eg10's.

Like expert v12 this driver reads the simulator's state directly (positions, speeds, lanes, the environment's plan).
No message is modelled: the yielding cars are told by the driver, not by radio. That is a simplification; the
hive-mind drivers (traffic/hivemind_driver.py) model the radio.

Every decision is recorded as v12's are (expert.jsonl). A ramp car that goes this way records `envgap` in its
junction entry, and one that v12 holds records why it did not go (`envgap_no`); a yielding car records
`envgap_yield`.

The driver id carries a version: change a rule or SETTINGS and the id must change with it, since results are keyed by
driver id.
"""
from __future__ import annotations

import math
import types

from traffic import hivemind_ghost as G
from traffic import v16_rule_expert_v11 as v11
from traffic import v16_rule_expert_v12 as v12

DRIVER = 'rule:expert-v12-envgap'
SETTINGS = dict(
    go_margin_m_s=1.0,      # the band's low edge this far above the car's speed: the gate is grading it slow
    enter_m_s2=1.9,         # a yielder must manage with this much steady braking for the ramp car to go
    hold_m_s2=2.5,          # ...and with this much once it has gone (the merge gate allows neighbours -3.0)
    firm_m_s2=3.0,          # a going car whose yielders cannot manage hold_m_s2 keeps going if they can with this
                            # (code check eg8: 7 of 12 goes were dropped, and a dropped go far out brakes hard)
    lead=1.2,               # a yielder brakes this many times the steady braking it needs, so it is early
    floor_m_s=5.0,          # a yielder is never asked to go slower than this (plan v16's movement check M2)
    margin_m=2.0,           # room over the environment's following gap
    window_s=4.0,           # the gap is checked this long after the ramp car crosses its line
    ramp_m_s2=1.2,          # the ramp car's acceleration in the check, at most
    step_s=.1,
    horizon_s=15.,          # a plan that does not cross the line within this is not a go
    go_within_s=5.0,        # a car goes only when the check has it crossing its line within this (code check eg1:
                            # a go 9.6 s out came and went with the environment's plan, and each loss braked it hard)
    fresh_s=.15,            # a yielder acts on a ramp car's go no older than this
    after_m_s2=1.5,         # past its line the ramp car climbs with the band, at this rate, for front_window_s
    front_window_s=6.0,
    slow_front_m_s=1.0,     # no go into a gap whose front car (projected, within front_range_m) is this much slower
    front_range_m=100.,     # than the environment's planned speed: the car gets stuck behind it past the line while
                            # the band climbs (code check eg3, row 26)
)
_EXTRA = {}                 # the term added for the car being decided (read by compose)


def compose(speed, measured, target, ceiling, *, leaders=(), extra=None, pull_away=False, merge=False):
    """v11's compose (v12 uses it), with this driver's term for the car being decided. With none, it is v11's."""
    added = _EXTRA.get('extra')
    if added:
        extra = dict(extra or {}, **added)
    return v11.compose(speed, measured, target, ceiling, leaders=leaders, extra=extra, pull_away=pull_away,
                       merge=merge)


def _with_names(function):
    """The same code object (v12's copy of v11's decide) with `compose` resolved to this module's."""
    names = dict(function.__globals__, compose=compose)
    copy = types.FunctionType(function.__code__, names, function.__name__, function.__defaults__,
                              function.__closure__)
    copy.__doc__, copy.__qualname__ = function.__doc__, 'RuleExpert.v11_decide'
    return copy


def ramp_motion(speed, target, horizon, s=SETTINGS):
    """The ramp car's motion in the check: (dt, [(t, travelled, speed)]), toward the plan's target at the plan's rate,
    no faster than `ramp_m_s2`, then holding it."""
    accel = (target - speed) / max(horizon, s['step_s'])
    accel = min(accel, s['ramp_m_s2'])
    out, x, v, t = [], 0., speed, 0.
    n = int(round((s['horizon_s'] + s['window_s']) / s['step_s']))
    for _ in range(n + 1):
        out.append((t, x, v))
        nv = v + accel * s['step_s']
        nv = min(nv, target) if accel >= 0. else max(nv, target, 0.)
        x += .5 * (v + nv) * s['step_s']
        v, t = nv, t + s['step_s']
    return out


def crossing(motion, stop):
    """Index of the first step at which the ramp car has travelled `stop` metres, or None."""
    return next((i for i, (_, x, _) in enumerate(motion) if x >= stop), None)


def yielder_brake(motion, start, window, shared, length, to_point, speed, limit, s=SETTINGS):
    """The least steady braking (0.1 m/s^2 steps up to `limit`) with which a car `to_point` metres from the shared
    lane at `speed` stays the environment's following gap (`G.guard_gap`) plus `margin_m` behind the ramp car (front
    `shared` metres from the shared lane, `length` long) at every step from `start` through `window`. None if no
    braking up to `limit` does."""
    steps = int(round(limit / .1))
    for k in range(steps + 1):
        b = k * .1
        x, v, ok = 0., speed, True
        for i, (t, xr, vr) in enumerate(motion[:start + window + 1]):
            if i >= start:
                gap = (to_point - x) - (shared - xr) - length
                if gap < G.guard_gap(v, vr) + s['margin_m']:
                    ok = False
                    break
            nv = max(s['floor_m_s'] if speed > s['floor_m_s'] else speed, v - b * s['step_s'])
            x += .5 * (v + nv) * s['step_s']
            v = nv
        if ok:
            return round(b, 2)
    return None


def after_line(motion, start, road, s=SETTINGS):
    """The ramp car's motion from its crossing for `front_window_s`: on at `after_m_s2` up to `road` (the merge gate's
    band climbs at 1.5 m/s^2 from the crossing, and a car held below it by the car ahead fails it)."""
    t, x, v = motion[start]
    out = []
    for _ in range(int(round(s['front_window_s'] / s['step_s'])) + 1):
        out.append((t, x, v))
        nv = min(max(v, road), v + s['after_m_s2'] * s['step_s']) if v < road else v
        x += .5 * (v + nv) * s['step_s']
        v, t = nv, t + s['step_s']
    return out


def front_clear(path, leaders, s=SETTINGS):
    """Whether the ramp car on `path` stays the environment's following gap behind every projected leader (gap now,
    speed), each at its present speed."""
    for gap, speed in leaders:
        for t, xr, vr in path:
            if gap + speed * t - xr < G.guard_gap(vr, speed):
                return False
    return True


class RuleExpert(v12.RuleExpert):
    """rule:expert-v12-envgap: expert v12, and our main-road cars open the environment's gap. See the module text."""

    v11_decide = _with_names(v12.RuleExpert.v11_decide)

    def __init__(self, env_source, *, record=True, hive=None, name=DRIVER, settings=None):
        super().__init__(env_source, record=record)
        self.name = name
        unknown = set(settings or {}) - set(SETTINGS)
        if unknown:
            raise ValueError(f'Unknown envgap settings {sorted(unknown)}')
        self.s = dict(SETTINGS, **(settings or {}))
        self._go, self._go_episode = {}, None
        self.log = dict(goes=0, decisions_going=0, aborted=0, yield_decisions=0)

    def _fresh(self, env):
        key = str(getattr(env, 'directory', id(env)))
        if key != self._go_episode:
            self._go, self._go_episode = {}, key
            self.log = dict(goes=0, decisions_going=0, aborted=0, yield_decisions=0)

    @staticmethod
    def _cache(env, agent):
        return (getattr(env, '_v14_cache', None) or {}).get(agent) or {}

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        """v12's gap choice, and change 1: a car that v12 holds only for cars of ours goes when they can yield."""
        self._fresh(env)
        decision = super()._junction(env, agent, state, entry, rears, in_maneuver)
        before = self._go.pop(agent, None)
        if decision is None:
            return decision
        if decision['committed'] and not decision.get('dilemma'):
            if before is not None:                                   # v12's own test now passes: its yielders keep
                self._go[agent] = dict(before, t=env.time)           # their last braking until it has crossed
            return decision                                          # v12 goes by itself
        if decision.get('dilemma'):
            if before is not None:                                   # it had gone: its yielders hold firm
                self._go[agent] = dict(before, t=env.time, yielders={c: self.s['hold_m_s2'] / self.s['lead']
                                                                     for c in before['yielders']}, dilemma=True)
            return decision
        go = self._check(env, agent, state, entry, rears, decision, held=before is not None)
        if isinstance(go, str) and before is not None and go.startswith('yielder'):
            go = self._check(env, agent, state, entry, rears, decision, held=True, limit=self.s['firm_m_s2'])
        if isinstance(go, str):
            if before is not None:
                self.log['aborted'] += 1
            return dict(decision, envgap_no=go)
        self._go[agent] = dict(t=env.time, yielders=go['yielders'], dilemma=False, firm=go['firm'])
        self.log['goes'] += int(before is None)
        self.log['decisions_going'] += 1
        out = dict(decision, committed=True, rear=decision['waited_for'][0], envgap=go)
        self._commit[agent] = out
        return out

    def _check(self, env, agent, state, entry, rears, decision, held, limit=None):
        s = self.s
        waited = decision.get('waited_for') or []
        if not waited or any(c not in env.agents for c in waited):
            return 'human'                                           # a human car is in the way: v12's wait
        cached = self._cache(env, agent)
        gate = (cached.get('target') or {}).get('follow_gate') or {}
        plan = cached.get('plan') or {}
        speed = state['speed']
        low = [v for v in (gate.get('reference_m_s'), gate.get('road_target_m_s')) if isinstance(v, (int, float))]
        if not held and (not gate.get('yield_entry') or not low or min(low) < speed + s['go_margin_m_s']):
            return 'band'                                            # the gate does not grade it slow
        if not plan.get('known') or plan.get('crossing_time_s') is None or plan.get('target_m_s') is None:
            return 'plan'
        lane, stop = entry.get('target_lane'), entry.get('distance_to_start_m')
        shared = self._distances(env, agent).get(lane)
        if shared is None or stop is None or stop <= 0.:
            return 'map'
        motion = ramp_motion(speed, float(plan['target_m_s']), float(plan.get('prediction_horizon_s') or 3.), s)
        start = crossing(motion, stop)
        if start is None:
            return 'no_crossing'
        if not held and motion[start][0] > s['go_within_s'] + 1e-9:
            return 'far'
        window = int(round(s['window_s'] / s['step_s']))
        length = state.get('length', 5.)
        leaders = [(gap, vl) for gap, vl, _, vid, shared_lane, _ in self.projections(env, agent)[0]
                   if shared_lane == lane]
        arrive = next((t for t, x, _ in motion if x >= shared), None)
        for _, rear_speed, theirs, vid, shared_lane in rears:        # stream cars that pass before it: its front then
            if shared_lane == lane and vid not in waited and arrive is not None                     and theirs / max(rear_speed, .1) < arrive:
                length_c = (env.states.get(vid) or {}).get('length', 5.)
                leaders.append((shared - theirs - length_c, rear_speed))
        road = max(float(plan['target_m_s']), *[v for v in (gate.get('road_target_m_s'),) if isinstance(v, (int, float))])
        if not front_clear(after_line(motion, start, road, s), leaders, s):
            return 'front'
        planned = float(plan['target_m_s'])
        if not held and any(gap <= s['front_range_m'] and vl < planned - s['slow_front_m_s'] for gap, vl in leaders):
            return 'slow_front'
        firm = limit is not None
        limit = limit if firm else s['hold_m_s2'] if held else s['enter_m_s2']
        where = {vid: (theirs, rear_speed) for _, rear_speed, theirs, vid, shared_lane in rears if shared_lane == lane}
        yielders = {}
        for c in waited:
            if c not in where:
                return 'unplaced'
            theirs, rear_speed = where[c]
            b = yielder_brake(motion, start, window, shared, length, theirs, rear_speed, limit, s)
            if b is None:
                return f'yielder {c}'
            yielders[c] = b
        return dict(yielders=yielders, line_s=round(motion[start][0], 2), held=held, firm=firm,
                    plan_m_s=round(float(plan['target_m_s']), 2))

    def _yield_term(self, env, agent):
        """Change 2: the term of a car a going ramp car counts on, or None."""
        s, worst = self.s, None
        for ramp, go in self._go.items():
            if agent in go['yielders'] and go['t'] >= env.time - s['fresh_s'] - 1e-9:
                cap = s['firm_m_s2'] if go.get('firm') else s['hold_m_s2']
                term = -min(cap, s['lead'] * go['yielders'][agent])
                if worst is None or term < worst[0]:
                    worst = (term, ramp)
        return worst

    def decide(self, env, agent, ceiling):
        """One car's (request m/s^2, lane delta, record): v12's, with the yield term while a ramp car counts on it."""
        self._fresh(env)
        found = self._yield_term(env, agent)
        if found is not None:
            _EXTRA['extra'] = dict(envgap=found[0])
            self.log['yield_decisions'] += 1
        try:
            request, lane, record = super().decide(env, agent, ceiling)
        finally:
            _EXTRA.pop('extra', None)
        if found is not None:
            record = dict(record, envgap_yield=dict(ramp=found[1], term=round(found[0], 3)))
        return request, lane, record

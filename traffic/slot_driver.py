"""Expert v12 with a reserved merge slot (driver `rule:expert-v12-slot`).

The user, December 6, 2026, after expert-v12-envgap was not adopted: "keep making changed that you think are best
accordinng to real research and papers that document rl learning until you get to that 98%".

What the research says, and what it changes here:
- **Merge-zone coordination** (Rios-Torres and Malikopoulos, "Automated and Cooperative Vehicle Merging at Highway
  On-Ramps", IEEE T-ITS 2016/2017): cars entering a control zone before the merge point are each given a crossing
  time there, and each car then drives to meet its own time. The time is a commitment; nobody re-decides it at every
  step. expert-v12-envgap re-checked its go at every decision and let both cars off freely: 7 of 12 goes were dropped
  and two dropped goes ended in junction collisions (documentation/la-sections-competency-v01.md).
- **The virtual vehicle** (the method traffic/hivemind_ghost.py implements; plan v01's source [6]): the car that lets
  a merging car in follows a "ghost" of it, as if it were already ahead in its lane, so the gap opens gradually and is
  the right size when the merging car arrives.
- **A safety supervisor that overrides unsafe actions** (Chen et al., "Deep Multi-agent Reinforcement Learning for
  Highway On-Ramp Merging in Mixed Traffic", arXiv 2105.05701): here, expert v12's own following terms stay in every
  decision, and a bound car may brake harder than the gentle limit only when its gap behind the ghost is below the
  environment's following gap.

The rule, at a yield line only; everything else is expert v12's.
1. **Reserve the environment's slot.** The environment's gap plan names the car that will be behind the ramp car
   (`rear_id`; for its `behind_rear` slot, the stream car after the one it falls in behind). The ramp car reserves
   that slot when v12 would hold it and (a) that rear car is ours and can follow the ramp car's ghost braking at no
   more than `reserve_m_s2`, or is a human car that already has the environment's following gap at its present
   speed, and (b) the ramp car stays clear of the cars that will be ahead of it while it climbs with the merge gate's
   band after the line.
2. **The reservation binds both cars.** The ramp car drives to the environment's road target (the speed the merge
   gate's band moves to) and is committed, as v12 is when its own test passes. The rear car, if ours, follows the
   ramp car's ghost (its planned arrival at the merge point, at its planned speed) by the rule driver's following
   formula, braking at no more than `bound_m_s2`, or up to `safety_m_s2` when it is inside the environment's
   following gap. The binding lasts until the ramp car is on the shared lane.
3. **A reservation is dropped only while the ramp car can still stop gently** (`release_m_s2`) and only when its rear
   car can no longer make room with `bound_m_s2`. After that the reservation holds, and the rear car's safety braking
   is what keeps it.

Like expert v12 this driver reads the simulator's state directly. No message is modelled.

Every decision is recorded as v12's are (expert.jsonl). A ramp car with a reservation records `slot` in its junction
entry (and `slot_no`, why it has none, otherwise); a bound rear car records `slot_bound`.

Fixes made during its checks: the ramp car drives the motion its reservation was checked on (v8's decide would hold a
committed car with a rear at no less than its speed, so in row 59 it arrived early, ahead of a car it had planned to
follow, and collided); a bound rear car brakes by the reservation's own test; v3's projection of its ramp car is left
out of its leaders; a reserved ramp car has a term for the stream cars it falls in behind (the reservation's front
test on its present state).

**Result: not adopted** (development checks sl1-sl3, December 6, 2026; documentation/la-sections-competency-v01.md).
0 of v12's 8 failing rows, and 26 of the 48 seed 1-4 merge rows (v12: 40) with collisions in six rows.

The driver id carries a version: change a rule or SETTINGS and the id must change with it.
"""
from __future__ import annotations

import math
import types

from traffic import hivemind_ghost as G
from traffic import v16_rule_expert_v11 as v11
from traffic import v16_rule_expert_v12 as v12
from traffic.envgap_driver import after_line, crossing, front_clear, ramp_motion

DRIVER = 'rule:expert-v12-slot'
SETTINGS = dict(
    reserve_m_s2=1.5,       # a rear car of ours must be able to follow the ghost with this much braking to reserve
    bound_m_s2=2.5,         # a bound rear car brakes at most this much for the ghost...
    safety_m_s2=4.5,        # ...or this much when it is inside the environment's following gap behind it
    release_m_s2=1.5,       # a reservation is dropped only while the ramp car could stop at its line with this
    margin_m=2.0,           # room over the environment's following gap
    window_s=4.0,           # the gap behind the ramp car is checked this long after it crosses its line
    ramp_m_s2=1.2,          # the ramp car's climb in its plan, at most
    after_m_s2=1.5,         # past its line it climbs with the band at this rate, for front_window_s
    front_window_s=6.0,
    step_s=.1,
    horizon_s=15.,
    go_within_s=8.0,        # a slot is reserved only when the ramp car's plan crosses its line within this
    go_within_m=150.,       # ...and its line is this close
)
_EXTRA = {}


def compose(speed, measured, target, ceiling, *, leaders=(), extra=None, pull_away=False, merge=False):
    """v11's compose (v12 uses it), with this driver's term for the car being decided."""
    added = _EXTRA.get('extra')
    if added:
        extra = dict(extra or {}, **added)
    return v11.compose(speed, measured, target, ceiling, leaders=leaders, extra=extra, pull_away=pull_away,
                       merge=merge)


def _with_names(function):
    names = dict(function.__globals__, compose=compose)
    copy = types.FunctionType(function.__code__, names, function.__name__, function.__defaults__,
                              function.__closure__)
    copy.__doc__, copy.__qualname__ = function.__doc__, 'RuleExpert.v11_decide'
    return copy


def arrival(motion, shared):
    """(seconds, speed) at which the ramp car's planned motion reaches the merge point `shared` metres ahead, or None."""
    for t, x, v in motion:
        if x >= shared:
            return t, v
    return None


def ghost_gap(to_point, arrive_s, arrive_m_s, length):
    """The gap from a rear car `to_point` metres before the merge point to the ramp car's ghost: a car that reaches
    the point `arrive_s` from now at `arrive_m_s` and drives at that speed (the virtual vehicle)."""
    return to_point - arrive_m_s * max(0., arrive_s) - length


def bound_term(speed, gap, ghost_m_s, s=SETTINGS):
    """A bound rear car's acceleration: the rule driver's following formula behind the ghost (hivemind_ghost's
    merge spacing), at most `bound_m_s2` of braking, or `safety_m_s2` inside the environment's following gap."""
    term = G.idm_term(speed, ghost_m_s, gap)
    inside = gap < G.guard_gap(speed, ghost_m_s)
    return max(-(s['safety_m_s2'] if inside else s['bound_m_s2']), term), inside


def needed_brake(to_point, speed, arrive_s, arrive_m_s, length, limit, s=SETTINGS):
    """The least steady braking (0.1 m/s^2 steps) with which a rear car reaches the environment's following gap plus
    the margin behind the ghost by the ramp car's arrival and keeps it for `window_s`; None if `limit` is not enough."""
    for k in range(int(round(limit / .1)) + 1):
        b, ok = k * .1, True
        x, v, t = 0., speed, 0.
        while t <= arrive_s + s['window_s'] + 1e-9:
            if t >= arrive_s - 1e-9:
                gap = (to_point - x) - (arrive_m_s * (arrive_s - t)) - length
                if gap < G.guard_gap(v, arrive_m_s) + s['margin_m']:
                    ok = False
                    break
            nv = max(min(speed, 5.), v - b * s['step_s'])
            x += .5 * (v + nv) * s['step_s']
            v, t = nv, t + s['step_s']
        if ok:
            return round(b, 2)
    return None


class RuleExpert(v12.RuleExpert):
    """rule:expert-v12-slot: expert v12 with a reserved, binding merge slot. See the module text."""

    v11_decide = _with_names(v12.RuleExpert.v11_decide)

    def __init__(self, env_source, *, record=True, hive=None, name=DRIVER, settings=None):
        super().__init__(env_source, record=record)
        self.name = name
        unknown = set(settings or {}) - set(SETTINGS)
        if unknown:
            raise ValueError(f'Unknown slot settings {sorted(unknown)}')
        self.s = dict(SETTINGS, **(settings or {}))
        self._slot_episode = None
        self._res = {}               # ramp car -> its reservation
        self._ghost = {}             # ramp car -> (time, lane, arrive_s, arrive_m_s, length) for its rear car

    def _fresh(self, env):
        key = str(getattr(env, 'directory', id(env)))
        if key != self._slot_episode:
            self._slot_episode, self._res, self._ghost = key, {}, {}

    @staticmethod
    def _cache(env, agent):
        return (getattr(env, '_v14_cache', None) or {}).get(agent) or {}

    # ------------------------------------------------------------------ the ramp car

    def _target(self, env, agent, state):
        res = self._res.get(agent)
        if res is not None and not res.get('crossed'):
            motion, _ = self._motion(env, agent, state, None)       # drive the motion the reservation was checked on
            accel = (motion[1][2] - motion[0][2]) / self.s['step_s']
            return state['speed'] + accel / v11.SETTINGS['free_gain_per_s'], 'slot'
        return super()._target(env, agent, state)

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        self._fresh(env)
        decision = super()._junction(env, agent, state, entry, rears, in_maneuver)
        res = self._res.get(agent)
        if decision is None:
            if res is not None:
                self._after_line(env, agent, res)
            return decision
        if res is not None and res.get('crossed'):
            res.pop('crossed')
        found = self._reserve(env, agent, state, entry, rears, decision, res)
        if res is not None:
            res['stop_m'] = entry.get('distance_to_start_m')
        if isinstance(found, str):
            if res is not None:
                stop = entry.get('distance_to_start_m') or 0.
                need = state['speed'] ** 2 / (2. * max(stop - 1., .1))
                if need > self.s['release_m_s2']:            # too late to stop gently: the reservation holds
                    self._ghost_for(env, agent, state, entry, res)
                    out = dict(decision, committed=True, rear=res['rear'], slot=dict(res, held=found))
                    self._commit[agent] = out
                    return dict(out, rear=None)
                self._res.pop(agent, None)
                self._ghost.pop(agent, None)
            return dict(decision, slot_no=found)
        found['stop_m'] = entry.get('distance_to_start_m')
        self._res[agent] = found
        self._ghost_for(env, agent, state, entry, found)
        out = dict(decision, committed=True, rear=found['rear'], slot=found)
        self._commit[agent] = out              # our other cars now see it as a leader (v3's projections)
        return dict(out, rear=None)            # v8 would hold it at no less than its speed; it drives its plan

    def _after_line(self, env, agent, res):
        """Past its stop line: the binding holds until the ramp car is on the shared lane."""
        lane = res['lane']
        d = self._distances(env, agent).get(lane)
        if d is None or d <= 0. or agent not in env.states:
            self._res.pop(agent, None)
            self._ghost.pop(agent, None)
            return
        res['crossed'] = True
        state = env.states[agent]
        self._ghost[agent] = dict(t=env.time, lane=lane, rear=res['rear'], arrive_s=d / max(state['speed'], 1.),
                                  arrive_m_s=state['speed'], length=state.get('length', 5.))

    def _motion(self, env, agent, state, entry):
        gate = (self._cache(env, agent).get('target') or {}).get('follow_gate') or {}
        plan = self._cache(env, agent).get('plan') or {}
        road = gate.get('road_target_m_s')
        target = float(road) if isinstance(road, (int, float)) else float(plan.get('target_m_s') or state['speed'])
        return ramp_motion(state['speed'], target, float(plan.get('prediction_horizon_s') or 3.), self.s), target

    def _ghost_for(self, env, agent, state, entry, res):
        lane = res['lane']
        shared = self._distances(env, agent).get(lane)
        motion, _ = self._motion(env, agent, state, entry)
        got = arrival(motion, shared) if shared is not None else None
        if got is None:
            return
        self._ghost[agent] = dict(t=env.time, lane=lane, rear=res['rear'], arrive_s=got[0], arrive_m_s=max(got[1], 1.),
                                  length=state.get('length', 5.))

    def _reserve(self, env, agent, state, entry, rears, decision, res):
        """The ramp car's reservation (dict) or why it has none (str)."""
        s = self.s
        if decision['committed'] and not decision.get('dilemma') and res is None:
            return 'v12_goes'
        plan = self._cache(env, agent).get('plan') or {}
        if not plan.get('known') or plan.get('crossing_time_s') is None:
            return 'plan'
        lane, stop = entry.get('target_lane'), entry.get('distance_to_start_m')
        shared = self._distances(env, agent).get(lane)
        if shared is None or stop is None or stop <= 0.:
            return 'map'
        if res is None and stop > s['go_within_m']:
            return 'far'
        motion, road = self._motion(env, agent, state, entry)
        start = crossing(motion, stop)
        if start is None:
            return 'no_crossing'
        if res is None and motion[start][0] > s['go_within_s'] + 1e-9:
            return 'far'
        got = arrival(motion, shared)
        if got is None:
            return 'no_arrival'
        arrive_s, arrive_m_s = got
        length = state.get('length', 5.)
        stream = sorted((theirs, rear_speed, vid) for _, rear_speed, theirs, vid, shared_lane in rears
                        if shared_lane == lane)
        rear = res['rear'] if res is not None else plan.get('rear_id')
        if res is None and plan.get('slot') == 'behind_rear':
            ahead = plan.get('front_id')                         # it falls in behind this car: the next is its rear
            ids = [vid for _, _, vid in stream]
            rear = ids[ids.index(ahead) + 1] if ahead in ids and ids.index(ahead) + 1 < len(ids) else None
        where = {vid: (theirs, v) for theirs, v, vid in stream}
        if rear is not None and rear not in where:
            if res is not None:
                return 'rear_gone'
            rear = None
        # the cars that will be ahead of it: projected leaders, and stream cars before its rear
        leaders = [(gap, vl) for gap, vl, _, vid, shared_lane, _ in self.projections(env, agent)[0]
                   if shared_lane == lane]
        cut = where[rear][0] if rear is not None else math.inf
        fronts = []
        for theirs, v, vid in stream:
            if theirs < cut:
                leaders.append((shared - theirs - (env.states.get(vid) or {}).get('length', 5.), v))
                fronts.append(vid)
        if not front_clear(after_line(motion, start, max(road, motion[start][2]), s), leaders, s):
            return 'front'
        brake = None
        if rear is not None:
            theirs, v = where[rear]
            if rear in env.agents:
                limit = s['bound_m_s2'] if res is not None else s['reserve_m_s2']
                brake = needed_brake(theirs, v, arrive_s, arrive_m_s, length, limit, s)
                if brake is None:
                    return 'rear_cannot'
            elif needed_brake(theirs, v, arrive_s, arrive_m_s, length, 0., s) is None:
                return 'human_rear'
        return dict(lane=lane, rear=rear, brake=brake, arrive_s=round(arrive_s, 2), arrive_m_s=round(arrive_m_s, 2),
                    fronts=fronts, since=res['since'] if res is not None else round(env.time, 2))

    def _front_term(self, env, agent):
        """A reserved ramp car's term for the stream cars it falls in behind (v3's projections list them as its rears
        until they pass the merge point, so v12's own terms do not follow them). The reservation's own front test is
        run on the car's present state: when its planned path is not clear, the least braking (0.25 m/s^2 steps, up
        to `safety_m_s2`) whose path is clear, or with which it stops before its line, is its term."""
        res, state = self._res.get(agent), env.states.get(agent)
        if res is None or res.get('crossed') or state is None:
            return None
        lane, s = res['lane'], self.s
        mine = self._distances(env, agent).get(lane)
        if mine is None:
            return None
        leaders, near = [], None
        for vid in res.get('fronts') or ():
            other = env.states.get(vid)
            theirs = self._distances(env, vid).get(lane) if other is not None else None
            if theirs is None or theirs <= 0.:
                continue                    # gone, or past the merge point: v12 follows it as an ordinary leader
            leaders.append((mine - theirs - other.get('length', 5.), other['speed']))
            near = vid if near is None else near
        if not leaders:
            return None
        motion, road = self._motion(env, agent, state, None)
        stop = self._stop_line(env, agent, res)
        if stop is None:
            return None

        def clear(path):
            start = crossing(path, stop)
            return start is None or front_clear(after_line(path, start, max(road, path[start][2]), s), leaders, s)

        if clear(motion):
            return None
        k = 1
        while k * .25 <= s['safety_m_s2'] + 1e-9:
            b = k * .25
            if clear(ramp_motion(state['speed'], 0., state['speed'] / b, s)):
                return -b, near, round(leaders[0][0], 2)
            k += 1
        return -s['safety_m_s2'], near, round(leaders[0][0], 2)

    def _stop_line(self, env, agent, res):
        """Distance to the ramp car's stop line, from its last junction entry."""
        return res.get('stop_m')

    # ------------------------------------------------------------------ the rear car

    def projections(self, env, agent):
        """v3's projections, less the reserved ramp cars this car is bound behind: it follows their ghost instead
        (v3 places a ramp car where it is now, at its distance to the merge point, which asks for far more braking than
        the ramp car's planned arrival does)."""
        leaders, rears = super().projections(env, agent)
        bound = {ramp for ramp, g in self._ghost.items() if g['rear'] == agent and g['t'] >= env.time - .15 - 1e-9
                 and not (self._res.get(ramp) or {}).get('crossed')}
        if bound:
            leaders = [x for x in leaders if x[3] not in bound]
        return leaders, rears

    def _bound(self, env, agent):
        """The bound term of a rear car (the hardest over its ramp cars), or None."""
        state = env.states.get(agent)
        if state is None:
            return None
        worst = None
        for ramp, g in self._ghost.items():
            if g['rear'] != agent or g['t'] < env.time - .15 - 1e-9:
                continue
            to_point = self._distances(env, agent).get(g['lane'])
            if to_point is None or to_point <= 0.:
                continue
            age = env.time - g['t']
            gap = ghost_gap(to_point, g['arrive_s'] - age, g['arrive_m_s'], g['length'])
            need = needed_brake(to_point, state['speed'], max(0., g['arrive_s'] - age), g['arrive_m_s'], g['length'],
                                self.s['bound_m_s2'], self.s)       # the same test the reservation passed
            if need is not None:
                term, inside = -need, False
            else:
                term, inside = bound_term(state['speed'], gap, g['arrive_m_s'], self.s)
            if worst is None or term < worst[0]:
                worst = (term, ramp, round(gap, 2), inside)
        return worst

    def decide(self, env, agent, ceiling):
        self._fresh(env)
        found = self._bound(env, agent)
        front = self._front_term(env, agent)
        added = {}
        if found is not None:
            added['slot'] = found[0]
        if front is not None:
            added['slot_front'] = front[0]
        if added:
            _EXTRA['extra'] = added
        try:
            request, lane, record = super().decide(env, agent, ceiling)
        finally:
            _EXTRA.pop('extra', None)
        if found is not None:
            record = dict(record, slot_bound=dict(ramp=found[1], term=round(found[0], 3), gap=found[2],
                                                  inside=found[3]))
        if front is not None:
            record = dict(record, slot_front=dict(car=front[1], term=round(front[0], 3), gap=front[2]))
        return request, lane, record

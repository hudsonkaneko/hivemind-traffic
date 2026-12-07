"""Expert v12 where the ramp car drives the merge gate's band (driver `rule:expert-v12-band`).

The user, December 6, 2026: "keep making changed that you think are best accordinng to real research and papers that
document rl learning until you get to that 98%".

Why: on la-sections-01 no driver had passed rows 56, 58 and 59 in about 21 saved runs each. A probe
(traffic/reference_probe.py) whose ramp car drives the middle of the gate's band, with v12's following terms kept,
passed the speed match on rows 56 and 64 for the first time; both then failed only because our car behind the merging
car kept 1.19-1.29 s of headway (1.5 s needed). The environment's gap plan, which the gate's band follows, is a
merge-zone schedule in the sense of Rios-Torres and Malikopoulos ("Automated and Cooperative Vehicle Merging at
Highway On-Ramps", IEEE T-ITS 2017): a crossing time and speed for the merging car. This driver keeps to that schedule
and has our car behind the planned gap make room for it with the virtual-vehicle method (traffic/hivemind_ghost.py):
it follows a ghost of the merging car placed at its planned arrival.

The rule; everything else is expert v12's.
1. **The ramp car drives the band.** At a yield entry, before it reaches the shared lane, every ramp car is committed
   (so v3's projections show it to our other cars) and drives the middle of the gate's band, as the probe does. v12's
   following terms stay in every decision. (A first version let v12 decide whenever the plan's rear car was a human
   without room; switching between the two pushed our earlier ramp cars out of their own bands.)
2. **Our car behind the planned gap makes room.** That rear car follows the ramp car's ghost (its arrival at the merge
   point, `arrival` below) with the least steady braking that gives the environment's following gap plus `margin_m`
   from the arrival on for `window_s` (slot_driver.needed_brake, up to `bound_m_s2`); when no braking up to that is
   enough, the rule driver's following formula behind the ghost, at most `bound_m_s2`, or `safety_m_s2` inside the
   environment's following gap. v3's projection of that ramp car is left out of the rear car's leaders while it is
   bound (it places the ramp car at its present distance to the merge point, which asks for far more braking).

Like expert v12 this driver reads the simulator's state directly. No message is modelled. Junction entries record
`band` (the plan's rear, the arrival) or `band_no` (why v12 decides); a bound rear car records `band_bound`.

**Result: not adopted** (development checks bd1-bd3, December 6, 2026; documentation/la-sections-competency-v01.md).
On expert v12's 8 failing rows of la-sections-01 it passes 0 of 8, with collisions in rows 26 and 106. Binding the rear
car moves the failure to that car, which is itself a recent merger inside its own graded window. The probe it is built
on passes 23 of 48 development merge rows (v12: 40), with collisions in 11: the environment's gap plan
is not safe to follow as it stands.

The driver id carries a version: change a rule or SETTINGS and the id must change with it.
"""
from __future__ import annotations

import math
import types

from traffic import v16_rule_expert_v11 as v11
from traffic import v16_rule_expert_v12 as v12
from traffic.envgap_driver import ramp_motion
from traffic.slot_driver import arrival, bound_term, ghost_gap, needed_brake

DRIVER = 'rule:expert-v12-band'
SETTINGS = dict(
    bound_m_s2=2.5,         # a bound rear car brakes at most this much for the ghost...
    safety_m_s2=4.5,        # ...or this much when it is inside the environment's following gap behind it
    margin_m=2.0,           # room over the environment's following gap
    window_s=4.0,           # kept this long after the ramp car's arrival
    ramp_m_s2=1.5,          # the ramp car's climb in the arrival estimate, at most: the band's own rise rate
    own_band_m_s=1.0,       # a bound rear car with a band of its own is not braked below its lower edge less this
    step_s=.1,
    horizon_s=15.,
    fresh_s=.15,            # a ghost older than this binds nobody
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


def rear_of(plan, stream):
    """The car the environment's plan puts behind the ramp car: its `rear_id`, or for a `behind_rear` slot the stream
    car after its `front_id`. `stream`: the stream's car ids, nearest the merge point first."""
    if plan.get('slot') == 'behind_rear':
        ahead = plan.get('front_id')
        if ahead in stream and stream.index(ahead) + 1 < len(stream):
            return stream[stream.index(ahead) + 1]
        return None
    return plan.get('rear_id')


class RuleExpert(v12.RuleExpert):
    """rule:expert-v12-band: see the module text."""

    v11_decide = _with_names(v12.RuleExpert.v11_decide)

    def __init__(self, env_source, *, record=True, hive=None, name=DRIVER, settings=None):
        super().__init__(env_source, record=record)
        self.name = name
        unknown = set(settings or {}) - set(SETTINGS)
        if unknown:
            raise ValueError(f'Unknown band settings {sorted(unknown)}')
        self.s = dict(SETTINGS, **(settings or {}))
        self._band_episode = None
        self._ghost = {}             # ramp car -> dict(t, lane, rear, arrive_s, arrive_m_s, length)

    def _fresh(self, env):
        key = str(getattr(env, 'directory', id(env)))
        if key != self._band_episode:
            self._band_episode, self._ghost = key, {}

    @staticmethod
    def _cache(env, agent):
        return (getattr(env, '_v14_cache', None) or {}).get(agent) or {}

    def _gate(self, env, agent):
        return (self._cache(env, agent).get('target') or {}).get('follow_gate') or {}

    # ------------------------------------------------------------------ the ramp car

    def _target(self, env, agent, state):
        gate = self._gate(env, agent)
        low, high = gate.get('lower_m_s'), gate.get('upper_m_s')
        if gate.get('yield_entry') and isinstance(low, (int, float)) and isinstance(high, (int, float)):
            return .5 * (low + high), 'band'
        return super()._target(env, agent, state)

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        self._fresh(env)
        decision = super()._junction(env, agent, state, entry, rears, in_maneuver)
        if decision is None:
            self._ghost.pop(agent, None)
            return decision
        if not self._gate(env, agent).get('yield_entry'):
            self._ghost.pop(agent, None)
            return decision
        found = self._band(env, agent, state, entry, rears)
        if isinstance(found, str):
            self._ghost.pop(agent, None)
        else:
            self._ghost[agent] = found
        out = dict(decision, committed=True, band=found)
        self._commit[agent] = out              # our other cars see it as a leader (v3's projections)
        return dict(out, rear=None)            # v8 would hold it at no less than its speed; it drives the band

    def _band(self, env, agent, state, entry, rears):
        """The ramp car's ghost (dict) when it drives the band, or why v12 decides (str)."""
        s = self.s
        gate = self._gate(env, agent)
        if not gate.get('yield_entry'):
            return 'no_yield_entry'
        plan = self._cache(env, agent).get('plan') or {}
        if not plan.get('known'):
            return 'plan'
        lane = entry.get('target_lane')
        shared = self._distances(env, agent).get(lane)
        if shared is None or shared <= 0.:
            return 'map'
        road = gate.get('road_target_m_s')
        if not isinstance(road, (int, float)) or not math.isfinite(road):
            return 'road'
        upper = gate.get('upper_m_s')
        climb_to = float(upper) if isinstance(upper, (int, float)) and math.isfinite(upper) else float(road)
        got = arrival(ramp_motion(state['speed'], climb_to, 1. / s['ramp_m_s2'] * max(climb_to - state['speed'], 0.)
                                  or s['step_s'], s), shared)
        if got is None:
            return 'no_arrival'
        arrive_s, arrive_m_s = got
        length = state.get('length', 5.)
        stream = sorted((theirs, v, vid) for _, v, theirs, vid, shared_lane in rears if shared_lane == lane)
        rear = rear_of(plan, [vid for _, _, vid in stream])
        if rear not in env.agents:
            return 'rear_not_ours'
        return dict(t=env.time, lane=lane, rear=rear, arrive_s=round(arrive_s, 2),
                    arrive_m_s=round(max(arrive_m_s, 1.), 2), length=length)

    # ------------------------------------------------------------------ the rear car

    def _bound(self, env, agent):
        """The bound term of a rear car (the hardest over its ramp cars), or None."""
        state = env.states.get(agent)
        if state is None:
            return None
        worst = None
        for ramp, g in self._ghost.items():
            if g['rear'] != agent or g['t'] < env.time - self.s['fresh_s'] - 1e-9:
                continue
            to_point = self._distances(env, agent).get(g['lane'])
            if to_point is None or to_point <= 0.:
                continue
            age = env.time - g['t']
            left = max(0., g['arrive_s'] - age)
            need = needed_brake(to_point, state['speed'], left, g['arrive_m_s'], g['length'], self.s['bound_m_s2'],
                                self.s)
            gap = ghost_gap(to_point, left, g['arrive_m_s'], g['length'])
            if need is not None:
                term, inside = -need, False
            else:
                term, inside = bound_term(state['speed'], gap, g['arrive_m_s'], self.s)
            if worst is None or term < worst[0]:
                worst = (term, ramp, round(gap, 2), inside)
        if worst is not None and not worst[3]:
            low = self._gate(env, agent).get('lower_m_s')
            if isinstance(low, (int, float)) and math.isfinite(low):     # its own band: kept, unless inside the gap
                room = state['speed'] - (low - self.s['own_band_m_s'])
                worst = (max(worst[0], min(0., -room / 1.)), *worst[1:])
        return worst

    def projections(self, env, agent):
        """v3's projections, less the ramp cars this car is bound behind: it follows their ghost instead."""
        leaders, rears = super().projections(env, agent)
        bound = {ramp for ramp, g in self._ghost.items()
                 if g['rear'] == agent and g['t'] >= env.time - self.s['fresh_s'] - 1e-9}
        if bound:
            leaders = [x for x in leaders if x[3] not in bound]
        return leaders, rears

    def decide(self, env, agent, ceiling):
        self._fresh(env)
        found = self._bound(env, agent)
        if found is not None:
            _EXTRA['extra'] = dict(band=found[0])
        try:
            request, lane, record = super().decide(env, agent, ceiling)
        finally:
            _EXTRA.pop('extra', None)
        if found is not None:
            record = dict(record, band_bound=dict(ramp=found[1], term=round(found[0], 3), gap=found[2],
                                                  inside=found[3]))
        return request, lane, record

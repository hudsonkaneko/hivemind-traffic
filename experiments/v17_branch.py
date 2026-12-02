"""Plan v17 Phase B: the branch driver for the ceiling search (driver ids 'branch:v12/...').

Up to the branch time it is expert v12, exactly: it is v12's own code, with only the final acceleration request of one
car, the subject, replaced from then on. Every other car of ours stays with v12 and reacts as usual. The environment's
bounds, lane-change check and overrides apply as always, so a candidate can't request anything v12 couldn't.

**How it hooks in.** v12's decide (traffic/v16_rule_expert_v12.py) runs v8's decide code with v11's names. This driver
runs the same code object with one name changed: `compose`, the last step of every decision, is this driver's
`_compose`. For every car and decision but the subject's after the branch time it calls v11's compose with exactly
the arguments v12 would, so a driver that never branches ('branch:v12/none') drives exactly as v12 does (the code
check compares trace hashes). For the subject it calls the same compose with the candidate's target and terms: the
same leaders (the car ahead in its lane, a lane change's cars, the projected car ahead at the junction), the same
rate band (0.3 m/s^2 per decision) and the same margin under the drive ceiling. Lane requests are replaced only on the
I-110 lane drop, and only to ask for the change while the environment's lane check is open.

**The branch time** is the first decision at which v12 plans the subject's merge: its first decision with an active
yield entry (v12's junction record), or on the I-110 lane drop (case v05-validation-i110-merge), where every ramp car
first crosses a yield entry that it doesn't wait at, its first decision after that junction with the lane end within
300 m. On the first decision of the branch the driver writes branch-snapshot.json to the episode folder: every
vehicle within 300 m (id, lane, position, speed, acceleration, length, whether it is ours, its SUMO accel, decel, tau
and minimum gap), for Phase C's offline tests.

**Candidates** (`CANDIDATES`), until the subject crosses the stop line (its junction ends) or, on I-110, until its
lane change starts:
1. go now: run up at the drive ceiling into whatever gap comes, no stop line, no gap test;
2. the environment's merge speed: track the reference of the gate's speed band (the follow gate's reference, which
   the speed-match sample is judged against) with compose's free-road term raised to the ceiling, no stop line;
3. runway launch into the environment's gap plan's gap: cross the line `yield_headway_s` (1.0 s, v3's) after the car
   ahead of the gap passes our point, at the fastest line speed the following bound behind that car allows (v13's
   front_cap) and the free-road speed, with traffic/v17_profiles' latest-turn launch at the ceiling; no gap test;
4. the same into the next gap (behind the plan's rear car);
5. the same into the gap before (ahead of the plan's front car);
7. send a gap (8-of-16 rows only): from the branch time less 5 s (or the first decision), our car that passes the
   subject's junction first eases off (an extra term of -1 m/s^2 in its own v12 compose) until the time gap ahead of
   it at the subject's point reaches SEND_GAP_S; the subject launches into the gap ahead of it. The branch time
   comes from the driver id (study-01's expert v11 run of the row); if v12 branches at another time the records say
   so (`t0_mismatch`) and the run goes on. Before the subject's yield entry is active, the passing times are taken
   at the start of the shared lane.
Candidate 6 (SUMO drives the car) isn't built: the environment commands every controlled car's acceleration at every
step (SUMO speed mode 96), so handing a car back to SUMO needs an environment change, and the plan drops it then.

On the I-110 lane drop, candidates 3 to 5 pace the car to the 1st, 2nd or 3rd gap behind the car alongside in the
target lane at the branch time (that car, then its SUMO followers), never below CRAWL_FLOOR_M_S (unless the car ahead
in its own lane is slower: the same leaders apply), and ask for the change as soon as the environment's lane check is
open while the car is in that gap. Candidates 1 and 2 ask for it whenever the check is open.

After the line (or the lane change), every candidate tracks the gate's reference with the free-road term raised to
the ceiling (about 2 m/s^2, not v3's 1.8 m/s^2 cap).

**What our other cars see.** v12 leaves a merging car of ours out of another car's leaders while its junction
decision says it is yielding (v3's `projections`: it won't cross its line before its rear has passed). No candidate
waits at the line, so from the branch time on, every other car of ours sees the subject's decision as committed and
follows it, as it would follow a car of ours that goes (the subject's own v12 decision is left as it is). Without
this, b-search's first runs on the 8-of-16 rows had our own cars ignore the subject (a collision on row 106).

Every decision of the subject after the branch time adds a `branch` record to v12's expert.jsonl record (candidate,
phase, piece, the request asked for, the gap, the planned crossing time and cap, lane request); the helper's add
`branch_helper`. This module is imported by the pool's workers (experiments/v16_pool.py) for 'branch:' driver ids.

**The stronger car** (decision v17-8, "Yes, quick test", December 2, 2026; ids ending ':strong'): the same candidate
with the subject made the stronger car of traffic/v17_strong_car.py at the branch time. The environment then lets that
car ask for up to 3.0 m/s^2 within its stronger drive bound (environments/highway_flow_rl_v14_env.enable_strong_car),
and from the branch time this driver gives the subject the same: the candidates' run-up ceiling, the free-road term,
IDM's maximum acceleration and compose's final clip go from 2.0 m/s^2 (1.8 for IDM) to the car's top, under the
stronger ceiling the environment will apply (`strong_ceiling`). Compose's last lines are re-run with that top
(`_strong_tail`), and with a 2.0 m/s^2 top they must give compose's own request bit for bit, or the run stops. A
request above 2.0 m/s^2 is handed to the environment beside the action, which can't say more than 2.0. Before the
branch time, and for every other car, nothing changes.
"""
from __future__ import annotations

import json
import math
import types
from pathlib import Path

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v11 as v11
from traffic import v16_rule_expert_v12 as v12
from traffic import v16_rule_expert_v13 as v13
from traffic import v17_profiles as F
from traffic import v17_strong_car as S

PREFIX = 'branch:v12/'
STRONG = 'strong'                # the trailing token of a stronger-car id (decision v17-8)
NEVER = PREFIX + 'none'
CANDIDATES = {1: 'go_now', 2: 'environment_speed', 3: 'launch_plan_gap', 4: 'launch_next_gap',
              5: 'launch_previous_gap', 7: 'send_gap'}
I110 = 'v05-validation-i110-merge'
LANE_END_RANGE_M = 300.
SNAPSHOT_RANGE_M = 300.
HELPER_LEAD_S, HELPER_EASE_M_S2, SEND_GAP_S = 5., 1., 3.
CRAWL_FLOOR_M_S = 5.             # I-110: the car never slows below this in the old lane for pacing
PACE_SLOW_M_S2 = 1.5             # I-110: the braking while it lets the target gap come alongside
_FULL = dict(v11.SETTINGS, free_max_m_s2=2.)          # compose's free-road term up to the action's 2 m/s^2
_FULL_STRONG = dict(v11.SETTINGS, free_max_m_s2=S.TOP_M_S2, idm_max_m_s2=S.TOP_M_S2)    # the stronger car's
_ORIGINAL = v12.RuleExpert.v11_decide


def parse(driver):
    """'branch:v12/none' -> None; 'branch:v12/<agent>:c<k>[:t<seconds>][:strong]' -> dict(subject, candidate, t0,
    strong)."""
    if not isinstance(driver, str) or not driver.startswith(PREFIX):
        raise ValueError(f'Not a branch driver: {driver!r}')
    spec = driver[len(PREFIX):]
    if spec == 'none':
        return None
    parts = spec.split(':')
    strong = parts[-1] == STRONG
    if strong:
        parts = parts[:-1]
    if len(parts) not in (2, 3) or not parts[0].startswith('agent_') or not parts[1].startswith('c') \
            or (len(parts) == 3 and not parts[2].startswith('t')):
        raise ValueError(f'Bad branch driver {driver!r}')
    candidate = int(parts[1][1:])
    if candidate not in CANDIDATES:
        raise ValueError(f'Unknown candidate {candidate} in {driver!r}')
    t0 = float(parts[2][1:]) if len(parts) == 3 else None
    if candidate == 7 and t0 is None:
        raise ValueError(f'Candidate 7 needs the branch time from the base run: {driver!r}')
    return dict(subject=parts[0], candidate=candidate, t0=t0, strong=strong)


def driver_id(subject, candidate, t0=None, strong=False):
    return (PREFIX + f'{subject}:c{candidate}' + ('' if t0 is None else f':t{t0:g}')
            + (f':{STRONG}' if strong else ''))


def _strong_tail(terms, measured, ceiling, pull_away, s, top):
    """Compose's lines after its terms (traffic/v16_rule_expert_v5.compose, the compose v11's calls), with `top` in
    place of its final 2.0 m/s^2 clip."""
    wanted = min(terms.values())
    others = [v for k, v in terms.items() if k != 'idm']
    if ('idm' in terms and -s['gentle_brake_m_s2'] <= terms['idm'] < -s['coast_m_s2']
            and all(v >= -s['coast_m_s2'] for v in others)):
        wanted = -s['coast_m_s2']
    if pull_away:
        wanted = max(wanted, s['pull_away_m_s2'])
    banded = max(measured - s['rate_m_s2'], min(measured + s['rate_m_s2'], wanted))
    request = min(banded, ceiling - s['ceiling_margin_m_s2'])
    return max(-4.5, min(top, request))


class BranchDriver(v12.RuleExpert):
    """Expert v12 with one car's drive replaced from its branch time (module docstring)."""

    def __init__(self, env_source, driver, case):
        super().__init__(env_source)
        self.spec, self.case, self.driver = parse(driver), case, driver
        self.strong = bool(self.spec and self.spec['strong'])
        names = dict(_ORIGINAL.__globals__, compose=self._compose)
        self._original_compose = _ORIGINAL.__globals__['compose']
        self.v11_decide = types.MethodType(types.FunctionType(_ORIGINAL.__code__, names, _ORIGINAL.__name__,
                                                              _ORIGINAL.__defaults__, _ORIGINAL.__closure__), self)
        self._reset_branch()

    # ----------------------------------------------------------------------------------------------- state
    def _reset_branch(self):
        self._phase, self._t0, self._seen_junction, self._junctions = 'pre', None, False, {}
        self._gap, self._chain, self._info, self._helper, self._helper_done = None, None, {}, None, False
        self._lane_wanted, self._env, self._agent, self._t0_mismatch = None, None, None, False

    def _new_episode(self, env):
        key = str(getattr(env, 'directory', id(env)))
        if key != self._episode:
            self._reset_branch()
        super()._new_episode(env)

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        decision = super()._junction(env, agent, state, entry, rears, in_maneuver)
        self._junctions[agent] = (decision, entry)
        return decision

    def projections(self, env, agent):
        """v12's projections, with the subject's junction decision shown as committed to every other car of ours once
        the branch has begun (module docstring: no candidate waits at the line)."""
        spec = self.spec
        subject = None if spec is None else spec['subject']
        decision = self._commit.get(subject) if subject is not None else None
        if agent == subject or self._phase == 'pre' or decision is None or decision.get('committed'):
            return super().projections(env, agent)
        self._commit[subject] = dict(decision, committed=True)
        try:
            return super().projections(env, agent)
        finally:
            self._commit[subject] = decision

    # ----------------------------------------------------------------------------------------------- decide
    def decide(self, env, agent, ceiling):
        self._env, self._agent, self._lane_wanted = env, agent, None
        self._info.pop(agent, None)
        request, lane, record = super().decide(env, agent, ceiling)
        if self.spec is None:
            return request, lane, record
        if agent == self.spec['subject'] and self.i110 and self._phase == 'branch':
            mandatory, mask = record.get('mandatory'), record.get('mask') or [0, 0, 0]
            if not record.get('maneuver') and mandatory is not None:     # else v12's own lane request stands
                lane = mandatory if self._lane_wanted and mask[mandatory + 1] else 0
                record = dict(record, lane=lane, reason='branch' if lane else None)
        info = self._info.get(agent)
        if info is not None:
            record = dict(record, **info)
        if self.strong and agent == self.spec['subject'] and self._phase != 'pre':
            env.strong_requests[agent] = request        # the action can't say more than 2.0 m/s^2 (module docstring)
        return request, lane, record

    @property
    def i110(self):
        return self.case == I110

    # ----------------------------------------------------------------------------------------------- compose hook
    def _compose(self, speed, measured, target, ceiling, *, leaders=(), extra=None, pull_away=False, merge=False):
        env, agent, spec = self._env, self._agent, self.spec
        original = self._original_compose
        if spec is None:
            return original(speed, measured, target, ceiling, leaders=leaders, extra=extra, pull_away=pull_away,
                            merge=merge)
        if spec['candidate'] == 7 and agent != spec['subject']:
            ease = self._helper_term(env, agent)
            if ease is not None:
                extra = dict(extra or {}, ease=ease)
        if agent != spec['subject']:
            return original(speed, measured, target, ceiling, leaders=leaders, extra=extra, pull_away=pull_away,
                            merge=merge)
        state = env.states[agent]
        self._advance_phase(env, agent, state)
        if self._phase == 'pre':
            return original(speed, measured, target, ceiling, leaders=leaders, extra=extra, pull_away=pull_away,
                            merge=merge)
        extra = {k: v for k, v in (extra or {}).items() if k != 'stop_line'}
        top, s = 2., _FULL
        if self.strong:                                  # decision v17-8: the ceiling step() will apply to this car
            ceiling, top, s = env.strong_ceiling(agent), S.TOP_M_S2, _FULL_STRONG
        accel = max(.1, min(top, ceiling - v11.SETTINGS['ceiling_margin_m_s2']))
        reference = self._reference(env, agent, target)
        cap = v3.curve_cap(self._curve_points(env, agent, state))
        info = dict(candidate=spec['candidate'], phase=self._phase, t0=self._t0)
        if self._t0_mismatch:
            info['t0_mismatch'] = spec['t0']             # candidate 7's helper was timed from this branch time
        if self._phase == 'post':
            new_target = reference
        elif self.i110:
            new_target, extra = self._i110(env, agent, state, speed, measured, accel, reference, extra, info)
        else:
            new_target, extra = self._yield(env, agent, state, speed, measured, accel, reference, extra, info)
        request, terms = original(speed, measured, min(new_target, cap), ceiling, leaders=leaders, extra=extra,
                                  pull_away=pull_away, merge=merge, s=s)
        if self.strong:
            clipped = request
            request = _strong_tail(terms, measured, ceiling, pull_away, s, top)
            if max(-4.5, min(2., request)) != clipped:
                raise RuntimeError(f'The stronger car\'s compose differs from compose: {request} against {clipped}')
            info.update(strong=dict(ceiling=round(ceiling, 4), top=top))
        info.update(request=round(request, 4), target=round(min(new_target, cap), 4))
        self._info[agent] = dict(branch=info)
        return request, terms

    # ----------------------------------------------------------------------------------------------- phases
    def _advance_phase(self, env, agent, state):
        decision, _ = self._junctions.get(agent, (None, None))
        if self._phase == 'pre':
            branch = False
            if self.i110:
                if decision is not None:
                    self._seen_junction = True
                distance = env.merge_distance(state)
                branch = decision is None and distance is not None and distance <= LANE_END_RANGE_M
            elif decision is not None:
                branch = True
            if not branch:
                return
            self._phase, self._t0 = 'branch', round(env.time, 3)
            self._t0_mismatch = self.spec['t0'] is not None and abs(self.spec['t0'] - self._t0) > 1e-6
            if self.strong:
                env.enable_strong_car(agent)            # decision v17-8: from this decision on
            self._snapshot(env, agent)
            self._choose(env, agent, state)
        elif self._phase == 'branch':
            if self.i110:
                if agent in env.maneuvers:
                    self._phase = 'post'
            elif decision is None:
                self._phase = 'post'

    def _reference(self, env, agent, fallback):
        gate = (env._v14_cache.get(agent) or {}).get('gate') or {}
        value = gate.get('target_m_s')
        if gate.get('eligible') and value is not None and math.isfinite(value):
            return float(value)
        return fallback

    # ----------------------------------------------------------------------------------------------- yield entries
    def _stream(self, env, agent, state, fallback=False):
        """Every moving car approaching our junction's shared lane, as (seconds until it passes our stop-line point,
        speed, distance to that point, id), in passing order, with the stop line's distance. With `fallback` (candidate
        7's helper), before the yield entry is active: the nearest lane shared with another approach, at its start."""
        decision, entry = self._junctions.get(agent, (None, None))
        leaders, rears = None, None
        if decision is not None and entry:
            lane, stop = entry.get('target_lane'), entry.get('distance_to_start_m')
        elif fallback:
            leaders, rears = self.projections(env, agent)
            mine = self._distances(env, agent)
            lanes = [x[4] for x in leaders] + [x[4] for x in rears]
            if not lanes:
                return [], None
            lane = min(lanes, key=lambda l: (mine.get(l, math.inf), l))
            stop = mine.get(lane)
        else:
            return [], None
        shared = self._distances(env, agent).get(lane)
        if shared is None or stop is None:
            return [], None
        junction_lane = max(0., shared - stop)
        if leaders is None:
            leaders, rears = self.projections(env, agent)
        cars = [(their - junction_lane, v, vid) for _, v, _, vid, l, their in leaders if l == lane]
        cars += [(their - junction_lane, v, vid) for _, v, their, vid, l in rears if l == lane]
        out = sorted((max(0., d) / max(v, 1.), v, d, vid) for d, v, vid in cars)
        return out, stop

    def _choose(self, env, agent, state):
        """At the branch time: the gap (front id, rear id) the candidate aims for, and on I-110 the chain of cars in
        the target lane; for candidate 7 the gap comes from the helper."""
        k = self.spec['candidate']
        if self.i110:
            if k in (3, 4, 5):
                self._chain = self._target_chain(env, agent)
            return
        plan = (env._v14_cache.get(agent) or {}).get('plan') or {}
        front, rear = plan.get('front_id'), plan.get('rear_id')
        stream, _ = self._stream(env, agent, state)
        order = [vid for *_, vid in stream]
        if k == 4 and rear is not None:            # no rear car: the plan's gap is the last one, so it stays
            front, rear = rear, (order[order.index(rear) + 1] if rear in order and order.index(rear) + 1 < len(order)
                                 else None)
        elif k == 5:
            i = order.index(front) if front in order else None
            front, rear = (order[i - 1] if i else None), front
        self._gap = (front, rear)

    def _helper_term(self, env, agent):
        """Candidate 7: the easing term of our helper car, or None."""
        start = max(0., self.spec['t0'] - HELPER_LEAD_S)
        if self._helper_done or env.time < start - 1e-9:
            return None
        if self._helper is None:
            subject = self.spec['subject']
            if subject not in env.states:
                return None
            stream, _ = self._stream(env, subject, env.states[subject], fallback=True)
            if not stream:
                return None
            ours = [vid for *_, vid in stream if vid.startswith('agent_') and vid != subject]
            if not ours:
                self._helper_done = True
                return None
            self._helper = ours[0]
        if agent != self._helper:
            return None
        subject = self.spec['subject']
        stream, _ = self._stream(env, subject, env.states[subject], fallback=True) if subject in env.states \
            else ([], None)
        order = [vid for *_, vid in stream]
        if agent not in order:
            self._helper_done = True
            return None
        i = order.index(agent)
        ahead = stream[i - 1][0] if i else -math.inf
        gap_s = stream[i][0] - ahead
        self._info[agent] = dict(branch_helper=dict(subject=subject, gap_s=round(gap_s, 3) if i else None,
                                                    ahead=order[i - 1] if i else None))
        if gap_s >= SEND_GAP_S:
            self._helper_done = True
            return None
        return -HELPER_EASE_M_S2

    def _yield(self, env, agent, state, speed, measured, accel, reference, extra, info):
        k = self.spec['candidate']
        if k == 1:
            info.update(piece='go')
            return max(reference, speed) + 5., dict(extra, cand=accel)
        if k == 2:
            info.update(piece='track')
            return reference, extra
        stream, stop = self._stream(env, agent, state)
        if k == 7 and self._helper is not None:
            order = [vid for *_, vid in stream]
            if self._helper in order:
                i = order.index(self._helper)
                self._gap = (order[i - 1] if i else None, self._helper)
        front, rear = self._gap or (None, None)
        passing = {vid: (when, v) for when, v, _, vid in stream}
        free = self._free_road(state)
        if stop is None or front is None or front not in passing:
            info.update(piece='go', gap=[front, rear])
            return max(reference, speed) + 5., dict(extra, cand=accel)
        when, v_front = passing[front]
        arrival = when + v3.SETTINGS['yield_headway_s']
        cap = min(free, v13.front_cap((when, v_front), arrival))
        wanted, piece, predicted = F.request(speed, measured, max(stop, .1), arrival, max(cap, .1), accel)
        info.update(piece=piece, gap=[front, rear], arrival_s=round(arrival, 3), cap=round(cap, 3),
                    predicted=[round(predicted[0], 3), round(predicted[1], 3)] if math.isfinite(predicted[0])
                    else None, stop=round(stop, 2))
        return max(cap, speed) + 5., dict(extra, cand=wanted)

    # ----------------------------------------------------------------------------------------------- I-110
    def _target_chain(self, env, agent):
        """The car alongside in the target lane (the side front, else none) and its SUMO followers: [A0, A1, A2, A3]."""
        context = env._context(agent)
        side = 'left'
        front = (context['neighbors'].get(side) or {}).get('front')
        rear = (context['neighbors'].get(side) or {}).get('rear')
        chain = [front['id'] if front else None]
        current = chain[0] or (rear['id'] if rear else None)
        if chain[0] is None and current is not None:
            chain.append(current)
        while current is not None and len(chain) < 4:
            found = env.conn.vehicle.getFollower(current, 200.)
            current = found[0] if found and found[0] else None
            if current is not None:
                chain.append(current)
        return chain

    def _i110(self, env, agent, state, speed, measured, accel, reference, extra, info):
        k = self.spec['candidate']
        distance = env.merge_distance(state)
        if distance is not None and agent not in env.maneuvers:
            term, _ = v3.lane_end_term(speed, distance)
            if term is not None:
                extra = dict(extra, lane_end=term)
        if k in (1, 2):
            self._lane_wanted = True
            info.update(piece='go' if k == 1 else 'track')
            if k == 1:
                return max(reference, speed) + 5., dict(extra, cand=accel)
            return reference, extra
        chain = self._chain or [None]
        want = k - 2                                    # the 1st, 2nd or 3rd gap behind the car alongside
        if len(chain) <= want:
            info.update(piece='no_gap', chain=chain)
            self._lane_wanted = True
            return reference, extra
        front, rear = chain[want - 1], chain[want]
        context = env._context(agent)
        side = context['neighbors'].get('left') or {}
        lf, lr = (side.get('front') or {}).get('id'), (side.get('rear') or {}).get('id')
        index = {vid: i for i, vid in enumerate(chain) if vid is not None}
        if lf == front and lr == rear:
            if front is None:                           # the head of the chain: nothing ahead in the target lane
                wanted = accel
            else:
                gf, gr = side['front']['bumper_gap_m'], side['rear']['bumper_gap_m']
                v_front = env.states[front]['speed'] if front in env.states else speed
                wanted = max(-PACE_SLOW_M_S2, min(accel, .4 * (gf - gr) / 2. + 1. * (v_front - speed)))
            piece = 'in_gap'
            self._lane_wanted = True
        elif (lr in index and index[lr] <= want - 1) or (lf is None and front is not None):
            wanted, piece = -PACE_SLOW_M_S2, 'let_it_come'
        elif lf in index and index[lf] >= want:
            wanted, piece = accel, 'catch_up'
        else:
            wanted, piece = None, 'lost'
            self._lane_wanted = True
        if wanted is not None and speed <= CRAWL_FLOOR_M_S:
            wanted = max(wanted, 0.)
        info.update(piece=piece, gap=[front, rear], left=[lf, lr])
        if wanted is None:
            return reference, extra
        return max(reference, speed) + 5., dict(extra, cand=wanted)

    # ----------------------------------------------------------------------------------------------- snapshot
    def _snapshot(self, env, agent):
        me = env.states[agent]
        cars = []
        for vid, other in sorted(env.states.items()):
            if math.hypot(other['x'] - me['x'], other['y'] - me['y']) > SNAPSHOT_RANGE_M:
                continue
            accel, decel, tau, min_gap = self._idm(env, vid)
            cars.append(dict(id=vid, lane=other['lane_id'], lane_position=round(other['lane_position'], 3),
                             x=round(other['x'], 3), y=round(other['y'], 3), speed=round(other['speed'], 4),
                             acceleration=round(other.get('acceleration', 0.), 4),
                             length=other.get('length'), ours=vid in env.agents,
                             sumo=dict(accel=accel, decel=decel, tau=tau, min_gap=min_gap)))
        plan = (env._v14_cache.get(agent) or {}).get('plan') or {}
        snapshot = dict(driver=self.driver, subject=agent, t0=self._t0, case=self.case,
                        gap_plan={k: plan.get(k) for k in ('front_id', 'rear_id', 'slot', 'target_m_s',
                                                           'crossing_time_s', 'distance_to_line_m')},
                        cars=cars)
        with open(Path(env.directory) / 'branch-snapshot.json', 'w', encoding='utf-8') as handle:
            handle.write(json.dumps(snapshot, sort_keys=True) + '\n')

"""Hive-mind MAPPO plan v01, Phase 1: the cooperative rule driver, rule:hivemind-v01. Expert v12 plus calls.

User decisions of November 29, 2026: "Yes, start Phase 1", and to keep clear of the main Claude session. So this is a
new driver id in a new file. It imports experts v3, v11 and v12 and changes none of them, and it is NOT called
expert v13, so the expert numbering stays free.

What it adds to v12, and nothing else:
- **A car that has to wait asks.** At a yield line, when its own gap test makes it let cars pass; at a lane change it
  must make, when that has been refused for 1 s. It asks up to 5 of our cars within 250 m (traffic/hivemind_group),
  takes the cheapest offer and names the car behind the gap (traffic/hivemind_call).
- **The car behind the gap follows the asker's ghost** (traffic/hivemind_ghost): one extra term in v12's Level 1,
  never braking harder than 1.0 m/s^2 for the call (0.5 with a human driver close behind). It is not slowed more
  than 2 m/s below the speed it agreed at, and it withdraws once the asker is no longer ahead of it. (Code check 1,
  on development row 0, found a helper without those two limits sinking to 6 m/s beside a crawling asker and
  braking on after it had passed it.)
- **The asker drives exactly as v12 does.** A call can open a gap, but it never moves the asker: v12's own gap and
  lane-change tests still decide when it goes. (Timing the asker's approach to the opening gap is Phase 2's.)
- **A car does not help while its own merge is being graded.** The merge gate grades a merging car's speed for 8 s
  after it is in. Code check 2 found a car that helped in that time dropping its own speed match from 0.75 to 0.47.
  So a car whose merge is still pending declines ('own merge').
- **Nothing learned.** These are the plan's "rules first".

With `calls` off, or while no call involves a car, every decision is v12's own: the only change to v12's code path
is `compose`, which adds the ghost term when there is one and is v11's compose otherwise.

Two kinds of call, by what the asker is waiting at:
- `beside`: a lane change (the I-110 lane end). There is no fixed point, so the point is taken `beside_ahead_s` of
  the asker's travel ahead of it. A car is "in the lane the asker wants" if that lane is on its own route, and it
  is placed by lane distances (v3's `_distances`), not by headings: code check 3 found the heading version losing
  a helper on a curve.
- `stream`: a yield line. The merge point is the start of the lane both cars are heading for; each car's distance to
  it is along its own route. **Switched off (`stream_calls`).** Code check 3, on development row 22, found why: the
  helper sized its gap for a ramp car arriving at speed, but the ramp car, driving as v12 does, braked to its crawl
  and never took the gap, so the helper only delayed the cars the ramp car was waiting for (it merged 2.7 s later).
  A yield-line call needs the asker's own approach timed to the gap. That is expert v13's subject, in the main
  Claude session, and it is not measured yet.

Like experts v3 to v12, this driver reads the simulator's state directly (positions, speeds, lanes). Messages are
what is modelled: every ask, offer, confirm and ack travels on traffic/hivemind_channel.Channel with its reach,
delay and loss, and a car acts only on what was delivered to it.

Every decision is recorded as v12's are (expert.jsonl), with a `hivemind` entry while a car is in a call.
"""
from __future__ import annotations

import json
import math
import types
from pathlib import Path

from traffic import hivemind_call as C
from traffic import hivemind_gaps as GAPS
from traffic import hivemind_policy as POL
from traffic import hivemind_ghost as G
from traffic import hivemind_group as GR
from traffic import hivemind_merge as MERGE
from traffic import hivemind_order as O
from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v8 as v8
from traffic import v16_rule_expert_v11 as v11
from traffic import v16_rule_expert_v12 as v12
from traffic.hivemind_channel import Channel
from traffic.hivemind_metrics import Measurements

DRIVER = 'rule:hivemind-v01'
SETTINGS = dict(v12.SETTINGS)                 # v12's, unchanged: the cooperative settings are HIVE below
NEW_SETTINGS, CHANGED_SETTINGS = v12.NEW_SETTINGS, v12.CHANGED_SETTINGS
HIVE = dict(
    calls=True,                # off: every decision is v12's
    stream_calls=False,        # calls at a yield line: off until the asker's approach is timed to the gap
    group_rule='relevant',     # 'relevant' (the plan's) or 'nearest' (the user's 5 closest)
    group=5,                   # helpers named in one ask
    reach_m=250.,              # decision H-8; 150. to compare
    delay_steps=1,             # one decision of delay, as the environment's status messages
    loss=0.,                   # share of copies lost
    seed=0,                    # the row's seed, for the loss draws
    silent=(),                 # cars whose radio is off (scenario C2)
    outage=None,               # (first decision, last decision) with no delivery at all (scenario C3)
    silence_helper_after_s=None,   # the first call's helper loses its radio this long after it agreed (C2)
    refused_s=1.,              # a lane change refused this long before the car asks
    beside_ahead_s=8.,         # a beside call's point: this much of the asker's travel ahead of it
    human_close_s=1.5,         # a human driver this close behind a helper halves its braking for the call
    # driver v02 (Phase 2). Off, the driver is v01.
    ahead_s=None,              # a car asks this long before it reaches a lane it will have to leave
    beside_match=True,         # the helper beside a lane change also matches the asker's speed; off: it only holds the gap
    promise=False,             # a yield line: the helper holds a gap for the asker's planned arrival, and the asker
                               # approaches without crawling. v12's own gap test still decides when it goes
    promise_hold='plan',       # how the asker approaches meanwhile: 'plan', the steady speed that arrives as the
                               # cars ahead of the helper allow; 'target', the environment's own speed target
    slot=False,                # a lane change: an asker with a helper keeps room behind the car ahead of its gap
    rear_holds=False,          # v04: the car a committed merge names as the car behind its gap holds its speed and
                               # follows the merging car until that car is out of the junction
    gaps=None,                 # close following: traffic/hivemind_gaps settings with enabled=True, or None (off)
    rear_follow='always',      # v04: the held car follows the merging car wherever that car is. v05: 'inside',
                               # only while the merging car is inside the junction (see `_rear_hold`)
    order=None,                # v06 (plan v02): a ramp car behind another car of ours in its line plans its own place
                               # and asks for it at once (traffic/hivemind_order settings, {} for its defaults). None:
                               # off, and only the first car in a line asks, as in v05. Needs stream_calls and promise
    call_timeout_s=None,       # plan v02, decision H-22: how long an agreed call may last before the asker cancels it.
                               # None: the call's own 15 s (traffic/hivemind_call), or with `order` on the order
                               # settings' 30 s. A number is that limit and changes nothing else
)
_NOW = {}                      # the terms the cooperative layer adds for the car being decided (read by compose)


def compose(speed, measured, target, ceiling, *, leaders=(), extra=None, pull_away=False, merge=False):
    """v11's compose, with the cooperative layer's terms for the car being decided. With none, it is v11's.

    Close following (the gap table on) changes two more things for one decision: the leader this car follows by
    the gap table is taken out of v11's own following terms (`drop`, by its gap), and a car that is letting the
    car behind close up drives a little under its target (`ease`)."""
    added = _NOW.get('extra')
    if added:
        extra = dict(extra or {}, **added)
    drop, ease = _NOW.get('drop'), _NOW.get('ease')
    if drop is not None:
        leaders = [leader for leader in leaders if abs(leader[1] - drop) > 1e-9]
    for gap in _NOW.get('drops') or ():                 # the merge into a line: the car ahead of the place as well
        leaders = [leader for leader in leaders if abs(leader[1] - gap) > 1e-9]
    if ease:
        target = max(0., target - ease)
    return v11.compose(speed, measured, target, ceiling, leaders=leaders, extra=extra, pull_away=pull_away,
                       merge=merge)


def lane_change_ok(speed, front, rear, *args, **kwargs):
    """v3's lane-change test, except for a car with an agreed place in a close line (traffic/hivemind_merge.py). On
    the side of its place, behind a car of the line and ahead of the car that agreed to be behind it, the test is
    the line's own. The environment makes the same test before it lets the change start."""
    place = _NOW.get('place')
    found = MERGE.place_check(speed, front, rear, place, place['talking'], place['s']) if place else None
    if found is not None and found[0]:                   # the place's own test passes; else the ordinary rule
        return True, dict(follower_response=None, front_headroom=None, place=found[1])
    return v3.lane_change_ok(speed, front, rear, *args, **kwargs)


def _with_hive_names(function):
    """The same code object (v12's copy of v11's decide) with `compose` and `lane_change_ok` resolved to this
    module's."""
    names = dict(function.__globals__, compose=compose, lane_change_ok=lane_change_ok)
    copy = types.FunctionType(function.__code__, names, function.__name__, function.__defaults__,
                              function.__closure__)
    copy.__doc__, copy.__qualname__ = function.__doc__, 'RuleExpert.v11_decide'
    return copy


def advanced(need, age_s):
    """An asker's need moved on by the age of the message it came in: it has travelled speed x age since. Beside a
    lane change that moves it along the lane (the point stays the same distance ahead of it); at a yield line it
    brings it nearer the point."""
    moved = need['speed'] * max(0., age_s)
    if need.get('mode') == 'beside':
        return dict(need, pos=need['pos'] + moved)
    out = dict(need, to_point_m=need['to_point_m'] - moved)
    if need.get('arrive_s') is not None:                  # a timed arrival: that much nearer in time as well
        out['arrive_s'] = out['eta_s'] = need['arrive_s'] - max(0., age_s)
    return out


class RuleExpert(v12.RuleExpert):
    """rule:hivemind-v01: v12's driver, and the call between our cars. See the module text."""

    v11_decide = _with_hive_names(v12.RuleExpert.v11_decide)

    def __init__(self, env_source, *, record=True, hive=None, name=DRIVER, chooser=None):
        super().__init__(env_source, record=record)
        self.name = name                                 # the driver id this instance runs as, for its report
        # Phase 3: what makes the asker's and the helper's choice (traffic/hivemind_policy.Chooser). None: the
        # rules make them, and nothing below differs from the driver Phase 2 ran.
        self.chooser = chooser
        unknown = set(hive or {}) - set(HIVE)
        if unknown:
            raise ValueError(f'Unknown hive settings {sorted(unknown)}')
        self.hive = dict(HIVE, **(hive or {}))
        if self.hive['group_rule'] not in ('relevant', 'nearest'):
            raise ValueError("group_rule: 'relevant' or 'nearest'")
        if self.hive['rear_follow'] not in ('always', 'inside'):
            raise ValueError("rear_follow: 'always' or 'inside'")
        order = self.hive['order']
        if order is not None and set(order) - set(O.SETTINGS):
            raise ValueError(f'Unknown order settings {sorted(set(order) - set(O.SETTINGS))}')
        self._order = None if order is None else dict(O.SETTINGS, **order)       # v06: places for queued ramp cars
        self._start()

    def _start(self):
        h = self.hive
        self.channel = Channel(h['reach_m'], h['delay_steps'], h['loss'], h['seed'])
        self.channel.silent |= set(h['silent'])
        if h['outage']:
            self.channel.outage(*h['outage'])
        self.managers, self.measure = {}, Measurements()
        self._refused, self._side, self._inbox, self._floor, self._wanted = {}, {}, {}, {}, {}
        self._candidate = {}                             # v02: at a yield line, the car of ours each car could ask
        self._agreed = {}                                # v06: when each car with a place agreed to cross (env time)
        self._bonded = {}                                # v06: the helper each ramp car has run up on (decision H-19)
        self._bound = {}                                 # v06: the call each helper last held a gap for
        self._braking = {}                               # v06, a check: until when a car brakes as hard as it can
        self._order_log = dict(bonded=0, bond_lost=0, bound_holds=0, brake_tests=0)
        self._said_no = {}                               # v06 (`ask_again_s`): {asker: {car: not asked again before}}
        self._last_asked, self._outcomes_seen = {}, {}   # ...the car each call named, and the outcomes dealt with
        self._firm_until = {}                            # v06 (`firm_stop_m_s2`): until when a car stops firmly
        self._behind = {}                                # v04: the committed merge each car is the car behind
        gaps = self.hive['gaps']
        self._gaps = dict(GAPS.SETTINGS, **gaps) if gaps and gaps.get('enabled') else None
        self._cacc, self._close_log = {}, dict(decisions=0, short=0, silent=0, easing=0, brake_test=0)
        self._brake_t = {}                               # scenario B2: when each line leader's braking test started
        self._place = {}                                 # the merge into a line: each entering car's agreed place
        self._merge_log = dict(lining_up=0, holding=0, places=[])        # ...and decisions spent lining up, holding
        self._hold = {}                                  # Phase 3: until when an asker that chose to hold waits
        if self.chooser is not None:
            self.chooser.reset()
        self._tick, self._tick_time, self._silenced = 0, None, None

    def _new_episode(self, env):
        new = str(getattr(env, 'directory', id(env))) != self._episode
        super()._new_episode(env)
        if new:
            self._start()
            if hasattr(env, 'hivemind_attach'):
                env.hivemind_attach(self)                # the environment's report carries the measurements

    # ----------------------------------------------------------------------- one decision

    def _call_limits(self):
        """The settings every car's side of a call is made with (traffic/hivemind_call.SETTINGS for the rest)."""
        limits = dict(group=self.hive['group'])
        if self._order is not None:                      # v06: a place is asked for up to 15 s before the merge
            limits['timeout_s'] = self._order['timeout_s']
        if self.hive['call_timeout_s'] is not None:      # decision H-22: the time limit by itself
            limits['timeout_s'] = float(self.hive['call_timeout_s'])
        return limits

    def decide(self, env, agent, ceiling):
        """One car's (request m/s^2, lane delta, record): v12's, with the ghost term while it helps a call."""
        if not self.hive['calls']:
            return super().decide(env, agent, ceiling)
        self._begin_tick(env)
        t = round(env.time, 3)
        m = self.managers.get(agent)
        if m is None:
            m = self.managers[agent] = C.CallManager(agent, self._call_limits())
        m.receive(t, self._inbox.get(agent, []))
        state = env.states[agent]
        shadow, term = self._follow(env, agent, m, t, state)
        if term is None and agent in self._bound:        # v06: a bound helper holds its gap though the call is gone
            term = self._bound_term(env, agent, state)
        slot = self._slot(env, agent, m, state) if self.hive['slot'] else None
        extra = dict(ghost=term) if term is not None else dict(slot=slot) if slot is not None else {}
        hold = self._rear_hold(env, agent, state) if self.hive['rear_holds'] else None
        if hold is not None:
            extra['rear_hold'] = hold
        if self._braking.get(agent, -math.inf) > env.time:               # v06, a check: see `brake_test_s`
            extra['brake_test'] = -4.5
        close = self._close(env, agent, state) if self._gaps else None
        if close:
            extra.update(close.get('extra') or {})
            _NOW.update(drop=close.get('drop'), ease=close.get('ease'), lift=close.get('lift'),
                        line=close.get('line'))
        merge = self._merge(env, agent, m, state) if self._gaps and self._gaps['merge'] else None
        if merge:                                        # this car has a place in a line: it lines up for it
            extra.update(merge['extra'])
            _NOW.update(place=merge['place'], drops=merge['drops'], lift=merge['lift'])
        _NOW['extra'] = extra or None
        _NOW['agent'] = agent                            # v06: `_junction` may add a term for this car's decision
        try:
            request, lane, record = super().decide(env, agent, ceiling)
        finally:
            for key in ('extra', 'drop', 'ease', 'lift', 'line', 'agent', 'place', 'drops'):
                _NOW.pop(key, None)
        if close:
            record = dict(record, close={k: v for k, v in close.items() if k not in ('extra', 'drop', 'line')})
        if merge:
            record = dict(record, place=merge['record'])
        if agent in self._bonded and record.get('junction') is None:     # v06: it has crossed its stop line
            self._bonded.pop(agent)
            if self._order.get('brake_test_s'):
                self._braking[agent] = env.time + self._order['brake_test_s']
                self._order_log['brake_tests'] += 1
        self._ask(env, agent, m, t, state, record)
        m.offering(t, lambda ask: self._offer(env, agent, ask, t))
        for message, to in m.step(t):
            self.channel.send(self._tick, agent, message, to)
        self._after_calls(agent, m, t)
        if m.role is not None or term is not None:
            call = m.call['id'] if m.call else m.helping['call'] if m.helping else None
            record = dict(record, hivemind=dict(
                role=m.role, call=call, state=m.call['state'] if m.call else None,
                ghost_gap=None if shadow is None else round(shadow['gap_m'], 2),
                ghost_term=None if term is None else round(term, 4)))
            if slot is not None:
                record['hivemind']['slot_term'] = round(slot, 4)
        return request, lane, record

    def act(self, local, deterministic=True):
        """v12's. At the first decision of a staged scene with the gap table on, each car's limit is read from the
        environment once this driver has attached, in place of the one in its observation: that observation was
        made at the reset, before any driver was there, with the environment's ordinary 1.5 s rule. A line staged
        8 m apart was told to brake at 4.5 m/s^2 by it (close-line run 1). On any other row nothing changes."""
        env = self.env_source()
        if env is not None and str(getattr(env, 'directory', id(env))) != self._episode:
            self._new_episode(env)
            if self._gaps and getattr(env, 'hive_stage', None) is not None:
                limits = env.hive_start()
                local = local.clone()
                for i, agent in enumerate(v3.AGENTS):
                    if agent in limits:
                        local[i, SETTINGS['ceiling_input']] = max(-1., min(1., limits[agent]
                                                                          / SETTINGS['ceiling_scale_m_s2']))
        return super().act(local, deterministic)

    def _target(self, env, agent, state):
        """v12's speed target, except for a car that follows by the gap table: the environment's own target holds
        today's gap behind the car ahead (plumbing check 12: the followers settled 1.8 s back), so such a car aims
        at its free-road speed and the gap table's command does the following."""
        target, source = super()._target(env, agent, state)
        lift = _NOW.get('lift')
        if lift is not None and lift > target:
            return lift, 'close'
        return target, source

    def projections(self, env, agent):
        """v3's projected leaders and rears. A helper that is holding a gap for a timed arrival already follows that
        arrival (its ghost), so v3's constant-speed projection of the same asker is left out: plumbing check 6, on
        development row 22, had it ask the helper to brake at 4.5 m/s^2 while the asker was running up."""
        leaders, rears = super().projections(env, agent)
        line = _NOW.get('line') if _NOW.get('agent') == agent and (self._gaps or {}).get('line_ahead') else None
        if line:
            # close following: a car of its own line further ahead is not a stranger crossing its path. Where the
            # road's edges join, v3 lists the car two ahead as one, 20 m away, and by v12's 1.5 s rule the car
            # braked for it at every join (close-line run 1: 2.1 m/s^2 at 22 s)
            leaders = [leader for leader in leaders if leader[3] not in line]
        m = self.managers.get(agent)
        helping = m.helping if m else None
        if helping and helping['role'] == C.REAR and helping['need'].get('arrive_s') is not None:
            leaders = [leader for leader in leaders if leader[3] != helping['asker']]
        bound = self._bound.get(agent)                   # v06: the same for a bound helper whose call is gone
        if bound and self._bonded.get(bound['asker']) == agent:
            leaders = [leader for leader in leaders if leader[3] != bound['asker']]
        if self._bonded and leaders:
            # v06: and a car behind a bound helper does not follow that helper's ramp car either. The helper stands
            # between them and holds the gap; this car follows the cars ahead of it in its own lane. (Code check
            # 24: the car behind a helper braked at 4.4 m/s^2 for a ramp car that had just run up, 25 m ahead of
            # it by v3's constant-speed projection.)
            mine, kept = self._distances(env, agent), []
            for leader in leaders:
                helper = self._bonded.get(leader[3])
                between = None if helper in (None, agent) or helper not in env.states \
                    else self._distances(env, helper).get(leader[4])
                if between is None or between >= mine.get(leader[4], -math.inf):
                    kept.append(leader)
            leaders = kept
        return leaders, rears

    def _rear_hold(self, env, agent, state):
        """v04: this car's term while a ramp car of ours has committed to a gap with this car behind it.

        v12 commits a ramp car on a test that judges the car behind the gap at that car's present speed, and v12's
        mainline cars do not follow a slower car that is still inside the junction. That holds together as long as
        the car behind keeps its speed, which it does under v12. A helper does not: it has slowed for the call, and
        step p2-02 recorded what happens when it speeds up again once the ramp car has crossed its stop line.

        So from the moment a committed plan names this car as the car behind (every car reads the commit, as v3's
        projection does), it does not go faster than it was then, and it follows the merging car whenever that car
        is the nearer of the two to the lane they share. It is let go when the merging car has left the junction,
        when this car has reached that lane first, or after `rear_hold_s`.

        v05 (`rear_follow='inside'`) follows the merging car only while that car is inside the junction, and lets
        this car go as soon as no committed plan names it and the merging car is not inside. Step p3-04, validation
        rows 35, 41 and 47 (the Adams ramp at one seed): a ramp car of ours committed while it was still queued
        behind a background car on the ramp. The mainline car it named followed it as v04 says, at the distance
        each had left to the shared lane, so it braked for a car standing on the ramp and stopped on an open road
        for as long as the hold lasts; the cars behind it stopped too. Before the junction a committed ramp car is
        not something to follow: its own test has judged the gap at this car's speed, and this car keeping to that
        speed is the whole of the agreement."""
        s = G.SETTINGS
        inside_only = self.hive['rear_follow'] == 'inside'
        held = self._behind.get(agent)
        for asker, plan in self._commit.items():
            if asker == agent or not plan or not plan.get('committed') or plan.get('rear') != agent \
                    or asker not in env.states:
                continue
            if held is None or held['asker'] != asker:
                lane = (((getattr(env, 'flow_contexts', None) or {}).get(asker) or {}).get('entry') or {}).get(
                    'target_lane')
                held = self._behind[agent] = dict(asker=asker, cap=state['speed'], lane=lane, inside=False,
                                                  since=env.time)
            held['cap'] = min(held['cap'], state['speed'])
        if held is None:
            return None
        other = env.states.get(held['asker'])
        mine = self._distances(env, agent).get(held['lane']) if held['lane'] else None
        internal = bool(other) and bool(env.graph.lanes[other['lane_id']]['internal'])
        held['inside'] = held['inside'] or internal
        if other is None or mine is None or mine <= 0. or (held['inside'] and not internal) \
                or env.time - held['since'] > s['rear_hold_s']:
            self._behind.pop(agent, None)
            return None
        if inside_only and not internal:
            plan = self._commit.get(held['asker']) or {}
            if not (plan.get('committed') and plan.get('rear') == agent):
                self._behind.pop(agent, None)            # nobody counts on this car now, and nobody is in its way
                return None
        term = s['rear_hold_gain_per_s'] * (held['cap'] - state['speed'])
        theirs = self._distances(env, held['asker']).get(held['lane'])
        if theirs is not None and mine - theirs - other.get('length', 4.8) > 0. and (internal or not inside_only):
            term = min(term, max(-s['promise_firm_m_s2'], v3.idm_interaction(
                state['speed'], other['speed'], mine - theirs - other.get('length', 4.8))))
        return term

    def _close(self, env, agent, state):
        """Close following for one decision, with the gap table on (traffic/hivemind_gaps.py): what replaces v12's
        own following behind a car of ours, and whether this car eases off for the car behind it.

        - Behind one of ours whose last status message is fresh (the environment's own inbox), inside the line
          limit and with no human driver close behind: the cooperative-cruise command at the short gap, from the
          leader's announced acceleration. v12's own terms for that leader are dropped for this decision.
        - Behind one of ours whose messages have stopped: the gap is reopened gently, unless it is unsafe on
          sensors alone.
        - Otherwise v12's own following stands (a human driver ahead, a lane change under way, a line that is full).
        - A car with a talking car of ours not yet closed up behind it drives under its target, by an amount
          proportional to the distance still to close (at most `join_slow_m_s`).
        - Scenario B2: the first car of a line brakes as hard as it can during the test (once, from the first
          decision at or after the test's time at which a car of ours has closed up behind it).
        Returns dict(extra, drop, ease, lift, kind, gap_s, place) or None when nothing changes.

        With the table's `members` set (a staged line), only those cars follow by the table. Any other car of ours
        drives by v12's own following, and a member treats it as it treats any car that is not in its line."""
        s, ours = self._gaps, set(env.agents)
        if s.get('members') is not None:
            ours &= set(s['members'])
            if agent not in ours:
                return None
        near = env._context(agent)['neighbors']['own']
        front, rear = near['front'], near['rear']
        speed = state['speed']
        out = {}

        def age(follower, leader):
            message = (getattr(env, 'inbox', None) or {}).get(follower, {}).get(leader)
            return None if message is None else env.time - message['time']
        self._close_log['decisions'] += 1
        # With `merge` on, a car changing lane into its place and the car behind that place keep following by the
        # table through the change. Otherwise a lane change under way is v12's to follow, by its own 1.5 s rule.
        moving, inside = agent not in env.maneuvers or s['merge'], False
        follower_kind = follower_gap_s = follower_speed = None
        if rear and rear.get('id') in ours and rear['id'] not in env.maneuvers and moving:
            follower_kind = GAPS.kind(agent, ours, age(rear['id'], agent), s)
            follower_speed = max(1., speed + rear['relative_speed_m_s'])
            follower_gap_s = max(0., rear['bumper_gap_m'] - s['standstill_m']) / follower_speed
        human_behind = bool(rear and rear.get('id') not in ours and
                            rear['bumper_gap_m'] / max(1., speed + rear['relative_speed_m_s']) < s['human_close_s'])
        leads = follower_kind == GAPS.TALKING and follower_gap_s is not None and \
            follower_gap_s <= s['short_gap_s'] + s['join_slack_s']
        if front and front.get('id') in ours and moving and (s['merge'] or front['id'] not in env.maneuvers):
            kind = GAPS.kind(front['id'], ours, age(agent, front['id']), s)
            kinds, current = [], agent
            for _ in range(s['line_max'] + 1):                       # the kinds of the cars ahead, nearest first
                ahead = env._context(current)['neighbors']['own']['front'] if current in env.agents else None
                if not ahead:
                    break
                kinds.append(GAPS.kind(ahead['id'], ours, age(current, ahead['id']), s))
                if kinds[-1] != GAPS.TALKING:
                    break
                current = ahead['id']
            place = GAPS.line_place(kinds)
            gap_s = GAPS.time_gap(kind, place, human_behind, s)
            leader_speed = max(0., speed + front['relative_speed_m_s'])
            last = self._cacc.get(agent, state.get('acceleration', 0.))
            command = None
            if kind == GAPS.TALKING and gap_s < s['normal_gap_s']:
                planned = float(env.inbox[agent][front['id']].get('request') or 0.)
                command = GAPS.cacc(last, speed, state.get('acceleration', 0.), leader_speed, planned,
                                    front['bumper_gap_m'], gap_s, s)
                self._close_log['short'] += 1
                leads = False                                        # it is inside a line, not at its head
                inside = True
            elif kind == GAPS.SILENT:
                command = GAPS.reopen(last, speed, state.get('acceleration', 0.), leader_speed,
                                      front['bumper_gap_m'], s, age(agent, front['id']))
                self._close_log['silent'] += 1
            if command is not None:
                self._cacc[agent] = command
                out.update(extra=dict(cacc=command), drop=front['bumper_gap_m'], kind=kind, gap_s=gap_s, place=place)
                # With the eased rule, the table's command also governs while the gap reopens behind a silent
                # leader. Without it v12 drives to the environment's own target, which is made for the 1.5 s rule:
                # 3.6 m/s for a car 8 m behind another at 60 mph. The car behind the silent car braked at up to
                # 3.7 m/s^2 and dropped to 15 m/s (close-line run 3).
                tabled = kind == GAPS.TALKING or (kind == GAPS.SILENT and s['stale_ease_m_s2'] is not None)
                if tabled and s['line_ahead']:
                    # its leader and the cars of that leader's line: v12's own terms for them are left out as its
                    # leader's are (`projections`). The leader follows them by the table
                    out['line'] = self._line_ahead(env, front['id'], ours, age, s)
                tracker = (getattr(env, 'merge_trackers', None) or {}).get(agent)
                if tabled and getattr(tracker, 'status', None) != 'pending' \
                        and env.merge_distance(state) is None:
                    # the road's speed, as a free car's target is; not for a car whose own merge is still ahead
                    out['lift'] = min(SETTINGS['free_road_m_s'], state.get('allowed_speed', SETTINGS['free_road_m_s']))
            else:
                self._cacc.pop(agent, None)
        else:
            self._cacc.pop(agent, None)
        if human_behind or follower_speed is None:
            ease = 0.
        elif s['line_easing'] == 'head':
            # only the first car of a line eases off, for whichever car of its line is furthest behind its place
            ease = 0. if inside else self._line_lag(env, agent, ours, age, s, self._holding(env))
        else:
            ease = GAPS.easing(rear['bumper_gap_m'], follower_speed, follower_kind, s)
        if ease > 1e-3:
            out['ease'] = ease
            self._close_log['easing'] += 1
        started = GAPS.brake_started(env.time, leads and s['brake_car'] in (None, agent), self._brake_t.get(agent), s)
        if started is not None:
            self._brake_t[agent] = started
        if GAPS.testing_brake(env.time, started, s):
            out.setdefault('extra', {})['brake_test'] = -s['brake_m_s2']
            out['brake_test'] = True
            self._close_log['brake_test'] += 1
        return out or None

    @staticmethod
    def _line_ahead(env, leader, ours, age, s):
        """A car's leader and the cars ahead of that leader in its lane, each the one the car behind it follows.
        Its leader stands between it and every one of them, whether they talk to each other or not: behind a car
        whose radio had stopped, the next car braked at 3 m/s^2 for the cars beyond it (close-line run 4)."""
        line, current = [leader], leader
        for _ in range(s['line_max']):
            ahead = env._context(current)['neighbors']['own']['front'] if current in env.agents else None
            if not ahead:
                break
            current = ahead['id']
            line.append(current)
        return tuple(line)

    @staticmethod
    def _line_lag(env, agent, ours, age, s, holding=()):
        """`line_easing` 'head': how far under its target the first car of a line drives. Walking back through its
        line (each car talking to the one ahead of it, within reach and not changing lanes), the most that any of
        them would ask of the car directly ahead of it (`GAPS.easing`). A car in `holding` keeps a hole open ahead
        of it for a car that is merging into the line: that gap is not one to close, and asks nothing."""
        ease, current = 0., agent
        for _ in range(s['line_max']):
            rear = env._context(current)['neighbors']['own']['rear'] if current in env.agents else None
            if not rear or rear.get('id') not in ours or rear['id'] in env.maneuvers or current in env.maneuvers:
                break
            if GAPS.kind(current, ours, age(rear['id'], current), s) != GAPS.TALKING:
                break
            speed = max(1., env.states[current]['speed'] + rear['relative_speed_m_s'])
            if (rear['bumper_gap_m'] - s['standstill_m']) / speed > s['join_range_s']:
                break
            if rear['id'] not in holding:
                ease = max(ease, GAPS.easing(rear['bumper_gap_m'], speed, GAPS.TALKING, s))
            current = rear['id']
        return ease

    # ----------------------------------------------------------------------- the merge into a line

    def _members(self, env):
        """The cars that follow by the gap table now."""
        members = self._gaps.get('members')
        return set(env.agents) if members is None else set(env.agents) & set(members)

    def _merging(self, env, car):
        """Whether a call of `car`'s is a merge into a line: the table's `merge` is on and the car follows by it."""
        return bool(self._gaps and self._gaps['merge'] and car in self._members(env))

    def _holding(self, env):
        """The cars that keep a hole open for a car merging into their line now (the car behind each place)."""
        if not self._gaps or not self._gaps['merge']:
            return ()
        return {car for car, m in self.managers.items()
                if m.helping and m.helping['role'] == C.REAR and m.helping['need'].get('mode') == 'beside'
                and self._merging(env, m.helping['asker'])}

    @staticmethod
    def _heard(env, listener, sender):
        """The acceleration `sender` last announced to `listener` (the environment's status messages), else 0."""
        message = (getattr(env, 'inbox', None) or {}).get(listener, {}).get(sender) or {}
        return float(message.get('request') or 0.)

    def _age(self, env):
        """age(listener, sender): seconds since the sender's last status message reached the listener, or None."""
        def age(listener, sender):
            message = (getattr(env, 'inbox', None) or {}).get(listener, {}).get(sender)
            return None if message is None else env.time - message['time']
        return age

    def _line_speed(self, env, agent, need):
        """The speed of the line a car is merging into: the fastest of the cars of ours that follow by the table
        and are in the lane it wants or heading for it. (The cars behind its place slow while they open the hole;
        the ones ahead of it keep the line's speed.) Its own speed if there is none."""
        speeds = [env.states[car]['speed'] for car in self._members(env)
                  if car != agent and car in env.states and self._to_point(env, car, need) is not None]
        return max(speeds) if speeds else env.states[agent]['speed']

    def _as_told(self, env, agent, state, need):
        """A lane-change need as the helpers are told it. With the merge into a line on, for a car that follows by
        the table: the car as it will be once it has reached the line's speed (traffic/hivemind_merge.projected),
        so the place agreed is the one that will be beside it then. Any other need is unchanged."""
        if need is None or not self._merging(env, agent):
            return need
        pos, speed = MERGE.projected(need['pos'], state['speed'], self._line_speed(env, agent, need), self._gaps)
        ahead = max(40., speed * self.hive['beside_ahead_s'])
        return dict(need, pos=pos, speed=speed, entry_speed=speed, to_point_m=ahead, eta_s=ahead / max(speed, 1.))

    def _along(self, env, agent, state, lane, other):
        """The gap from this car's front end to `other`'s rear end, measured along the lane this car wants (as its
        helpers measure it), or by the two cars' positions where that lane is no longer ahead of `other`."""
        ahead, theirs = self._distances(env, agent), self._distances(env, other).get(lane)
        mine = ahead.get(lane)
        if mine is None:                                 # its own lane beside the one it wants starts where that does
            road = str(lane).rsplit('_', 1)[0]
            mine = next((start for own, start in ahead.items() if str(own).rsplit('_', 1)[0] == road), None)
        if mine is None or theirs is None:
            return MERGE.bumper_gap(state, env.states[other])
        return mine - theirs - env.states[other].get('length', 4.8)

    def _merge(self, env, agent, m, state):
        """The merge into a line (traffic/hivemind_merge.py), for a car whose own call has a helper.

        Its place is between the helper (`rear`) and the car of the line ahead of the helper (`front`). It follows
        that car as a leader in the next lane, so it settles a close gap behind it; v12's own terms for that car
        are left out; it aims at the road's speed; and the driver's lane-change test and the environment's are
        told the place. Returns dict(extra, drops, lift, place, record), or None when this car has no place."""
        s, call = self._gaps, m.call
        if not call or call['state'] != 'confirmed' or call['ack_t'] is None or call['need'].get('mode') != 'beside' \
                or call['rear'] not in env.states or agent not in self._members(env):
            self._place.pop(agent, None)
            return None
        members = self._members(env)
        place = self._place.get(agent)
        if place is None or place['call'] != call['id']:
            ahead = env._context(call['rear'])['neighbors']['own']['front'] if call['rear'] in env.agents else None
            front = ahead['id'] if ahead and ahead.get('id') in members and ahead['id'] != agent else None
            place = self._place[agent] = dict(call=call['id'], delta=int(call['need']['side']), rear=call['rear'],
                                              front=front, lane=call['need']['lane'])
            self._merge_log['places'].append(dict(t=round(env.time, 1), car=agent, rear=place['rear'],
                                                  front=place['front']))
        out = dict(place=dict(place, s=s, talking=MERGE.talking(agent, members, self._age(env), s)), drops=[],
                   extra={}, record=dict(rear=place['rear'], front=place['front']),
                   lift=min(SETTINGS['free_road_m_s'], state.get('allowed_speed', SETTINGS['free_road_m_s'])))
        leader = env.states.get(place['front']) if place['front'] else None
        if leader is not None:
            gap = self._along(env, agent, state, self._wanted.get(agent, place['lane']), place['front'])
            command = MERGE.place_term(state['speed'], leader['speed'], self._heard(env, agent, place['front']),
                                       gap, s)
            out['extra']['place'] = command
            out['record'].update(gap_m=round(gap, 2), term=round(command, 3))
            self._merge_log['lining_up'] += 1
            # v12 lists the target lane's front as a leader of its own while the change runs, by its 1.5 s rule
            flow = (getattr(env, 'flow_contexts', None) or {}).get(agent) or {}
            for side in ('left', 'right', 'own'):
                other = ((flow.get('corridors') or {}).get(side) or {}).get('front')
                if other and other.get('id') == place['front']:
                    out['drops'].append(other['bumper_gap_m'])
        return out

    def _hold_place(self, env, agent, helping, need, shadow, state):
        """The car behind a place (traffic/hivemind_merge.py): the lower of two terms.

        - The hole: it follows the car ahead of it in its own lane, the car ahead of the place, at the width of the
          hole. That opens the place whatever the entering car is doing.
        - The entering car as it was told (`shadow`, at the line's speed): it follows that as a leader in the next
          lane at the place's own gap, so it is behind the entering car if that car ends further back than planned.
        Once the entering car is moving over it is the car ahead in this car's own lane, and only the second is
        left: the gap table then follows it as it follows any car of its line."""
        s, asker = self._gaps, helping['asker']
        term = MERGE.place_term(state['speed'], shadow['speed'], 0., shadow['gap_m'], s)
        front = env._context(agent)['neighbors']['own']['front'] if agent in env.agents else None
        if front and front.get('id') != asker and front.get('id') in self._members(env):
            ahead = max(0., state['speed'] + front['relative_speed_m_s'])
            hole = MERGE.place_term(state['speed'], ahead, self._heard(env, agent, front['id']),
                                    front['bumper_gap_m'], s,
                                    MERGE.hole_gap(state['speed'], shadow['speed'], need['length'], s))
            term = min(term, hole)
        self._merge_log['holding'] += 1
        return term

    def place(self, agent):
        """For the environment's lane-change test: the place this car has agreed (delta, rear, front), or None."""
        if not self._gaps or not self._gaps['merge']:
            return None
        return self._place.get(agent)

    def _slot(self, env, agent, m, state):
        """The asker's own term while its lane-change call is acknowledged and it has not started across: room behind
        the car ahead of its gap (traffic/hivemind_ghost.slot_term). None when there is nothing to hold."""
        call = m.call
        if not call or call['state'] != 'confirmed' or call['ack_t'] is None or call['need'].get('mode') != 'beside' \
                or agent in getattr(env, 'maneuvers', {}):
            return None
        flow = (getattr(env, 'flow_contexts', None) or {}).get(agent) or {}
        side = 'left' if call['need']['side'] > 0 else 'right'
        front = ((flow.get('corridors') or {}).get(side) or {}).get('front')
        if not front:
            return None
        term = G.slot_term(state['speed'], max(0., state['speed'] + front['relative_speed_m_s']), front['bumper_gap_m'])
        return term if term < 0. else None               # only as a brake: with room ahead it must not cap the car

    def _begin_tick(self, env):
        """Once per decision time, before the first car decides: deliver the messages that are due, and measure."""
        if self._tick_time is not None and abs(self._tick_time - env.time) < 1e-9:
            return
        self._tick_time, self._tick = env.time, self._tick + 1
        ours = [a for a in env.agents if a in env.states]
        self._inbox = self.channel.deliver(self._tick, {a: (env.states[a]['x'], env.states[a]['y']) for a in ours})
        t = round(env.time, 3)
        for agent, m in self.managers.items():           # calls that began or ended since the last decision
            call = m.call
            if call and call['ack_t'] is not None and call['id'] not in self.measure.live:
                behind = self._rear(env, call['rear']) if call['rear'] in env.states else None
                self.measure.opened(t, call['id'], agent, call['rear'], behind and behind['id'], env.states)
            for outcome in m.outcomes:
                if outcome['call'] in self.measure.live:
                    self.measure.closed(t, outcome['call'], outcome['outcome'])
        self.measure.observe(t, env.states, ours)
        after = self.hive['silence_helper_after_s']
        if after is not None and self._silenced is None:          # scenario C2: a helper's radio fails mid-call
            for record in self.measure.live.values():
                if t - record['start_t'] >= after - 1e-9:
                    self._silenced = record['helper']['car']
                    self.channel.silent.add(self._silenced)
                    break

    # ----------------------------------------------------------------------- the helper

    def _follow(self, env, agent, m, t, state):
        """(the asker's ghost, the term that follows it) while this car is the one behind a call's gap."""
        helping = m.ghost(t)
        if not helping or helping['role'] != C.REAR:
            return None, None
        need = advanced(helping, helping['age_s'])
        mine = self._to_point(env, agent, need, helping=True)
        if mine is None or mine <= 0.:
            m.withdraw(t, 'no longer behind the point')
            return None, None
        shadow = G.ghost(mine, need)
        beside, timed = need.get('mode') == 'beside', need.get('arrive_s') is not None
        human = self._human_behind(env, agent)
        ran_up = self._bonded.get(helping['asker']) == agent     # v06: its asker has run up on this car's commitment
        if timed:                                        # v02, a yield line: can it still be behind the asker in time?
            brake = G.promise_brake(mine, state['speed'], need['arrive_s'], need['entry_speed'], need['length'])
            going = bool((self._commit.get(helping['asker']) or {}).get('committed'))
            if self._order is not None and self._order['bond_m_s2'] is not None and (ran_up or not human):
                # v06, decision H-19: a helper that has agreed is bound. It does not withdraw because the gap has
                # become hard to hold: only its asker ends the call. It holds the environment's following gap, at
                # no more than the bond's own level until its asker is on its way in and firmly after. With a
                # human driver close behind it no ramp car runs up on it (`_junction`), so until that driver has
                # dropped back it helps as v05 does.
                self._bound[agent] = dict(asker=helping['asker'], need=dict(need))
                limit = G.SETTINGS['promise_firm_m_s2'] if going or ran_up else self._order['bond_m_s2']
                term = G.bond_term(mine, state['speed'], need, limit, self._order['bond_lead'])
            else:
                if not going and need['arrive_s'] > G.SETTINGS['promise_settled_s'] and (
                        brake is None or brake > G.SETTINGS['promise_trust_m_s2']):
                    m.withdraw(t, 'cannot hold the gap')     # the asker has not committed: it waits, as v12 would
                    return None, None
                term = G.yield_term(mine, state['speed'], need, self._idm(env, agent), SETTINGS['entry_safe_m_s2'],
                                    human_behind=human, firm=going)
        elif beside and shadow is not None and self._merging(env, helping['asker']):
            # the merge into a line: it follows the entering car by the line's own rule, from wherever it is. A car
            # level with the entering car drops back; it does not withdraw
            term = self._hold_place(env, agent, helping, need, shadow, state)
        elif shadow is not None and shadow['gap_m'] < 0.:
            if beside:                                   # level with the asker or past it: it cannot be let in ahead
                m.withdraw(t, 'no longer behind the asker')
                return None, None
            return shadow, None                          # a yield line: the asker is further from the point for now
        elif beside:
            term = G.beside_term(state['speed'], shadow, human_behind=human, match=self.hive['beside_match'])
        else:
            term = G.ghost_term(state['speed'], shadow, human_behind=human)
        floor = self._floor.get((agent, m.helping['call']), G.SETTINGS['min_speed_m_s'])
        if term is not None and term < 0. and state['speed'] <= floor and not ran_up:
            term = 0.                                    # not slowed further than the floor it agreed to (v06: a car
                                                         # whose asker has run up on it holds the gap regardless)
        return shadow, term

    def _choose(self, kind, env, agent, x, teacher, t):
        """Phase 3: one choice by the chooser (1 or 0), written to the episode's hive-choices.jsonl with the rule's
        own choice beside it and the scene as the central critic sees it."""
        trackers = getattr(env, 'merge_trackers', None) or {}
        merging = sum(getattr(tracker, 'status', None) == 'pending' for tracker in trackers.values())
        g = POL.scene(env.states, set(env.agents), merging, env.time,
                      sum(m.call is not None for m in self.managers.values()),
                      sum(m.helping is not None for m in self.managers.values()))
        action, entry = self.chooser.choose(kind, x, g, teacher, t, agent)
        if getattr(env, 'directory', None) is not None:
            with open(Path(env.directory) / 'hive-choices.jsonl', 'a', encoding='utf-8') as handle:
                handle.write(json.dumps(entry, separators=(',', ':')) + '\n')
        return action

    def _around(self, env, agent, m):
        """What this car can sense or hear around it, for a choice: the calls it knows of are its own."""
        known = int(m.call is not None) + int(m.helping is not None) + len(m.asks)
        return POL.surroundings(env.states, set(env.agents), agent, known)

    def _offer(self, env, agent, ask, t):
        """This car's answer to an ask (traffic/hivemind_ghost.offer), from what it can see of itself."""
        tracker = (getattr(env, 'merge_trackers', None) or {}).get(agent)
        pending = getattr(tracker, 'status', None) == 'pending'
        if pending and self.chooser is None:
            return dict(can=C.DECLINE, reason='own merge')       # its own merge is still being graded
        need = advanced(ask['need'], (self._tick - ask['sent_step']) * v3.DT)
        mine = self._to_point(env, agent, need)
        state = env.states[agent]
        me = dict(to_point_m=mine, speed=state['speed'], human_behind=self._human_behind(env, agent))
        rear = self._rear(env, agent)
        me['followers'] = int(rear is not None and
                              rear['bumper_gap_m'] / max(state['speed'], 1.) < G.SETTINGS['follower_gap_s'])
        front = env._context(agent)['neighbors']['own']['front']
        if mine is not None and front and front.get('id') in env.states:
            other = env.states[front['id']]
            ahead = mine - front['bumper_gap_m'] - other.get('length', 4.8)      # the leader's distance to the point
            if ahead > 0.:
                me.update(leader=front['id'], leader_passes_s=ahead / max(other['speed'], G.MOVING_M_S))
        costing = G.SETTINGS
        if need.get('mode') == 'beside' and self._merging(env, ask.get('sender')):
            costing = MERGE.offer_settings(G.SETTINGS, need, self._gaps)          # a place in a close line
        offer = G.offer(me, need, costing)
        if self._order is not None and self._order['bond_m_s2'] is not None and need.get('arrive_s') is not None \
                and offer['can'] == C.DECLINE and offer.get('reason') in ('too_late', 'too_slow') \
                and not me['human_behind']:
            # v06, decision H-19: the answer is judged by what a bound helper commits to, the environment's
            # following gap behind the asker's crossing with no more than the bond's steady braking. The general
            # answer above sizes the rule driver's own, larger following gap at the call's gentle limit, and said
            # "too late" to every first car in a line in v05.
            T = max(0., need['arrive_s'])
            brake = G.promise_brake(mine, state['speed'], T, need['entry_speed'], need['length'])
            if brake is not None and brake <= self._order['bond_m_s2']:
                then = max(0., state['speed'] - brake * T)
                short = brake * T * T / 2.
                offer = dict(can=C.REAR, opens_s=round(T, 2), leader=me.get('leader'), bound=True,
                             passes_s=round(G.passing_s(mine, state['speed']), 2),
                             cost_s=round(short / max(state['speed'], 1.), 3),
                             behind_cost_s=round(short / max(state['speed'], 1.) * me['followers'], 3),
                             brake_m_s2=round(brake, 3), fall_back_m=round(short, 2), speed_then=round(then, 2),
                             gap_m=round(G.guard_gap(then, need['entry_speed']) + need['length'], 2))
        if self.chooser is not None:                     # Phase 3: the helper's choice, where it could help
            if offer['can'] == C.REAR:
                x = POL.local(POL.OFFER, need, ask.get('urgency_s'), dict(me, own_merge=pending),
                              self._around(env, agent, self.managers[agent]), offer)
                if not self._choose(POL.OFFER, env, agent, x, 0 if pending else 1, t):
                    return dict(can=C.DECLINE, reason='own merge' if pending else 'chose not to')
            elif pending:
                return dict(can=C.DECLINE, reason='own merge')
        if offer['can'] == C.REAR:                       # how slow this car may be taken for this call
            self._floor[(agent, ask['call'])] = G.floor_speed(offer.get('speed_then', state['speed']),
                                                              need['entry_speed'])
        return offer

    def _to_point(self, env, car, need, helping=False):
        """A car's distance to the asker's merge point along its own lane, or None if it is not heading there. A car
        that is already `helping` a lane change keeps its place while the asker moves over into its lane."""
        if car not in env.states:
            return None
        if need.get('mode') == 'beside':
            start = self._distances(env, car).get(need['lane'])      # to the start of the lane the asker wants
            if start is None:
                return None                                          # that lane is not on this car's route ahead
            return need['to_point_m'] + start + need['pos']          # the asker is `pos` along it, this car -start
        start = self._distances(env, car).get(need['lane'])
        return None if start is None else start - need.get('offset_m', 0.)

    def _rear(self, env, agent):
        return env._context(agent)['neighbors']['own']['rear'] if agent in env.agents else None

    def _human_behind(self, env, agent):
        """Whether a background car is close behind this one (then it brakes at most 0.5 m/s^2 for a call)."""
        rear = self._rear(env, agent)
        if not rear or rear.get('id') in env.agents:
            return False
        speed = max(1., env.states[agent]['speed'] + rear['relative_speed_m_s'])
        return rear['bumper_gap_m'] / speed < self.hive['human_close_s']

    # ----------------------------------------------------------------------- the asker

    def _ask(self, env, agent, m, t, state, record):
        """Start, refresh or end this car's own call from v12's record of the decision it just made."""
        junction, mandatory = record.get('junction'), record.get('mandatory')
        blocked = bool(mandatory and record['lane'] == 0 and not record['maneuver'] and record['safety'] is not None)
        self._refused[agent] = self._refused.get(agent, 0) + 1 if blocked else 0
        if mandatory:
            self._side[agent] = mandatory
        need, promise = None, self.hive['promise']
        if junction is not None:
            need = self._stream_need(env, agent, state, record, m) if self.hive['stream_calls'] else None
        elif mandatory or (record['maneuver'] and m.call and m.call['need'].get('mode') == 'beside'):
            need = self._beside_need(env, agent, state, self._side.get(agent, 1), bool(record['maneuver']))
        stream_call = bool(m.call and m.call['need'].get('mode') == 'stream')
        if need is None and self.hive['ahead_s'] is not None and not mandatory and not record['maneuver']                 and not stream_call:
            need = self._ahead_need(env, agent, state, m)    # also on a ramp the lane map counts as a junction
        if m.call is not None:
            if need is None and junction is not None and promise and stream_call:
                m.finish(t, 'cancelled', 'the helper is no use to the plan now')
            elif need is None:
                m.finish(t, 'done' if m.call['state'] == 'confirmed' else 'cancelled', 'no longer waiting')
            else:
                m.update(t, need, self._urgency(env, state, need))
            return
        if need is not None and need.get('ahead'):
            wants = True
        elif junction is not None:                       # v02 asks only a car of ours it would otherwise wait for
            wants = not junction['committed'] and (need is not None if promise else junction['waited_for'])
        else:
            wants = blocked and self._refused[agent] * v3.DT >= self.hive['refused_s'] - 1e-9
        if not wants or need is None or not m.can_ask(t):
            return
        asker = dict(id=agent, x=state['x'], y=state['y'])
        cars = {a: dict(x=env.states[a]['x'], y=env.states[a]['y'], speed=env.states[a]['speed'],
                        to_point_m=self._to_point(env, a, need))
                for a in env.agents if a != agent and a in env.states}
        both = GR.compare(asker, cars, need['eta_s'], self.hive['group'], self.hive['reach_m'])
        group = both[self.hive['group_rule']]
        if need.get('helper') is not None:               # a timed arrival is planned around one car: only it is asked
            near = {vid for _, vid in GR.in_reach(asker, cars, self.hive['reach_m'])}
            group = [need['helper']] if need['helper'] in near else []
        if group and self.chooser is not None:           # Phase 3: the asker's choice, where the rules would ask
            if t < self._hold.get(agent, -math.inf):
                return
            rear = self._rear(env, agent)
            tracker = (getattr(env, 'merge_trackers', None) or {}).get(agent)
            me = dict(speed=state['speed'], to_point_m=need.get('to_point_m'),
                      human_behind=self._human_behind(env, agent),
                      followers=int(rear is not None and rear.get('id') in env.agents and
                                    rear['bumper_gap_m'] / max(state['speed'], 1.) < G.SETTINGS['follower_gap_s']),
                      own_merge=getattr(tracker, 'status', None) == 'pending')
            x = POL.local(POL.ASK, need, self._urgency(env, state, need), me, self._around(env, agent, m),
                          group=len(group), refused_s=self._refused.get(agent, 0) * v3.DT)
            if not self._choose(POL.ASK, env, agent, x, 1, t):
                self._hold[agent] = t + self.chooser.hold_s
                return
        if group and m.ask(t, need, self._urgency(env, state, need), group):
            self._last_asked[agent] = need.get('helper') if need.get('mode') == 'stream' else None
            self.measure.grouped(t, agent, both)

    def _stream_need(self, env, agent, state, record, m=None):
        """What a car waiting at a yield line tells its helpers: the lane it is entering, its distance to that lane's
        start along its route, and when and how fast it would get there if it ran up now (v3's run-up).

        With `promise` on (v02) it is a timed arrival instead: when and how fast the car plans to cross its stop
        line if one named car of ours holds a gap for it (`_junction` below), and how far the stop line is from the
        lane's start, so the helper measures to the same place."""
        flow = (getattr(env, 'flow_contexts', None) or {}).get(agent) or {}
        lane = (flow.get('entry') or {}).get('target_lane')
        to_point = self._distances(env, agent).get(lane) if lane else None
        if to_point is None:
            return None
        if self.hive['promise']:
            junction, call, plan = record['junction'], m.call if m else None, self._candidate.get(agent)
            front = env._context(agent)['neighbors']['own']['front']
            # v06: a car with a place of its own asks before its turn (`_turn`), and keeps the call it has while the
            # car ahead of it is crossing the line (code check 19: for those few decisions it is neither behind that
            # car nor clear of it, and its call was cancelled)
            holds_a_call = self._order is not None and call is not None and call['need'].get('helper') is not None
            if front and front['bumper_gap_m'] < junction['stop_line'] and not junction.get('turn') \
                    and not holds_a_call:
                return None                              # another car is between it and its stop line: not its turn
            if call is not None and call['need'].get('helper') is not None:
                helper, offset = call['need']['helper'], call['need']['offset_m']
                if junction['committed']:                           # v12's test has passed: it is on its way in
                    plan = dict(helper=helper, arrive_s=junction['arrive_s'], entry_m_s=junction['entry_m_s'],
                                offset_m=offset)
                elif junction.get('promised') == helper:            # approaching on the helper's promise
                    plan = dict(helper=helper, arrive_s=junction['coop_arrive_s'],
                                entry_m_s=junction['coop_entry_m_s'], offset_m=offset)
                elif plan is None or plan['helper'] != helper:      # it has passed, or it cannot hold the gap
                    return None
            if plan is None:
                return None
            return dict(mode='stream', lane=lane, to_point_m=to_point, speed=state['speed'], length=state['length'],
                        eta_s=plan['arrive_s'], entry_speed=plan['entry_m_s'], arrive_s=plan['arrive_s'],
                        offset_m=plan['offset_m'], helper=plan['helper'])
        cap = min(self._free_road(state), math.inf if record.get('curve') is None else record['curve'])
        eta, entry = v3.run_up(state['speed'], to_point, cap)
        return dict(mode='stream', lane=lane, to_point_m=to_point, speed=state['speed'], length=state['length'],
                    eta_s=eta, entry_speed=entry)

    def _beside_need(self, env, agent, state, side, changing=False):
        """What a car that must change lanes tells its helpers: the lane it wants and how far along it the car is,
        and a point `beside_ahead_s` of its own travel ahead to size the gap for. None if the lane is not known.

        The lane wanted is the one beside it on that side (the environment's own context). While the change is
        under way the last one named is kept, or the car's own lane once it is on the next stretch of road."""
        flow = (getattr(env, 'flow_contexts', None) or {}).get(agent) or {}
        lane = ((flow.get('corridors') or {}).get('left' if side > 0 else 'right') or {}).get('lane_id')
        kept = self._wanted.get(agent)
        if changing and kept is not None:
            same_road = str(kept).rsplit('_', 1)[0] == str(state['lane_id']).rsplit('_', 1)[0]
            lane = kept if same_road else state['lane_id']
        if lane is None:
            return None
        self._wanted[agent] = lane
        ahead = max(40., state['speed'] * self.hive['beside_ahead_s'])
        return self._as_told(env, agent, state, dict(
            mode='beside', side=int(side), lane=lane, pos=state['lane_position'], to_point_m=ahead,
            speed=state['speed'], length=state['length'], eta_s=ahead / max(state['speed'], 1.),
            entry_speed=state['speed']))

    def _ahead_need(self, env, agent, state, m):
        """v02: the same need as `_beside_need`, before the car is on the lane it will have to leave. Its lane does
        not lead to the end of its route, and somewhere ahead a lane beside its path does: that lane is the one it
        will want, and its place along it is negative until it gets there. None if no such lane is ahead, or it is
        still more than `ahead_s` away and has not asked yet."""
        graph, route = getattr(env, 'graph', None), state.get('route')
        if graph is None or not route:
            return None
        here, last = self._distances(env, agent), route[-1]
        if any(graph.lanes[lane]['edge'] == last for lane in here):
            return None                                  # its own lane leads all the way
        speed = max(state['speed'], 1.)
        for lane, start in sorted(here.items(), key=lambda item: item[1]):
            if graph.lanes[lane]['internal']:
                continue
            for delta in (1, -1):
                wanted = graph.adjacent(lane, delta)[0]
                if wanted is None or not any(graph.lanes[x]['edge'] == last
                                             for x in graph.distances(wanted, 0., route)):
                    continue
                if start / speed > self.hive['ahead_s'] and m.call is None:
                    return None                          # still too far away to ask
                ahead = max(40., state['speed'] * self.hive['beside_ahead_s'])
                self._side[agent], self._wanted[agent] = delta, wanted
                return self._as_told(env, agent, state, dict(
                    mode='beside', side=delta, lane=wanted, pos=-start, to_point_m=ahead,
                    speed=state['speed'], length=state['length'], eta_s=ahead / speed,
                    entry_speed=state['speed'], ahead=True))
        return None

    # ----------------------------------------------------------------------- the asker at a yield line (v02)

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        """v12's gap choice at a yield line, which alone decides when the car goes: it is made on the real stream,
        helper included, every decision.

        With `promise` on, two things are added while v12's plan is still to wait. A car with no call notes the
        first car of ours it is waiting for, as the car to ask. A car whose call has been acknowledged does not
        crawl while it waits: it approaches at the speed of the plan it would have if its helper held the gap
        (`promise_hold`), for as long as the helper still can (traffic/hivemind_ghost.promise_brake). v12's own
        stop-line term still brings it to a stop at the line if its test has not passed by then.

        v02 committed on the helper's promise instead. Step p2-01 showed what that costs: a helper that could no
        longer hold the gap withdrew, the asker was too fast to stop, and the two cars met in the junction."""
        if not (self.hive['calls'] and self.hive['stream_calls'] and self.hive['promise']):
            return super()._junction(env, agent, state, entry, rears, in_maneuver)
        self._candidate.pop(agent, None)
        if self._order is not None and self._order['places']:    # v06: a car behind another car of ours in its line
            turn = self._turn(env, agent, state, entry, rears, in_maneuver)
            if turn is not None:
                return self._firm_stop(env, agent, state, turn)
        return self._firm_stop(env, agent, state, self._first_in_line(env, agent, state, entry, rears, in_maneuver))

    def _first_in_line(self, env, agent, state, entry, rears, in_maneuver):
        """`_junction` for a car that is first in its line (or is no car with a place): v05's rules, and v06's bond."""
        plan = super()._junction(env, agent, state, entry, rears, in_maneuver)
        bonded = self._bonded.get(agent) if plan is not None else None
        if bonded is not None:                           # v06: it has run up on its helper's commitment. That
            kept = self._bond(env, agent, state, entry, rears, bonded, firm=True)    # holds while the helper can
            if kept is not None:
                return self._run_up(agent, plan, kept)
            self._bonded.pop(agent, None)                # the helper cannot, even braking firmly: v12's own rules
            self._order_log['bond_lost'] += 1
        if plan is None or plan['committed']:
            return plan
        helper = self._promised(agent)
        if helper is None:
            self._agreed.pop(agent, None)                # v06: no call, so no agreed crossing time to keep
            found = self._whom_to_ask(env, agent, state, entry, rears, in_maneuver, plan) \
                if self._order is None else self._first_place(env, agent, state, entry, rears)
            if found is not None:
                self._candidate[agent] = found
            return plan
        would = self._counting_on(env, agent, state, entry, rears, in_maneuver, helper)
        if would is None:
            return plan
        if self._order is not None and self._order['bond_drop_early'] \
                and self._order['bond_min_entry_m_s'] is not None and entry.get('distance_to_start_m') is not None \
                and v3.run_up(state['speed'], entry['distance_to_start_m'], self._free_road(state))[1] \
                < self._order['bond_min_entry_m_s']:
            self._order_log['slow'] = self._order_log.get('slow', 0) + 1
            return plan                                  # it can no longer cross fast enough: the call ends now
        if self._order is not None and self._order['bond_m_s2'] is not None \
                and not self._human_behind(env, helper):
            # v06, decision H-19: the helper is bound, so this car may run up now if the cars ahead of its place
            # are clear and its helper can be at the following gap behind it with gentle braking. Not behind a
            # helper with a human driver close behind it, who has agreed to nothing.
            kept = self._bond(env, agent, state, entry, rears, helper, firm=False)
            if kept is not None and kept.get('refused'):
                # (`bond_min_entry_m_s`) with no promise in its record the call ends, its helper drives on, and
                # expert v12's own rules decide when this car goes
                self._order_log['slow'] = self._order_log.get('slow', 0) + 1
                return plan
            if kept is not None:
                self._bonded[agent] = helper
                self._order_log['bonded'] += 1
                return self._run_up(agent, plan, kept)
        hold = would['hold_m_s'] if self.hive['promise_hold'] == 'plan' and would['hold_m_s'] is not None \
            else self._free_road(state)
        hold = self._gate_floor(env, agent, state, hold, would['arrive_s'])
        return dict(plan, hold_m_s=max(plan['hold_m_s'] or 0., hold), promised=helper,
                    coop_arrive_s=would['arrive_s'], coop_entry_m_s=would['entry_m_s'],
                    promise_brake=would['promise_brake'])

    def _bond(self, env, agent, state, entry, rears, helper, firm):
        """v06, decision H-19 ("Yes, with commitment"): the junction record of a ramp car that runs up on its
        helper's binding commitment, or None if it may not.

        Expert v12's gap test still judges every car ahead of the helper: the run-up from where the car is must find
        them clear (traffic/hivemind_order.place on the stream ahead of the helper waits for nobody). The helper is
        judged by what it has committed to instead: it can be at the environment's following gap behind this car when
        it crosses, with no more than the order's `bond_m_s2` of steady braking from now. v12's test would judge it
        at the speed it has, as if it would not slow (code check 20).

        `firm`: the car is already running up. The bond then holds while the helper can still be there braking at up
        to the call's firm limit. The cars ahead are judged again at every decision either way: if one of them is
        no longer clear, the bond is given up and v12's own rules decide (stop if it can, else its dilemma rule)."""
        found = self._before(env, agent, entry, rears, helper)
        if found is None or helper not in env.states:
            return None
        lane, stop = entry.get('target_lane'), entry.get('distance_to_start_m')
        stream = [(distance - found[1], v, vid, self._idm(env, vid))
                  for _, v, distance, vid, shared_lane in found[0] if shared_lane == lane]
        length = state.get('length', 5.)
        o, speed = self._order, state['speed']
        go = O.place(stop, speed, stream, length, self._free_road(state))
        if go['waited_for'] or go['rear'] is not None:
            return None                                  # a car ahead of its place has not cleared yet (or this car
                                                         # would enter ahead of one: v12's own test decides that)
        # The car ahead of its place, by the gate's own headway: v7's rule lets a car cross 1.0 s after that car's
        # front has passed, which is close behind one that has slowed (code check 24: 1.48 s behind a helper of
        # the ramp car before). If the full run-up would arrive too near, the arrival is timed instead.
        ahead = self._ahead_of_place(env, agent, lane, helper)
        T, u, steady = go['T'], go['u'], None
        front = O.front_time(stop, go['u'], stream, ahead, length, o)
        if front > T + 1e-6:
            T = front
            steady, u = O.timed(stop, speed, T)
            if steady < (o['bond_late_m_s2'] if firm else o['bond_on_time_m_s2']) or u < .5:
                return None                              # too early to run up behind that car (or, once running
                                                         # up, it can no longer arrive that late: v12's own rules)
        mine = self._distances(env, helper).get(lane)
        brake = None if mine is None else G.promise_brake(
            mine - found[1], env.states[helper]['speed'], T, u, length, most=G.SETTINGS['promise_firm_m_s2'])
        limit = G.SETTINGS['promise_firm_m_s2'] if firm else o['bond_m_s2']
        if brake is None or brake > limit:
            return None
        if not firm and o['bond_min_entry_m_s'] is not None and u < o['bond_min_entry_m_s']:
            return dict(refused='slow', entry_m_s=round(u, 2))       # everything else holds, but it would cross
                                                                     # too slowly to be worth its helper's time
        return dict(committed=True, dilemma=False, bonded=True, kept=firm, rear=helper, waited_for=[],
                    gap_at_entry=None, response=None,    # v12's test did not judge this gap: the bond did
                    arrive_s=round(T, 2), go_s=round(go['go_s'], 2), entry_m_s=round(u, 2),
                    timed_m_s2=None if steady is None else round(steady, 3),
                    hold_m_s=None, promised=helper, coop_arrive_s=round(T, 2),
                    coop_entry_m_s=round(u, 2), promise_brake=round(brake, 3))

    def _ahead_of_place(self, env, agent, lane, helper):
        """v06: [(bumper gap in the shared projection, speed)] of the cars already nearer the lane this car is
        entering than it is (v3's projected leaders for that lane)."""
        return [(gap, v) for gap, v, _, vid, shared_lane, _ in self.projections(env, agent)[0]
                if shared_lane == lane and vid != helper]

    def _gate_floor(self, env, agent, state, hold, expected_s):
        """v06: a hold speed, kept no more than `gate_slack_m_s` under the environment's own target once the car
        expects to cross its line within `gate_window_s`. The merge gate grades the 8 s before a merge against that
        target (code check 24: a car that slowed early for its place was more than 2 m/s under it for 2.4 s of
        them). Its stop-line term and the cars ahead still slow it."""
        o = self._order
        if o is None or o['gate_slack_m_s'] is None or hold is None:
            return hold
        if o['gate_window_s'] is not None and (expected_s is None or expected_s > o['gate_window_s']):
            return hold                                  # (with no window it holds throughout the approach)
        return max(hold, self._target(env, agent, state)[0] - o['gate_slack_m_s'])

    def _after_calls(self, agent, m, t):
        """v06 (`ask_again_s`): a yield-line call of this car's that ended before any helper had agreed does not
        make it wait the call's own `recall_wait_s`. It may ask again at once; the car it named, and any car that
        answered, is left alone for `ask_again_s`."""
        o, seen = self._order, self._outcomes_seen.get(agent, 0)
        self._outcomes_seen[agent] = len(m.outcomes)
        if o is None or o['ask_again_s'] is None:
            return
        for record in m.outcomes[seen:]:
            named = self._last_asked.get(agent)
            if named is None or record['confirm_t'] is not None or record['outcome'] not in ('declined', 'cancelled'):
                continue
            refused = self._said_no.setdefault(agent, {})
            for car in [named] + sorted(record.get('offers') or {}):
                refused[car] = t + o['ask_again_s']
            m.last_end_t = None

    def _no(self, agent, t):
        """v06 (`ask_again_s`): the cars this car does not ask again yet."""
        return {car for car, until in (self._said_no.get(agent) or {}).items() if until > t + 1e-9}

    def _trust(self):
        """The steady braking up to which a ramp car goes on counting on its helper: the call's own level, or with
        the bond `bond_keep_m_s2` when that is set (it still runs up only at `bond_m_s2` or less)."""
        o = self._order
        if o is not None and o['bond_m_s2'] is not None and o['bond_keep_m_s2'] is not None:
            return o['bond_keep_m_s2']
        return G.SETTINGS['promise_trust_m_s2']

    def _firm_stop(self, env, agent, state, record):
        """v06 (`firm_stop_m_s2`): a waiting car whose helper is holding a gap for it approaches its line able to
        stop firmly, not comfortably. While expert v12 would add its stop-line term (the car is in the holding
        phase of expert v8's waiting profile), this term takes that one's place for the decision. It goes on for
        `firm_stop_for_s` after the helper is lost. Returns the record, unchanged."""
        o = self._order
        if o is None or o['firm_stop_m_s2'] is None or record is None or record.get('committed'):
            return record
        if record.get('promised'):
            self._firm_until[agent] = env.time + o['firm_stop_for_s']
        if env.time > self._firm_until.get(agent, -math.inf) + 1e-9 or _NOW.get('agent') != agent:
            return record
        waiting = v8.wait_profile(state['speed'], record['stop_line'], record['arrive_s'], record['hold_m_s'],
                                  SETTINGS)
        if waiting['phase'] == 'hold':
            _NOW['extra'] = dict(_NOW.get('extra') or {},
                                 stop_line=O.firm_stop_term(record['stop_line'], state['speed'], o))
        return record

    def _asking(self, agent):
        """v06: the car this car's own yield-line call names (asked or agreed), or None. With the bond a call is
        kept while its helper can still be bound (traffic/hivemind_order.candidate, `prefer`)."""
        m = self.managers.get(agent)
        call = m.call if m else None
        if self._order is None or self._order['bond_m_s2'] is None or not call:
            return None
        return call['need'].get('helper') if call['need'].get('mode') == 'stream' else None

    def _run_up(self, agent, plan, kept):
        """v06: the record of a car that is running up on a bond, kept as its commit state. If its arrival is timed
        behind the car ahead of its place, the steady acceleration that keeps to it joins this decision's terms."""
        record = self._commit[agent] = dict(plan, **kept)
        if kept['timed_m_s2'] is not None and _NOW.get('agent') == agent:
            _NOW['extra'] = dict(_NOW.get('extra') or {}, bond_front=kept['timed_m_s2'])
        return record

    def _bound_term(self, env, agent, state):
        """v06: the term of a helper whose call is gone (messages lost, or a time limit) while the ramp car it was
        bound to is still running up on it. It keeps holding the gap from that car's own record, as `_rear_hold`
        reads a merging car's, until the car has crossed its stop line. None, and the bond forgotten, otherwise."""
        bound = self._bound[agent]
        plan = self._commit.get(bound['asker'])
        if self._bonded.get(bound['asker']) != agent or plan is None:
            self._bound.pop(agent, None)
            return None
        need = dict(bound['need'], arrive_s=plan['arrive_s'], entry_speed=plan['entry_m_s'])
        mine = self._to_point(env, agent, need, helping=True)
        if mine is None or mine <= 0.:
            self._bound.pop(agent, None)
            return None
        self._order_log['bound_holds'] += 1
        return G.bond_term(mine, state['speed'], need, G.SETTINGS['promise_firm_m_s2'], self._order['bond_lead'])

    def _first_place(self, env, agent, state, entry, rears):
        """v06: whom the first car in a line asks, with the plan it would then drive (as `_whom_to_ask` returns it):
        the first car of ours that can be ready in time (traffic/hivemind_order.candidate), not simply the first it
        waits for. v05 asked that first car 4 to 5 s before arriving, and every answer was "too late"."""
        lane = entry.get('target_lane')
        shared, stop = self._distances(env, agent).get(lane) if lane else None, entry.get('distance_to_start_m')
        if shared is None or stop is None:
            return None
        junction_lane = max(0., shared - stop)
        minimum = self._order['bond_min_entry_m_s']
        if minimum is not None and v3.run_up(state['speed'], stop, self._free_road(state))[1] < minimum:
            return None                                  # a full run-up from here would cross too slowly: no ask
        stream = [(distance - junction_lane, v, vid, self._idm(env, vid))
                  for _, v, distance, vid, shared_lane in rears if shared_lane == lane]
        found = O.candidate(stop, state['speed'], stream, set(env.agents), self._no(agent, env.time),
                            state.get('length', 5.), self._free_road(state), 0., G.SETTINGS['headway_s'], None,
                            self._order['ready_s'], self._order['bond_m_s2'], prefer=self._asking(agent))
        if found is None:
            return None
        self._agreed[agent] = env.time + found['arrive_s']       # the crossing time it asks its helper to be ready for
        return dict(helper=found['helper'], arrive_s=found['arrive_s'], entry_m_s=found['entry_m_s'],
                    offset_m=junction_lane)

    def _turn(self, env, agent, state, entry, rears, in_maneuver):
        """v06: the junction record of a ramp car that has another car of ours between it and its stop line, or None
        for any other car (the first in its line, a car behind a human driver, a car away from a yield entry), which
        v05's rules above then handle.

        Such a car cannot enter yet, so its record always says wait. What it gets is a place (traffic/hivemind_order):
        a planned crossing no sooner than `turn_headway_s` after the car ahead of it plans to cross, the speed that
        keeps to that plan, and the car of ours to ask for the gap, which it asks at once (`_stream_need`). Expert
        v12's own choice would plan it as if the car ahead were not there. Once the car ahead has crossed, this car
        is first in its line: v12's gap test decides when it goes, and the call it already has carries over."""
        s, o = SETTINGS, self._order
        lane = entry.get('target_lane')
        if not (entry.get('known') and entry.get('entry_active') and lane) or in_maneuver:
            return None
        shared, stop = self._distances(env, agent).get(lane), entry.get('distance_to_start_m')
        if shared is None or stop is None:
            return None
        front = env._context(agent)['neighbors']['own']['front']
        if not front or front['bumper_gap_m'] >= stop:
            return None                                  # first in its line
        ahead = front.get('id')
        if ahead not in env.agents or ahead not in env.states:
            return None                                  # behind a human driver
        speed, length, cap = state['speed'], state.get('length', 5.), self._free_road(state)
        theirs = self._commit.get(ahead)
        if theirs is not None:
            their_time = theirs['coop_arrive_s'] if theirs.get('promised') else theirs['arrive_s']
        else:
            # The car ahead has no record: it decides after this car at a row's first decision, or its front has
            # crossed the line. Its own run-up from where it is stands in for its plan (code check 18: the third car
            # of a line planned as if it were first for one decision, asked, and cancelled).
            other = env.states[ahead]
            theirs, their_stop = {}, stop - front['bumper_gap_m'] - other.get('length', 5.)
            if their_stop <= 0.:
                return None                              # it is crossing now: this car is first in its line
            their_time = v3.run_up(other['speed'], their_stop, cap)[0]
        junction_lane = max(0., shared - stop)
        stream = [(distance - junction_lane, v, vid, self._idm(env, vid))
                  for _, v, distance, vid, shared_lane in rears if shared_lane == lane]
        not_before = max(0., their_time) + o['turn_headway_s']
        plan = O.place(stop, speed, stream, length, cap, not_before)
        # The car the car ahead is using: its helper once that helper is holding its gap, else the car it is asking
        # and the car behind the gap it would take unhelped. (Code check 21: a promised car's own fallback plan
        # named a different car behind it, and the third car in the line dropped the helper it had just agreed.)
        using = {theirs['promised']} if theirs.get('promised') else \
            {theirs.get('rear'), (self._candidate.get(ahead) or {}).get('helper')}
        taken = set(theirs.get('takes') or ()) | using | self._no(agent, env.time)
        taken.discard(None)
        found = O.candidate(stop, speed, stream, set(env.agents), taken, length, cap, not_before,
                            G.SETTINGS['headway_s'], plan, o['ready_s'], o['bond_m_s2'], prefer=self._asking(agent))
        # It holds a little under the steady speed to its planned crossing, so that its last 3 s are a run-up
        # (traffic/hivemind_order.approach). v12's other way of waiting, a 0.5 m/s crawl and a run-up, is for a car
        # at its stop line; this one is a car's length or more behind another car.
        decision = dict(committed=False, dilemma=False, arrive_s=round(plan['T'], 2), go_s=round(plan['go_s'], 2),
                        entry_m_s=round(plan['u'], 2), hold_m_s=round(O.approach(plan, stop, cap, o), 3),
                        stop_need=round(speed * speed / (2. * max(stop - s['stop_line_margin_m'], .1)), 3),
                        rear=plan['rear'],
                        gap_at_entry=None if plan['gap_at_entry'] is None else round(plan['gap_at_entry'], 2),
                        response=None if plan['response'] is None else round(max(plan['response'], -99.), 3),
                        waited_for=[ahead] + plan['waited_for'], kept=False, stop_line=round(stop, 2),
                        turn=dict(behind=ahead, not_before_s=round(not_before, 2)))
        if found is not None:
            self._candidate[agent] = dict(helper=found['helper'], arrive_s=found['arrive_s'],
                                          entry_m_s=found['entry_m_s'], offset_m=junction_lane)
            helper = self._promised(agent)
            mine = self._distances(env, helper).get(lane) if helper == found['helper'] and helper in env.states \
                else None
            brake = None if mine is None else G.promise_brake(
                mine - junction_lane, env.states[helper]['speed'], found['arrive_s'], found['entry_m_s'], length)
            if brake is not None and brake <= self._trust():                 # its helper is holding the gap
                decision.update(hold_m_s=round(max(decision['hold_m_s'], found['hold_m_s']), 3), promised=helper,
                                coop_arrive_s=round(found['arrive_s'], 2),
                                coop_entry_m_s=round(found['entry_m_s'], 2), promise_brake=round(brake, 3))
                self._agreed[agent] = env.time + found['arrive_s']       # kept when it becomes first in its line
        if 'promised' not in decision:
            self._agreed.pop(agent, None)                # nobody is holding a gap for it (any more)
        decision['hold_m_s'] = round(self._gate_floor(
            env, agent, state, decision['hold_m_s'], decision.get('coop_arrive_s', decision['arrive_s'])), 3)
        mine_too = {found['helper']} if found else {plan['rear']}
        mine_too.discard(None)
        decision['takes'] = sorted(taken | mine_too)     # for the car behind this one: one helper serves one ramp car
        self._commit[agent] = decision
        return decision

    def _promised(self, agent):
        """The helper this car's acknowledged yield-line call names, or None."""
        m = self.managers.get(agent)
        call = m.call if m else None
        if call and call['state'] == 'confirmed' and call['ack_t'] is not None \
                and call['need'].get('arrive_s') is not None:
            return call['rear']
        return None

    def _before(self, env, agent, entry, rears, helper):
        """(the stream without `helper` and the cars that pass after it, the junction lane's length, the helper's
        passing time) for this car's entry, or None if the helper is not in the stream. Cars behind the helper
        follow it, so they arrive no sooner than it does."""
        lane = entry.get('target_lane')
        shared, stop = self._distances(env, agent).get(lane) if lane else None, entry.get('distance_to_start_m')
        if shared is None or stop is None:
            return None
        junction_lane = max(0., shared - stop)
        passing = {r[3]: max(0., r[2] - junction_lane) / max(r[1], 1.) for r in rears if r[4] == lane}
        if helper not in passing:
            return None
        kept = [r for r in rears if r[4] != lane or (r[3] != helper and passing[r[3]] < passing[helper])]
        return kept, junction_lane, passing[helper]

    def _what_if(self, env, agent, state, entry, rears, in_maneuver, keep):
        """v12's plan on another stream. Unless `keep`, the car's own commit state is put back afterwards."""
        saved = self._commit.get(agent)
        plan = super()._junction(env, agent, state, entry, rears, in_maneuver)
        if not keep:
            if saved is None:
                self._commit.pop(agent, None)
            else:
                self._commit[agent] = saved
        return plan

    def _counting_on(self, env, agent, state, entry, rears, in_maneuver, helper):
        """The plan this car would have if `helper` held the gap (v12's plan on the cars that pass before it), with
        the steady braking the helper still needs for that; None if the helper is gone or can no longer do it."""
        found = self._before(env, agent, entry, rears, helper)
        if found is None or helper not in env.states:
            return None
        agreed = self._agreed.get(agent) if self._order is not None else None
        if agreed is not None:
            # v06: this car agreed its place while it was behind another car. It keeps that crossing time now that it
            # is first in its line. v12's plan would be the run-up from where it is, sooner than its helper was asked
            # to be ready for (code check 18: the call ended the decision the car ahead crossed).
            lane, stop = entry.get('target_lane'), entry.get('distance_to_start_m')
            stream = [(distance - found[1], v, vid, self._idm(env, vid))
                      for _, v, distance, vid, shared_lane in found[0] if shared_lane == lane]
            cap = self._free_road(state)
            place = O.place(stop, state['speed'], stream, state.get('length', 5.), cap, max(0., agreed - env.time))
            would = dict(arrive_s=round(place['T'], 2), entry_m_s=round(place['u'], 2),
                         hold_m_s=round(O.approach(place, stop, cap, self._order), 3))
        else:
            would = self._what_if(env, agent, state, entry, found[0], in_maneuver, keep=False)
        mine = self._distances(env, helper).get(entry.get('target_lane'))
        brake = None if would is None or mine is None else G.promise_brake(
            mine - found[1], env.states[helper]['speed'], would['arrive_s'], would['entry_m_s'],
            state.get('length', 5.))
        if brake is None or brake > self._trust():
            return None
        return dict(would, promise_brake=round(brake, 3))

    def _whom_to_ask(self, env, agent, state, entry, rears, in_maneuver, plan):
        """The first car of ours this car would wait for whose holding back would let it in sooner, with the plan
        it would then drive: dict(helper, arrive_s, entry_m_s, offset_m). None if there is none."""
        for helper in plan['waited_for']:
            if helper == agent or helper not in env.agents or helper not in env.states:
                continue
            found = self._before(env, agent, entry, rears, helper)
            if found is None:
                continue
            would = self._what_if(env, agent, state, entry, found[0], in_maneuver, keep=False)
            if would is None or found[2] < would['arrive_s'] - G.SETTINGS['headway_s']:
                continue                                 # it passes before this car could arrive anyway
            return dict(helper=helper, arrive_s=would['arrive_s'], entry_m_s=would['entry_m_s'], offset_m=found[1])
        return None

    def _urgency(self, env, state, need):
        """Seconds until the asker runs out of road: to its merge point, or to the end of its lane."""
        if need.get('mode') == 'beside':
            left = env.merge_distance(state)
            return need['eta_s'] if left is None else left / max(state['speed'], 1.)
        return need['to_point_m'] / max(state['speed'], 1.)

    # ----------------------------------------------------------------------- the report

    def hive_report(self):
        """The episode's measurements (traffic/hivemind_metrics), for the environment's report. No side effects."""
        events = sorted((e for m in self.managers.values() for e in m.events), key=lambda e: (e['t'], e['car']))
        report = dict(driver=self.name, settings={k: (list(v) if isinstance(v, (tuple, set)) else v)
                                               for k, v in sorted(self.hive.items())},
                      events=events, close_following=dict(self._close_log) if self._gaps else None,
                      **self.measure.report(C.tally(self.managers.values()), self.channel.report()))
        if self.chooser is not None:                     # only then: the rule drivers' reports stay as they were
            report['choices'] = self.chooser.report()
        if self._order is not None:                      # v06: run-ups on a bond, bonds lost, holds without a call
            report['order'] = dict(self._order_log)
        if self._gaps and self._gaps['merge']:           # the merge into a line: places agreed, decisions spent on them
            report['merge'] = dict(self._merge_log)
        return report

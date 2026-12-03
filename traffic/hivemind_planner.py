"""Cooperative planner, phase 1: candidate gaps, speed profiles, checks and cost for one car that has to merge
(documentation/hivemind-planner-build-v01.md, "The planner"). Plain Python: no simulator, no environment and no
driver object. It calls pure functions of expert v3 and of the merge gate, and the forward model
(traffic/hivemind_predict.py).

Watch mode, the merging car only. Nothing here drives a car: `plan` returns what the planner would do, for the
record. A gap that would need a helper is counted under `refused` with the check that failed.

**The scene.** `predict(cars)` runs the forward model's three settings and keeps every run. A car's worst side is
taken from all three: a car AHEAD of the planning car is where the slowest run puts it, at the lowest of the three
speeds; a car BEHIND is where the fastest run puts it, at the highest speed.

**Candidates.** The cars of the lane the planning car must enter, in order, bound the gaps: the gap its natural
arrival falls in and three either side. Inside each gap a crossing every 0.5 s, and for each crossing three shapes:
- `steady`: one acceleration held from now to the crossing;
- `late and quick`: the present speed held, then a launch at the acceleration limit;
- `wait then run up`: comfort braking to expert v3's crawl, a wait, then a launch at the acceleration limit.
A shape is a family with one free number (the held acceleration, or when the launch starts). The family is driven
once per plan on a grid of that number, and the profile that crosses at the asked time is a mix of the two
neighbours that bracket it. A mix of two profiles that keep the limits keeps them too (each limit is a bound on a
linear quantity), so no search is needed.

**What a profile keeps to** (`limits`, `SETTINGS`): jerk 3 m/s^3, acceleration at most the lower of the request
band's top and the ceiling the driver has for the car at this decision, braking at most 2.0 m/s^2, and before the
crossing the lowest free-road speed of the lanes up to it and the driver's curve cap. The ceiling and the curve cap
are the driver's values NOW, held for the whole profile: the planner has no model of how the environment's bounds
move. After the crossing the profile drives as expert v3's own Level 1 would on a free road or behind the car ahead
(`free_term`, `idm_interaction`, traffic/v15_rule_expert.py:143-155), inside the same limits.

**Checks** (`CHECKS` says each rule and where it comes from). A candidate is refused by the first one it fails.

**Cost,** in seconds: the car's own time to merge, plus its own lost progress, plus the time every other
predicted car loses inside the horizon (a second run of the nominal model with the car put into the lane it enters,
`extra`), plus a small comfort term. Lost progress (`lost_s`) is the distance the car's profile falls short, at
the end of the horizon, of driving the whole horizon at the road target, over that target: the road target is the
lower of the lane's limit and the cap the task carries (`task['cap']`, already under the limit; the lower of it
and the profile cap). The time to merge alone stops counting at the merge, so it made a plan that crawls to drop
back behind a car almost as cheap as one that keeps its speed; lost progress counts that crawl.
**A speed floor:** a plan whose lowest speed falls under `SETTINGS['floor_share']` of the road target (or under
the car's present speed, if that is lower) is not chosen while any plan that passes stays above it; when none
does, the cheapest may still be chosen. The second run is made only for candidates that pass every check, those
above the floor first and then the cheapest by own time, lost progress and comfort, at most
`SETTINGS['cost_candidates']` of them; `chosen` is the cheapest of those, above the floor if any of them is.

**What the speed-match check is, and is not.** It uses the merge gate's own reference code
(traffic/highway_flow_rl_v14_follow_gate.py `start`, `advance`, `band`, `matches`, `rise_rate`, as
experiments/v15_regrade.py replays it). What the planner cannot have is the gate's road target at each future
decision: the environment computes that target, and before a merge it comes from the environment's own gap plan
and merge bounds. So the check is made only where the target can be stood in for, and is None elsewhere:
- **At a yield line, after the stop line.** There the re-grade restarts the reference from the car's own speed
  (its rule R2), and the car is past the gap plan. The road target is taken as the lower of the lane's limit and
  the leader's bound (`front_speed_bound`, traffic/highway_flow_rl_v03_rewards.py:37-48, on the worst side of the
  car ahead): two of the bounds the environment builds that target from (:116-119), and the reference is held
  under it at once, as the gate holds its own (experiments/v15_regrade.py:81, 147-151). The environment's
  target can still be lower. Every decision from the line to the horizon or to 8 s after the merge is counted,
  the junction lane's too.
- **Before the stop line: not graded** (`speed_match_before_line` is None). The reference there started before
  this plan and follows the environment's gap-plan target.
- **A yield into a lane that is not a through lane: None.** The merge the gate grades is the later lane change.
- **A lane that ends: None.** Until the change is over the gate's target holds the environment's bounds on the
  gaps of the lane entered, and the reference after it depends on that target.
"""
from __future__ import annotations

import math

from traffic import highway_flow_rl_v14_follow_gate as F
from traffic import hivemind_predict as P
from traffic import v15_rule_expert as v3
from traffic.highway_flow_rl_v03_rewards import front_speed_bound, required_gap

SCHEMA = 'hivemind_planner_v01'
DT = v3.DT                                   # one decision, 0.1 s (traffic/v15_rule_expert.py:138)
RUNS = ('cautious', 'nominal', 'eager')
SHAPES = ('steady', 'late and quick', 'wait then run up')
_V3 = v3.SETTINGS
SETTINGS = dict(
    horizon_s=10., step_s=.5,                # the record's (build spec, "The planner record")
    seen_m=120.,                             # the plan's decision 2; also the environment's own neighbour range
    #                                          (traffic/i110_policy_interface.py:109)
    # --- what a profile keeps to
    accel_m_s2=2.,                           # the top of the experts' request band (traffic/v15_rule_expert.py:345)
    ceiling_margin_m_s2=_V3['ceiling_margin_m_s2'],     # the request stays this far under the ceiling (:102, :344)
    jerk_m_s3=round(_V3['rate_m_s2'] / v3.DT, 9),       # 0.3 m/s^2 a decision: 3 m/s^3 (:102, :343)
    brake_m_s2=_V3['crawl_brake_m_s2'],      # comfort braking of a planned approach: expert v13's approach_brake
    #                                          (traffic/v16_rule_expert_v13.py:87), which is v3's crawl brake (:119)
    crawl_m_s=_V3['crawl_m_s'],              # v3's crawl while it waits (:119)
    free_road_m_s=_V3['free_road_m_s'], speed_margin_m_s=_V3['speed_margin_m_s'],     # v3's _free_road (:466-469)
    # --- checks at a yield line: v3's select_gap (:208-237)
    yield_rear_brake_m_s2=_V3['entry_safe_m_s2'], yield_headway_s=_V3['yield_headway_s'],
    # --- checks at a lane change: v3's lane_change_ok (:357-367) and the environment's lane mask
    change_rear_brake_m_s2=_V3['mobil_safe_m_s2'],
    new_front_margin_m_s=_V3['new_front_margin_m_s'], new_front_idm_m_s2=_V3['new_front_idm_m_s2'],
    change_s=3.1,                            # environments/highway_environment_v05.py:111 (3.0 s) and :352 (+ 0.1 s)
    runway_accel_m_s2=2., runway_clear_m=2.5,           # environments/highway_environment_v05.py:353
    neighbour_m=120.,                        # a neighbour further off is not in the lane mask (the same line)
    # --- after the merge: the per-car check (traffic/highway_v05_metrics.py:57), measured as
    #     environments/highway_environment_v05.py:632-634 measures it
    headway_s=1.5, ttc_s=3.,
    # --- the merge gate (traffic/highway_flow_rl_v04_rewards.py:15-16; a stop is a speed under 0.1 m/s,
    #     environments/highway_flow_rl_v04_env.py:95)
    stop_s=1., stop_m_s=.1, match_share=.9, match_window_s=8.,
    # --- candidates: the build spec's
    gaps_each_side=3,
    # --- choices of this module, none of them a measurement
    steady_grid_m_s2=.5,                     # the held accelerations a `steady` family is driven at
    launch_grid_s=.5,                        # the launch times the two launching families are driven at
    cost_candidates=5,                       # second runs of the forward model per plan
    weight_own=1., weight_others=1.,         # seconds for seconds
    weight_lost=1.,                          # the car's own lost progress, seconds for seconds
    floor_share=.5,                          # a plan under this share of the road target is chosen only when no
    #                                          plan that passes stays above it
    weight_comfort=.1,                       # a tie-breaker: one second at the comfort limit costs 0.1 s
)
CHECKS = dict(
    reach='the shape can be at the place at that time inside the profile limits (lane end: inside the gap)',
    following_bound='before the merge, the speed stays under the environment\'s following bound behind the car '
                    'ahead on its own lanes, vL + 0.5 (gap - 2.5 - 1.5 v): headroom m/s, at least 0 '
                    '(traffic/v15_rule_expert.py:168-170)',
    cross_after_front='yield: seconds from the car ahead of the gap passing our stop-line point to our crossing '
                      'of the line, at least 1.0 (traffic/v15_rule_expert.py:220-226)',
    rear_brake='the braking m/s^2 of the car behind the gap by SUMO\'s IDM when we cross the stop line (yield, at '
               'most 2.0; traffic/v15_rule_expert.py:227-233) or start the change (lane end, at most 1.5; :252-259)',
    runway='lane end: metres to spare on the lane entered and on the lane left over v 3.1 + 0.5 x 2 x 3.1^2 + 2.5 '
           '(environments/highway_environment_v05.py:331-355; counting the lane left is this module\'s choice)',
    env_gap_front='lane end: metres to spare over the environment\'s gap to the car ahead in the lane entered, '
                  'now (environments/i110_merge_env.py:235) and 3.1 s on at constant speeds '
                  '(traffic/highway_flow_rl_v04_rewards.py:27-51)',
    env_gap_rear='the same to the car behind in the lane entered',
    new_front='lane end: headroom m/s under the following bound behind the new leader, at least 1.0, and IDM '
              'behind it at least -1.5 m/s^2 (traffic/v15_rule_expert.py:362-366)',
    headway='after the merge, the smallest gap to the car ahead over our speed, at least 1.5 s',
    ttc='after the merge, the smallest gap over the closing speed, at least 3 s (None: never closing)',
    stop='seconds under 0.1 m/s in the whole profile, at most 1.0',
    speed_match='yield into a through lane: the share of the decisions after the stop line inside the merge '
                'gate\'s band, at least 0.9. None where it is not graded; see the module text',
)
NOT_CHECKED = ('the 5 s lane-change cooldown and the 40-decision speed dwell before a required lane change '
               '(environments/i110_merge_env.py:225, traffic/highway_flow_rl_v11_rewards.py:75-91): both are the '
               'environment\'s own counters, which the planner does not read')
_EPS = 1e-9


def mask_gap(follower, leader):
    """The gap the environment's lane mask asks for on one side (environments/i110_merge_env.py:235)."""
    return 2.5 + max(1.5 * follower, follower * .1 + follower * follower / 9. - leader * leader / 18.)


# --------------------------------------------------------------------------- the scene

def predict(cars, settings=None, horizon_s=SETTINGS['horizon_s'], step_s=SETTINGS['step_s']):
    """The band's three runs of the forward model over `cars` (traffic.hivemind_predict.rollout's cars).

    Returns dict(cars {id: car}, order [cars], runs {setting: {id: dict(m, v, a_min)}}, band {id: dict(lo, mid, hi)},
    settings, horizon_s, step_s). `band` is traffic.hivemind_predict.band's, from the same three runs."""
    chosen = P.BAND if settings is None else settings
    runs = {name: P.rollout(cars, chosen[name], horizon_s, step_s) for name in RUNS}
    band = {}
    for car in cars:
        series = [runs[name][car['id']]['m'] for name in RUNS]
        band[car['id']] = dict(lo=[min(m) for m in zip(*series)], mid=list(series[1]),
                               hi=[max(m) for m in zip(*series)])
    return dict(cars={car['id']: car for car in cars}, order=list(cars), runs=runs, band=band, settings=chosen,
                horizon_s=horizon_s, step_s=step_s)


def _starts(path):
    out = {}
    for entry in path:
        out.setdefault(entry[0], float(entry[1]))
    return out


def tracks(scene, corridor, skip=()):
    """Every predicted car that shares a lane with `corridor` ({lane: start_m in the planning car's frame}), in
    that frame: {id: dict(id, ours, length, lanes, joins, lo, hi, mid, v_lo, v_hi, v_mid, on)}.

    `lo`, `mid`, `hi` are where the car's front is at each step (the slowest, the nominal and the fastest of the
    three runs) and `v_lo`, `v_mid`, `v_hi` its lowest, nominal and highest speed. A car that is not on the
    corridor yet is placed by its distance to the first lane they share, so a car still on the main road is
    'behind the merge point by so many metres'; `joins` is that lane. `on[k]` says whether the slowest run has it
    on a lane of the corridor at step k: only then can it be the car ahead."""
    out = {}
    for name, car in scene['cars'].items():
        if name in skip:
            continue
        lanes = [entry[0] for entry in car['path']]
        shared = next((lane for lane in lanes if lane in corridor), None)
        if shared is None:
            continue
        shift = corridor[shared] - _starts(car['path'])[shared]
        ends = [entry[1] + entry[2] for entry in car['path']]
        member = [lane in corridor for lane in lanes]
        ms = [scene['runs'][run][name]['m'] for run in RUNS]
        vs = [scene['runs'][run][name]['v'] for run in RUNS]
        low = [min(m) for m in zip(*ms)]
        on, i = [], 0
        for m in low:                                   # as traffic.hivemind_predict._Car.place finds the lane
            while i < len(ends) - 1 and m >= ends[i] - _EPS:
                i += 1
            on.append(member[i])
        out[name] = dict(id=name, ours=bool(car.get('ours')), length=float(car.get('length', P.LENGTH)),
                         lanes=set(lanes), joins=shared, lo=[shift + m for m in low],
                         hi=[shift + max(m) for m in zip(*ms)],
                         mid=[shift + m for m in ms[1]], v_lo=[min(v) for v in zip(*vs)],
                         v_hi=[max(v) for v in zip(*vs)], v_mid=list(vs[1]), on=on)
    return out


def _at(series, t, step_s):
    """A series at time t, straight between its steps and held at its ends."""
    place = min(max(t / step_s, 0.), len(series) - 1.)
    i = min(int(place), len(series) - 2) if len(series) > 1 else 0
    return series[i] if len(series) == 1 else series[i] + (series[i + 1] - series[i]) * (place - i)


def _reach_time(series, speeds, target, step_s):
    """When a car's front reaches `target` metres: negative if it already has (how long ago, at its present
    speed), None if it does not inside the horizon."""
    if series[0] >= target:
        return -(series[0] - target) / max(speeds[0], 1.)
    for i in range(1, len(series)):
        if series[i] >= target:
            before = series[i - 1]
            return (i - 1 + (target - before) / max(series[i] - before, _EPS)) * step_s
    return None


def _ahead(found, j, x):
    """The car ahead of a front at `x` at step j on the slowest side: (track, bumper gap) or (None, None)."""
    best = None
    for tr in found:
        if tr['lo'][j] > x and tr['on'][j] and (best is None or tr['lo'][j] < best['lo'][j]):
            best = tr
    return (best, best['lo'][j] - best['length'] - x) if best is not None else (None, None)


# --------------------------------------------------------------------------- what a profile keeps to

def speed_caps(path, curve=None, allowed_now=None, s=SETTINGS):
    """[(start_m, end_m, cap_m_s)] along a path: each lane's free-road speed as expert v3 takes it
    (`_free_road`, traffic/v15_rule_expert.py:466-469: the lower of 26.8224 m/s and the allowed speed, less 0.3),
    under the curve cap the driver has now (`record['curve']`). The allowed speed of a lane ahead is its limit;
    `allowed_now` is the simulator's own for the lane the car is on."""
    out = []
    for i, entry in enumerate(path):
        allowed = entry[3] if i or allowed_now is None else allowed_now
        cap = max(0., min(s['free_road_m_s'], allowed) - s['speed_margin_m_s'])
        out.append((float(entry[1]), float(entry[1] + entry[2]), cap if curve is None else min(cap, curve)))
    return out


def lane_limits(path, allowed_now=None, s=SETTINGS):
    """[(start_m, end_m, limit_m_s)] along a path: the gate's own lane bound, the lower of 26.8224 m/s and the
    lane's limit (`occupied_lane_limit`, traffic/highway_flow_rl_v03_rewards.py:116)."""
    return [(float(entry[1]), float(entry[1] + entry[2]),
             min(s['free_road_m_s'], entry[3] if i or allowed_now is None else allowed_now))
            for i, entry in enumerate(path)]


def cap_before(caps, upto_m):
    """The lowest cap of the lanes a car is on from now until it has travelled `upto_m`."""
    found = [cap for start, end, cap in caps if end > 0. and start < max(upto_m, _EPS)]
    return min(found) if found else 0.


def _cap_at(caps, x):
    for start, end, cap in caps:
        if x < end:
            return cap
    return caps[-1][2] if caps else 0.


def limits(speed, acceleration, ceiling, cap, s=SETTINGS):
    """What one car's profiles keep to: dict(v0, a0, accel, brake, jerk, cap, ceiling). `ceiling` is the
    acceleration ceiling the driver has for the car at this decision and `cap` the speed cap before the crossing;
    both are held for the whole profile. A ceiling at or under its margin leaves no acceleration at all."""
    return dict(v0=max(0., float(speed)), a0=float(acceleration), jerk=s['jerk_m_s3'], brake=s['brake_m_s2'],
                accel=max(0., min(s['accel_m_s2'], float(ceiling) - s['ceiling_margin_m_s2'])), cap=float(cap),
                ceiling=float(ceiling))


def _step(x, v, a, want, cap, lim, floor=0.):
    """One decision: the acceleration nearest `want` that the limits allow, then SUMO's update (speed first, then
    place). The speed comes up to `cap` and down to `floor` without passing them: near either the acceleration
    is at most what the jerk limit can still bring to zero there, the rule of the gate's own reference
    (traffic/highway_flow_rl_v14_follow_gate.py:83-97), less the most a 0.1 s decision can add to it. Further than
    4 m/s from either the rule allows more than any limit here, and is skipped."""
    step = lim['jerk'] * DT
    half, twice, slack = .5 * step, 2. * lim['jerk'], step * DT / 8.
    room = v - floor - slack
    if room < 4.:
        root = math.sqrt(half * half + twice * abs(room)) - half
        want = max(want, root if room <= 0. else -root)
    room = cap - v - slack
    if room < 4.:                                       # after the floor: where the two disagree the cap is kept
        root = math.sqrt(half * half + twice * abs(room)) - half
        want = min(want, root if room > 0. else -root)
    high, low = max(lim['accel'], a - step), min(-lim['brake'], a + step)      # a car outside the band comes into
    want = min(max(want, low), high)                                            # it at the jerk limit
    want = min(max(want, a - step), a + step)
    after = v + want * DT
    if after < 0.:
        after, want = 0., -v / DT
    return x + after * DT, after, want


def _drive(state, steps, goal, lim, floor=0.):
    """`steps` decisions asking for `goal` m/s^2 from `state` (x, v, a): the lists of x, v and a after each."""
    x, v, a = state
    xs, vs, acs = [], [], []
    for _ in range(steps):
        x, v, a = _step(x, v, a, goal, lim['cap'], lim, floor)
        xs.append(x)
        vs.append(v)
        acs.append(a)
    return xs, vs, acs


def families(lim, steps, s=SETTINGS):
    """{shape: [profiles]}: each shape driven for `steps` decisions on a grid of its one free number, ordered so
    that the metres travelled at any time never fall from one profile to the next. A profile is (x, v, a), lists
    of steps + 1 values from now; a[k] is the acceleration of the decision that ended at k (a[0]: measured now)."""
    start = (0., lim['v0'], lim['a0'])

    def whole(pieces):
        return tuple([first] + rest for first, rest in zip(start, pieces))

    count = int(round((lim['accel'] + lim['brake']) / s['steady_grid_m_s2']))
    goals = sorted({-lim['brake'], 0., lim['accel']} |
                   {min(lim['accel'], -lim['brake'] + i * s['steady_grid_m_s2']) for i in range(count + 1)})
    out = {'steady': [whole(_drive(start, steps, goal, lim)) for goal in goals]}
    every = max(1, int(round(s['launch_grid_s'] / DT)))
    for shape, goal, floor in (('late and quick', 0., 0.),
                               ('wait then run up', -lim['brake'], min(lim['v0'], s['crawl_m_s']))):
        before = whole(_drive(start, steps, goal, lim, floor))
        members = [before]                              # never launches: the slowest of the family
        for at in range(steps - steps % every, -1, -every):
            if at >= steps:
                continue
            launch = _drive(tuple(series[at] for series in before), steps - at, lim['accel'], lim)
            members.append(tuple(series[:at + 1] + tail for series, tail in zip(before, launch)))
        out[shape] = members
    return out


def blend(members, n, target):
    """The profile of a family that has travelled `target` metres at decision n, as (x, v, a) up to n: the two
    neighbours that bracket it, mixed. None if the family cannot be there then."""
    if not members[0][0][n] - 1e-6 <= target <= members[-1][0][n] + 1e-6:
        return None
    over = next(i for i, member in enumerate(members) if member[0][n] >= target - 1e-6)
    if over == 0 or members[over][0][n] - members[over - 1][0][n] <= 1e-9:
        return tuple(list(series[:n + 1]) for series in members[over])
    low, high = members[over - 1], members[over]
    w = min(1., max(0., (target - low[0][n]) / (high[0][n] - low[0][n])))
    return tuple([a + (b - a) * w for a, b in zip(low[k][:n + 1], high[k][:n + 1])] for k in range(3))


def _crossing(xs, vs, target):
    """(seconds, speed) when a profile has travelled `target` metres, straight between decisions; None if never."""
    if target <= xs[0]:
        return 0., vs[0]
    for k in range(1, len(xs)):
        if xs[k] >= target:
            share = (target - xs[k - 1]) / max(xs[k] - xs[k - 1], _EPS)
            return (k - 1 + share) * DT, vs[k - 1] + (vs[k] - vs[k - 1]) * share
    return None


def _after(pre, steps, per, ahead_of, caps, lim):
    """A profile driven on from its last decision to decision `steps` as expert v3's Level 1 would drive it: the
    free-road term toward the lane's cap, and IDM behind the car ahead on its slowest side
    (traffic/v15_rule_expert.py:143-155), inside the profile limits. `ahead_of(j, x)` gives (track, gap)."""
    xs, vs, acs = (list(series) for series in pre)
    x, v, a = xs[-1], vs[-1], acs[-1]
    lead = None
    for k in range(len(xs) - 1, steps):
        j, part = divmod(k, per)
        if part == 0 or k == len(pre[0]) - 1:
            lead = ahead_of(j, x)[0]
        cap = _cap_at(caps, x)
        want = v3.free_term(v, cap)
        if lead is not None:
            share, nxt = part / per, min(j + 1, len(lead['lo']) - 1)
            gap = lead['lo'][j] + (lead['lo'][nxt] - lead['lo'][j]) * share - lead['length'] - x
            if gap <= _V3['idm_range_m']:
                want = min(want, v3.idm_interaction(v, lead['v_lo'][j] + (lead['v_lo'][nxt] - lead['v_lo'][j]) * share,
                                                    gap))
        x, v, a = _step(x, v, a, want, cap, lim)
        xs.append(x)
        vs.append(v)
        acs.append(a)
    return xs, vs, acs


# --------------------------------------------------------------------------- checks shared by both tasks

def _bound_before(profile, last, per, ahead_of):
    """The lowest headroom under the environment's following bound at the steps 1..last (None: nobody ahead)."""
    lowest = None
    for j in range(1, last + 1):
        tr, gap = ahead_of(j, profile[0][j * per])
        if tr is not None:
            v = profile[1][j * per]
            room = v3.bound_speed(v, tr['v_lo'][j], gap) - v
            lowest = room if lowest is None else min(lowest, room)
    return lowest


def _headway_ttc(profile, first, per, ahead_of):
    """(smallest headway s, smallest time to collision s) from step `first` on, as the environment measures them
    (environments/highway_environment_v05.py:632-634); None where there is no car ahead, or it is never closed on."""
    headway = ttc = None
    for j in range(first, (len(profile[0]) - 1) // per + 1):
        x, v = profile[0][j * per], profile[1][j * per]
        tr, gap = ahead_of(j, x)
        if tr is None:
            continue
        now = gap / v if v > .1 else math.inf
        headway = now if headway is None else min(headway, now)
        closing = v - tr['v_lo'][j]
        if closing > .01:
            ttc = gap / closing if ttc is None else min(ttc, gap / closing)
    return headway, ttc


def _stopped_s(profile, s=SETTINGS):
    return sum(v < s['stop_m_s'] for v in profile[1][1:]) * DT


def speed_match(profile, first, last, per, road_at, rise):
    """The share of the decisions `first`..`last - 1` whose next speed lies in the merge gate's band, with the
    gate's own reference (see the module text): dict(share, samples). The reference starts at decision `first`
    from the profile's speed and acceleration there. `road_at(j, x, v)` gives the road target at a step, which
    is also the cap the reference is held under at once. None without a decision to grade."""
    xs, vs, acs = profile
    last = min(last, len(xs) - 1)
    if last <= first:
        return None
    reference, matched, road = None, 0, None
    for k in range(first, last):
        if road is None or k % per == 0:
            road = road_at(k // per, xs[k], vs[k])
        if reference is None:
            reference = F.start(vs[k], acs[k], road, rise, k * DT)
        else:
            reference, _ = F.advance(reference, road, road, rise, vs[k], acs[k], k * DT)
        matched += F.matches(vs[k + 1], *F.band(reference['value'], road))
    return dict(share=matched / (last - first), samples=last - first)


def _comfort(profile, lim):
    """Seconds at the comfort limit: the time sum of (acceleration / comfort braking)^2."""
    return sum((a / lim['brake']) ** 2 for a in profile[2][1:]) * DT


def _points(profile, per, step_s):
    return [[round(j * step_s, 3), round(profile[0][j * per], 2), round(profile[1][j * per], 3)]
            for j in range((len(profile[0]) - 1) // per + 1)]


def others_lost_s(scene, entry):
    """Seconds every other predicted car loses inside the horizon when the planning car is put into the lane it
    enters: a second run of the nominal model with `entry` as `extra`, against the first. A car's loss is the
    metres it is short at the horizon over its speed there (at least 1 m/s, as traffic/hivemind_driver.py:672
    turns a helper's metres into seconds)."""
    base = scene['runs']['nominal']
    run = P.rollout(scene['order'], scene['settings']['nominal'], scene['horizon_s'], scene['step_s'], extra=[entry])
    lost = 0.
    for name, row in base.items():
        short = row['m'][-1] - run[name]['m'][-1]
        if short > 0.:
            lost += short / max(row['v'][-1], 1.)
    return lost


def _entry(task, path, profile, n, per, step_s):
    """The planning car as the forward model's `extra`: on `path` from decision n on, following its profile."""
    x0 = profile[0][n]
    lanes = [(lane, start - x0, length, limit) for lane, start, length, limit in path if start + length > x0 + 1e-3]
    lanes[0] = (lanes[0][0], min(0., lanes[0][1])) + tuple(lanes[0][2:])
    points = [(k * DT, profile[0][k] - x0, profile[1][k]) for k in range(n, len(profile[0]), per)]
    return dict(id=f'{task["agent"]}#planned', t=n * DT, lane=lanes[0][0], pos=-lanes[0][1], speed=profile[1][n],
                length=task['length'], path=lanes, plan=points)


def road_target(task, lim):
    """The road target the car's own lost progress is measured against: the lower of the lane's limit and the cap
    the task carries (`task['cap']` is already under the limit), and under the profile's own cap."""
    return min(float(task['cap']), lim['cap'])


def lost_progress_s(profile, target, horizon_s):
    """The car's own lost progress: the metres its profile falls short, at the end of the horizon, of driving the
    whole horizon at `target`, over `target` (at least 1 m/s), in seconds; at least 0."""
    return max(0., target * horizon_s - profile[0][-1]) / max(target, 1.)


def _choose(passing, scene, task, lim, per, s):
    """Cost the passing candidates, those above the speed floor first and then the cheapest by own time, lost
    progress and comfort, and return the cheapest as the record's `chosen` (None: none): the cheapest above the
    floor if any costed one is (module text)."""
    target = road_target(task, lim)
    floor = min(s['floor_share'] * target, lim['v0'])
    for c in passing:
        c['lost_s'] = lost_progress_s(c['profile'], target, scene['horizon_s'])
        c['low'] = min(c['profile'][1]) < floor - 1e-6
        c['cheap'] = s['weight_own'] * c['own_s'] + s['weight_lost'] * c['lost_s'] + s['weight_comfort'] * c['comfort_s']
    passing.sort(key=lambda c: (c['low'], c['cheap'], c['own_s'], c['order']))
    best = None
    for candidate in passing[:s['cost_candidates']]:
        entry = _entry(task, candidate['path'], candidate['profile'], candidate['n'], per, scene['step_s'])
        others = others_lost_s(scene, entry)
        comfort = s['weight_comfort'] * candidate['comfort_s']
        total = candidate['cheap'] + s['weight_others'] * others
        candidate['cost'] = dict(own_s=round(candidate['own_s'], 3), lost_s=round(candidate['lost_s'], 3),
                                 others_s=round(others, 3), comfort=round(comfort, 3), total=round(total, 3))
        if best is None or (candidate['low'], total) < (best[1]['low'], best[0] - 1e-9):
            best = (total, candidate)
    if best is None:
        return None
    c = best[1]
    chosen = dict(front=c['front'], rear=c['rear'], cross_s=round(c['cross_s'], 3), cross_m_s=round(c['cross_m_s'], 3),
                  shape=c['shape'], profile=_points(c['profile'], per, scene['step_s']),
                  lane_change_s=c.get('lane_change_s'), cost=c['cost'],
                  checks={name: (round(value, 3) if isinstance(value, float) else value)
                          for name, value in c['checks'].items()})
    if 'line_s' in c:                       # a yield line: when and how fast it crosses its stop line, where v3 judges
        chosen.update(line_s=c['line_s'], line_m_s=c['line_m_s'])
    return chosen


class _Tally:
    """One plan's candidates: how many, which check refused each, and the ones that passed."""

    def __init__(self):
        self.candidates, self.refused, self.passing = 0, {}, []
        self.gap, self.by_gap = None, {}                 # the gap the loop is on, and each gap's own tally

    def refuse(self, check, count=1):
        self.refused[check] = self.refused.get(check, 0) + count
        if self.gap is not None:
            mine = self.by_gap.setdefault(self.gap, {})
            mine[check] = mine.get(check, 0) + count

    def result(self, chosen, s):
        by_gap = {gap: dict(tally) for gap, tally in self.by_gap.items()}
        for one in self.passing:                         # the candidates that passed, per gap
            mine = by_gap.setdefault(gap_label(one.get('front'), one.get('rear')), {})
            mine['passed'] = mine.get('passed', 0) + 1
        return dict(candidates=self.candidates, feasible=len(self.passing),
                    costed=min(len(self.passing), s['cost_candidates']), chosen=chosen,
                    refused=dict(sorted(self.refused.items())),
                    by_gap={gap: dict(sorted(t.items())) for gap, t in sorted(by_gap.items())})


def gap_label(front, rear):
    """A gap's name in the record: the car ahead of it and the car behind it ('-' for none), as 'front|rear'."""
    return f"{front or '-'}|{rear or '-'}"


def _road(along, ahead_of, s=SETTINGS):
    """The road target at a step as far as the planner can know it (module text): the lower of the lane's limit
    (`along`: `lane_limits`) and the leader's bound."""
    def at(j, x, v):
        road = _cap_at(along, x)
        tr, gap = ahead_of(j, x)
        if tr is not None and gap <= s['neighbour_m']:
            road = min(road, front_speed_bound(max(gap, 0.), tr['v_lo'][j]))
        return road
    return at


# --------------------------------------------------------------------------- the two tasks

def yield_task(agent, length, path, target_lane, stop_line_m, curve=None, allowed_now=None, graded=None, idm=None,
               s=SETTINGS):
    """A car at a yield line, as `plan_yield` takes it. `path`: its lanes through the merge in the forward model's
    form, which must hold `target_lane` (the lane it enters; the merge point is that lane's start).
    `stop_line_m`: metres to its stop line. `curve` and `allowed_now`: the driver's curve cap and the simulator's
    allowed speed now (`speed_caps`). `graded`: whether entering that lane is the merge the gate grades (True,
    False, or None for unknown). `idm`: {car: (accel, decel, tau, min gap)}, SUMO's own numbers for the cars that
    have them; expert v3's balanced profile stands in for the others. `task['cap']` is the cap up to the merge
    point, for `limits`."""
    point = _starts(path)[target_lane]
    caps = speed_caps(path, curve, allowed_now, s)
    return dict(kind='yield', agent=agent, length=float(length), target_lane=target_lane, to_point_m=point,
                stop_line_m=float(stop_line_m), path=list(path), caps=caps,
                lane_limits=lane_limits(path, allowed_now, s), cap=cap_before(caps, point), graded=graded,
                idm=dict(idm or {}))


def lane_end_task(agent, length, own_path, target_path, target_lane, target_ends=False, curve=None,
                  allowed_now=None, s=SETTINGS):
    """A car that must leave its lane before it ends, as `plan_lane_end` takes it. `own_path`: its own lanes to
    where they end. `target_path`: the lanes it changes into from the lane beside it on, each start measured
    from the car's front to that lane's start (the lane beside it starts behind the car). `target_ends`: whether
    those lanes end too. `task['to_point_m']` is the distance to the end of its own lane and `task['cap']` the
    cap of its own lanes, for `limits`."""
    end = own_path[-1][1] + own_path[-1][2]
    return dict(kind='lane_end', agent=agent, length=float(length), target_lane=target_lane, to_point_m=end,
                own_path=list(own_path), target_path=list(target_path),
                target_end_m=target_path[-1][1] + target_path[-1][2] if target_ends else None,
                caps=speed_caps(target_path, curve, None, s),
                cap=cap_before(speed_caps(own_path, curve, allowed_now, s), end))


# --------------------------------------------------------------------------- a yield line

def plan_yield(task, scene, lim, s=SETTINGS):
    """The plan of a car at a yield line: `task` from `yield_task`, `scene` from `predict`, `lim` from `limits`
    with `task['cap']`. A candidate is a gap of the stream, the time the car's front reaches the merge point and
    a shape. Expert v3 judges a gap at the moment the car crosses its stop line, and so do the two yield checks."""
    step_s, tally = scene['step_s'], _Tally()
    per, steps = int(round(step_s / DT)), int(round(scene['horizon_s'] / DT))
    point, length = task['to_point_m'], task['length']
    stop = min(max(task['stop_line_m'], 0.), point)
    found = tracks(scene, _starts(task['path']), (task['agent'],))
    here = task['path'][0][0]
    # the stream: every car heading for that lane, but not one coming up behind on the car's own approach
    stream = [tr for tr in found.values()
              if task['target_lane'] in tr['lanes'] and not (here in tr['lanes'] and tr['mid'][0] <= 0.)]

    def passes(tr):
        when = _reach_time(tr['mid'], tr['v_mid'], point, step_s)
        return when if when is not None else scene['horizon_s'] + (point - tr['mid'][-1]) / max(tr['v_mid'][-1], 1.)
    order = sorted(stream, key=lambda tr: (passes(tr), tr['id']))
    times = [passes(tr) for tr in order]
    # its natural arrival: the run-up a v01 ask carries (experiments/hivemind_room.py:175)
    natural = v3.run_up(lim['v0'], point, max(lim['cap'], .1))[0]
    home = sum(when < natural for when in times)
    ahead_of = lambda j, x: _ahead(found.values(), j, x)                                        # noqa: E731
    road_at = _road(task['lane_limits'], ahead_of, s)
    grown = families(lim, steps, s)
    for j in range(1, steps // per + 1):
        n, place = j * per, sum(when < j * step_s for when in times)
        if abs(place - home) > s['gaps_each_side']:
            continue
        front = order[place - 1] if place else None
        rear = order[place] if place < len(order) else None
        tally.gap = gap_label(front and front['id'], rear and rear['id'])
        for shape in SHAPES:
            tally.candidates += 1
            pre = blend(grown[shape], n, point)
            if pre is None:
                tally.refuse('reach')
                continue
            checks = dict(reach=True)
            checks['following_bound'] = _bound_before(pre, j, per, ahead_of)
            if checks['following_bound'] is not None and checks['following_bound'] < -1e-6:
                tally.refuse('following_bound')
                continue
            line_s, line_m_s = _crossing(pre[0], pre[1], stop)
            checks['cross_after_front'] = None
            if front is not None:
                when = _reach_time(front['lo'], front['v_lo'], stop, step_s)
                if when is None or line_s - when < s['yield_headway_s'] - 1e-9:
                    tally.refuse('cross_after_front')
                    continue
                checks['cross_after_front'] = line_s - when
            checks['rear_brake'] = None
            if rear is not None:
                behind = stop - length - _at(rear['hi'], line_s, step_s)
                speed = _at(rear['v_hi'], line_s, step_s)
                response = v3.background_response(speed, line_m_s, max(behind, .1), max(speed, 1.),
                                                  (task.get('idm') or {}).get(rear['id']))
                if behind <= 0. or response < -s['yield_rear_brake_m_s2']:
                    tally.refuse('rear_brake')
                    continue
                checks['rear_brake'] = -response
            profile = _after(pre, steps, per, ahead_of, task['caps'], lim)
            checks['headway'], checks['ttc'] = _headway_ttc(profile, j, per, ahead_of)
            if checks['headway'] is not None and checks['headway'] < s['headway_s'] - 1e-9:
                tally.refuse('headway')
                continue
            if checks['ttc'] is not None and checks['ttc'] < s['ttc_s'] - 1e-9:
                tally.refuse('ttc')
                continue
            checks['stop'] = _stopped_s(profile, s)
            if checks['stop'] > s['stop_s'] + 1e-9:
                tally.refuse('stop')
                continue
            checks['speed_match'], checks['speed_match_samples'], checks['speed_match_before_line'] = None, 0, None
            if task.get('graded'):
                crossed = next(k for k, x in enumerate(profile[0]) if x >= stop - 1e-9)
                graded = speed_match(profile, crossed, n + int(round(s['match_window_s'] / DT)), per, road_at,
                                     F.rise_rate(lim['ceiling']))
                if graded is not None:
                    checks['speed_match'], checks['speed_match_samples'] = graded['share'], graded['samples']
                    if graded['share'] < s['match_share'] - 1e-9:
                        tally.refuse('speed_match')
                        continue
            tally.passing.append(dict(order=len(tally.passing), front=front and front['id'], rear=rear and rear['id'],
                                      cross_s=j * step_s, cross_m_s=profile[1][n], shape=shape, profile=profile,
                                      n=n, own_s=j * step_s, comfort_s=_comfort(profile, lim), checks=checks,
                                      path=task['path'], line_s=round(line_s, 3), line_m_s=round(line_m_s, 3)))
    return tally.result(_choose(tally.passing, scene, task, lim, per, s), s)


# --------------------------------------------------------------------------- a lane that ends

def plan_lane_end(task, scene, lim, s=SETTINGS):
    """The plan of a car that must leave its lane before it ends: `task` from `lane_end_task`, `scene` from
    `predict`, `lim` from `limits` with `task['cap']`.

    A candidate is a gap, the time the change starts and a shape. The profile brings the car's front, at that
    time, to the place in the gap nearest to where it would be at its present speed that the environment's gaps
    leave (at present speeds; the checks then use the profile's own). The car's place along the lane it enters is
    taken as its place along its own (lanes of one road differ little in length)."""
    step_s, tally = scene['step_s'], _Tally()
    per, steps = int(round(step_s / DT)), int(round(scene['horizon_s'] / DT))
    length, end, change = task['length'], task['to_point_m'], int(round(s['change_s'] / DT))
    beside = tracks(scene, _starts(task['target_path']), (task['agent'],))
    own = tracks(scene, _starts(task['own_path']), (task['agent'],))
    for tr in beside.values():              # in that lane: on it, or coming up it from behind the car's place
        tr['on'] = [on or tr['joins'] == task['target_path'][0][0] for on in tr['on']]
    grown = families(lim, steps, s)
    slowest, fastest, held = grown['steady'][0][0], grown['steady'][-1][0], grown['late and quick'][0][0]
    in_own = lambda j, x: _ahead(own.values(), j, x)                                            # noqa: E731
    in_new = lambda j, x: _ahead(beside.values(), j, x)                                         # noqa: E731

    def in_both(start):
        def ahead_of(j, x):
            new, old = in_new(j, x), in_own(j, x) if j * per < start + change else (None, None)
            return old if new[0] is None or (old[0] is not None and old[1] < new[1]) else new
        return ahead_of


    def need(v):                            # the environment's runway for one whole change at this speed
        return v * s['change_s'] + .5 * s['runway_accel_m_s2'] * s['change_s'] ** 2 + s['runway_clear_m']
    for j in range(0, (steps - change) // per + 1):
        n = j * per
        order = sorted((tr for tr in beside.values() if tr['on'][j]), key=lambda tr: (-tr['mid'][j], tr['id']))
        home = sum(tr['mid'][j] > held[n] for tr in order)                 # the gap it is beside if it keeps its speed
        for place in range(max(0, home - s['gaps_each_side']), min(len(order), home + s['gaps_each_side']) + 1):
            front = order[place - 1] if place else None
            rear = order[place] if place < len(order) else None
            tally.gap = gap_label(front and front['id'], rear and rear['id'])
            low = rear['hi'][j] + length if rear else None
            high = front['lo'][j] - front['length'] if front else None
            # where to be: as near to where it would be at its present speed as the environment's own gaps at
            # present speeds leave; the middle of the gap if they leave nothing
            least = -math.inf if low is None else low + mask_gap(rear['v_hi'][j], lim['v0'])
            most = math.inf if high is None else high - mask_gap(lim['v0'], front['v_lo'][j])
            aim = min(max(held[n], least), most) if least <= most else (low + high) / 2.
            aim = min(max(aim, slowest[n]), fastest[n])
            shapes = SHAPES if j else SHAPES[:1]                           # a change that starts now has one profile
            tally.candidates += len(shapes)
            if (low is not None and aim < low) or (high is not None and aim > high):
                tally.refuse('reach', len(shapes))                         # it cannot be inside the gap then
                continue
            for shape in shapes:
                pre = blend(grown[shape], n, aim)
                if pre is None:
                    tally.refuse('reach')
                    continue
                x, v = pre[0][n], pre[1][n]
                checks = dict(reach=True)
                checks['following_bound'] = _bound_before(pre, j, per, in_own)
                if checks['following_bound'] is not None and checks['following_bound'] < -1e-6:
                    tally.refuse('following_bound')
                    continue
                left = end - x if task.get('target_end_m') is None else min(end, task['target_end_m']) - x
                checks['runway'] = left - need(v)
                if checks['runway'] < -1e-8:
                    tally.refuse('runway')
                    continue
                sides, failed = {}, None
                for name, tr in (('front', front), ('rear', rear)):
                    checks[f'env_gap_{name}'] = None
                    if tr is None:
                        continue
                    if name == 'front':
                        gap, follower, leader = tr['lo'][j] - tr['length'] - x, v, tr['v_lo'][j]
                    else:
                        gap, follower, leader = x - length - tr['hi'][j], tr['v_hi'][j], v
                    if gap > s['neighbour_m']:
                        continue                                           # the mask does not see it
                    sides[name] = dict(bumper_gap_m=gap, relative_speed_m_s=(leader - v) if name == 'front'
                                       else (follower - v))
                    later = gap + (leader - follower) * s['change_s']
                    checks[f'env_gap_{name}'] = min(gap - mask_gap(follower, leader),
                                                    min(gap, later) - required_gap(follower, leader))
                    if checks[f'env_gap_{name}'] < 0. and failed is None:
                        failed = f'env_gap_{name}'
                if failed:
                    tally.refuse(failed)
                    continue
                checks['new_front'] = None
                if 'front' in sides:
                    other = max(0., v + sides['front']['relative_speed_m_s'])
                    checks['new_front'] = v3.bound_speed(v, other, sides['front']['bumper_gap_m']) - v
                    if checks['new_front'] < s['new_front_margin_m_s'] or v3.idm_interaction(
                            v, other, sides['front']['bumper_gap_m']) < s['new_front_idm_m_s2']:
                        tally.refuse('new_front')
                        continue
                response = v3.mobil_safe(v, sides.get('rear'))[1]
                checks['rear_brake'] = None if response is None else -response
                if response is not None and response < -s['change_rear_brake_m_s2']:
                    tally.refuse('rear_brake')
                    continue
                ahead_of = in_both(n)
                profile = _after(pre, steps, per, ahead_of, task['caps'], lim)
                checks['headway'], checks['ttc'] = _headway_ttc(profile, j, per, ahead_of)
                if checks['headway'] is not None and checks['headway'] < s['headway_s'] - 1e-9:
                    tally.refuse('headway')
                    continue
                if checks['ttc'] is not None and checks['ttc'] < s['ttc_s'] - 1e-9:
                    tally.refuse('ttc')
                    continue
                checks['stop'] = _stopped_s(profile, s)
                if checks['stop'] > s['stop_s'] + 1e-9:
                    tally.refuse('stop')
                    continue
                checks['speed_match'] = None                               # not graded here: the module text
                tally.passing.append(dict(order=len(tally.passing), front=front and front['id'],
                                          rear=rear and rear['id'], cross_s=j * step_s, cross_m_s=v, shape=shape,
                                          lane_change_s=round(j * step_s, 3), profile=profile, n=n,
                                          own_s=j * step_s + s['change_s'], comfort_s=_comfort(profile, lim),
                                          checks=checks, path=task['target_path']))
    return tally.result(_choose(tally.passing, scene, task, lim, per, s), s)


def plan(task, scene, lim, s=SETTINGS):
    """One car's plan for the record: dict(candidates, feasible, costed, chosen, refused, by_gap). `task['kind']` is
    'yield' (`plan_yield`) or 'lane_end' (`plan_lane_end`); `chosen` is None when no candidate passes every check,
    and `refused` counts each refused candidate under the first check it failed."""
    if task['kind'] not in ('yield', 'lane_end'):
        raise ValueError(f'unknown task {task["kind"]!r}')
    return (plan_yield if task['kind'] == 'yield' else plan_lane_end)(task, scene, lim, s)


# --------------------------------------------------------------------------- a made-up scene, for timing and tests

def synthetic_net():
    """A made-up network for timing and tests, never a result: a 20.1 m/s ramp `r` that meets the right lane of a
    two-lane road (`m1`, `m2`, `m3`) at a yield line, and apart from it a two-lane road `d` whose right lane ends
    while its left lane goes on as `e`."""
    length = {'r_0': 200., ':j_0': 15., 'm1_0': 2000., 'm1_1': 2000., ':k_0': 15., ':k_1': 15., 'm2_0': 400.,
              'm2_1': 400., 'm3_0': 600., 'm3_1': 600., 'd_0': 400., 'd_1': 400., ':x_0': 10., 'e_0': 600.}
    limit = dict({lane: 29.1 for lane in length}, **{'r_0': 20.1, ':j_0': 20.1})
    following = {'r_0': [':j_0'], ':j_0': ['m2_0'], 'm1_0': [':k_0'], 'm1_1': [':k_1'], ':k_0': ['m2_0'],
                 ':k_1': ['m2_1'], 'm2_0': ['m3_0'], 'm2_1': ['m3_1'], 'd_1': [':x_0'], ':x_0': ['e_0']}
    return P.Lanes(length, limit, following, {lane: lane.rsplit('_', 1)[0] for lane in length},
                   {lane: int(lane.rsplit('_', 1)[1]) for lane in length}, internal={':j_0', ':k_0', ':k_1', ':x_0'},
                   minor={('r_0', ':j_0')})


def scene_car(net, name, ours, lane, pos, speed, route, length=4.8):
    """One car as the watch driver hands it to the forward model: its path along its route in the lane it is on,
    its yield lines, and for a car SUMO drives the lanes to its left. A car of ours waits at a yield line ahead
    of it in every run (watch mode has no plan for it, and a car on the minor approach is not something SUMO's
    cars react to before it crosses its stop line: traffic/v15_rule_expert.py:31-33)."""
    info = P.path_info(net, lane, pos, route, P.reach_m(SETTINGS['horizon_s']))
    car = dict(id=name, ours=int(bool(ours)), lane=lane, pos=float(pos), speed=float(speed), length=float(length),
               path=info['path'], yields=info['yields'], exits=info['end'] == 'route', end=info['end'])
    car.update(dict(idm=dict(wait_at_yield=True)) if ours else dict(left=P.left_path(net, info['path'])))
    return car


def synthetic(merging=1, cars=16, apart_m=38.):
    """The made-up scene the timing is taken on: `merging` cars of ours on the ramp of `synthetic_net`, 30 m apart
    at 12 m/s, and the rest on the two-lane road in pairs `apart_m` apart at 22 and 24 m/s, one in four of them
    ours. Returns (net, cars, tasks): one yield task per ramp car."""
    net, out, tasks = synthetic_net(), [], []
    for i in range(merging):
        car = scene_car(net, f'agent_{i}', True, 'r_0', 130. - 30. * i, 12., ['r', 'm2', 'm3'])
        out.append(car)
        tasks.append(yield_task(car['id'], 4.8, car['path'], 'm2_0',
                                _starts(car['path'])['m2_0'] - net.length[':j_0'], graded=True))
    for i in range(cars - merging):
        ours = i % 4 == 0
        out.append(scene_car(net, f'agent_{merging + i // 4}' if ours else f'main_{i}', ours,
                             'm1_0' if i % 2 == 0 else 'm1_1', 1990. - apart_m * (i // 2), 22. + (i % 2) * 2.,
                             ['m1', 'm2', 'm3']))
    return net, out, tasks


def timing(repeats=5):
    """Milliseconds per plan tick on the made-up 16-car scene with 1 and with 3 merging cars: the band's three
    runs and one plan per merging car. Two streams: 38 m apart, where no candidate passes and no second run is
    made, and 250 m apart, where candidates pass and a plan makes its second runs. Returns the rows it prints."""
    import time
    rows = []
    for apart in (38., 250.):
        for merging in (1, 3):
            _, cars, tasks = synthetic(merging, apart_m=apart)
            spent, band, plans = [], [], None
            for _ in range(repeats):
                start = time.perf_counter()
                scene = predict(cars)
                band.append(time.perf_counter() - start)
                plans = [plan(task, scene, limits(12., 0., 2., task['cap'])) for task in tasks]
                spent.append(time.perf_counter() - start)
            rows.append(dict(apart_m=apart, merging=merging, cars=len(cars), tick_ms=round(min(spent) * 1000., 1),
                             band_ms=round(min(band) * 1000., 1), candidates=[p['candidates'] for p in plans],
                             passing=[p['feasible'] for p in plans], second_runs=[p['costed'] for p in plans]))
            print(rows[-1])
    return rows


if __name__ == '__main__':
    timing()

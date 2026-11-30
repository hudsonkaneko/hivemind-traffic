"""Hive-mind MAPPO plan v01, Phase 0: count the room. Offline, from saved SUMO records only.

User decision of November 29, 2026: "Yes, start Phase 0". Nothing is simulated in SUMO or Isaac Sim and nothing is
charged; every number is a post hoc reading of records that earlier benchmark steps of plan v16 saved.

The question (documentation/hivemind-mappo-plan-v01.md, Phases): before any cooperation is built, how often was one
of OUR cars in a position to help another of ours, and what would helping have cost?

What is read (outputs/highway-merge-v16/benchmark/<step>, one saved episode per row):
- `held-out-7` (expert v12, 210 rows), `study-01` (expert v11, 420 rows), `dev-06` (expert v11, the 70 development
  rows) and `study-02` (expert v12 on the study set's 60 passing rows). v12 runs v11's decisions on every task but
  passing (traffic/v16_rule_expert_v12.py), so v11's merge, following and cruise records stand for v12's; passing is
  read from v12's records only.
- Each controlled car's own state, its neighbours by id, the environment's lane-change checks and its merge-quality
  sample at every decision (actions.jsonl.gz), and the rule driver's own record of what it waited for (expert.jsonl).

What is counted:
- **A. Merging cars** (cars that start on a ramp). How long each waited, and for whom:
  - at a yield line, the cars its driver let pass (`junction.waited_for`), by decision, while it had not committed;
  - at a lane change it had to make (`mandatory`), the two cars that formed the gap beside it (`entry.front` and
    `entry.rear`), by decision, while the environment's check or the driver's own test refused the change; and, while
    one of those two was a mainline car of ours, how many metres short of the environment's own check the gap was
    (required gap less the smaller of the current and the projected gap, front plus rear);
  - each neighbour braking harder than the merge gate's 3 m/s^2 within 8 s of the merge, and whether that car was ours
    (its own record shows the same acceleration at the same instant) or not.
  A car in any of those sets is "in the stream". A car of ours in the stream is one a call could have reached.
- **B. Passing rows with several of our cars** (Adams, 4 of 16). For each car behind the slow leader that could still
  reach the pass point (`early_pass.reachable`), the decisions at which the left lane was refused, and whether the car
  that refused it (the left lane's front car by id, its rear car by position) was ours.
- **C. Following.** For every controlled car and decision above 5 m/s: is the car ahead in its lane ours, a background
  car, or further than 3 s away, and at what time gap.

Labels: "ours" is a controlled car of the episode (`agent_*`); every other id (`main_*`, `ramp_*`, `slow_leader`) is a
background car driven by SUMO, the benchmark's stand-in for a human driver.

Usage: python experiments/hivemind_phase0.py --records <benchmark folder> [--workers 8]
       (writes documentation/evidence/hivemind-phase0/)
"""
from __future__ import annotations

import argparse
import collections
import gzip
import hashlib
import json
import math
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCHEMA = 'hivemind_phase0_v01'
OUT = 'documentation/evidence/hivemind-phase0'
BENCHMARK = 'outputs/highway-merge-v16/benchmark'
STEPS = (('held-out-7', 'rule:expert-v12'), ('study-01', 'rule:expert-v11'), ('dev-06', 'rule:expert-v11'),
         ('study-02', 'rule:expert-v12'))
MERGE_STEPS = ('held-out-7', 'study-01', 'dev-06')          # v11 and v12 decide alike off passing tasks
PASSING_STEPS = ('held-out-7', 'study-02')                  # passing is v12's own
LABEL = ('offline reading of saved SUMO records (plan v16 benchmark steps held-out-7, study-01, study-02, dev-06); '
         'nothing simulated; post hoc')
DT = .1
RANGE_M = 150.             # the message range (environments/highway_merge_v15_env.MESSAGE_RANGE_M)
NEAREST = 5                # the user's "5 closest cars"
SLOW_M_S = 5.              # "slow": below 5 m/s (plan v16's movement check M2)
WAITED_S = 1.              # "waited": refused for at least this long in all
GATE_BRAKE_M_S2 = -3.      # the merge gate's neighbour-braking limit
WINDOW_S = 8.              # the gate's window either side of merge completion
FOLLOW_S = 3.              # "following": within this time gap of the car ahead
MOVING_M_S = 5.            # following is counted above this speed
PASS_SAFE_M_S2 = 2.5       # v12's limit on the new rear car's braking (early_pass_safe_m_s2)
MATCH_M = 1.5              # tolerance when a rear car is identified by position
GAP_BINS = (0.6, 1.0, 1.5, 2.0, 3.0)


def below_normal():
    import ctypes
    if hasattr(ctypes, 'windll'):
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)


def _t(x):
    return round(float(x), 1)


# --------------------------------------------------------------------------- the saved records

def step_rows(step_dir, driver):
    """[(row, results record, episode folder)] of a benchmark step for one driver (the step's own canary row, driven
    by expert v3, is left out)."""
    step_dir = Path(step_dir)
    rows = {}
    for line in (step_dir / 'results.jsonl').read_text(encoding='utf-8').splitlines():
        if not line.strip():
            continue
        r = json.loads(line)
        if r['fields']['driver'] != driver or r['attempt'] != 'first':
            continue
        found = sorted((step_dir / 'episodes' / r['key'][:16] / 'first').glob('episode-*'))
        if len(found) != 1:
            raise ValueError(f'{step_dir.name} row {r["fields"]["row"]}: {len(found)} episodes')
        if r['fields']['row'] in rows:
            raise ValueError(f'{step_dir.name}: row {r["fields"]["row"]} twice')
        rows[r['fields']['row']] = (r, found[0])
    return [(row, *rows[row]) for row in sorted(rows)]


def step_failing(step_dir):
    """({row: the step report's entry} for the rows the step's own grading failed, the report's counts)."""
    report = json.loads((Path(step_dir) / 'report.json').read_text(encoding='utf-8'))
    return ({int(k): v for k, v in report['failing'].items()},
            {k: report[k] for k in ('rows', 'rebaselined', 'recorded')})


def _car(neighbour):
    """A neighbour record with its plain vehicle id. The environment tags a car that is part-way through a lane
    change with a suffix after a NUL character (agent_5, NUL, 'occupied:sb3_1'); the car is the same one."""
    if not neighbour:
        return None
    return dict(neighbour, id=str(neighbour['id']).split('\x00')[0])


def _entry(entry):
    return dict(entry, front=_car(entry.get('front')), rear=_car(entry.get('rear')))


def read_episode(episode):
    """{cars: {agent: {t: state}}, expert: {agent: {t: record}}} of one saved episode, by the decision's own time
    (the state the car decided on; the action record is written one tick later)."""
    episode = Path(episode)
    cars = collections.defaultdict(dict)
    with gzip.open(episode / 'actions.jsonl.gz', 'rt', encoding='utf-8') as handle:
        for line in handle:
            if not line.strip():
                continue
            r = json.loads(line)
            for agent, a in r['agents'].items():
                audit = a.get('v04_reward_audit') or {}
                pre = audit.get('pre_action') or {}
                es = pre.get('ego_state') or {}
                fc = a.get('flow_context') or {}
                corridors = fc.get('corridors') or {}
                sample = audit.get('quality_sample') or {}
                tau = _t(pre.get('time_s', r['time'] - DT))
                cars[agent][tau] = dict(
                    t=tau, lane=es.get('lane_id'), pos=es.get('lane_position'), v=es.get('speed'),
                    acc=es.get('acceleration'), x=es.get('x'), y=es.get('y'), angle=es.get('angle'),
                    length=es.get('length', 4.8), kind=(es.get('lane_identity') or {}).get('kind'),
                    allowed=es.get('allowed_speed'),
                    front={k: _car((corridors.get(k) or {}).get('front')) for k in ('own', 'left', 'right')},
                    side={k: (corridors.get(k) or {}).get('lane_id') for k in ('left', 'right')},
                    entry=_entry(fc.get('entry') or {}), checks=pre.get('maneuver_gap_checks') or {},
                    neighbor=sample.get('neighbor_acceleration'), sample_t=sample.get('time_s'),
                    done=bool(a.get('merge_completed')), moving=bool((a.get('maneuver') or {}).get('in_progress')))
    expert = collections.defaultdict(dict)
    with open(episode / 'expert.jsonl', encoding='utf-8') as handle:
        for line in handle:
            if line.strip():
                e = json.loads(line)
                expert[e['agent']][_t(e['t'])] = e
    return dict(cars=dict(cars), expert=dict(expert))


# --------------------------------------------------------------------------- pure pieces

def who(vid, ours):
    return 'ours' if vid in ours else 'background'


def lane_index(lane_id):
    """The lane's index on its edge (the number after the last underscore), or None."""
    try:
        return int(str(lane_id).rsplit('_', 1)[1])
    except (IndexError, ValueError):
        return None


def along(a, b):
    """(metres b's front bumper is ahead of a's along a's heading, metres to a's left), from world positions. SUMO's
    angle is in degrees clockwise from north."""
    hx, hy = math.sin(math.radians(a['angle'])), math.cos(math.radians(a['angle']))
    dx, dy = b['x'] - a['x'], b['y'] - a['y']
    return dx * hx + dy * hy, -dx * hy + dy * hx


def rear_match(a, others, gap, delta=1, tolerance=MATCH_M):
    """The id of the car in `others` {id: state} that is the rear neighbour `gap` m behind `a` in the lane `delta`
    lanes to its left (the environment's bumper gap: front bumper to a's rear bumper, clamped at 0 while they
    overlap), or None. Used where a record gives a rear car's gap but not its id."""
    index = lane_index(a['lane'])
    best = None
    for vid, b in others.items():
        if index is None or lane_index(b['lane']) != index + delta:
            continue
        ahead, _ = along(a, b)
        if ahead >= 0.:
            continue                                   # level or ahead: the environment calls it a front car
        bumper = -ahead - a['length']
        error = abs(max(bumper, 0.) - gap)
        if error <= tolerance and (best is None or error < best[0]):
            best = (error, vid)
    return best and best[1]


def gap_bin(h):
    for edge in GAP_BINS:
        if h < edge:
            return f'<{edge}'
    return None


def share(n, d):
    return None if not d else round(n / d, 3)


def quantiles(xs):
    xs = sorted(xs)
    if not xs:
        return None

    def q(p):
        return round(xs[min(len(xs) - 1, int(p * len(xs)))], 2)
    return dict(n=len(xs), p10=q(.1), median=round(statistics.median(xs), 2), p90=q(.9), max=round(xs[-1], 2))


# --------------------------------------------------------------------------- A. merging cars

def kind_of(vid, ours, ramp):
    """'ours mainline' (a controlled car that started on the mainline: one that could open a gap), 'ours ramp' (a
    controlled car that started on a ramp: a queue partner) or 'background'."""
    return 'background' if vid not in ours else 'ours ramp' if vid in ramp else 'ours mainline'


def best_kind(kinds):
    return next((k for k in ('ours mainline', 'ours ramp', 'background') if k in kinds), 'none')


def merge_car(agent, data, ours, ramp):
    """One ramp car's wait and the cars it waited for (see the module text)."""
    recs, ex = data['cars'][agent], data['expert'].get(agent, {})
    times = sorted(recs)
    done = next((t for t in times if recs[t]['done']), None)
    before = [t for t in times if done is None or t < done]
    speeds = [recs[t]['v'] for t in before]
    out = dict(agent=agent, first_t=times[0], merge_completed_t=done, start_lane=recs[times[0]]['lane'],
               below_5_s=round(sum(v < SLOW_M_S for v in speeds) * DT, 1),
               stopped_s=round(sum(v < .1 for v in speeds) * DT, 1),
               min_speed=round(min(speeds), 2) if speeds else None)
    if done is not None:
        r = recs[done]
        front = r['front']['own']
        out.update(merge_speed=round(r['v'], 2), merge_legal_speed=r['allowed'],
                   merge_front_speed=None if not front else round(r['v'] + front['relative_speed_m_s'], 2))
    stream, first_seen = collections.Counter(), {}     # id -> decisions it was waited for, and the first of them
    # the yield line: decisions with a junction plan the driver has not committed to
    yield_wait, decisive, anyone = [], collections.Counter(), collections.Counter()
    for t in before:
        j = (ex.get(t) or {}).get('junction')
        if not j or j['committed']:
            continue
        yield_wait.append(t)
        for vid in j['waited_for']:
            stream[vid] += 1
            first_seen.setdefault(vid, t)
        decisive[kind_of(j['waited_for'][-1], ours, ramp) if j['waited_for'] else 'none'] += 1
        anyone[best_kind({kind_of(v, ours, ramp) for v in j['waited_for']})] += 1
    commits = [(t, (ex.get(t) or {}).get('junction')) for t in before]
    commits = [(t, j) for t, j in commits if j and j['committed']]
    out['yield'] = dict(wait_s=round(len(yield_wait) * DT, 1), first_wait_t=yield_wait[0] if yield_wait else None,
                        last_car_by_decision=dict(decisive), best_car_by_decision=dict(anyone),
                        accepted_rear=commits[-1][1]['rear'] if commits else None)
    if commits and commits[-1][1]['rear']:
        out['yield']['accepted_rear_driver'] = who(commits[-1][1]['rear'], ours)
    # the lane change it must make: decisions where the change is wanted, the lane is there, and it is refused
    lane_wait, partners, refused_by, room = [], collections.Counter(), collections.Counter(), []
    for t in before:
        e, r = ex.get(t) or {}, recs[t]
        if not e.get('mandatory') or e.get('maneuver') or r['moving']:
            continue
        side = 'left' if e['mandatory'] > 0 else 'right'
        if r['side'][side] is None:
            continue
        check = r['checks'].get(side) or {}
        safety = e.get('safety')
        if check.get('permitted', True) and (safety is None or safety.get('safe', True)):
            continue
        lane_wait.append(t)
        entry = r['entry'] if r['entry'].get('lane_delta') else {}
        pair = {k: (entry.get(k) or {}).get('id') for k in ('front', 'rear')}
        if pair['front'] is None and r['front'][side]:
            pair['front'] = r['front'][side]['id']
        for vid in pair.values():
            if vid:
                stream[vid] += 1
                first_seen.setdefault(vid, t)
        partners[best_kind({kind_of(v, ours, ramp) for v in pair.values() if v})] += 1
        short = {}
        for k in ('front', 'rear'):
            c = (check.get('checks') or {}).get(k)
            short[k] = 0. if c is None else max(0., c['required_gap_m'] - min(c['current_gap_m'],
                                                                             c['projected_gap_m']))
            if c is not None and not c['permitted']:
                refused_by[f'{k}:{who(pair[k], ours) if pair[k] else "unknown"}'] += 1
        mine = {k: bool(pair[k]) and kind_of(pair[k], ours, ramp) == 'ours mainline' for k in ('front', 'rear')}
        if mine['front'] or mine['rear']:
            rear = entry.get('rear')
            room.append(dict(t=t, short_m=short['front'] + short['rear'], front_ours=mine['front'],
                             rear_ours=mine['rear'], speed=r['v'],
                             rear_speed=None if not rear else r['v'] + rear['relative_speed_m_s']))
    out['lane_change'] = dict(wait_s=round(len(lane_wait) * DT, 1), first_wait_t=lane_wait[0] if lane_wait else None,
                              gap_cars_by_decision=dict(partners), refused_by=dict(refused_by))
    if room:
        shorts = [x['short_m'] for x in room]
        first = room[0]
        out['lane_change']['beside_ours'] = dict(
            wait_s=round(len(room) * DT, 1), first_t=first['t'], short_first_m=round(first['short_m'], 1),
            short_median_m=round(statistics.median(shorts), 1), short_min_m=round(min(shorts), 1),
            rear_ours_s=round(sum(x['rear_ours'] for x in room) * DT, 1),
            front_ours_s=round(sum(x['front_ours'] for x in room) * DT, 1),
            speed_first=round(first['speed'], 2),
            rear_speed_first=None if first['rear_speed'] is None else round(first['rear_speed'], 2))
    # neighbours braking past the gate's limit near the merge, and whose car it was
    brakes = []
    for t in times:
        r = recs[t]
        if r['neighbor'] is None or r['neighbor'] >= GATE_BRAKE_M_S2 or done is None:
            continue
        if not done - WINDOW_S - 1e-9 <= r['sample_t'] <= done + WINDOW_S + DT + 1e-9:
            continue
        at = _t(r['sample_t'])
        braker = next((o for o in sorted(ours) if o != agent and at in data['cars'].get(o, {})
                       and abs(data['cars'][o][at]['acc'] - r['neighbor']) < 1e-6), None)
        brakes.append(dict(t=at, m_s2=round(r['neighbor'], 2), car=braker, driver='ours' if braker else 'background'))
    out['neighbor_brakes'] = brakes
    # who was within reach when it first had to wait (else at its first decision)
    waits = sorted(yield_wait + lane_wait)
    need = waits[0] if waits else times[0]
    here = recs[need]
    near = sorted((math.hypot(o_rec['x'] - here['x'], o_rec['y'] - here['y']), o)
                  for o in ours if o != agent and (o_rec := data['cars'].get(o, {}).get(need)))
    in_range = [o for d, o in near if d <= RANGE_M]
    stream_ours = sorted(v for v in stream if v in ours)
    brake_ours = sorted({b['car'] for b in brakes if b['car']})
    detail = []
    for v in stream_ours:                              # where each of ours was when it first mattered
        t1 = first_seen[v]
        me, it = recs[t1], data['cars'].get(v, {}).get(t1)
        d = None if it is None else math.hypot(it['x'] - me['x'], it['y'] - me['y'])
        closer = None if d is None else sum(
            1 for o in ours if o not in (agent, v) and (x := data['cars'].get(o, {}).get(t1))
            and math.hypot(x['x'] - me['x'], x['y'] - me['y']) < d)
        detail.append(dict(car=v, origin='ramp' if v in ramp else 'mainline', first_t=t1, decisions=stream[v],
                           distance_m=None if d is None else round(d, 1),
                           rank=None if closer is None else closer + 1))
    out.update(waited_s=round(len(waits) * DT, 1), need_t=need, ours_in_range=len(in_range),
               nearest=in_range[:NEAREST], stream_ours=stream_ours,
               stream_background=sorted(v for v in stream if v not in ours),
               stream_decisions={v: n for v, n in sorted(stream.items())},
               stream_ours_in_nearest=[v for v in stream_ours if v in in_range[:NEAREST]],
               stream_ours_in_range=[v for v in stream_ours if v in in_range],
               stream_ours_detail=detail,
               stream_ours_mainline=[x['car'] for x in detail if x['origin'] == 'mainline'],
               braking_ours=brake_ours)
    return out


# --------------------------------------------------------------------------- B. passing

def passing_row(data, ours):
    """Every car that could still reach the pass point: when the left lane was refused, and by whose car."""
    out = {}
    for agent, ex in sorted(data['expert'].items()):
        checks = {t: e['early_pass'] for t, e in ex.items() if e.get('early_pass')}
        if not checks:
            continue
        recs = data['cars'][agent]
        changed = next((t for t in sorted(ex) if ex[t].get('reason') in ('passing_early', 'passing')), None)
        reachable = [t for t in sorted(checks) if checks[t].get('reachable') and (changed is None or t < changed)]
        by, cars = collections.Counter(), collections.Counter()
        refused = 0
        for t in reachable:
            p, r = checks[t], recs.get(t)
            if r is None or (p.get('mask') and p.get('safe')):
                continue
            refused += 1
            check = (r['checks'].get('left') or {}).get('checks') or {}
            blockers = set()
            front = r['front']['left']
            if front and ((check.get('front') or {}).get('permitted') is False
                          or (p.get('front_headroom') is not None and p['front_headroom'] < 0.)):
                blockers.add((who(front['id'], ours), front['id']))
            rear = check.get('rear')
            if rear and (rear['permitted'] is False
                         or (p.get('follower_response') is not None and p['follower_response'] < -PASS_SAFE_M_S2)):
                others = {o: data['cars'][o][t] for o in ours if o != agent and t in data['cars'].get(o, {})}
                match = rear_match(r, others, rear['current_gap_m'])
                blockers.add(('ours', match) if match else ('background', 'rear'))
            kinds = {k for k, _ in blockers}
            by['none identified' if not kinds else 'both' if len(kinds) > 1 else kinds.pop()] += 1
            for kind, vid in blockers:
                if kind == 'ours':
                    cars[vid] += 1
        out[agent] = dict(first_t=min(checks), reachable_s=round(len(reachable) * DT, 1), changed_t=changed,
                          refused_s=round(refused * DT, 1), refused_by={k: round(n * DT, 1) for k, n in by.items()},
                          ours_blocking_s={k: round(n * DT, 1) for k, n in sorted(cars.items())})
    return out


# --------------------------------------------------------------------------- C. following

def following(data, ours):
    """Decisions of every controlled car above 5 m/s by the car ahead in its lane."""
    out = dict(decisions=0, slow=0, free=0, ours=0, background=0,
               bins=dict(ours=collections.Counter(), background=collections.Counter()),
               gap_sum_s=dict(ours=0., background=0.), spare_m=0.)
    for recs in data['cars'].values():
        for r in recs.values():
            out['decisions'] += 1
            if r['v'] is None or r['v'] <= MOVING_M_S:
                out['slow'] += 1
                continue
            front = r['front']['own']
            h = front['bumper_gap_m'] / r['v'] if front else math.inf
            if h >= FOLLOW_S:
                out['free'] += 1
                continue
            kind = who(front['id'], ours)
            out[kind] += 1
            out['bins'][kind][gap_bin(h)] += 1
            out['gap_sum_s'][kind] += h
            if kind == 'ours':
                out['spare_m'] += max(0., front['bumper_gap_m'] - GAP_BINS[0] * r['v'])
    out['bins'] = {k: dict(v) for k, v in out['bins'].items()}
    return out


# --------------------------------------------------------------------------- one episode

def episode_result(job):
    below_normal()
    step, row, record, episode, failing = job
    data = read_episode(episode)
    ours = set(data['cars'])
    f = record['fields']
    out = dict(step=step, row=row, case=f['case'], seed=f['seed'], driver=f['driver'], key=record['key'],
               trace_sha=record.get('trace_sha'), controlled=len(ours),
               failed=None if failing is None else failing.get('failures'),
               failing_cars=sorted((failing or {}).get('cars') or {}))
    tasks = {e.get('task') for ex in data['expert'].values() for e in ex.values()} - {None}
    out['task'] = sorted(tasks)[0] if tasks else None
    ramp = sorted(a for a, recs in data['cars'].items() if recs[min(recs)]['kind'] == 'ramp')
    out['merge_cars'] = [merge_car(a, data, ours, set(ramp)) for a in ramp] if step in MERGE_STEPS else []
    out['passing'] = passing_row(data, ours) if step in PASSING_STEPS and out['task'] == 'passing' else None
    out['following'] = following(data, ours) if step in MERGE_STEPS else None
    return out


# --------------------------------------------------------------------------- summaries

def merge_summary(results):
    """By step and case: cars, how many waited, and whether one of ours was in the stream."""
    table = collections.OrderedDict()
    for e in results:
        if e['step'] not in MERGE_STEPS or not e['merge_cars']:
            continue
        s = table.setdefault((e['step'], e['case']), dict(
            step=e['step'], case=e['case'], rows=0, controlled=collections.Counter(), failed_rows=0, cars=0,
            failing_cars=0, waited=0, waited_ours=0, waited_mainline=0, slow=0, slow_ours=0, slow_mainline=0,
            failing_ours=0, failing_mainline=0, failing_waited=0, braked=0, braked_by_ours=0,
            yield_decisions=collections.Counter(), yield_last=collections.Counter(),
            lane_decisions=collections.Counter(), helpers=0, helpers_in_range=0, helpers_in_nearest=0,
            helper_distance_m=[], waited_s=[], below_5_s=[], merge_speed_ratio=[], ours_in_range=[],
            beside_cars=0, beside_wait_s=[], beside_short_first_m=[], beside_short_median_m=[],
            beside_helper_cost_s=[]))
        s['rows'] += 1
        s['controlled'][e['controlled']] += 1
        s['failed_rows'] += bool(e['failed'])
        for c in e['merge_cars']:
            failing = c['agent'] in e['failing_cars']
            reach = bool(c['stream_ours'] or c['braking_ours'])
            mainline = bool(c['stream_ours_mainline'])
            waited, slow = c['waited_s'] >= WAITED_S, c['below_5_s'] >= WAITED_S
            s['cars'] += 1
            s['failing_cars'] += failing
            s['waited'] += waited
            s['waited_ours'] += waited and reach
            s['waited_mainline'] += waited and mainline
            s['slow'] += slow
            s['slow_ours'] += slow and reach
            s['slow_mainline'] += slow and mainline
            s['failing_ours'] += failing and reach
            s['failing_mainline'] += failing and mainline
            s['failing_waited'] += failing and waited
            s['braked'] += bool(c['neighbor_brakes'])
            s['braked_by_ours'] += bool(c['braking_ours'])
            s['yield_decisions'].update(c['yield']['best_car_by_decision'])
            s['yield_last'].update(c['yield']['last_car_by_decision'])
            s['lane_decisions'].update(c['lane_change']['gap_cars_by_decision'])
            beside = c['lane_change'].get('beside_ours')
            if beside:
                s['beside_cars'] += 1
                s['beside_wait_s'].append(beside['wait_s'])
                s['beside_short_first_m'].append(beside['short_first_m'])
                s['beside_short_median_m'].append(beside['short_median_m'])
                speed = beside['rear_speed_first'] or beside['speed_first']
                s['beside_helper_cost_s'].append(beside['short_median_m'] / max(speed, 1.))
            for x in c['stream_ours_detail']:
                if x['origin'] != 'mainline' or x['distance_m'] is None:
                    continue
                s['helpers'] += 1
                s['helpers_in_range'] += x['distance_m'] <= RANGE_M
                s['helpers_in_nearest'] += x['distance_m'] <= RANGE_M and x['rank'] <= NEAREST
                s['helper_distance_m'].append(x['distance_m'])
            s['waited_s'].append(c['waited_s'])
            s['below_5_s'].append(c['below_5_s'])
            s['ours_in_range'].append(c['ours_in_range'])
            if c.get('merge_speed') is not None and c.get('merge_legal_speed'):
                s['merge_speed_ratio'].append(c['merge_speed'] / c['merge_legal_speed'])
    out = []
    for s in table.values():
        for k in ('controlled', 'yield_decisions', 'yield_last', 'lane_decisions'):
            s[k] = dict(s[k])
        for k in ('waited_s', 'below_5_s', 'merge_speed_ratio', 'ours_in_range', 'helper_distance_m',
                  'beside_wait_s', 'beside_short_first_m', 'beside_short_median_m', 'beside_helper_cost_s'):
            s[k] = quantiles(s[k])
        out.append(s)
    return out


def merge_cars_of_interest(results):
    """Every failing merge car, and every car that waited with one of ours in its stream, one line each."""
    out = []
    for e in results:
        for c in e['merge_cars']:
            failing = c['agent'] in e['failing_cars']
            if not (failing or ((c['stream_ours'] or c['braking_ours']) and c['waited_s'] >= WAITED_S)):
                continue
            out.append(dict(
                step=e['step'], row=e['row'], case=e['case'], controlled=e['controlled'], agent=c['agent'],
                failing=failing, waited_s=c['waited_s'], below_5_s=c['below_5_s'], yield_wait_s=c['yield']['wait_s'],
                lane_wait_s=c['lane_change']['wait_s'], merge_completed_t=c['merge_completed_t'],
                merge_speed=c.get('merge_speed'), stream_ours=c['stream_ours'],
                stream_ours_detail=c['stream_ours_detail'],
                stream_background=len(c['stream_background']),
                ours_decisions=sum(n for v, n in c['stream_decisions'].items() if v in c['stream_ours']),
                all_decisions=sum(c['stream_decisions'].values()), last_car=c['yield']['last_car_by_decision'],
                gap_cars=c['lane_change']['gap_cars_by_decision'],
                beside_ours=c['lane_change'].get('beside_ours'),
                brakes=[(b['t'], b['m_s2'], b['car'] or 'background') for b in c['neighbor_brakes']][:6],
                ours_in_range=c['ours_in_range'], accepted_rear=c['yield'].get('accepted_rear')))
    return out


def passing_summary(results):
    rows = []
    for e in results:
        if e['passing'] is None or e['controlled'] < 2:
            continue
        cars = e['passing']
        refused = collections.Counter()
        for c in cars.values():
            for k, v in c['refused_by'].items():
                refused[k] += v
        rows.append(dict(step=e['step'], row=e['row'], case=e['case'], controlled=e['controlled'],
                         failed=bool(e['failed'] and 'passing' in e['failed']), candidates=len(cars),
                         reachable_s=round(sum(c['reachable_s'] for c in cars.values()), 1),
                         refused_s={k: round(v, 1) for k, v in refused.items()},
                         changed=sorted(a for a, c in cars.items() if c['changed_t'] is not None),
                         ours_blocking_s={a: c['ours_blocking_s'] for a, c in cars.items() if c['ours_blocking_s']}))
    return rows


def following_summary(results):
    table = collections.OrderedDict()
    for e in results:
        f = e['following']
        if not f:
            continue
        s = table.setdefault(e['case'], dict(
            case=e['case'], rows=0, controlled=collections.Counter(), decisions=0, slow=0, free=0, ours=0,
            background=0, spare_m=0., bins=dict(ours=collections.Counter(), background=collections.Counter()),
            gap_sum_s=dict(ours=0., background=0.)))
        s['rows'] += 1
        s['controlled'][e['controlled']] += 1
        for k in ('decisions', 'slow', 'free', 'ours', 'background', 'spare_m'):
            s[k] += f[k]
        for kind in ('ours', 'background'):
            s['bins'][kind].update(f['bins'][kind])
            s['gap_sum_s'][kind] += f['gap_sum_s'][kind]
    out = []
    for s in table.values():
        moving = s['decisions'] - s['slow']
        out.append(dict(
            case=s['case'], rows=s['rows'], controlled=dict(s['controlled']),
            car_seconds=round(s['decisions'] * DT, 1), moving_s=round(moving * DT, 1),
            share_behind_ours=share(s['ours'], moving), share_behind_background=share(s['background'], moving),
            share_free=share(s['free'], moving),
            mean_gap_behind_ours_s=None if not s['ours'] else round(s['gap_sum_s']['ours'] / s['ours'], 2),
            mean_gap_behind_background_s=None if not s['background'] else round(
                s['gap_sum_s']['background'] / s['background'], 2),
            bins_behind_ours={k: round(v * DT, 1) for k, v in sorted(s['bins']['ours'].items())},
            bins_behind_background={k: round(v * DT, 1) for k, v in sorted(s['bins']['background'].items())},
            mean_spare_m_at_0p6_s=None if not s['ours'] else round(s['spare_m'] / s['ours'], 1)))
    return out


# --------------------------------------------------------------------------- run

def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(records, workers=8):
    records = Path(records)
    jobs, steps = [], {}
    for step, driver in STEPS:
        failing, counts = step_failing(records / step)
        rows = step_rows(records / step, driver)
        steps[step] = dict(driver=driver, rows_read=len(rows), results_sha256=digest(records / step / 'results.jsonl'),
                           report_sha256=digest(records / step / 'report.json'), **counts)
        jobs += [(step, row, record, str(episode), failing.get(row)) for row, record, episode in rows]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        results = list(pool.map(episode_result, jobs, chunksize=4))
    return steps, results


def main(argv=None):
    below_normal()
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--records', default=str(ROOT / BENCHMARK))
    parser.add_argument('--out', default=str(ROOT / OUT))
    parser.add_argument('--workers', type=int, default=8)
    args = parser.parse_args(argv)
    if not 1 <= args.workers <= 16:
        raise SystemExit('workers: 1 to 16 (the user\'s CPU limit)')
    steps, results = run(args.records, args.workers)
    summary = dict(schema=SCHEMA, label=LABEL, steps=steps,
                   settings=dict(range_m=RANGE_M, nearest=NEAREST, slow_m_s=SLOW_M_S, waited_s=WAITED_S,
                                 gate_brake_m_s2=GATE_BRAKE_M_S2, window_s=WINDOW_S, follow_s=FOLLOW_S,
                                 moving_m_s=MOVING_M_S, pass_safe_m_s2=PASS_SAFE_M_S2, match_m=MATCH_M),
                   code_sha256=digest(__file__), merges=merge_summary(results),
                   passing=passing_summary(results), following=following_summary(results))
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    with gzip.open(out / 'episodes.json.gz', 'wt', encoding='utf-8') as handle:
        json.dump(dict(schema=SCHEMA, label=LABEL, episodes=results), handle, sort_keys=True)
    with gzip.open(out / 'cars.json.gz', 'wt', encoding='utf-8') as handle:
        json.dump(dict(schema=SCHEMA, label=LABEL, cars=merge_cars_of_interest(results)), handle, sort_keys=True)
    (out / 'summary.json').write_text(json.dumps(summary, indent=1, sort_keys=True) + '\n', encoding='utf-8',
                                      newline='\n')
    return summary, results


if __name__ == '__main__':
    s, _ = main()
    print(json.dumps(s['steps'], indent=1))
    for line in s['merges']:
        print({k: v for k, v in line.items() if k not in ('waited_s', 'below_5_s', 'merge_speed_ratio',
                                                          'ours_in_range', 'controlled')})

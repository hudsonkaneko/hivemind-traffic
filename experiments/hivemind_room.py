"""Hive-mind plan v02, Phase 0: count the room for an early merge order (decision H-14).

The user, November 30, 2026: "Start Phase 0", in answer to "Should I start Phase 0 (decision H-14)? It means committed
analysis scripts and the 400 s of re-runs; no driver code." (documentation/hivemind-mappo-plan-v02.md).

Two parts.

**0a, from saved records (no simulation): `records`.** rule:hivemind-v05's saved decision records on this track's
validation and held-out rows (steps p2-06 and p4-01) are read again for:
- where the ramp cars are at their first record, and how long they have (the plan's "measured for this plan");
- on I-110, which of a merging car's acceleration terms is lowest before and on the lane that ends, and where its
  speed target comes from;
- before a ramp car's first ask (or the end of its junction plan if it never asks), what it was doing at each
  decision: `committed` (its own gap test says go), `not first in line` (a car of its own lane between it and its
  stop line), `waiting, no car of ours to ask` and `waiting for a car of ours, not asked`. In that order: the first
  that holds is the decision's class;
- each switch from go to wait, by cause, in this order: `a car ahead on the ramp` (a car of its own lane between it
  and its stop line at the switch), `committed while braking` (the commit began while the car's measured braking was
  1 m/s^2 or more), then by the car behind the gap the commit named: `the car behind is ours`, `the car behind is a
  human driver` or `no car behind`;
- for every ramp car, the samples of its graded merge window (experiments/v15_regrade.window, graded with the rules
  the fresh rows were reported with) that miss the speed match, by what the car was doing then: `not first in line`,
  `waiting` (first in line, its own test says wait), `committed`, or `past its junction plan`.

**0b, with positions (SUMO, charged to ledger phase `hivemind-5`): `count`.** Thirty validation rows are run once
more under `rule:hivemind-v05-probe`: rule:hivemind-v05 with a log and nothing else. `Probe` writes, at the first
decision and every 0.5 s after it, where every car is and how far each is from the merge point (room.jsonl in the
episode's folder). It reads what the driver already reads and writes one file; a row's trace must equal the trace
rule:hivemind-v05 saved for it in step p2-06, and `count` refuses a step where one differs.

The count, fixed here before any row was run (plan v02's exit rule for Phase 0):
- The merge point of a yield entry is the start of the lane the ramp car enters. Every car whose route reaches that
  lane is either in the ramp line (it arrives over the ramp's own last lane before the point) or in the stream.
- The ramp line is ordered by distance to the point. A car of ours plans to arrive at its run-up time from where it
  is (traffic/v15_rule_expert.run_up, what a v01 ask carries), and no sooner than 1.0 s (the ghost's headway) after
  the car ahead of it in the line. A human driver in the line is taken at its present speed.
- A stream car passes the point at its distance over its present speed (traffic/hivemind_group.passing_s). The car
  behind a ramp car's first-come place is the first stream car that passes later than the ramp car's planned arrival
  less the headway (traffic/hivemind_group.relevant).
- A ramp car **has room** when that car is one of ours, is not inside its own merge, and its own answer to an ask
  made at that moment would be to open the gap (traffic/hivemind_ghost.offer says REAR): gentle braking, at most
  1.0 m/s^2 and 0.5 m/s^2 with a human driver close behind, never below 5 m/s, opens the gap by the planned arrival.
  The answer is computed as the driver computes it (traffic/hivemind_driver.RuleExpert._offer), from the first
  logged decision.
- **The rule:** on the yield-ramp rows with 12 or 16 of the 16 cars ours, at least 4 in 10 of the ramp cars of ours
  that are second or later in their line have room. A car behind a human driver in its line does not have room (it
  plans as v05 does), and neither does a car with nobody behind its place (it needs no help).
- Reported beside it and not part of the rule: the first cars in each line; the same count with one place a helper
  (a ramp car whose helper is taken by the ramp car ahead tries the next place back, once); and the same count with
  the helper's limit at 1.5 m/s^2 (0.75 with a human driver close behind).
- I-110 (the lane end), reported and not part of the rule: for each car of ours at its first logged decision on the
  lane that ends, the car behind it in the lane it wants, and that car's answer to a lane-change ask
  (traffic/hivemind_driver.RuleExpert._beside_need's need).

Changed after step p0-01 ran and its first count was read (November 30, 2026). Neither change touches the rule's
count, which gave 19 of 36 before and after:
- `zipper` is new: one place a helper, strictly (see the function). The first count showed that two ramp cars often
  arrive in one gap of the stream, which the "once" version above does not follow through a whole line.
- The lane end is counted from the logged positions (`behind_on_lane`). The probe read the car behind from the
  environment's lane-change context, which has no such entry, so that column was empty in the first count.

Usage (with .venv-traffic's Python, from this worktree):
    python -m experiments.hivemind_room records             # 0a: writes documentation/evidence/hivemind-room/records.json
    python -m experiments.hivemind_room count p0-01         # 0b: after the step has run; writes room.json
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from traffic import hivemind_driver as H          # noqa: E402
from traffic import hivemind_ghost as G           # noqa: E402
from traffic import v15_rule_expert as v3         # noqa: E402
from traffic.hivemind_call import REAR            # noqa: E402

SCHEMA = 'hivemind_room_v01'
PARENT, PROBE = 'rule:hivemind-v05', 'rule:hivemind-v05-probe'
PARENT_STEP = 'p2-06'                 # the step that saved rule:hivemind-v05's traces of the validation rows
LOG = 'room.jsonl'
EVERY = 5                             # decisions between two logged ones (0.5 s); the first decision is logged
HEADWAY_S = G.SETTINGS['headway_s']
EVIDENCE = ROOT / 'documentation/evidence/hivemind-room'
THRESHOLD, RULE_SHARES = .4, (12, 16)
RECORD_STEPS = (('p2-06', 'hivemind-val', 60), ('p4-01', 'hivemind-held-out', 80))
FIRMER = dict(help_brake_m_s2=1.5, help_brake_human_behind_m_s2=.75)
BRAKING_M_S2 = 1.                     # "committed while braking": the measured braking when the commit began


def road(case):
    return 'pasadena' if 'pasadena' in case else 'adams' if 'adams' in case else 'i110'


# --------------------------------------------------------------------------- the probe (0b)

class Probe(H.RuleExpert):
    """rule:hivemind-v05 with a log. Every decision is the parent's: the log is written after the decision is made,
    from what the driver reads anyway (the simulator's state, the lane map, the car's own record)."""

    def _start(self):
        super()._start()
        self._probe_now = False

    def _begin_tick(self, env):
        fresh = self._tick_time is None or abs(self._tick_time - env.time) >= 1e-9
        super()._begin_tick(env)
        if fresh:
            self._probe_now = (self._tick - 1) % EVERY == 0
            if self._probe_now:
                self._write(env, self._snapshot(env))

    def decide(self, env, agent, ceiling):
        request, lane, record = super().decide(env, agent, ceiling)
        if self._probe_now and self.hive['calls']:
            self._write(env, self._note(env, agent, record))
        return request, lane, record

    @staticmethod
    def _write(env, entry):
        if getattr(env, 'directory', None) is not None:
            with open(Path(env.directory) / LOG, 'a', encoding='utf-8') as handle:
                handle.write(json.dumps(entry, separators=(',', ':')) + '\n')

    def _snapshot(self, env):
        """Every car, and each car's distance to every merge point one of our cars is yielding at."""
        from traffic.highway_flow_context import flow_context
        ours = set(env.agents)
        cars = {vid: [int(vid in ours), s['lane_id'], round(s['lane_position'], 2), round(s['speed'], 3),
                      round(s.get('length', 4.8), 2), round(s['x'], 2), round(s['y'], 2)]
                for vid, s in env.states.items()}
        lanes = []
        for agent in env.agents:
            if agent not in env.states:
                continue
            entry = flow_context(env.graph, env.states[agent], env.states)['entry']
            if entry.get('known') and entry.get('entry_active') and entry.get('target_lane') \
                    and entry['target_lane'] not in lanes:
                lanes.append(entry['target_lane'])
        points = {}
        for lane in lanes:
            reach = {}
            for vid, s in env.states.items():
                if not s.get('route'):
                    continue
                ahead = self._distances(env, vid)
                if lane not in ahead:
                    continue
                before = [(start, name) for name, start in ahead.items() if start < ahead[lane] - 1e-9]
                reach[vid] = [round(ahead[lane], 2), max(before)[1] if before else s['lane_id']]
            points[lane] = reach
        return dict(kind='tick', t=round(env.time, 3), cars=cars, points=points)

    def _note(self, env, agent, record):
        """One of our cars at a logged decision: its neighbours, and its plan if it is at a yield line."""
        state = env.states[agent]
        own = env._context(agent)['neighbors']['own']
        tracker = (getattr(env, 'merge_trackers', None) or {}).get(agent)
        flow = (getattr(env, 'flow_contexts', None) or {}).get(agent) or {}
        entry = dict(kind='car', t=round(env.time, 3), agent=agent, front=near(own.get('front')),
                     rear=near(own.get('rear')), merging=getattr(tracker, 'status', None) == 'pending',
                     mandatory=record.get('mandatory'), maneuver=bool(record.get('maneuver')))
        junction = record.get('junction')
        lane = (flow.get('entry') or {}).get('target_lane')
        to_point = self._distances(env, agent).get(lane) if junction is not None and lane else None
        if to_point is not None:
            cap = min(self._free_road(state), math.inf if record.get('curve') is None else record['curve'])
            eta, speed = v3.run_up(state['speed'], to_point, cap)
            entry['ramp'] = dict(lane=lane, to_point_m=round(to_point, 2), stop_line_m=junction['stop_line'],
                                 eta_s=round(eta, 3), entry_m_s=round(speed, 3), committed=junction['committed'],
                                 waited_for=junction['waited_for'])
        if record.get('mandatory'):
            side = 'left' if record['mandatory'] > 0 else 'right'
            beside = (flow.get('corridors') or {}).get(side) or {}
            entry['beside'] = dict(lane=beside.get('lane_id'), front=near(beside.get('front')),
                                   rear=near(beside.get('rear')))
        return entry


def near(neighbor):
    """[id, bumper gap, relative speed] of a neighbour in the environment's own context, or None."""
    if not neighbor or neighbor.get('bumper_gap_m') is None:
        return None
    return [neighbor.get('id'), round(neighbor['bumper_gap_m'], 2), round(neighbor.get('relative_speed_m_s', 0.), 3)]


# --------------------------------------------------------------------------- the count (0b, pure)

def read_log(path):
    """(ticks by time, our cars' notes by time and car) of one episode's room.jsonl."""
    ticks, notes = {}, {}
    with open(path, encoding='utf-8') as handle:
        for line in handle:
            entry = json.loads(line)
            if entry['kind'] == 'tick':
                ticks[entry['t']] = entry
            else:
                notes.setdefault(entry['t'], {})[entry['agent']] = entry
    return ticks, notes


def passing_s(to_point_m, speed):
    """traffic/hivemind_group.passing_s: None for a car that is all but stopped."""
    return None if speed < G.MOVING_M_S else to_point_m / speed


def helper(tick, notes, car, to_point_m):
    """What a car of ours would know of itself when asked (traffic/hivemind_driver.RuleExpert._offer's `me`)."""
    cars, note = tick['cars'], notes[car]
    speed = cars[car][3]
    me = dict(to_point_m=to_point_m, speed=speed, human_behind=False, followers=0)
    rear = note.get('rear')
    if rear:
        if rear[0] in cars and not cars[rear[0]][0]:
            me['human_behind'] = rear[1] / max(1., speed + rear[2]) < H.HIVE['human_close_s']
        me['followers'] = int(rear[1] / max(speed, 1.) < G.SETTINGS['follower_gap_s'])
    front = note.get('front')
    if front and front[0] in cars:
        ahead = to_point_m - front[1] - cars[front[0]][4]
        if ahead > 0.:
            me.update(leader=front[0], leader_passes_s=ahead / max(cars[front[0]][3], G.MOVING_M_S))
    return me


def answer(tick, notes, car, to_point_m, need, settings=None):
    """(class, the offer) of one car of ours for a need: 'room' when it would open the gap."""
    if notes[car].get('merging'):
        return 'refuses: own merge', None
    offer = G.offer(helper(tick, notes, car, to_point_m), need, dict(G.SETTINGS, **(settings or {})))
    return ('room' if offer['can'] == REAR else f'refuses: {offer.get("reason", offer["can"])}'), offer


def line_of(tick, notes, lane):
    """The ramp line and the stream of one merge point at one logged decision.

    Returns (line, stream): line [dict(car, ours, to_point_m, speed, length, eta_s, entry_m_s, behind_human)],
    nearest the point first, with first-come planned arrivals; stream [(passing time, car)] in passing order."""
    cars, points = tick['cars'], tick['points'][lane]
    planned = {a: n['ramp'] for a, n in notes.items() if n.get('ramp') and n['ramp']['lane'] == lane and a in points}
    if not planned:
        return [], []
    via = Counter(points[a][1] for a in planned).most_common(1)[0][0]
    line, last, human = [], None, False
    for distance, car in sorted((d, c) for c, (d, way) in points.items() if way == via):
        ours, speed = bool(cars[car][0]), cars[car][3]
        if car in planned:
            eta, entry = planned[car]['eta_s'], planned[car]['entry_m_s']
        else:
            eta, entry = distance / max(speed, G.MOVING_M_S), speed
        if last is not None:
            eta = max(eta, last + HEADWAY_S)
        line.append(dict(car=car, ours=ours, planned=car in planned, to_point_m=distance, speed=speed,
                         length=cars[car][4], eta_s=round(eta, 3), entry_m_s=entry, behind_human=human))
        last, human = eta, human or not ours
    stream = sorted((p, c) for c, (d, way) in points.items()
                    if way != via and (p := passing_s(d, cars[c][3])) is not None)
    return line, stream


def places(tick, notes, lane):
    """Every ramp car of ours with a plan at one merge point: its place in the line, the car behind its first-come
    place and that car's answer. See the module text for each class."""
    line, stream = line_of(tick, notes, lane)
    cars, points, out, taken = tick['cars'], tick['points'].get(lane, {}), [], set()
    for position, car in enumerate(line, start=1):
        if not (car['ours'] and car['planned']):
            continue
        need = dict(to_point_m=car['to_point_m'], speed=car['speed'], length=car['length'], eta_s=car['eta_s'],
                    entry_speed=car['entry_m_s'])
        behind = [c for p, c in stream if p >= car['eta_s'] - HEADWAY_S]
        row = dict(car=car['car'], position=position, to_point_m=car['to_point_m'], speed=car['speed'],
                   eta_s=car['eta_s'], behind=behind[0] if behind else None, brake_m_s2=None, shared=None)
        if car['behind_human']:
            row.update(room='behind a human driver in its line', firmer=None, one_each=None)
        elif not behind:
            row.update(room='nobody behind its place', firmer=None, one_each=None)
        elif not cars[behind[0]][0]:
            row.update(room='the car behind is a human driver', firmer=None, one_each=None)
        else:
            first = behind[0]
            row['room'], offer = answer(tick, notes, first, points[first][0], need)
            row['brake_m_s2'] = None if offer is None else offer.get('brake_m_s2')
            row['firmer'] = answer(tick, notes, first, points[first][0], need, FIRMER)[0]
            row['shared'] = first in taken
            row['one_each'] = row['room']
            if first in taken:                            # one place a helper: the next place back, once
                later = dict(need, eta_s=max(need['eta_s'], dict((c, p) for p, c in stream)[first] + HEADWAY_S))
                after = behind[1] if len(behind) > 1 else None
                if after is None:
                    row['one_each'] = 'nobody behind its place'
                elif not cars[after][0]:
                    row['one_each'] = 'the car behind is a human driver'
                else:
                    row['one_each'] = answer(tick, notes, after, points[after][0], later)[0]
                    after = after if row['one_each'] == 'room' else None
                first = after
            if row['one_each'] == 'room' and first is not None:
                taken.add(first)
        out.append(row)
    return out


def zipper(tick, notes, lane):
    """Added after the first count (November 30, 2026) and not part of the rule: one place a helper, strictly.

    The first count found most later ramp cars sharing the car behind their first-come place with the ramp car ahead
    of them (two ramp cars arrive in one gap of the stream). Here each ramp car of ours, in line order, takes the
    first car behind its place that no ramp car ahead of it has taken, and its arrival moves back behind every taken
    car it lets pass first. Returns {car: class}."""
    line, stream = line_of(tick, notes, lane)
    cars, points, taken, out = tick['cars'], tick['points'].get(lane, {}), set(), {}
    for car in line:
        if not (car['ours'] and car['planned']):
            continue
        if car['behind_human']:
            out[car['car']] = 'behind a human driver in its line'
            continue
        eta, result = car['eta_s'], 'nobody behind its place'
        for passes, other in stream:
            if passes < eta - HEADWAY_S:
                continue
            if other in taken:                            # it lets this car pass and enters behind it
                eta = max(eta, passes + HEADWAY_S)
                continue
            if not cars[other][0]:
                result = 'the car behind is a human driver'
            else:
                need = dict(to_point_m=car['to_point_m'], speed=car['speed'], length=car['length'], eta_s=eta,
                            entry_speed=car['entry_m_s'])
                result = answer(tick, notes, other, points[other][0], need)[0]
                if result == 'room':
                    taken.add(other)
            break
        out[car['car']] = result
    return out


def behind_on_lane(cars, car, lane):
    """[id, bumper gap] of the nearest car behind `car` on a lane of the same stretch of road (the same edge), from
    the logged lane positions (a SUMO lane position is the front bumper's). None if that lane holds no car behind it;
    a car still on the road before that stretch is not seen."""
    mine = cars[car]
    if lane is None or str(lane).rsplit('_', 1)[0] != str(mine[1]).rsplit('_', 1)[0]:
        return None
    back = [(mine[2] - other[2], vid) for vid, other in cars.items()
            if vid != car and other[1] == lane and other[2] <= mine[2]]
    if not back:
        return None
    apart, vid = min(back)
    return [vid, round(apart - mine[4], 2)]


def lane_end(tick, notes):
    """Every car of ours that must change lane at this logged decision: the car behind it in the lane it wants and
    that car's answer to a lane-change ask (the need of traffic/hivemind_driver.RuleExpert._beside_need).

    The car behind is found from the logged positions (`behind_on_lane`). The probe also logged the environment's
    own lane-change context, but that has no car-behind entry, so the first count's lane-end column was empty."""
    cars, out = tick['cars'], []
    for car, note in sorted(notes.items()):
        beside = note.get('beside')
        if not beside or note.get('maneuver'):
            continue
        speed, length = cars[car][3], cars[car][4]
        ahead = max(40., speed * H.HIVE['beside_ahead_s'])
        need = dict(mode='beside', to_point_m=ahead, speed=speed, length=length, eta_s=ahead / max(speed, 1.),
                    entry_speed=speed)
        rear = behind_on_lane(cars, car, beside.get('lane'))
        row = dict(car=car, speed=speed, behind=rear[0] if rear else None, gap_m=rear[1] if rear else None)
        if not rear:
            row['room'] = 'nobody behind on the same stretch of the lane it wants'
        elif rear[0] not in cars or not cars[rear[0]][0]:
            row['room'] = 'the car behind is a human driver'
        elif rear[0] not in notes:
            row['room'] = 'the car behind has no note'
        else:
            row['room'], offer = answer(tick, notes, rear[0], ahead + rear[1] + length, need)
            row['brake_m_s2'] = None if offer is None else offer.get('brake_m_s2')
        out.append(row)
    return out


def episode_room(path):
    """One episode: the yield-ramp places at the first logged decision, and each lane-end car at its first logged
    decision on the lane that ends."""
    ticks, notes = read_log(path)
    if not ticks:
        return dict(first_t=None, ramp=[], lane_end=[])
    first = min(ticks)
    ramp = []
    for lane in ticks[first]['points']:
        strict = zipper(ticks[first], notes.get(first, {}), lane)
        ramp += [dict(row, lane=lane, zipper=strict.get(row['car']))
                 for row in places(ticks[first], notes.get(first, {}), lane)]
    seen, ends = set(), []
    for t in sorted(ticks):
        for row in lane_end(ticks[t], notes.get(t, {})):
            if row['car'] not in seen:
                seen.add(row['car'])
                ends.append(dict(row, t=t))
    return dict(first_t=first, ramp=ramp, lane_end=ends)


def tally(rows, key='room'):
    return dict(Counter(r[key] for r in rows).most_common())


def rule(episodes):
    """Plan v02's exit rule on the counted episodes: [dict(road, share, ramp=[...])]."""
    later = [r for e in episodes if e['road'] != 'i110' and e['share'] in RULE_SHARES for r in e['ramp']
             if r['position'] >= 2]
    have = sum(r['room'] == 'room' for r in later)
    return dict(cars=len(later), with_room=have, share=round(have / len(later), 4) if later else None,
                threshold=THRESHOLD, passes=bool(later) and have / len(later) >= THRESHOLD,
                rows=sum(1 for e in episodes if e['road'] != 'i110' and e['share'] in RULE_SHARES))


def count(step):
    """Read a finished probe step, check every trace against the parent's, and count."""
    from experiments import hivemind_benchmark as B
    built = B._built_rows()
    out, parent_out = B.out_dir(step), B.out_dir(PARENT_STEP)
    records, parents = B._records(out), B._records(parent_out)
    episodes, mismatched = [], []
    for (driver, row_set, row), record in sorted(records.items(), key=lambda item: (item[0][1], item[0][2])):
        if driver != PROBE:
            continue
        parent = parents[(PARENT, row_set, row)]
        if record['trace_sha'] != parent['trace_sha']:
            mismatched.append(row)
            continue
        b = built[row_set][row]
        directory = Path(B._episode(out, record))
        logs = sorted(directory.glob(f'episode-*/{LOG}')) + sorted(directory.glob(LOG))
        if len(logs) != 1:
            raise FileNotFoundError(f'{directory}: expected one {LOG}, found {len(logs)}')
        episodes.append(dict(row_set=row_set, row=row, case=b['case']['id'], road=road(b['case']['id']),
                             share=b['controlled_count'], seed=b['seed'], trace_sha=record['trace_sha'],
                             **episode_room(logs[0])))
    if mismatched:
        raise ValueError(f'The probe changed rows {mismatched}: their traces differ from {PARENT}\'s in {PARENT_STEP}')
    yields = [e for e in episodes if e['road'] != 'i110']
    ramp = [dict(r, road=e['road'], share=e['share']) for e in yields for r in e['ramp']]
    later, first = [r for r in ramp if r['position'] >= 2], [r for r in ramp if r['position'] == 1]

    def by(rows, field):
        return {str(k): tally([r for r in rows if r[field] == k]) for k in sorted({r[field] for r in rows})}
    result = dict(schema=SCHEMA, step=step, parent=PARENT, parent_step=PARENT_STEP, episodes=len(episodes),
                  same_traces_as_parent=len(episodes), rule=rule(episodes),
                  second_and_later=dict(cars=len(later), room=tally(later), by_share=by(later, 'share'),
                                        by_road=by(later, 'road'), by_position=by(later, 'position'),
                                        one_place_a_helper=tally(later, 'one_each'),
                                        one_place_a_helper_strictly=tally(later, 'zipper'),
                                        strictly_by_share=by([dict(r, room=r['zipper']) for r in later], 'share'),
                                        firmer_limit=tally([r for r in later if r['firmer']], 'firmer'),
                                        shared_helper=sum(bool(r['shared']) for r in later)),
                  first_in_line=dict(cars=len(first), room=tally(first), by_share=by(first, 'share')),
                  seconds_to_arrival={str(p): quantiles([r['eta_s'] for r in ramp if r['position'] == p])
                                      for p in sorted({r['position'] for r in ramp})},
                  brake_with_room_m_s2=quantiles([r['brake_m_s2'] for r in later
                                                  if r['room'] == 'room' and r['brake_m_s2'] is not None]),
                  lane_end=dict(cars=sum(len(e['lane_end']) for e in episodes if e['road'] == 'i110'),
                                room=tally([r for e in episodes if e['road'] == 'i110' for r in e['lane_end']])),
                  rows=[dict(row=e['row'], case=e['case'], share=e['share'], seed=e['seed'], ramp=e['ramp'],
                             lane_end=e['lane_end']) for e in episodes])
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    (EVIDENCE / 'room.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    return result


def quantiles(values):
    """[10th percentile, median, 90th percentile, how many], or None."""
    values = sorted(v for v in values if v is not None)
    if not values:
        return None
    pick = lambda p: values[min(len(values) - 1, int(p * len(values)))]      # noqa: E731
    return [round(pick(.1), 2), round(statistics.median(values), 2), round(pick(.9), 2), len(values)]


# --------------------------------------------------------------------------- 0a: the saved records (pure pieces)

def queued(record):
    """A car of its own lane between this car and its stop line (traffic/hivemind_driver._stream_need's test)."""
    junction = record.get('junction')
    return bool(junction) and any(kind == 'own' and gap < junction['stop_line']
                                  for kind, _, gap in record.get('leaders') or [])


def before_asking(record, ours):
    """What a ramp car was doing at one decision before it asked. See the module text."""
    junction = record['junction']
    if junction['committed']:
        return 'committed'
    if queued(record):
        return 'not first in line'
    if any(car in ours for car in junction['waited_for']):
        return 'waiting for a car of ours, not asked'
    return 'waiting, no car of ours to ask'


def switches(records, ours):
    """Every switch from go to wait in one car's records, with its cause. See the module text."""
    out, began = [], None
    plan = [r for r in records if r.get('junction')]
    for before, after in zip(plan, plan[1:]):
        if before['junction']['committed'] and began is None:
            began = before
        if not before['junction']['committed']:
            began = None
        if before['junction']['committed'] and not after['junction']['committed']:
            rear = before['junction'].get('rear')
            if queued(after):
                cause = 'a car ahead on the ramp'
            elif began is not None and began.get('a', 0.) <= -BRAKING_M_S2:
                cause = 'committed while braking'
            elif rear is None:
                cause = 'no car behind'
            else:
                cause = 'the car behind is ours' if rear in ours else 'the car behind is a human driver'
            out.append(dict(t=after['t'], cause=cause, stop_line_m=after['junction']['stop_line'],
                            speed=after['v'], dilemma=bool(before['junction'].get('dilemma'))))
            began = None
    return out


def doing(record):
    """What a ramp car was doing at one graded sample."""
    junction = record.get('junction') if record else None
    if not junction:
        return 'past its junction plan'
    if junction['committed']:
        return 'committed'
    return 'not first in line' if queued(record) else 'waiting'


def _episode_records(job):
    """One saved episode, for `records` (runs in a worker process)."""
    from experiments import v15_regrade as GR
    from experiments import v16_regrade as G16
    directory, ours, name = Path(job['directory']), set(job['ours']), job['road']
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    by = {}
    with open(sorted(directory.glob('episode-*/expert.jsonl'))[0], encoding='utf-8') as handle:
        for line in handle:
            entry = json.loads(line)
            by.setdefault(entry['agent'], []).append(entry)
    asks = {}
    for event in (report.get('hivemind') or {}).get('events') or []:
        if event['event'] == 'ask':
            asks.setdefault(event['car'], event['t'])
    out = dict(row_set=job['row_set'], row=job['row'], road=name, share=job['share'], ramp=[], lane=[], misses=[])
    steps = None
    for agent, records in by.items():
        plan = [i for i, r in enumerate(records) if r.get('junction')]
        if name != 'i110' and plan:
            first, last = plan[0], plan[-1]
            travelled = sum(records[k]['v'] * (records[k + 1]['t'] - records[k]['t']) for k in range(first))
            asked = asks.get(agent)
            until = [records[i] for i in plan if asked is None or records[i]['t'] < asked - 1e-9]
            classes = Counter(before_asking(r, ours) for r in until)
            car = dict(agent=agent, failing=agent in job['failing'], asked_s=asked,
                       start_m=round(records[first]['junction']['stop_line'] + travelled, 2),
                       start_m_s=round(records[0]['v'], 2), first_plan_s=round(records[first]['t'] - records[0]['t'], 2),
                       plan_s=round(records[last]['t'] - records[first]['t'], 2),
                       before_asking={k: round(v * v3.DT, 1) for k, v in classes.items()},
                       switches=switches(records, ours))
            if steps is None:
                steps = G16.episode_steps(directory, report, G16.WIDE_WAIT_M_S)
            graded = steps.get(agent)
            window = GR.window(graded) if graded else None
            if window:
                band = GR.bands(graded, GR.RULES, first=window[0])
                at = {round(r['t'], 1): r for r in records}
                missed = Counter()
                for i in window:
                    if not GR.speed_match(graded[i], band[i]):
                        record = at.get(round(graded[i]['t'], 1)) or at.get(round(graded[i]['t'] - v3.DT, 1))
                        missed[doing(record)] += 1
                car.update(window=len(window), missed=dict(missed))
            out['ramp'].append(car)
        if name == 'i110':
            first = next((i for i, r in enumerate(records) if r.get('mandatory')), None)
            if first is None:
                continue
            change = next((i for i, r in enumerate(records) if i >= first and r.get('lane')
                           and r.get('reason') == 'mandatory'), len(records))
            for label, group in (('before', records[max(0, first - 60):first]), ('on', records[first:change])):
                tallies, sources = Counter(), Counter()
                for r in group:
                    terms = {k: v for k, v in (r.get('terms') or {}).items() if v is not None}
                    tallies[min(terms, key=terms.get) if terms else None] += 1
                    sources[r.get('source')] += 1
                out['lane'].append(dict(agent=agent, part=label, decisions=len(group), lowest=dict(tallies),
                                        source=dict(sources), targets=[r['target'] for r in group],
                                        speeds=[r['v'] for r in group]))
    return out


def records(steps=RECORD_STEPS, processes=8):
    """0a: read rule:hivemind-v05's saved records of the fresh rows again. No simulation."""
    from concurrent.futures import ProcessPoolExecutor
    from experiments import hivemind_benchmark as B
    from experiments import v15_runner as R
    built = B._built_rows()
    jobs = []
    for step, row_set, rows in steps:
        out = B.out_dir(step)
        saved = B._records(out)
        summary = R.read_results(B.EVIDENCE / step / 'rows.summary.json')
        for row in range(rows):
            b = built[row_set][row]
            jobs.append(dict(directory=str(B._episode(out, saved[(PARENT, row_set, row)])), row_set=row_set, row=row,
                             road=road(b['case']['id']), share=b['controlled_count'],
                             ours=[f'agent_{i}' for i in range(b['controlled_count'])],
                             failing=sorted(summary[f'{PARENT}|{row_set}|{row}'].get('failing_cars') or {})))
    if processes > 1:
        with ProcessPoolExecutor(max_workers=processes) as pool:
            episodes = list(pool.map(_episode_records, jobs, chunksize=2))
    else:
        episodes = [_episode_records(job) for job in jobs]
    result = summarize_records(episodes)
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    (EVIDENCE / 'records.json').write_text(json.dumps(result, indent=1), encoding='utf-8')
    return result


def summarize_records(episodes):
    def total(counters):
        out = Counter()
        for c in counters:
            out.update(c)
        return dict(out.most_common())
    result = dict(schema=SCHEMA, driver=PARENT, steps=[list(s) for s in RECORD_STEPS], episodes=len(episodes), sets={})
    for name in sorted({e['row_set'] for e in episodes}) + ['all']:
        chosen = [e for e in episodes if name in ('all', e['row_set'])]
        ramp = [dict(c, road=e['road'], share=e['share']) for e in chosen for c in e['ramp']]
        asked = [c for c in ramp if c['asked_s'] is not None]
        flips = [dict(s, failing=c['failing']) for c in ramp for s in c['switches']]
        lane = [part for e in chosen for part in e['lane']]
        entry = dict(
            rows=len(chosen), ramp_cars=len(ramp), failing=sum(c['failing'] for c in ramp),
            start_m=quantiles([c['start_m'] for c in ramp]), start_m_s=quantiles([c['start_m_s'] for c in ramp]),
            start_s=quantiles([c['start_m'] / max(c['start_m_s'], 1.) for c in ramp]),
            plan_from_first_record=sum(c['first_plan_s'] == 0. for c in ramp),
            plan_s={r: quantiles([c['plan_s'] for c in ramp if c['road'] == r]) for r in ('pasadena', 'adams')},
            asked=len(asked),
            before_asking_s=dict(cars_that_asked=total(c['before_asking'] for c in asked),
                                 cars_that_never_asked=total(c['before_asking'] for c in ramp if c['asked_s'] is None)),
            asked_after_s=quantiles([c['asked_s'] for c in asked]),
            asked_after_queueing=sum(c['before_asking'].get('not first in line', 0.) > 2. for c in asked),
            switches=dict(all=len(flips), cars=sum(bool(c['switches']) for c in ramp), by_cause=tally(flips, 'cause'),
                          of_failing_cars=tally([s for s in flips if s['failing']], 'cause')),
            missed_samples=dict(failing=total(c.get('missed', {}) for c in ramp if c['failing']),
                                passing=total(c.get('missed', {}) for c in ramp if not c['failing']),
                                window_samples=dict(failing=sum(c.get('window', 0) for c in ramp if c['failing']),
                                                    passing=sum(c.get('window', 0) for c in ramp if not c['failing']))),
            lane_end={part: dict(decisions=sum(p['decisions'] for p in lane if p['part'] == part),
                                 lowest_term=total(p['lowest'] for p in lane if p['part'] == part),
                                 target_source=total(p['source'] for p in lane if p['part'] == part),
                                 target_m_s=quantiles([t for p in lane if p['part'] == part for t in p['targets']]),
                                 speed_m_s=quantiles([v for p in lane if p['part'] == part for v in p['speeds']]))
                      for part in ('before', 'on')})
        result['sets'][name] = entry
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('records', 'count'))
    parser.add_argument('step', nargs='?')
    parser.add_argument('--processes', type=int, default=8)
    args = parser.parse_args(argv)
    if args.command == 'records':
        result = records(processes=args.processes)
        print(json.dumps(result, indent=1))
    else:
        if not args.step:
            parser.error('count needs the probe step')
        result = count(args.step)
        print(json.dumps({k: v for k, v in result.items() if k != 'rows'}, indent=1))


if __name__ == '__main__':
    main()

"""Early lane planning on SUMO's own driver (December 11, 2026): hivemind cars sort into the lanes their route needs
kilometres ahead, through roomy holes only, and share their lane needs so they take turns and make way for each other.

The port of traffic/lane_plan.py (the sandbox policy driver's layer; documentation/early-lane-planning-v01.md) to the
SUMO-base build (traffic/sumo_hive.py, documentation/sumo-base-plan-v01.md). Rules, no learning.

Why it is here. On the SUMO base, last-second gap requests did worse than plain SUMO (sumo_hive.IntentAhead's text:
a car that is slowed to be let in cannot be let into a faster lane). What a hivemind car has that a SUMO car lacks is
its route far ahead and its neighbours' routes, so the gain has to come upstream: be in the right lane long before a
gap is needed. SUMO's own driver starts a route lane change about 10 s of driving per lane before the lane ends
(20 s to the left; lcStrategic 1), and from there it slows down to find a gap.

Split of work with sumo_hive.IntentAhead (agreed with its thread): this module owns WHEN and INTO WHICH LANE a car
changes early; IntentAhead owns helpers reacting to intents (`EarlyLanesHelped` runs both: IntentAhead with its own
first-comfortable-hole change switched off, this planner making the changes). Lane choice only: no speed wish is ever
given here (wave smoothing owns speed).

What a car knows: `legs.lanes_ahead(car)` (SUMO's getBestLanes for its goal route): for every lane of its way, how
many lane changes that lane needs and how far it leads on (`ahead_m`, the deadline; SUMO measures it from the start
of the car's lane, so the car's position on the lane is taken off).

Each decision (`decide_s`), for every treated car with `late_s` of slack or more (with less, the change is SUMO's own
urgent lane changing, exactly as without this layer):

- **Turn-taking** (`lane_plan.assign`, the same pure rule in every car): the car and the hivemind cars it hears on
  its way within `near_m`, soonest deadline first, are each given one lane step toward their deadline's lanes;
  at most `cap` cars are given one lane, the rest hold for now. Only cars WITH a lane need broadcast (`lane_plan`
  messages on a traffic/hivemind_channel.Channel: 250 m, one step of delay, every `broadcast_s`, dropped after
  `max_age_s`), so the cap counts movers, not the cars already settled in a lane. (The policy-driver version counted
  both; at 600 cars and more every lane has `cap` cars within `near_m` and nobody would ever move.)
- **Make way** (`vacate`): a car with no need within `vacate_m`, in the lane that a car behind it with a sooner
  deadline is given, moves one lane away from it, only to a lane that needs no change of its own and leads on as far.
- **Roomy holes, by how long the move can wait** (`_room`): the time gap asked for on both sides of the hole is
  `roomy_s` with `relax_from_s` of slack or more and falls to `tight_s` (IntentAhead's comfortable hole) at
  `relax_to_s`; a faster follower or slower leader needs dv^2 / (2 x `closing_m_s2`) more. A move that can wait is
  made only when it costs neither car a speed change; a make-way move always asks `roomy_s`.
- **The move is SUMO's**: `changeLane` for one decision, with the car's lane-change mode set to 'respect gaps, no
  speed adaptation' (bits 8-9 = 11). SUMO still checks the gap; a request it refuses lapses and is counted. Asked
  for at `confirm` decisions in a row, at most once per `spacing_s` a car, never within `end_s` of its lane's end.
- **Hold** (`hold`): a car with a need within `look_m`, a car in a lane next to one that would give it a need
  within `hold_m`, and any car for `stay_s` after a move here keeps SUMO's speed-gain and keep-right lane changes
  off (lane-change mode bits 4-7), so SUMO does not drift it back out. Its route (strategic) lane changes, its
  cooperative ones and every safety check stay on.

Layers (experiments/goal_legs_run.py --driver sumo --behaviour traffic.sumo_lanes:<Class>):
    EarlyLanes         the planner, radio on
    EarlyLanesSolo     the planner, each car alone ("move toward my lanes early when it is roomy"): the radio-off arm
    EarlyLanesHelped   EarlyLanes + sumo_hive.IntentAhead's helpers (its own early change off)
    EarlyLanes1km / EarlyLanes3km / EarlyLanesNoVacate / EarlyLanesNoHold: horizon arms and ablations
Treated cars: `legs.treated`, else `env.hive_treated`, else `legs.hive`. Per-car settings are only set here.
Written beside the run's legs.csv every 30 s of traffic: early_lanes.json (`report()`).
"""
from __future__ import annotations

import collections
import json

from traffic.hivemind_channel import Channel
from traffic.lane_plan import assign

SCHEMA = 'early_lanes_sumo_v01'
DT = .1
CELL_M = 250.
SPEED_GAIN_KEEP_RIGHT_BITS = 0b11110000   # SUMO lane-change mode bits 4-7
TRACI_NO_SPEED_ADAPT = 0b1100000000       # bits 8-9 = 11: a requested change respects gaps and never changes speed
RIGHT, LEADERS = 1, 2                     # vehicle.getNeighbors mode bits

PLAN = dict(
    decide_s=.5,
    look_m=6000.,         # needs further off than this are not planned for yet
    late_s=8.,            # with less slack than this the change is SUMO's own (IntentAhead's late_s)
    change_s=3.,          # slack: time left at the car's speed, less this per change still needed
    floor_m_s=8.,         # ...with the speed taken as at least this
    # turn-taking and making way
    near_m=300.,          # cars on the same way within this are ordered together
    cap=3,                # at most this many of them given one lane at a time
    vacate=True,
    vacate_m=3000.,       # a car with no need within this may be asked to leave a lane for a sooner deadline behind it
    # the hole
    roomy_s=2.0,          # time gap either side for a move that can wait...
    tight_s=1.2,          # ...down to this for one that soon cannot
    relax_from_s=120.,    # slack at which the gap starts to fall from roomy_s...
    relax_to_s=45.,       # ...and at which it has reached tight_s
    min_m=5.,             # bumper room either side on top
    closing_m_s2=2.,      # dv^2 / (2 x this) more for a faster follower or a slower leader
    # the move
    move=True,            # False: the hold alone, no early lane change (the ablation that separates the two)
    confirm=2,            # asked for at this many decisions in a row
    spacing_s=15.,        # at most one move per car in this long
    end_s=1.5,            # not within this much driving (or end_m) of the lane's end: the request would carry over
    end_m=30.,
    made_s=5.,            # a requested move counts as refused by SUMO if the car is not in the lane after this long
    # the hold
    hold=True,
    hold_m=2000.,         # a settled car is held where the lane beside it would give it a need within this
    stay_s=10.,           # and every car this long after a move made here
    # radio
    broadcast_s=1.,
    max_age_s=2.,
)


def gap_s(slack, vacate=False, p=PLAN):
    """The time gap asked for either side of the hole: roomy while the move can wait, tighter as its slack runs out.
    A make-way move (`vacate`) and a move with no deadline (`slack` None) can always wait."""
    if vacate or slack is None or slack >= p['relax_from_s']:
        return p['roomy_s']
    if slack <= p['relax_to_s']:
        return p['tight_s']
    f = (slack - p['relax_to_s']) / (p['relax_from_s'] - p['relax_to_s'])
    return p['tight_s'] + f * (p['roomy_s'] - p['tight_s'])


def roomy(speed, front, rear, time_gap, p=PLAN):
    """Whether the hole takes a car at `speed`: `front` and `rear` are None or (bumper gap m, that car's speed)."""
    if front is not None:
        gap, vf = front
        if gap < p['min_m'] + time_gap * speed + max(0., speed - vf) ** 2 / (2. * p['closing_m_s2']):
            return False
    if rear is not None:
        gap, vr = rear
        if gap < p['min_m'] + time_gap * vr + max(0., vr - speed) ** 2 / (2. * p['closing_m_s2']):
            return False
    return True


def vacate_ok(here, there, look_m):
    """A make-way move costs the car nothing of its own: the lane it goes to needs no change and leads on as far
    (as far as the plan looks). `here`, `there`: lanes_ahead entries (changes, ahead_m)."""
    return there is not None and not there['changes'] and there['ahead_m'] >= min(here['ahead_m'], look_m) - 1.


def held(need, beside, staying, p=PLAN):
    """Whether SUMO's speed-gain and keep-right changes are off for a car: `need` (it has a lane need within the
    plan), `beside` (the ahead_m of the lanes next to it that need a change), `staying` (just moved)."""
    return staying or need or any(a < p['hold_m'] for a in beside)


class LanePlanner:
    """The planner. `tick()` after every SUMO step. `busy(car)`: cars another layer is acting on now (skipped)."""

    def __init__(self, env, legs, seed, shared=True, settings=None, busy=None):
        self.env, self.legs, self.seed, self.shared = env, legs, seed, shared
        self.p = dict(PLAN, **(settings or {}))
        self.v = env.conn.vehicle
        self.treated = frozenset(getattr(legs, 'treated', None) or getattr(env, 'hive_treated', None) or legs.hive)
        self.busy = busy or (lambda car: False)
        self.every = max(1, int(round(self.p['decide_s'] / DT)))
        self.steps = 0
        self.channel = Channel(seed=seed or 0)
        self.inbox = collections.defaultdict(dict)       # receiver -> sender -> message
        self.outbox = {}
        self.intents = {}                                # car -> dict(delta, changes, ahead_m, slack): what it needs
        self.stats = collections.Counter()
        self.moves = []                                  # every move made: t, car, step, vacate, deadline_m, slack_s
        self._base, self._pinned = {}, set()
        self._pending, self._asked, self._last_move, self._stay = {}, {}, {}, {}
        self._length = {}
        for car in sorted(self.treated):
            self._mode(car)

    # -- per-car SUMO settings ------------------------------------------------------------------------------------
    def _mode(self, car):
        base = self._base.get(car)
        if base is None:
            try:
                base = self._base[car] = self.v.getLaneChangeMode(car) | TRACI_NO_SPEED_ADAPT
                self.v.setLaneChangeMode(car, base)
            except Exception:
                return None
        return base

    def _pin(self, car, on):
        if on == (car in self._pinned):
            return
        base = self._mode(car)
        if base is None:
            return
        try:
            self.v.setLaneChangeMode(car, base & ~SPEED_GAIN_KEEP_RIGHT_BITS if on else base)
        except Exception:
            return
        (self._pinned.add if on else self._pinned.discard)(car)

    # -- radio ----------------------------------------------------------------------------------------------------
    def _radio(self, states):
        step = self.steps
        if self.inbox or self.channel.pending():
            positions = {c: (states[c]['x'], states[c]['y']) for c in self.treated if c in states}
            for receiver, messages in self.channel.deliver(step, positions).items():
                for m in messages:
                    self.inbox[receiver][m['sender']] = m
        if step % max(1, int(round(self.p['broadcast_s'] / DT))) or not self.outbox:
            return
        grid = collections.defaultdict(list)
        for c in self.treated:
            st = states.get(c)
            if st is not None:
                grid[(int(st['x'] // CELL_M), int(st['y'] // CELL_M))].append(c)
        for sender, message in sorted(self.outbox.items()):
            st = states.get(sender)
            if st is None:
                continue
            cx, cy = int(st['x'] // CELL_M), int(st['y'] // CELL_M)
            to = [b for i in (-1, 0, 1) for j in (-1, 0, 1) for b in grid.get((cx + i, cy + j), ())]
            self.channel.send(step, sender, message, to)
        self.outbox.clear()

    def _heard(self, car, now):
        box = self.inbox.get(car)
        if not box:
            return []
        out = []
        for sender in list(box):
            m = box[sender]
            age = now - m['t']
            if age > self.p['max_age_s']:
                del box[sender]
                continue
            out.append(dict(m, car=sender, pos_m=m['pos_m'] + m['speed'] * age,
                            deadline_m=m['deadline_m'] - m['speed'] * age))
        if len(out) > self.stats['heard_max']:
            self.stats['heard_max'] = len(out)
        return out

    # -- the hole -------------------------------------------------------------------------------------------------
    def _room(self, car, step, speed, time_gap, states):
        side = RIGHT if step < 0 else 0
        try:
            behind = self.v.getNeighbors(car, side)
            ahead = self.v.getNeighbors(car, side | LEADERS)
        except Exception:
            return False

        def nearest(found):
            if not found:
                return None
            other, gap = min(found, key=lambda x: x[1])
            o = states.get(other)
            return gap, (o['speed'] if o is not None else speed)
        return roomy(speed, nearest(ahead), nearest(behind), time_gap, self.p)

    def _lane_left_m(self, st):
        lane = st['lane_id']
        length = self._length.get(lane)
        if length is None:
            try:
                length = self._length[lane] = float(self.env.conn.lane.getLength(lane))
            except Exception:
                return 1e9
        return length - st['lane_position']

    # -- every decision -------------------------------------------------------------------------------------------
    def _decide(self, states):
        p, t, s = self.p, self.env.time, self.stats
        # moves asked for: made (SUMO takes about 3 s over a lane change here: the lane id changes when the car
        # crosses the line), or refused by SUMO's own gap check (not made within `made_s`)
        for car, (edge, index, step, vacate, deadline, slack, asked_t) in list(self._asked.items()):
            st = states.get(car)
            if st is None:
                del self._asked[car]
                continue
            at_edge, _, at = st['lane_id'].rpartition('_')
            if at_edge == edge and at == str(index):
                del self._asked[car]
                s['moves'] += 1
                s['vacate_moves'] += int(vacate)
                self._stay[car] = t + p['stay_s']
                if len(self.moves) < 50000:
                    self.moves.append(dict(t=round(t, 1), car=car, step=step, vacate=vacate,
                                           deadline_m=None if deadline is None else round(deadline),
                                           slack_s=None if slack is None else round(slack, 1)))
            elif t - asked_t > p['made_s']:
                del self._asked[car]
                s['not_made'] += 1
            elif at_edge != edge and not st['lane_id'].startswith(':'):
                del self._asked[car]
                s['left_way'] += 1                           # onto the next way before the line was crossed
        plans, self.intents = {}, {}
        for car in self.treated:
            st = states.get(car)
            if st is None:
                continue
            lane = st['lane_id']
            if lane.startswith(':'):
                continue
            edge, _, index = lane.rpartition('_')
            try:
                index = int(index)
                best = self.legs.lanes_ahead(car)
            except Exception:
                continue
            # getBestLanes measures how far a lane leads on from the START of the car's lane, not from the car
            # (two cars 1.2 km apart on one 4.3 km lane report the same length; found by the SUMO-base thread)
            at = st['lane_position']
            best = {i: dict(b, ahead_m=max(0., b['ahead_m'] - at)) for i, b in best.items()}
            here = best.get(index)
            if here is None:
                continue
            n = abs(int(here['changes']))
            if n and here['ahead_m'] > p['look_m']:
                n = 0
            side = (1 if here['changes'] > 0 else -1) if n else 0
            deadline = here['ahead_m'] if n else None
            slack = None if not n else deadline / max(st['speed'], p['floor_m_s']) - p['change_s'] * n
            me = dict(car=car, way=edge, index=index, pos_m=st['lane_position'], speed=st['speed'], deadline_m=deadline,
                      changes=n, side=side, t=t)
            plans[car] = (me, best, here, slack, st)
            if n:
                self.intents[car] = dict(delta=side, changes=n, ahead_m=deadline, slack=slack)
                if self.shared:
                    self.outbox[car] = dict(kind='lane_plan', **{k: v for k, v in me.items() if k != 'car'})
        s['decisions'] += len(plans)
        s['with_need'] += len(self.intents)
        order = sorted(plans, key=lambda c: (plans[c][3] if plans[c][3] is not None else 1e9, c))
        for car in order:
            me, best, here, slack, st = plans[car]
            index, n = me['index'], me['changes']
            staying = t < self._stay.get(car, -1.)
            if p['hold']:
                beside = [b['ahead_m'] for b in (best.get(index - 1), best.get(index + 1)) if b and b['changes']]
                self._pin(car, held(bool(n), beside, staying, p))
            if not p['move'] or staying or car in self._asked or self.busy(car):
                self._pending.pop(car, None)
                continue
            if n and slack <= p['late_s']:
                s['late'] += 1                               # SUMO's own urgent lane changing from here
                self._pending.pop(car, None)
                continue
            heard = self._heard(car, t) if self.shared else []
            step = assign(me, heard, p['cap'], p['near_m'], p['vacate_m'])
            if not step:
                if n and heard:
                    s['waited_turn'] += 1                    # its lane is given to cars with sooner deadlines for now
                self._pending.pop(car, None)
                continue
            vacate = not n or step != me['side']
            there = best.get(index + step)
            if there is None:
                self._pending.pop(car, None)
                continue
            if vacate:
                if not p['vacate'] or not vacate_ok(here, there, p['look_m']):
                    s['vacate_no_lane'] += 1
                    self._pending.pop(car, None)
                    continue
            elif abs(int(there['changes'])) >= n:
                self._pending.pop(car, None)
                continue
            s['wanted'] += 1
            last, count = self._pending.get(car, (None, 0))
            count = count + 1 if last == step else 1
            self._pending[car] = (step, count)
            if count < p['confirm']:
                continue
            if t - self._last_move.get(car, -1e9) < p['spacing_s']:
                s['spaced'] += 1
                continue
            if self._lane_left_m(st) < max(p['end_m'], p['end_s'] * st['speed']):
                s['lane_end'] += 1
                continue
            if not self._room(car, step, st['speed'], gap_s(slack, vacate, p), states):
                s['tight'] += 1                              # no roomy hole now: nobody slows for it, try again later
                continue
            try:
                self.v.changeLane(car, index + step, p['decide_s'] + DT)
            except Exception:
                continue
            s['requests'] += 1
            self._asked[car] = (me['way'], index + step, step, vacate, me['deadline_m'], slack, t)
            self._last_move[car] = t
            self._pending.pop(car, None)
        for car in [c for c in self._pinned if c not in plans and c not in states]:
            self._pinned.discard(car)

    def tick(self):
        states = self.env.states
        if self.shared:
            self._radio(states)
        if self.steps % self.every == 0:
            self._decide(states)
        self.steps += 1
        if self.steps % 300 == 0:
            self.write()

    # -- output ---------------------------------------------------------------------------------------------------
    def report(self):
        return dict(schema=SCHEMA, shared=self.shared, settings=self.p, treated=len(self.treated),
                    stats=dict(sorted(self.stats.items())), pinned_now=len(self._pinned),
                    channel=self.channel.report(), moves=self.moves)

    def write(self):
        out = getattr(self.legs, 'out', None)
        if out is not None:
            (out / 'early_lanes.json').write_text(json.dumps(self.report(), indent=1), encoding='utf-8')


class EarlyLanes:
    """Early lane planning alone on SUMO's driver, radio on."""
    name = 'early-lanes-sumo-v01'
    shared = True
    settings = None

    def __init__(self, env, legs, seed):
        self.plan = LanePlanner(env, legs, seed, shared=self.shared, settings=self.settings)
        env.lane_plan = self.plan

    def tick(self):
        self.plan.tick()


class EarlyLanesSolo(EarlyLanes):
    """Radio off: each car plans from its own route alone (no turn-taking, nobody makes way)."""
    name = 'early-lanes-sumo-v01-solo'
    shared = False


class EarlyLanesNoVacate(EarlyLanes):
    """Ablation: turn-taking only, nobody makes way."""
    name = 'early-lanes-sumo-v01-no-vacate'
    settings = dict(vacate=False)


class EarlyLanesNoHold(EarlyLanes):
    """Ablation: SUMO's speed-gain and keep-right lane changes stay on."""
    name = 'early-lanes-sumo-v01-no-hold'
    settings = dict(hold=False)


class EarlyLanesSoloNoHold(EarlyLanesSolo):
    name = 'early-lanes-sumo-v01-solo-no-hold'
    settings = dict(hold=False)


class EarlyLanesNoCap(EarlyLanes):
    """Ablation: cars make way, nobody waits a turn."""
    name = 'early-lanes-sumo-v01-no-cap'
    settings = dict(cap=10 ** 6)


class EarlyLanesHoldOnly(EarlyLanesSolo):
    """Ablation: no early lane change at all; only SUMO's speed-gain and keep-right changes are off for a car with
    a lane need within the plan or beside a lane that would give it one. Shows how much of the planner's effect is
    moving early and how much is not drifting out of the lane."""
    name = 'early-lanes-sumo-v01-hold-only'
    settings = dict(move=False)


class EarlyLanesSolo1km(EarlyLanesSolo):
    name = 'early-lanes-sumo-v01-solo-1km'
    settings = dict(look_m=1000., hold_m=1000.)


class EarlyLanesSolo3km(EarlyLanesSolo):
    name = 'early-lanes-sumo-v01-solo-3km'
    settings = dict(look_m=3000.)


class EarlyLanes1km(EarlyLanes):
    """A short horizon: needs are planned for from 1 km (Subraveti et al. 2021, from the research thread's report:
    lane-assignment gains stopped growing once the control zone passed about 1 km)."""
    name = 'early-lanes-sumo-v01-1km'
    settings = dict(look_m=1000., vacate_m=1000., hold_m=1000.)


class EarlyLanes3km(EarlyLanes):
    name = 'early-lanes-sumo-v01-3km'
    settings = dict(look_m=3000.)


from traffic.sumo_hive import IntentAhead, IntentAheadSilent     # noqa: E402


class EarlyLanesHelped(IntentAhead):
    """The planner makes the early lane changes; IntentAhead's helpers (the would-be new follower drifting back
    when the hole is short behind) act on the intents as they do without it."""
    name = 'early-lanes-sumo-v01+intent-ahead-helpers'

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, dict(settings or {}, early=False))
        self.plan = LanePlanner(env, legs, seed, shared=True, busy=lambda car: car in self.helping)
        env.lane_plan = self.plan

    def tick(self):
        super().tick()
        self.plan.tick()


# ----------------------------------------------------------------------------- the simple rule, with a density gate
# documentation/early-lane-planning-sumo-v01.md: IntentAhead's rule (change lane at the first comfortable hole, then
# keep the lane `pin_s`: SUMO's speed-gain and keep-right changes off) beat the planner above in light traffic, and
# in dense traffic keeping cars in their lane raised missed splits (104 to 174 with the planner's long hold, 117
# with the 40 s pin, 105 with none). These arms separate the early change from the pin and gate the pin on what
# the car itself senses.
class EarlyChange(IntentAheadSilent):
    """IntentAhead's early lane change alone (no helpers), pin as IntentAhead has it."""
    name = 'early-change-pin'
    pin_s = None           # None: IntentAhead's own (40 s)

    def __init__(self, env, legs, seed, settings=None):
        extra = {} if self.pin_s is None else dict(pin_s=self.pin_s)
        super().__init__(env, legs, seed, dict(settings or {}, **extra))


class EarlyChangeNoPin(EarlyChange):
    """The early change with no pin: SUMO's speed-gain and keep-right changes are never switched off.
    `from_s`: the early change starts only with this much slack or less (None: as soon as the need is seen).
    Changing as early as possible puts cars in the exit lane kilometres ahead, behind slower traffic."""
    name = 'early-change-no-pin'
    from_s = None

    def _early(self, car, w, states):
        if self.from_s is not None and w['slack'] > self.from_s:
            self.counts['early_too_soon'] += 1
            return
        try:
            self.v.changeLaneRelative(car, w['delta'], self.a['decide_s'] + DT)
        except Exception:
            return
        self.counts['early_requests'] += 1


class EarlyChangeGated(EarlyChange):
    """The early change, pinned only while the car itself is in freely moving traffic.

    The gate uses nothing but the car's own speedometer and the speed limit of its lane: `flow` is its speed over
    its allowed speed, smoothed over `smooth_s`. With `flow` at `free` or more an early change is pinned as in
    IntentAhead; below it the change is made without a pin, and a pin already on is dropped. One rule for every
    car count and share: the layer never sees how many cars the run has. `free` was chosen on tuning seeds and
    frozen before the validation seeds (the write-up says which)."""
    name = 'early-change-gated'
    free = .8
    smooth_s = 10.

    def __init__(self, env, legs, seed, settings=None):
        super().__init__(env, legs, seed, settings)
        self.flow = {}

    def _decide(self, states):
        k = min(1., self.a['decide_s'] / self.smooth_s)
        for car in self.hive:
            st = states.get(car)
            if st is None:
                continue
            now = min(1., st['speed'] / max(st['allowed_speed'], 1.))
            last = self.flow.get(car)
            self.flow[car] = now if last is None else last + k * (now - last)
        super()._decide(states)
        for car in [c for c in self.pinned if self.flow.get(c, 1.) < self.free]:
            self.pinned.pop(car)
            self._pin(car, False)
            self.counts['pins_dropped_slow'] += 1

    def _early(self, car, w, states):
        if self.flow.get(car, 1.) >= self.free:
            super()._early(car, w, states)
            self.counts['early_pinned'] += 1
            return
        try:
            self.v.changeLaneRelative(car, w['delta'], self.a['decide_s'] + DT)
        except Exception:
            return
        self.counts['early_requests'] += 1
        self.counts['early_unpinned_slow'] += 1


class EarlyChangeGated60(EarlyChangeGated):
    name = 'early-change-gated-0.6'
    free = .6


class EarlyChangeGated90(EarlyChangeGated):
    name = 'early-change-gated-0.9'
    free = .9


class EarlyChangeFrom60(EarlyChangeNoPin):
    name = 'early-change-no-pin-from-60s'
    from_s = 60.


class EarlyChangeFrom30(EarlyChangeNoPin):
    name = 'early-change-no-pin-from-30s'
    from_s = 30.

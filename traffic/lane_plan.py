"""Early lane planning v01: hivemind cars sort into their exit lanes kilometres ahead, using free gaps only, and share
their next deadlines so they do not all crowd one lane at once. Rules, no learning. Design: the Claude Doc "Early lane
planning v01: design and test plan" (documentation/early-lane-planning-v01.md).

A lane-command layer in front of the route layer (traffic/route_guard.py). Two phases toward each deadline (the end
of the way by which a car's next route lane changes must be made):

- **Commit**: inside the route layer's window (route_guard.start_m: 1.5 km + 0.5 km a change). The route layer and the
  cooperation layer (traffic/intent_coop.py) act exactly as without this module.
- **Settle**: the deadline is beyond that window, within LOOK_M (6 km). The car is given a lane (`_assign`) and asks
  for it through the plain lane command, ONLY when the environment's lane-change mask already allows the change: it
  never eases, holds or pulls for it, so it cannot make anyone brake. It never takes a lane that raises its lane
  changes over the 6 km ahead, nor over the route layer's 3 km. A driver's own change that would raise them over the
  6 km is cancelled (the route layer does the same within 2.5 km).

Who is in which lane (`_assign`, every decision, the same rule in every car): the car and the hivemind cars it hears
on its way within NEAR_M, soonest deadline first. Walking that order, each car is given the lane one step toward its
deadline's lanes, unless CAP cars are already given that lane: then it holds its lane for now. A car with no deadline
within VACATE_M, in the lane that a car with a sooner deadline behind it is given, is given a lane away from it.

What is heard (`shared`): each hivemind car sends a `lane_plan` message every BROADCAST_S on a
traffic/hivemind_channel.Channel (250 m, one step of delay); a message older than MAX_AGE_S is dropped. Regular (SUMO)
cars send and hear nothing. `solo`: the car hears nothing and the rule has the car alone: "move toward my exit side
early when it is free". The sweep's radio-off flag (`env.hive_radio_off`) makes `shared` behave as `solo`.

Driver hooks (experiments/goal_legs_run.py `--driver-hook`, experiments/share_sweep.py arms):
    traffic.lane_plan:install_shared   cooperation's hook (traffic/intent_coop.install) with this layer, radio on
    traffic.lane_plan:install_solo     the same, the layer hearing nothing
"""
from __future__ import annotations

import collections
import math

from traffic import route_guard as rg
from traffic.hivemind_channel import Channel

SCHEMA = 'lane_plan_v01'
LOOK_M = 6000.        # how far ahead the settle phase plans
NEAR_M = 300.         # cars on the same way within this are ordered together
CAP = 3               # at most this many cars given one lane within NEAR_M
VACATE_M = 3000.      # a car with no deadline within this may be asked to vacate a lane for one with a sooner deadline
CONFIRM = 2           # a settle move is made only when asked for at this many decisions in a row
SPACING_S = 15.       # and at most once per this many seconds per car
FRONT_S = 2.5         # a settle move is taken only with this much time gap to the new leader...
FRONT_MIN_M = 20.
SLOWER_M_S = 1.       # ...and that leader no more than this slower (else FRONT_SLOW_S of gap),
FRONT_SLOW_S = 4.
REAR_S = 2.           # and this much to the new follower at its speed (the environment's mask asks 1.5 s):
REAR_MIN_M = 15.      # a move that can wait is made only when it costs neither car a sharp speed change
EASE_IN_S = 6.        # for this long after a settle move the car's acceleration request may rise only...
RISE_M_S3 = 3.        # ...this fast (it may always fall: this never adds braking)
BROADCAST_S = 1.
MAX_AGE_S = 2.
DT = .1
CELL_M = 250.


class FarLanes(rg.RouteLanes):
    """The route layer's lane costs over a longer look-ahead."""

    def __init__(self, graph, keep, look_m=LOOK_M):
        super().__init__(graph, keep)
        self.look_m = look_m

    def horizon(self, ways, ahead_m):
        out, run = [], -ahead_m
        for way in ways:
            out.append(way)
            run += self.length(way)
            if run > self.look_m and len(out) >= 2:
                break
        return tuple(out)


def comfortable(speed, beside):
    """True when a settle move into the lane described by `beside` (the environment's neighbours there: 'front',
    'rear', each None or with bumper_gap_m and relative_speed_m_s, other minus own) leaves room to spare: the
    first version, with the mask's 1.5 s alone, had about four times the jerk of the route layer's changes on two
    seeds of the ramp scene, which match speed before they move."""
    front, rear = (beside or {}).get('front'), (beside or {}).get('rear')
    if front:
        gap, rel = front['bumper_gap_m'], front['relative_speed_m_s']
        need = (FRONT_S if rel >= -SLOWER_M_S else FRONT_SLOW_S) * speed
        if gap < max(FRONT_MIN_M, need):
            return False
    if rear:
        follower = max(0., speed + rear['relative_speed_m_s'])
        if rear['bumper_gap_m'] < max(REAR_MIN_M, REAR_S * follower):
            return False
    return True


def assign(me, heard, cap=CAP, near_m=NEAR_M, vacate_m=VACATE_M):
    """The lane step (-1, 0, +1) the rule gives car `me` among `heard` (both dicts: car, way, index, pos_m,
    deadline_m (None: no deadline within the plan), changes, side). Pure: the same inputs give the same answer, in
    any order. Only cars on `me`'s way within near_m count."""
    group = [me] + [h for h in heard if h['car'] != me['car'] and h['way'] == me['way']
                    and abs(h['pos_m'] - me['pos_m']) <= near_m]

    def key(c):
        if c['changes'] and c['deadline_m'] is not None:
            return (0, c['deadline_m'], c['deadline_m'] / c['changes'], str(c['car']))
        return (1, 0., 0., str(c['car']))

    given = collections.Counter()
    step = 0
    for c in sorted(group, key=key):
        want = c['index'] + (c['side'] if c['changes'] else 0)
        if want != c['index'] and given[want] >= cap:
            want = c['index']                        # that lane is full of sooner exits: hold one lane short for now
        given[want] += 1
        if c is me:
            step = want - c['index']
    if step or (me['changes'] and me['deadline_m'] is not None and me['deadline_m'] <= vacate_m):
        return step
    # vacate: a car with a sooner deadline behind, given my lane
    for c in group:
        if c is me or not c['changes'] or c['deadline_m'] is None or c['deadline_m'] > vacate_m:
            continue
        if c['pos_m'] < me['pos_m'] and c['index'] + c['side'] == me['index']:
            return -c['side'] if c['side'] else 0
    return 0


class LanePlanGuard(rg.RouteGuard):
    """The route layer with the settle phase in front of it. Same calls as RouteGuard."""

    def __init__(self, route_lanes, far_lanes, plan=None, shared=True, seed=0):
        super().__init__(route_lanes, plan)
        self.far, self.shared = far_lanes, shared
        self.stats.update(settle_decisions=0, settle_wanted=0, settle_moves=0, settle_refused=0, settle_spaced=0,
                          settle_claimed=0, settle_tight=0, eased_in=0, vacate_moves=0, far_vetoed=0, capped=0, heard_max=0)
        self.channel = Channel(seed=seed)
        self.inbox = collections.defaultdict(dict)     # receiver -> sender -> message
        self.outbox = {}                               # sender -> its latest message (sent every BROADCAST_S)
        self._step = None
        self._pending = {}                             # car -> (step asked for, decisions in a row)
        self._last_move = {}
        self._last_request = {}
        self.moves = []                                # every settle move: time, car, step, new follower's id

    # radio ---------------------------------------------------------------------------------------------------------
    def _radio_on(self, env):
        return self.shared and not getattr(env, 'hive_radio_off', False)

    def _radio(self, env):
        step = int(round(env.time / DT))
        if step == self._step:
            return
        self._step = step
        if not self._radio_on(env):
            return
        states = env.states
        cars = [a for a in env.agents if a in states]
        positions = {a: (states[a]['x'], states[a]['y']) for a in cars}
        for receiver, messages in self.channel.deliver(step, positions).items():
            for m in messages:
                self.inbox[receiver][m['sender']] = m
        every = int(round(BROADCAST_S / DT))
        if step % every:
            return
        grid = collections.defaultdict(list)
        for a, (x, y) in positions.items():
            grid[(int(x // CELL_M), int(y // CELL_M))].append(a)
        for sender, message in sorted(self.outbox.items()):
            if sender not in positions:
                continue
            x, y = positions[sender]
            cx, cy = int(x // CELL_M), int(y // CELL_M)
            to = [b for i in (-1, 0, 1) for j in (-1, 0, 1) for b in grid.get((cx + i, cy + j), ())]
            self.channel.send(step, sender, message, to)
        self.outbox.clear()

    def _heard(self, env, agent):
        box = self.inbox.get(agent)
        if not box:
            return []
        now, out = env.time, []
        for sender in list(box):
            m = box[sender]
            age = now - m['t']
            if age > MAX_AGE_S:
                del box[sender]
                continue
            d = m['deadline_m']
            out.append(dict(m, car=sender, pos_m=m['pos_m'] + m['speed'] * age,
                            deadline_m=None if d is None else d - m['speed'] * age))
        self.stats['heard_max'] = max(self.stats['heard_max'], len(out))
        return out

    # the settle phase ----------------------------------------------------------------------------------------------
    def _beside_total(self, lanes, env, lane_id, position, ahead, delta):
        target, known = env.graph.adjacent(lane_id, delta)
        if not known or target is None or env.graph.lanes[target]['internal']:
            return None
        return lanes.total(target, min(position, env.graph.lanes[target]['length']), ahead)

    def _worth(self, env, lane_id, position, ahead, step, far, far_now):
        """Whether a settle move one lane `step` is worth making. Toward the deadline: only when it lowers the lane
        changes over the 6 km ahead (it is one of them). Any other move (a vacate): only when it costs no more
        changes and brings no deadline nearer. Never when it raises the changes over the route layer's 3 km.
        A move at equal cost toward the deadline gains nothing, so it is not made (a safeguard; no run has shown such
        a case doing harm).
        """
        target, known = env.graph.adjacent(lane_id, step)
        if not known or target is None or env.graph.lanes[target]['internal']:
            return False
        at = min(position, env.graph.lanes[target]['length'])
        if self.lanes.total(target, at, ahead) > self.lanes.total(lane_id, position, ahead):
            return False
        there = self.far.total(target, at, ahead)
        if there < far_now:
            return True
        if there > far_now or (far['changes'] and step == far['side']):
            return False
        then = self.far.need(target, at, ahead)
        if then is None:
            return False
        if not then['changes']:
            return True
        return bool(far['changes']) and then['changes'] <= far['changes'] and then['distance_m'] >= far['distance_m']

    def lane(self, env, agent, requested):
        self._radio(env)
        result = super().lane(env, agent, requested)
        state = env.states.get(agent)
        near = self._need
        if state is None or agent in env.maneuvers or env.graph.lanes[state['lane_id']]['internal']:
            return result
        if near is None:
            return result                                    # no plan from here (RouteGuard.why says why)
        if near['changes'] and near['distance_m'] < rg.start_m(near['changes']):
            self._pending.pop(agent, None)
            return result                                    # commit phase: the route layer's
        ahead = self.plan(env, agent, state)
        lane_id, position = state['lane_id'], state['lane_position']
        far = self.far.need(lane_id, position, ahead)
        if far is None:
            return result
        lane = env.graph.lanes[lane_id]
        deadline = far['distance_m'] if far['changes'] else None
        me = dict(car=agent, way=lane['edge'], index=lane['index'], pos_m=position, speed=state['speed'],
                  deadline_m=deadline, changes=far['changes'], side=far['side'], t=env.time)
        if self._radio_on(env):
            self.outbox[agent] = dict(kind='lane_plan', **{k: v for k, v in me.items() if k != 'car'})
        self.stats['settle_decisions'] += 1
        # a driver's own change that adds lane changes over the long look-ahead is cancelled
        far_now = self.far.total(lane_id, position, ahead)
        if result:
            there = self._beside_total(self.far, env, lane_id, position, ahead, result)
            if there is not None and there > far_now:
                self.stats['far_vetoed'] += 1
                result = 0
        heard = self._heard(env, agent) if self._radio_on(env) else []
        step = assign(me, heard)
        if not step:
            self._pending.pop(agent, None)
            if far['changes'] and heard and far['side']:
                self.stats['capped'] += int(assign(me, []) != 0)
            return result
        if not self._worth(env, lane_id, position, ahead, step, far, far_now):
            self._pending.pop(agent, None)
            return result
        self.stats['settle_wanted'] += 1
        last, n = self._pending.get(agent, (None, 0))
        n = n + 1 if last == step else 1
        self._pending[agent] = (step, n)
        if n < CONFIRM:
            return result
        if env.time - self._last_move.get(agent, -1e9) < SPACING_S:
            self.stats['settle_spaced'] += 1
            return result
        context = env._context(agent)
        if not env._mask(agent, context)[step + 1]:
            self.stats['settle_refused'] += 1                # no free gap now: no easing, no pulling, try again later
            return result
        beside = (context.get('neighbors') or {}).get('left' if step > 0 else 'right')
        if not comfortable(state['speed'], beside):
            self.stats['settle_tight'] += 1                  # free by the 1.5 s rule, but not with room to spare
            return result
        if not self._claim(env, agent, state, step):
            self.stats['settle_claimed'] += 1
            return result
        self._last_move[agent] = env.time
        self.moves.append(dict(t=round(env.time, 1), car=agent, step=step, vacate=not far['changes'] or far['side'] != step,
                               follower=((beside or {}).get('rear') or {}).get('id'),
                               leader=((beside or {}).get('front') or {}).get('id'),
                               deadline_m=None if deadline is None else round(deadline)))
        self._pending.pop(agent, None)
        self.stats['settle_moves'] += 1
        self.stats['vacate_moves'] += int(not far['changes'] or far['side'] != step)
        return step

    def apply(self, env, agent, lane, request, ceiling):
        """The route layer's apply, then the ease-in: after a settle move the rule driver, now in a freer lane, asked
        for full acceleration at once (0 to +2 m/s^2 in one step, jerk 20 m/s^3); in the ramp scene that made the
        planner's jerk 2.5 times the route layer's (6 seeds). For EASE_IN_S after the move a rise in the request is
        limited to RISE_M_S3; a fall is never limited."""
        lane, request, note = super().apply(env, agent, lane, request, ceiling)
        last = self._last_request.get(agent)
        if last is not None and env.time - self._last_move.get(agent, -1e9) <= EASE_IN_S:
            top = last + RISE_M_S3 * DT
            if request > top:
                request = top
                self.stats['eased_in'] += 1
        self._last_request[agent] = request
        return lane, request, note

    def report(self):
        return dict(schema=SCHEMA, shared=self.shared, look_m=self.far.look_m, cap=CAP, near_m=NEAR_M,
                    stats=dict(self.stats), channel=self.channel.report(), moves=self.moves)


def _install(box, shared):
    from traffic import intent_coop
    intent_coop.install(box)                       # route layer + cooperation bound (cooperation acts only with its
    old = box.route_guard                          # behaviour layer, as before)
    keep = set(box.manifest['circulating_edges'])
    guard = LanePlanGuard(old.lanes, FarLanes(box.env.graph, keep), plan=old.plan, shared=shared,
                          seed=getattr(box, 'seed', 0) or 0)
    teacher = box.driver.__dict__['driver']         # CoopDriver -> RouteTeacher
    teacher.__dict__['guard'] = guard
    box.route_guard = box.env.intent_route_guard = guard
    box.env.lane_plan = guard
    return box.driver


def install_shared(box):
    return _install(box, True)


def install_solo(box):
    return _install(box, False)

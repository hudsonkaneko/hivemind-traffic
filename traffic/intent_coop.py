"""Intent cooperation v01: hivemind cars that need a lane change for their goal ask, and hivemind cars beside the
gap they need make room (December 11, 2026). Rules only; nothing is learned.

The user (project chat, December 10 to 11): cars that are in the wrong lane with their exit near "would be able to
chart an optimal path to the exit then the other surrounding cars would be able to see that path and try to help
make space", by "speeding up to make space behind or slowing to make space in front"; "it shouldnt be like
everything changes at once"; cars "form a sort of priority queue based on importance". And on December 11: "deadline
is tomorrow. rl isn't necessary but hivemind cooperation is". Plan: the Claude Doc "Hivemind intent negotiation:
design plan v01". This module is the smallest working version of it, not all of it.

It plugs into the travel-time-to-goal backend (traffic/goal_legs.py) as a behaviour layer:

    python experiments/goal_legs_run.py --share 30 --seed 1 --behaviour traffic.intent_coop:IntentCoop --out ...

Scene and drivers: the LA sandbox with every car one of SUMO's own drivers (`--driver sumo`). SUMO still drives
every car: it plans each goal car's route lane changes, checks every lane change for a safe gap, and keeps every
car's safe speed. This layer only gives a **helper** a speed wish for a few seconds, through `setSpeed`, which SUMO
caps at its own safe speed. The asker's lane change stays SUMO's: it changes lane the moment the gap is safe.
While its job runs the asker is given a speed wish too: to its place behind the **anchor**, the car in the lane it
wants that it will be behind once it is in. The hole (rear helper) and the pull (front helper) are measured to the
same car. Smoke runs v1 to v3 did not do this and missed more splits with the layer on than off: SUMO's driver
moves the asker's speed about while it looks for a gap, and helper and asker worked against each other. A car slower
than `floor_m_s` does not ask: a moving hole is no use to a car that stands.

Each decision (`decide_s`, 0.5 s), for every hivemind car:

1. **Window** (the planned path, as SUMO has it: `GoalLegs.lanes_ahead`). If the car's lane does not lead on along
   its route: how many lane changes it needs, which way, and how many metres it has left to make them (`ahead_m`).
   `slack_s` = time left at its speed - `change_s` per change still needed. This is the intent a car broadcasts.
2. **Need** (the priority; seconds): `miss_cost_s * clamp(1 - slack_s / slack_full_s)`. A car far from its split
   has need 0 and is never served; a car about to miss it has need near `miss_cost_s`. Every listener can compute it
   from the broadcast window: nothing is self-declared.
3. **Ask**, only if a car beside it is in the way (SUMO's own "blocking" neighbours) and need > `cost_s`.
4. **Queue.** Asks are served in order of need (ties: less slack, then car id). One job per car: a helper serves one
   asker, and an asker that is being helped does not help. One manoeuvre per stretch: a second ask into the same
   lane within `zone_m` of one being served waits.
5. **Helpers** (hivemind cars within `reach_m` that the asker hears, `comm=True` only):
   - **rear**: the car behind the gap in the target lane **opens a hole ahead of itself**: it eases off (at most
     `ease_m_s2`, to at most `under_m_s` below the car ahead of it in its own lane, never under `floor_m_s`) until
     the room ahead of it holds a car with a time gap either side, then keeps that room. The hole is measured in the
     helper's own lane, not to the asker: SUMO's driver moves the asker's speed about while it looks for a gap, and
     a helper that followed the asker's speed slowed down with it (smoke runs v1 and v2: more missed splits on than
     off). Refused when a regular car is close behind it, or it has a lane change of its own to make.
   - **front**: the car ahead of the gap **pulls ahead** (at most `pull_m_s2`, to at most `over_m_s` above the
     speed it had and never above its lane's limit). A car right beside the asker is a front helper too: SUMO's
     driver drops behind it, so it pulls ahead and the car behind it opens the hole.
6. **End.** The job ends when the asker no longer needs that change (`changed`: it changed lane the way it asked;
   `window_gone`: its plan changed, for instance a missed split and a new route), after `timeout_s`, when helper and
   asker are more than `drop_m` apart, or when a helper's own need passes the asker's.
   The helper's speed is handed back to SUMO at once.

`IntentCoopSilent` is the same layer with the radio off: windows and needs are computed and counted, nobody helps.
It drives exactly as `--behaviour none` and is the communication-off arm.

Not in v01 (the plan has them): relayed intents, message loss and delay (a message here arrives at once within
reach), helper cost in seconds from the cars behind, lane preference for far-goal cars, chains, the learned part.
Everything is SUMO (kinematic), not physics.
"""
from __future__ import annotations

import json
import math
from collections import defaultdict

SCHEMA = 'intent_coop_v01'
HARD_BRAKE_M_S2 = -3.     # a car-step braking harder than this is counted as hard braking
JERK_M_S3 = 10.           # and one with more jerk than this, as the sandbox's own health line counts it
RECOVER_S = 10.           # a helper's lost position is counted on this long after its release, at most
DT = .1

SETTINGS = dict(
    decide_s=.5,          # windows, needs and the queue are worked out this often
    change_s=3.,          # a lane change takes about this long
    slack_full_s=40.,     # with this much slack or more a car is not in need
    miss_cost_s=90.,      # what missing a split costs (a constant in v01; the plan: the detour, from the map)
    cost_s=3.,            # a helper serves an ask only when its need is above this
    reach_m=250.,         # radio reach, straight line (decision H-8)
    near_m=60.,           # a helper is a target-lane neighbour within this of the asker (along the road)
    zone_m=80.,           # one manoeuvre at a time into the same lane within this
    timeout_s=30.,
    drop_m=90.,           # helper and asker further apart than this along the road: the job ends
    gap_s=1.0,            # the room made: this time gap behind the asker for the rear helper...
    gap_front_s=.8,       # ...and ahead of the asker for the front helper
    min_gap_m=2.5,
    car_m=5.,
    ease_m_s2=1.,         # the rear helper eases off at most this
    under_m_s=3.,         # ...to at most this far under the asker's speed
    floor_m_s=5.,         # ...and never under this
    pull_m_s2=.8,         # the front helper pulls ahead at most this
    over_m_s=2.2,         # ...to at most 5 mph over the asker's speed
    human_close_s=1.5,    # a regular car this close behind a rear helper: it does not ease off
    slot_m_s2=1.5,        # the asker comes to its place behind the anchor car changing speed at most this
    slot_under_m_s=2.,    # ...driving at most this far under the anchor's speed while it drops back
)

# vehicle.getNeighbors mode bits (SUMO): 1 = right (else left), 2 = leaders (else followers), 4 = blocking only
RIGHT, LEADERS, BLOCKING = 1, 2, 4


# ---------------------------------------------------------------------------------------------------- pure helpers
def slack_s(ahead_m, speed, changes, s=SETTINGS):
    """Seconds a car has left to make its lane changes, beyond the time the changes themselves take."""
    return ahead_m / max(speed, s['floor_m_s']) - s['change_s'] * abs(changes)


def need_s(slack, s=SETTINGS):
    """The priority of a request, in seconds: 0 with slack_full_s of slack or more, miss_cost_s with none."""
    return s['miss_cost_s'] * min(1., max(0., 1. - slack / s['slack_full_s']))


def order(asks):
    """The queue: highest need first; ties to less slack, then to the lower car id. `asks`: dicts with car, need,
    slack."""
    return sorted(asks, key=lambda a: (-a['need'], a['slack'], a['car']))


def hole_m(speed, s=SETTINGS):
    """The room a rear helper keeps ahead of itself for the asker: a car, and a time gap either side of it."""
    return s['car_m'] + 2. * s['min_gap_m'] + (s['gap_s'] + s['gap_front_s']) * speed


def rear_wish(speed, leader_speed, leader_gap_m, s=SETTINGS):
    """The rear helper's speed for the next step: it opens a hole ahead of itself, measured to the car ahead of it
    in its own lane (not to the asker, whose speed SUMO's own lane changing moves about). Short of the hole: it
    eases off, by at most ease_m_s2, to at most under_m_s below that car and never under floor_m_s. With the hole
    open: that car's speed, so the hole stays. None with no car ahead within sight (nothing to open)."""
    if leader_gap_m is None:
        return None
    if leader_gap_m >= hole_m(speed, s):
        return min(speed + s['pull_m_s2'] * DT, leader_speed) if speed < leader_speed else leader_speed
    low = max(s['floor_m_s'], leader_speed - s['under_m_s'])
    return max(min(speed, low), speed - s['ease_m_s2'] * DT)


def slot_wish(speed, anchor_speed, gap_m, s=SETTINGS):
    """The asker's speed for the next step: to its place behind the anchor (the car in the lane it wants that it
    will be behind once it is in). `gap_m`: from the asker's front bumper to the anchor's rear bumper (negative:
    alongside). Short of its place it drives slot_under_m_s under the anchor's speed (never under floor_m_s); in its
    place it takes the anchor's speed. Speed changes by at most slot_m_s2."""
    step = s['slot_m_s2'] * DT
    if gap_m >= s['min_gap_m'] + s['gap_front_s'] * speed:
        return min(anchor_speed, speed + step) if speed < anchor_speed else max(anchor_speed, speed - step)
    target = max(s['floor_m_s'], anchor_speed - s['slot_under_m_s'])
    return speed if speed <= target else max(target, speed - step)


def front_wish(speed, asker_speed, gap_m, limit, start_speed, s=SETTINGS):
    """The front helper's speed for the next step, or None when the asker already fits behind it.
    `gap_m`: from the asker's front bumper to the helper's rear bumper (negative: alongside). It pulls ahead to at
    most over_m_s above the speed it had when it agreed, and never above its lane's limit."""
    want = s['min_gap_m'] + s['gap_front_s'] * asker_speed
    if gap_m >= want:
        return None
    top = min(limit, start_speed + s['over_m_s'])
    if speed >= top:
        return None
    return min(top, speed + s['pull_m_s2'] * DT)


# -------------------------------------------------------------------------------------------------------- the layer
class IntentCoop:
    """Built by experiments/goal_legs_run.py as IntentCoop(env, legs, seed); `tick()` after every SUMO step."""
    name = 'intent-coop-v01'
    comm = True
    roles = ('rear', 'front')      # which helpers act (ablations below)
    slot = True                    # whether the asker is given its place behind the anchor

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.legs, self.seed = env, legs, seed
        self.s = dict(SETTINGS, **(settings or {}))
        self.v = env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.every = max(1, int(round(self.s['decide_s'] / DT)))
        self.steps = 0
        self.jobs = {}                 # asker -> dict(asker, since, need, delta, rear, front, rear_gap, front_gap)
        self.helping = {}              # helper -> asker
        self.windows = {}              # car -> dict(changes, delta, ahead_m, slack, need): the broadcast intent
        self.asked = set()             # askers already counted for their current window
        self.counts = defaultdict(int)
        self.trace = []                # per job and decision: t, asker, gaps and speeds (for a look at one job)
        self.log = []                  # (t, event, asker, rear, front, delta, need_s, ahead_m)

    # -- what a car knows -----------------------------------------------------------------------------------------
    def _window(self, car, st):
        """The car's lane-change window from SUMO's plan for its route, or None when its lane leads on."""
        lane = st['lane_id']
        if lane.startswith(':'):
            return None
        try:
            index = int(lane.rsplit('_', 1)[1])
            best = self.legs.lanes_ahead(car).get(index)
        except Exception:
            return None
        if not best or not best['changes']:
            return None
        changes = int(best['changes'])
        slack = slack_s(best['ahead_m'], st['speed'], changes, self.s)
        return dict(car=car, changes=changes, delta=1 if changes > 0 else -1, ahead_m=best['ahead_m'],
                    slack=slack, need=need_s(slack, self.s), lane=lane)

    def _neighbours(self, car, delta):
        """(rear, front, blocked): the nearest follower and leader in the lane the car wants, as (id, gap m), and
        whether SUMO counts any neighbour as blocking the change now."""
        side = RIGHT if delta < 0 else 0
        try:
            behind = self.v.getNeighbors(car, side)
            ahead = self.v.getNeighbors(car, side | LEADERS)
            blocked = bool(self.v.getNeighbors(car, side | BLOCKING)) or \
                bool(self.v.getNeighbors(car, side | LEADERS | BLOCKING))
        except Exception:
            return None, None, False
        rear = min(behind, key=lambda x: x[1]) if behind else None
        front = min(ahead, key=lambda x: x[1]) if ahead else None
        return rear, front, blocked

    def _hears(self, a, b, states):
        if not self.comm:
            return False
        try:
            (ax, ay), (bx, by) = self.v.getPosition(a), self.v.getPosition(b)
        except Exception:
            return False
        return math.hypot(ax - bx, ay - by) <= self.s['reach_m']

    def _leader(self, car):
        """(the car ahead of `car` in its lane, bumper gap m) or None."""
        try:
            got = self.v.getLeader(car, 150.)
        except Exception:
            return None
        return (got[0], got[1]) if got and got[0] else None

    def _follower(self, car):
        try:
            got = self.v.getFollower(car, 80.)
        except Exception:
            return None
        return (got[0], got[1]) if got and got[0] else None

    def _apart(self, a, b):
        try:
            (ax, ay), (bx, by) = self.v.getPosition(a), self.v.getPosition(b)
        except Exception:
            return True
        return math.hypot(ax - bx, ay - by) > self.s['drop_m']

    def _human_close_behind(self, car, speed):
        try:
            got = self.v.getFollower(car, 60.)
        except Exception:
            return False
        if not got or not got[0]:
            return False
        other, gap = got
        return other not in self.hive and gap < self.s['human_close_s'] * max(speed, 1.)

    def _command(self, car, wish, role):
        """Give `car` a speed wish for the next step (None: none, its own driver decides). Here: SUMO's setSpeed,
        which SUMO caps at the car's safe speed."""
        try:
            self.v.setSpeed(car, -1 if wish is None else max(0., wish))
        except Exception:
            pass

    # -- jobs -----------------------------------------------------------------------------------------------------
    def _end(self, asker, why):
        job = self.jobs.pop(asker, None)
        if job is None:
            return
        for role in ('rear', 'front'):
            helper = job[role]
            if helper is not None:
                self.helping.pop(helper, None)
                self._command(helper, None, role)        # back to its own driver
        self._command(asker, None, 'asker')
        self.counts[f'ended_{why}'] += 1
        self.log.append((round(self.env.time, 1), f'end:{why}', asker, job['rear'] or '', job['front'] or '', job['delta'],
                         round(job['need'], 1), ''))

    def _decide(self, states):
        s, t = self.s, self.env.time
        self.windows = {}
        for car in self.hive:
            st = states.get(car)
            if st is None:
                continue
            w = self._window(car, st)
            if w is not None:
                self.windows[car] = w
        # jobs that are over
        for asker, job in list(self.jobs.items()):
            w = self.windows.get(asker)
            st = states.get(asker)
            if st is not None and not st['lane_id'].startswith(':'):
                edge, _, index = st['lane_id'].rpartition('_')
                if job['edge'] == edge and int(index) - job['index'] == job['delta']:
                    job['changed'] = True
                job['edge'], job['index'] = edge, int(index)
            if w is None or w['delta'] != job['delta']:
                self._end(asker, 'changed' if job['changed'] or self._changing(asker) else 'window_gone')
            elif t - job['since'] > s['timeout_s']:
                self._end(asker, 'timeout')
        for helper, asker in list(self.helping.items()):
            job = self.jobs.get(asker)        # a helper whose own lane change now comes first stops helping
            if job is not None and self._own_first(helper, job['need'], helping=True):
                self._end(asker, 'helper_withdrew')
        self.asked &= set(self.windows)
        # the queue
        asks = [w for w in self.windows.values() if w['need'] > s['cost_s']]
        self.counts['windows'] += len(self.windows)
        served_at = [(self.windows[a]['lane'], states[a]['lane_position']) for a in self.jobs if a in self.windows]
        for w in order(asks):
            car = w['car']
            if car in self.helping:
                continue
            rear, front, blocked = self._neighbours(car, w['delta'])
            if blocked:
                self.counts['blocked_decisions'] += 1            # times decide_s: seconds a change waited for a gap
                self.counts['blocked_in_job' if car in self.jobs else 'blocked_unserved'] += 1
            if car in self.jobs:
                self._update_job(car, w, rear, front, blocked, states)
                continue
            if not blocked:
                continue                                         # a safe gap is there: no message
            if states[car]['speed'] < s['floor_m_s']:
                self.counts['asker_slow'] += 1                   # a car that is nearly standing is left to SUMO
                continue
            if car not in self.asked:
                self.asked.add(car)
                self.counts['asks'] += 1
                self.legs.count(car, 'requests_made')
            pos = states[car]['lane_position']
            if any(lane == w['lane'] and abs(p - pos) < s['zone_m'] for lane, p in served_at):
                self.counts['waited_zone'] += 1
                continue
            edge, _, index = w['lane'].rpartition('_')
            job = dict(asker=car, since=t, need=w['need'], delta=w['delta'], rear=None, front=None,
                       rear_gap=None, front_gap=None, edge=edge, index=int(index), changed=False,
                       front_start=0., anchor=None, anchor_gap=None)
            # the anchor: the car in the lane the asker wants that it will be behind once it is in. A car right
            # beside the asker if there is one (the asker drops behind it), else the car ahead in that lane. The
            # rear helper is the car behind the anchor's place: it opens the hole there. The anchor, if it is one
            # of ours, pulls ahead.
            if rear and rear[1] < s['min_gap_m']:
                beside = rear[0]
                behind = self._follower(beside)
                front = (beside, -(rear[1] + 2. * s['car_m']))
                rear = None if behind is None else (behind[0], rear[1] + s['car_m'] + max(behind[1], 0.))
            if front and front[1] <= s['near_m']:
                job['anchor'], job['anchor_gap'] = front
            if front and front[1] >= s['min_gap_m'] + s['gap_front_s'] * states[car]['speed']:
                front = None                                     # the car ahead is already far enough: no pull
            for role, got in (('rear', rear), ('front', front)):
                if not got or role not in self.roles:
                    continue
                helper, gap = got
                why = self._refuses(helper, car, w, gap, role, states)
                if why:
                    self.counts[f'refused_{why}'] += 1
                    continue
                job[role], job[f'{role}_gap'] = helper, gap
                if role == 'front':
                    job['front_start'] = states[helper]['speed']
            if job['rear'] is None and job['front'] is None:
                continue
            self.jobs[car] = job
            served_at.append((w['lane'], pos))
            self.counts['agreed'] += 1
            for role in ('rear', 'front'):
                if job[role] is not None:
                    self.helping[job[role]] = car
                    self.counts[f'helpers_{role}'] += 1
                    self.legs.count(job[role], 'requests_received')
            self.log.append((round(t, 1), 'agree', car, job['rear'] or '', job['front'] or '', w['delta'], round(w['need'], 1),
                             round(w['ahead_m'])))

    def _refuses(self, helper, asker, w, gap, role, states):
        """Why `helper` does not serve this ask ('' when it does)."""
        s = self.s
        if helper not in self.hive:
            return 'regular'
        if helper in self.helping or helper in self.jobs:
            return 'busy'
        if gap > s['near_m']:
            return 'far'
        st = states.get(helper)
        if st is None or st['lane_id'].startswith(':'):
            return 'junction'
        if not self._hears(asker, helper, states):
            return 'unheard'
        if self._own_first(helper, w['need']):
            return 'own_window'                       # its own lane change comes first: its speed is its own
        if role == 'rear' and self._human_close_behind(helper, st['speed']):
            return 'human_behind'
        return ''

    def _update_job(self, car, w, rear, front, blocked, states):
        """A job that is under way, at a decision: its gaps, and whether it is over because the cars moved apart."""
        s = self.s
        # the gaps are read again where SUMO still names the helper as the nearest neighbour, and carried
        # forward from the two speeds where it does not (a helper that has made room is often no longer it)
        job = self.jobs[car]
        job['need'] = w['need']
        if rear and rear[0] == job['rear']:
            job['rear_gap'] = rear[1]
        if front and front[0] == job['front']:
            job['front_gap'] = front[1]
        if front and front[0] == job['anchor']:
            job['anchor_gap'] = front[1]
        elif rear and rear[0] == job['anchor']:
            job['anchor_gap'] = -(rear[1] + 2. * s['car_m'])
        apart = [h for h in (job['rear'], job['front']) if h is not None and self._apart(car, h)]
        gaps = [g for g in (job['rear_gap'], job['front_gap']) if g is not None]
        if len(apart) == sum(h is not None for h in (job['rear'], job['front'])) or \
                (gaps and min(gaps) > s['drop_m']):
            self._end(car, 'moved_apart')

    def _own_first(self, helper, need, helping=False):
        """Whether `helper`'s own lane change comes before an ask of this need. Without `help_margin_s`: whenever it
        has a window. With it: when its own need is not at least that many seconds below the asker's (the priority
        order: the more urgent change is served, the less urgent car helps). A car already `helping` stops only
        when its own need is that many seconds above the asker's, so two cars of like need do not swap every half
        second."""
        own = self.windows.get(helper)
        if own is None:
            return False
        margin = self.s.get('help_margin_s')
        if margin is None:
            return True
        return own['need'] > need + margin if helping else own['need'] > need - margin

    def _changing(self, car):
        """Whether the car is making a lane change right now (a change that takes several steps)."""
        return False

    def _rear_wish(self, job, a, h, helper, states):
        """The rear helper's speed wish: the hole is opened behind the car ahead of it in its own lane."""
        lead = self._leader(helper)
        lead_state = states.get(lead[0]) if lead else None
        return None if lead_state is None else rear_wish(h['speed'], lead_state['speed'], lead[1], self.s)

    # -- every step -----------------------------------------------------------------------------------------------
    def _motion(self, states):
        """What the driving costs, from the speeds, every step. All hivemind cars, in every arm: car-steps braking
        harder than HARD_BRAKE_M_S2 and with jerk over JERK_M_S3. Each help: the helper's position lost against
        holding the speed it had when the help began (metres; negative: gained), counted on after its release until
        it is back at that speed or RECOVER_S have passed, its hardest braking and its largest jerk."""
        last, t = self.__dict__.setdefault('_last', {}), self.env.time
        live, done = self.__dict__.setdefault('_live', {}), self.__dict__.setdefault('helps', [])
        for car in self.hive:
            st = states.get(car)
            if st is None:
                last.pop(car, None)
                continue
            v, was = st['speed'], last.get(car)
            a = jerk = None
            if was is not None:
                a = (v - was[0]) / DT
                jerk = None if was[1] is None else (a - was[1]) / DT
                self.counts['car_steps'] += 1
                self.counts['hard_brake_steps'] += a < HARD_BRAKE_M_S2
                self.counts['jerk_over_10_steps'] += jerk is not None and abs(jerk) > JERK_M_S3
            last[car] = (v, a)
            asker = self.helping.get(car)
            rec = live.get(car)
            if asker is not None and (rec is None or rec['released'] is not None):
                if rec is not None:
                    done.append(rec)
                job = self.jobs.get(asker) or {}
                rec = live[car] = dict(helper=car, role='rear' if job.get('rear') == car else 'front', t0=round(t, 1),
                                       v0=v, lost_m=0., min_a=0., max_jerk=0., helped_s=0., released=None)
            if rec is None:
                continue
            rec['lost_m'] += (rec['v0'] - v) * DT
            if a is not None:
                rec['min_a'] = min(rec['min_a'], a)
            if jerk is not None:
                rec['max_jerk'] = max(rec['max_jerk'], abs(jerk))
            if asker is not None:
                rec['helped_s'] += DT
            elif rec['released'] is None:
                rec['released'] = t
            if rec['released'] is not None and (v >= rec['v0'] or t - rec['released'] > RECOVER_S):
                done.append(live.pop(car))
        for car in [c for c in live if c not in states]:
            done.append(live.pop(car))

    def help_costs(self):
        """The helps so far, summed up by role (see `_motion`)."""
        out = {}
        for role in ('rear', 'front'):
            rows = [r for r in self.__dict__.get('helps', []) if r['role'] == role]
            if not rows:
                continue
            lost = sorted(r['lost_m'] for r in rows)
            pick = lambda q: round(lost[min(len(lost) - 1, int(q * len(lost)))], 1)
            out[role] = dict(helps=len(rows), lost_m_mean=round(sum(lost) / len(lost), 1), lost_m_median=pick(.5),
                             lost_m_p90=pick(.9), lost_m_max=round(lost[-1], 1),
                             helped_s_mean=round(sum(r['helped_s'] for r in rows) / len(rows), 1),
                             hardest_brake_m_s2=round(min(r['min_a'] for r in rows), 2),
                             helps_with_hard_brake=sum(r['min_a'] < HARD_BRAKE_M_S2 for r in rows),
                             helps_with_jerk_over_10=sum(r['max_jerk'] > JERK_M_S3 for r in rows))
        return out

    def tick(self):
        states = self.env.states
        self._motion(states)
        if self.steps % self.every == 0:
            self._decide(states)
            for asker, job in self.jobs.items():
                a = states.get(asker)
                sp = lambda c: '' if c is None or c not in states else round(states[c]['speed'], 2)
                rnd = lambda g: '' if g is None else round(g, 1)
                if a is not None and len(self.trace) < 200000:
                    self.trace.append((round(self.env.time, 1), asker, round(job['since'], 1), job['delta'],
                                       rnd(job['rear_gap']), rnd(job['anchor_gap']), sp(asker), sp(job['rear']),
                                       sp(job['anchor']), a['lane_id']))
        self.steps += 1
        if self.steps % 300 == 0:
            self.write()
        s = self.s
        for asker, job in list(self.jobs.items()):
            a = states.get(asker)
            if a is None:
                self._end(asker, 'gone')
                continue
            for role in ('rear', 'front'):
                helper, gap = job[role], job[f'{role}_gap']
                if helper is None:
                    continue
                h = states.get(helper)
                if h is None or gap is None or gap > s['drop_m']:
                    continue
                if role == 'rear':
                    wish = self._rear_wish(job, a, h, helper, states)
                    job['rear_gap'] = gap + (a['speed'] - h['speed']) * DT
                else:
                    wish = front_wish(h['speed'], a['speed'], gap, h['allowed_speed'], job['front_start'], s)
                    job['front_gap'] = gap + (h['speed'] - a['speed']) * DT
                self._command(helper, wish, role)
                if wish is not None:
                    self.counts[f'steps_{role}'] += 1
            anchor = states.get(job['anchor']) if job['anchor'] else None
            if self.slot and anchor is not None and job['anchor_gap'] is not None \
                    and not a['lane_id'].startswith(':'):
                # the asker goes to its place behind the anchor; the hole and the pull are measured to the same car,
                # so the three do not work against each other. Its lane change stays SUMO's.
                self._command(asker, slot_wish(a['speed'], anchor['speed'], job['anchor_gap'], s), 'asker')
                job['anchor_gap'] += (anchor['speed'] - a['speed']) * DT
                self.counts['steps_asker'] += 1
            else:
                self._command(asker, None, 'asker')


    def write(self):
        """intent_coop.json and intent_coop_log.csv beside the run's legs.csv (rewritten every 30 s of traffic)."""
        out = getattr(self.legs, 'out', None)
        if out is None:
            return
        (out / 'intent_coop.json').write_text(json.dumps(self.summary(), indent=1), encoding='utf-8')
        with open(out / 'intent_coop_log.csv', 'w', encoding='utf-8') as f:
            f.write('t,event,asker,rear,front,delta,need_s,ahead_m\n')
            for row in self.log:
                f.write(','.join(str(x) for x in row) + '\n')

        with open(out / 'intent_coop_trace.csv', 'w', encoding='utf-8') as f:
            f.write('t,asker,since,delta,rear_gap_m,anchor_gap_m,asker_speed,rear_speed,anchor_speed,asker_lane\n')
            for row in self.trace:
                f.write(','.join(str(x) for x in row) + '\n')

    def summary(self):
        return dict(schema=SCHEMA, name=self.name, comm=self.comm, settings=dict(self.s),
                    counts={k: int(v) for k, v in self.counts.items()}, open_jobs=len(self.jobs),
                    help_costs=self.help_costs())


class IntentCoopHoleOnly(IntentCoop):
    """Ablation: only the rear helper acts (it opens the hole); no pull, and the asker is left to SUMO."""
    name = 'intent-coop-v01-hole-only'
    roles, slot = ('rear',), False


class IntentCoopHoleSlot(IntentCoop):
    """Ablation: the rear helper opens the hole and the asker goes to its place; no car pulls ahead."""
    name = 'intent-coop-v01-hole-slot'
    roles = ('rear',)


class IntentCoopSilent(IntentCoop):
    """The communication-off arm: the same windows, needs and asks are counted, nobody hears, nobody helps."""
    name = 'intent-coop-v01-silent'
    comm = False


# ------------------------------------------------------------------------------------ the sandbox's policy cars
POLICY_SETTINGS = dict(
    zone_m=20.,           # all cars are ours and close together: one manoeuvre per 20 m of lane, not 80
    help_margin_s=3.,     # a car with a lane change of its own still helps one that needs its change 3 s more
    slack_full_s=60.,     # the route layer commands a change long before the deadline: ask in the last minute of slack
    gap_s=1.8,            # the environment accepts a lane change only with 1.5 s gaps: make a little more than that
    gap_front_s=1.8,
)


class IntentCoopPolicy(IntentCoop):
    """The same queue and helpers for the LA sandbox's policy cars driving with the route layer
    (traffic/route_guard.py):

        python experiments/goal_legs_run.py --driver policy --driver-hook traffic.intent_coop:install \\
            --behaviour traffic.intent_coop:IntentCoopPolicy ...

    What differs from the SUMO-driven cars:
    - **Window**: the route layer's (`RouteLanes.need` on the car's goal plan), from the distance at which the route
      layer starts to command the change.
    - **Blocked**: the environment's own lane-change mask refuses the change now (its 1.5 s gaps).
    - **Commands**: a helper's and the asker's wishes are not sent to SUMO. `install` wraps the driver, and the
      wrapper turns the wish into a bound on the driver's acceleration request for that car: a rear helper's request
      is capped (it eases off at most `ease_m_s2`), a front helper's is raised (at most `pull_m_s2`, under the
      environment's ceiling). The environment's guard, rate limit and safety override act on the result as on any
      request. The asker's speed is left to the route layer, which already seeks the gap.
    Without the hook the layer has no way to act and says so.
    """
    name = 'intent-coop-v01-policy'

    def __init__(self, env, legs, seed, settings=None):
        import os
        tried = json.loads(os.environ.get('INTENT_COOP_SETTINGS') or '{}')      # for tuning runs; recorded in the json
        super().__init__(env, legs, seed, dict(POLICY_SETTINGS, **tried, **(settings or {})))
        self.guard = getattr(env, 'intent_route_guard', None)
        if self.guard is None:
            raise RuntimeError('IntentCoopPolicy needs --driver policy --driver-hook traffic.intent_coop:install')
        self.wishes = {}               # car -> (role, speed wish): read by CoopDriver at the car's next decision
        self._bad = {}                 # car -> which of 'front', 'rear' refuse its change now (the last decision)
        env.intent_coop = self

    def _window(self, car, st):
        from traffic import route_guard as rg
        env = self.env
        lane = st['lane_id']
        if env.graph.lanes[lane]['internal'] or car in env.maneuvers:
            return None
        try:
            ahead = self.guard.plan(env, car, st)
        except Exception:
            return None
        if not ahead or ahead[0] != env.graph.lanes[lane]['edge']:
            return None
        need = self.guard.lanes.need(lane, st['lane_position'], ahead)
        if need is None or not need['changes'] or not need['delta'] or \
                need['distance_m'] >= rg.start_m(need['changes']):
            return None
        slack = slack_s(need['distance_m'], st['speed'], need['changes'], self.s)
        return dict(car=car, changes=need['changes'] * need['delta'], delta=need['delta'],
                    ahead_m=need['distance_m'], slack=slack, need=need_s(slack, self.s), lane=lane)

    def _neighbours(self, car, delta):
        """From the environment's own view of the lane beside the car, the one its lane-change mask uses. Blocked:
        the mask refuses the change and the refusal is a gap (the car ahead or behind in that lane), not the
        cool-down or the runway, which no neighbour can help with."""
        from traffic.highway_flow_rl_v04_rewards import maneuver_gap_evidence
        env = self.env
        try:
            if car in env.maneuvers:
                return None, None, False
            context = env._context(car)
            beside = context['neighbors']['left' if delta > 0 else 'right']
            pair = lambda n: (n['id'], float(n['bumper_gap_m'])) if n and n.get('id') else None
            rear, front = pair(beside.get('rear')), pair(beside.get('front'))
            if env._mask(car, context)[delta + 1]:
                return rear, front, False
            checks = maneuver_gap_evidence(env.states[car]['speed'], beside).get('checks', {})
        except Exception:
            return None, None, False
        bad = [n for n in ('front', 'rear') if not checks.get(n, {}).get('permitted', True)]
        self._bad[car] = bad
        for n in bad:
            other = (beside.get(n) or {}).get('id')
            self.counts['blocked_by_hivemind' if other in self.hive else 'blocked_by_regular'] += 1
        return rear, front, bool(bad)

    def _changing(self, car):
        return car in self.env.maneuvers

    def _update_job(self, car, w, rear, front, blocked, states):
        """The helpers are chosen again at every decision from who is in the way NOW. The asker's own route layer
        moves it against its neighbours (it eases off behind a car beside it, or pulls ahead of the car behind), so
        the car that was ahead at the ask is often behind half a second later; a helper kept in its first role would
        then work against the change (a 'front' helper pulling ahead from behind closes the gap). Front: the car
        whose gap ahead refuses the change, pulls ahead. Rear: the car behind in the wanted lane, eases off."""
        s, job = self.s, self.jobs[car]
        job['need'], job['anchor'] = w['need'], None
        if not blocked:
            return                                               # the gap is there: the change starts by itself
        bad = self._bad.get(car, ())
        want = dict(rear=rear if rear and rear[1] <= s['near_m'] else None,
                    front=front if front and 'front' in bad else None)
        from traffic import route_guard as rg
        if want['front'] and want['front'][1] < rg.LEVEL_M and \
                goes_first(car, w['need'], front[0], (self.windows.get(front[0]) or {}).get('need', 0.)):
            # a car level with the asker, which goes first (CoopDriver._who_yields): that car eases off behind it
            want = dict(rear=(front[0], 0.), front=None)
        new = {}
        for role, got in want.items():
            if not got:
                continue
            helper, gap = got
            if self.helping.get(helper) != car:
                why = self._refuses(helper, car, w, gap, role, states)
                if why:
                    self.counts[f'refused_{why}'] += 1
                    continue
            new[role] = (helper, gap)
        keep = {h for h, _ in new.values()}
        for role in ('rear', 'front'):
            old = job[role]
            if old is not None and old not in keep:
                self.helping.pop(old, None)
                self._command(old, None, role)
        for role in ('rear', 'front'):
            helper, gap = new.get(role, (None, None))
            if helper is not None and self.helping.get(helper) != car:
                self.helping[helper] = car
                self.counts[f'helpers_{role}'] += 1
                self.legs.count(helper, 'requests_received')
            if role == 'front' and helper is not None and helper != job['front']:
                job['front_start'] = states[helper]['speed']
            if helper is not None and helper != job[role]:
                self._command(helper, None, role)                # its wish in the other role is dropped
            job[role], job[f'{role}_gap'] = helper, gap

    def _command(self, car, wish, role):
        if wish is None or role == 'asker':
            self.wishes.pop(car, None)
        else:
            self.wishes[car] = (role, wish)

    def _rear_wish(self, job, a, h, helper, states):
        """The car behind in the wanted lane eases off under the asker's speed until it is `gap_s` behind it. The
        route layer has the asker pull ahead of it, or ease off behind the car ahead, meanwhile: the same way."""
        s, gap = self.s, job['rear_gap']
        if gap is None or gap >= s['min_gap_m'] + s['gap_s'] * h['speed']:
            return None
        return max(s['floor_m_s'], a['speed'] - s['under_m_s'])


class CoopDriver:
    """A driver whose acceleration request is bounded by the cooperation layer's wish for that car, when it has one
    (`env.intent_coop.wishes`). decide(env, agent, ceiling) -> (request m/s^2, lane, record), as the driver's."""

    def __init__(self, driver):
        self.__dict__.update(driver=driver, coop_stats=dict(rear=0, front=0))

    def __getattr__(self, name):
        return getattr(self.__dict__['driver'], name)

    def __setattr__(self, name, value):
        setattr(self.__dict__['driver'], name, value)

    def _who_yields(self, env, agent, state, request, ceiling, note, layer):
        """With communication on, the priority order decides which of two level hivemind cars pulls ahead and which
        eases off, in place of the route layer's rule by name (traffic/route_guard.py, LEVEL_M), which stays as it
        is with communication off. Only where the route layer is seeking a gap for this car now (its note says how)."""
        from traffic import route_guard as rg
        if not note or not note.get('speed'):
            return request
        try:
            beside = env._context(agent)['neighbors']['left' if note['delta'] > 0 else 'right']
        except Exception:
            return request
        level = [n for n in (beside.get('front'), beside.get('rear'))
                 if n and n['bumper_gap_m'] < rg.LEVEL_M and n.get('id') in layer.hive]
        if not level:
            return request
        other = level[0]['id']
        need = lambda car: (layer.windows.get(car) or {}).get('need', 0.)
        if goes_first(agent, need(agent), other, need(other)):
            note['speed'], note['by'] = 'pull', 'priority'
            self.coop_stats['first'] = self.coop_stats.get('first', 0) + 1
            return min(max(request, rg.PULL_M_S2), ceiling)
        note['speed'], note['by'] = 'ease', 'priority'
        self.coop_stats['yield'] = self.coop_stats.get('yield', 0) + 1
        return min(request, rg.DROP_M_S2) if state['speed'] > rg.DROP_FLOOR_M_S else request

    def decide(self, env, agent, ceiling):
        request, lane, record = self.driver.decide(env, agent, ceiling)
        layer = getattr(env, 'intent_coop', None)
        got = None if layer is None else layer.wishes.get(agent)
        state = env.states.get(agent)
        if layer is not None and layer.comm and state is not None and isinstance(record, dict):
            request = self._who_yields(env, agent, state, request, ceiling, record.get('route'), layer)
        if got is None or state is None:
            return request, lane, record
        role, wish = got
        request = bounded_request(request, state['speed'], wish, role, ceiling, layer.s)
        self.coop_stats[role] += 1
        if isinstance(record, dict):
            record['coop'] = role
        return request, lane, record


def goes_first(agent, need, other, other_need):
    """Of two level hivemind cars, whether `agent` is the one that pulls ahead: the one whose lane change is needed
    more (seconds), by name when they need it alike (the route layer's own rule)."""
    return need > other_need or (need == other_need and str(agent) > str(other))


def bounded_request(request, speed, wish, role, ceiling, s=SETTINGS):
    """The driver's acceleration request under a helper's speed wish. Rear: capped, never braking harder than
    ease_m_s2 for the layer's sake. Front: raised, by at most pull_m_s2 and never above the environment's ceiling."""
    toward = (wish - speed) / DT
    if role == 'rear':
        return min(request, max(toward, -s['ease_m_s2']))
    if role == 'front':
        return min(max(request, min(toward, s['pull_m_s2'])), max(ceiling, request))
    return request


def install(box):
    """Driver hook for experiments/goal_legs_run.py (`--driver policy --driver-hook traffic.intent_coop:install`):
    the scene's driver with the route layer (traffic/route_guard.install), then the cooperation bound on its
    requests. With `--behaviour none` the bound never applies: that run is the route layer alone."""
    from traffic import route_guard
    route_guard.install(box)
    box.env.intent_route_guard = box.route_guard
    box.driver = CoopDriver(box.driver)
    return box.driver


class IntentCoopPolicySilent(IntentCoopPolicy):
    """The communication-off arm for the policy cars."""
    name = 'intent-coop-v01-policy-silent'
    comm = False


class NullNudge:
    """Not hivemind: the noise check. One hivemind car is asked to drive 0.3 m/s slower for one step, 30 s into the
    run, and nothing else happens. Traffic is chaotic, so even this changes a run; the spread between `none` and
    this is what a difference between two arms has to exceed (the chain-formation headroom check used the same)."""
    name = 'null-nudge'

    def __init__(self, env, legs, seed):
        self.env, self.car, self.steps = env, sorted(legs.hive)[0], 0

    def tick(self):
        self.steps += 1
        if self.steps == 300:
            st = self.env.states.get(self.car)
            if st is not None:
                self.env.conn.vehicle.setSpeed(self.car, max(0., st['speed'] - .3))
        elif self.steps == 301:
            self.env.conn.vehicle.setSpeed(self.car, -1)

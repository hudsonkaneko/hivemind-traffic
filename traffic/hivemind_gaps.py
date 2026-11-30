"""Hive-mind MAPPO plan v01, Phase 1: the following gap that depends on who is ahead (the "gap table").

The user asked for a following distance that is "extremely close" between our cars, "but shouldn't be close if they
are close to a 'human' driver". The plan's table (documentation/hivemind-mappo-plan-v01.md, design part 3):

| Car ahead                                  | Gap our car keeps                       |
|--------------------------------------------|-----------------------------------------|
| one of ours, last message 0.2 s old or less | short: 0.6 s to start (decision H-2)    |
| one of ours, messages stale or lost         | 1.5 s again, reopened gently            |
| a human driver                              | 1.5 s, as today                         |

and, whoever is ahead: with a human driver close behind, the normal 1.5 s is kept ahead, so our car never has to
brake hard in front of them. Lines stay short: after 8 cars the next one keeps the normal gap.

**This is switched off.** Decisions H-1 (the following limit between two of our cars), H-2 (how close) and H-3 (the
gate) are the user's and are not answered. Nothing here runs in SUMO until they are. The module is the arithmetic and
a kinematic line of cars to test it on; `enabled` is False by default everywhere it is used.

The pieces (pure: no SUMO, no environment import):
- `kind(...)`: who is ahead: 'talking' (ours, fresh message), 'silent' (ours, stale) or 'human'.
- `time_gap(...)`: the table.
- `safe_speed(...)`: decision H-1's braking arithmetic as a speed. Both cars brake at most 4.5 m/s^2 (the
  environment clips every controlled car there); the follower starts braking `delay_s` after the leader. The follower
  can always stop behind the leader if its speed is at most
  -b d + sqrt((b d)^2 + u^2 + 2 b (gap - standstill)), the Krauss safe speed with reaction time d.
- `following_bound(...)`: the environment's following bound as an acceleration. For a 'talking' leader it uses
  `safe_speed`; otherwise it is today's expression unchanged, vL + 0.5 (gap - 2.5 - 1.5 v)
  (environments/highway_stage1_env.acceleration_constraints).
- `min_gap_m(...)`: the smallest gap the arithmetic allows at a speed pair: the floor decision H-3's gate would use.
- `cacc(...)`: the following rule itself. The follower uses the leader's planned acceleration from its message, plus
  a correction on the gap and on the speed difference, so a line brakes together instead of one after another. The
  command is smoothed over one time gap (the usual cooperative-cruise form): without that smoothing a braking wave
  grew from car to car in the line test.
- `reopen(...)`: what a follower does when its leader's messages stop. It opens the gap back to 1.5 s braking at
  most 1.0 m/s^2, unless the gap is unsafe without messages, judged by the same arithmetic with a longer delay
  (`silent_delay_s`: the car now has only its sensors).
- `Line`: a kinematic line of cars (0.1 s steps, the environment's acceleration limits, one step of message delay)
  for the tests of scenarios B1 to B3. It is arithmetic, not SUMO and not physics.

The gains in `cacc` and `silent_delay_s` are this module's own, chosen so the line tests pass (a braking wave
shrinks down the line, no contact when the leader brakes as hard as it can, a gentle reopening when messages stop).
They are settings to revisit with decisions H-1 and H-2, not published values.
"""
from __future__ import annotations

import math

SCHEMA = 'hivemind_gaps_v01'
SETTINGS = dict(
    enabled=False,            # decisions H-1 to H-3 are not answered: off
    short_gap_s=.6,           # H-2's first step: the shortest gap the sources report on real cars
    normal_gap_s=1.5,         # today's gap, behind a human driver or a silent car
    fresh_s=.2,               # "talking": the last message is no older than this
    standstill_m=2.5,         # the gap at rest, unchanged
    delay_s=.3,               # H-1: message delay plus the car's own response
    silent_delay_s=.5,        # the same without messages: the car has only its sensors
    brake_m_s2=4.5,           # the hardest braking of any car of ours (the environment's clip)
    accel_m_s2=2.0,           # and its hardest acceleration
    line_max=8,               # cars in one line at short gaps; the next keeps the normal gap
    human_close_s=1.5,        # a human driver this close behind counts as close
    reopen_m_s2=1.0,          # when messages stop, the gap reopens braking at most this, unless it is unsafe
    k_gap=.2, k_speed=2.,     # cacc: pull toward the gap (1/s^2) and toward the leader's speed (1/s)
)
TALKING, SILENT, HUMAN = 'talking', 'silent', 'human'
DT = .1


def kind(leader, ours, age_s, s=SETTINGS):
    """Who is ahead: 'talking' if it is one of ours and its last message is fresh, 'silent' if it is ours and the
    message is stale or missing (`age_s` None), else 'human'."""
    if leader not in ours:
        return HUMAN
    return TALKING if age_s is not None and age_s <= s['fresh_s'] + 1e-9 else SILENT


def time_gap(leader_kind, place=1, human_close_behind=False, s=SETTINGS):
    """The table. `place` is this car's place in its line (1 = directly behind the line's first car). The short gap
    needs the switch on, a talking leader, a place inside the line limit, and no human driver close behind."""
    short = s['enabled'] and leader_kind == TALKING and place < s['line_max'] and not human_close_behind
    return s['short_gap_s'] if short else s['normal_gap_s']


def line_place(kinds):
    """This car's place in its line, from the kinds of the cars ahead of it, nearest first: one more than the number
    of talking cars directly ahead before the first that is not."""
    place = 0
    for k in kinds:
        if k != TALKING:
            break
        place += 1
    return place


def human_close_behind(follower_kind, follower_gap_s, s=SETTINGS):
    """Whether a human driver is close behind: then the normal gap is kept ahead, whoever is ahead."""
    return follower_kind == HUMAN and follower_gap_s is not None and follower_gap_s < s['human_close_s']


def safe_speed(leader_speed, gap, s=SETTINGS, delay_s=None):
    """The highest speed from which the follower stops behind the leader when both brake at `brake_m_s2` and the
    follower starts `delay_s` later (see the module text)."""
    b, d = s['brake_m_s2'], s['delay_s'] if delay_s is None else delay_s
    room = max(0., gap - s['standstill_m'])
    return max(0., -b * d + math.sqrt((b * d) ** 2 + leader_speed ** 2 + 2. * b * room))


def min_gap_m(speed, leader_speed, s=SETTINGS, delay_s=None):
    """The smallest gap at which `speed` is safe behind `leader_speed`: standstill + delay x speed + the difference
    of the two braking distances (when the follower is the faster)."""
    extra = max(0., speed ** 2 - leader_speed ** 2) / (2. * s['brake_m_s2'])
    return s['standstill_m'] + (s['delay_s'] if delay_s is None else delay_s) * speed + extra


def following_bound(speed, leader_speed, gap, leader_kind=HUMAN, s=SETTINGS):
    """The environment's following bound, as the acceleration that reaches the bound speed in one 0.1 s step.

    With the switch on: `safe_speed` behind a talking leader, and the same with the longer `silent_delay_s` behind
    one of ours whose messages have stopped. Otherwise today's expression, term for term."""
    if s['enabled'] and leader_kind == TALKING:
        safe = safe_speed(leader_speed, gap, s)
    elif s['enabled'] and leader_kind == SILENT:
        safe = safe_speed(leader_speed, gap, s, s['silent_delay_s'])
    else:
        safe = max(0., leader_speed + .5 * (gap - 2.5 - 1.5 * speed))
    return (safe - speed) / DT


def cacc(command, speed, acceleration, leader_speed, leader_planned, gap, gap_s, s=SETTINGS):
    """The following rule: this car's next acceleration command from its last one.

    The target is command* = leader's planned acceleration + k_gap x (gap - standstill - gap_s x speed)
    + k_speed x (leader's speed - speed - gap_s x own acceleration), and the command moves toward it over one time
    gap: command += dt / gap_s x (command* - command). Clipped to the car's limits."""
    error = gap - s['standstill_m'] - gap_s * speed
    rate = leader_speed - speed - gap_s * acceleration
    wanted = command + DT / gap_s * (leader_planned + s['k_gap'] * error + s['k_speed'] * rate - command)
    return max(-s['brake_m_s2'], min(s['accel_m_s2'], wanted))


def reopen(command, speed, acceleration, leader_speed, gap, s=SETTINGS):
    """What a follower does when its leader's messages stop: open the gap back to the normal one, braking at most
    `reopen_m_s2`, unless the gap is unsafe without messages, when the bound for a silent leader takes over."""
    gentle = cacc(command, speed, acceleration, leader_speed, 0., gap, s['normal_gap_s'], s)
    return min(max(gentle, -s['reopen_m_s2']), following_bound(speed, leader_speed, gap, SILENT, s))


class Line:
    """A kinematic line of cars of ours for the tests of B1 to B3: positions and speeds stepped at 0.1 s, each
    follower by `cacc` under `following_bound`, hearing its leader's planned acceleration `delay_steps` late.

    `lead(t)` gives the first car's acceleration. `silent_from` cuts every message from that time on, so followers
    fall back to the 'silent' rule. Not SUMO and not physics: cars respond within one step."""

    def __init__(self, cars, speed, gap_s, settings=None, delay_steps=1, silent_from=None):
        self.s = dict(SETTINGS, enabled=True, short_gap_s=gap_s, **(settings or {}))
        self.n, self.delay_steps, self.silent_from = cars, delay_steps, silent_from
        spacing = self.s['standstill_m'] + gap_s * speed
        self.x = [-i * spacing for i in range(cars)]            # bumper positions: each car is a point
        self.v = [float(speed)] * cars
        self.a = [0.] * cars
        self.u = [0.] * cars                                     # each car's last command
        self.gap_s = gap_s
        self.sent = [[0.] * (delay_steps + 1) for _ in range(cars)]      # each car's recent planned accelerations
        self.t = 0.
        self.min_gap = math.inf
        self.hardest = [0.] * cars
        self.contact = False

    def step(self, lead_acceleration):
        s, talking = self.s, self.silent_from is None or self.t < self.silent_from - 1e-9
        plan = [max(-s['brake_m_s2'], min(s['accel_m_s2'], lead_acceleration))]
        for i in range(1, self.n):
            gap = self.x[i - 1] - self.x[i]
            if talking:
                heard = self.sent[i - 1][0]                     # what the leader planned `delay_steps` ago
                want = cacc(self.u[i], self.v[i], self.a[i], self.v[i - 1], heard, gap,
                            time_gap(TALKING, i, False, s), s)
                bound = following_bound(self.v[i], self.v[i - 1], gap, TALKING, s)
            else:
                want = reopen(self.u[i], self.v[i], self.a[i], self.v[i - 1], gap, s)
                bound = following_bound(self.v[i], self.v[i - 1], gap, SILENT, s)
            plan.append(max(-s['brake_m_s2'], min(want, bound, s['accel_m_s2'])))
        self.u = list(plan)
        for i in range(self.n):
            a = plan[i] if self.v[i] + plan[i] * DT >= 0. else -self.v[i] / DT
            self.x[i] += self.v[i] * DT + .5 * a * DT * DT
            self.v[i] = max(0., self.v[i] + a * DT)
            self.a[i] = a
            self.hardest[i] = min(self.hardest[i], a)
            self.sent[i] = self.sent[i][1:] + [plan[i]]
        gaps = [self.x[i - 1] - self.x[i] for i in range(1, self.n)]
        self.min_gap = min([self.min_gap] + gaps)
        self.contact = self.contact or any(g <= 0. for g in gaps)
        self.t = round(self.t + DT, 1)
        return gaps

    def run(self, lead, seconds):
        """Step for `seconds` with the first car's acceleration `lead(t)`; returns the gaps at the end."""
        gaps = []
        for _ in range(int(round(seconds / DT))):
            gaps = self.step(lead(self.t))
        return gaps

"""Close-following controller: one call per car per step, plain NumPy, for SUMO / chain-formation code to plug in.

    from traffic.close_follow import CloseFollower, Inputs
    ctl = CloseFollower.load('outputs/platoon-rl/run04/policy_selected.npz')   # or CloseFollower.cacc()
    accel = ctl.command(Inputs(gap_m=12., speed=26., accel=0., last_cmd=0., lead_speed=25.,
                               lead_packet_accel=-1., lead_packet_age_s=.05, time_gap_s=.4))

Inputs are what one car can know: its radar gap (bumper to bumper) and the car ahead's speed, its own state, the
newest packet from the car ahead (planned acceleration, age), optionally the newest packet from a broadcasting car
further ahead, and its own and the car ahead's braking limits and its actuator lag. The output is the acceleration
command (m/s^2) after the safety shield, so a caller can apply it directly. Every field may be a scalar or an array
(a batch of cars). The maths is the same as traffic/platoon_jax.py, where the policy was trained; the two are checked
against each other in tests/test_close_follow.py.

Steps are 50 ms. Call it every 50 ms; at other rates the learned policy is outside what it was trained on.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

S0, MARGIN, BUFFER, RADIO_BUDGET, BACKSTOP = 2.5, 1., 1., .2, 1.
U_MIN, U_MAX, DT = -8., 3., .05


@dataclass
class Inputs:
    gap_m: float                    # radar gap to the car ahead, bumper to bumper
    speed: float                    # own speed m/s
    accel: float                    # own measured acceleration
    last_cmd: float                 # own previous command
    lead_speed: float               # the car ahead's speed (radar)
    lead_packet_accel: float = 0.   # the car ahead's planned acceleration from its newest packet
    lead_packet_age_s: float = 1.   # how old that packet is (large = no radio)
    time_gap_s: float = .4          # requested time gap h (0.3-0.6 trained)
    brake_limit: float = 6.         # own braking capability, m/s^2 (positive)
    lead_brake_limit: float = 8.    # the car ahead's, from its packets; 8 if unknown (conservative)
    lag_s: float = .3               # own actuator lag
    bc_ahead: float = 0.            # 1 if a broadcasting car is ahead in the line
    bc_accel: float = 0.            # its broadcast acceleration
    bc_speed: float = 0.            # its broadcast speed
    bc_event: float = 0.            # 1 while it reports a braking/acceleration event
    bc_hops: float = 0.             # how many cars ahead it is
    bc_age_s: float = 1.
    place: float = 1.               # position in the line (1 = right behind the head car)


def _a(x):
    return np.asarray(x, dtype=np.float64)


def target_gap(i: Inputs):
    v, b, bl = _a(i.speed), _a(i.brake_limit), _a(i.lead_brake_limit)
    d = _a(i.lag_s) + RADIO_BUDGET
    safe = MARGIN + v * d + np.maximum(0., v ** 2 / (2 * b) - v ** 2 / (2 * bl))
    return np.maximum(S0 + _a(i.time_gap_s) * v, safe + BUFFER)


def shield_bound(i: Inputs):
    b, bl, v = _a(i.brake_limit), _a(i.lead_brake_limit), _a(i.speed)
    d = _a(i.lag_s) + np.clip(_a(i.lead_packet_age_s), RADIO_BUDGET, 1.)
    room = np.maximum(0., _a(i.gap_m) - MARGIN + _a(i.lead_speed) ** 2 / (2 * bl))
    over = v - (-b * d + np.sqrt((b * d) ** 2 + 2 * b * room))
    return np.where(over > BACKSTOP, np.maximum(-over / .1, -b), np.inf)


def observe(i: Inputs):
    gap, v, vl = _a(i.gap_m), _a(i.speed), _a(i.lead_speed)
    h = _a(i.time_gap_s)
    e = gap - S0 - h * v
    ahead = _a(i.bc_ahead)
    f = [gap / 20., np.clip(e, -20, 20) / 5., v / 30., _a(i.accel) / 5., (vl - v) / 5., _a(i.lead_packet_accel) / 5.,
         np.minimum(_a(i.lead_packet_age_s), 1.) / .5, ahead, _a(i.bc_accel) * ahead / 5.,
         (_a(i.bc_speed) - v) * ahead / 5., _a(i.bc_event) * ahead, _a(i.bc_hops) * ahead / 8.,
         np.minimum(_a(i.bc_age_s), 1.) * ahead / .5, h / .6, _a(i.last_cmd) / 5., _a(i.place) / 8.,
         np.clip((v - vl) / np.maximum(gap, .5), -2, 5), np.clip(gap - target_gap(i), -20, 20) / 5.,
         np.clip(shield_bound(i) - _a(i.last_cmd), -10, 10) / 5.]
    return np.stack(np.broadcast_arrays(*f), -1)


@dataclass
class CloseFollower:
    layers: list = field(default_factory=list)     # [(W, b)] of the learned policy; empty = tuned CACC
    kp: float = .7
    kd: float = 6.

    @classmethod
    def load(cls, path):
        d = np.load(path)
        n = len([k for k in d.files if k.startswith('w')])
        return cls([(d[f'w{j}'], d[f'b{j}']) for j in range(n)])

    @classmethod
    def cacc(cls, kp=.7, kd=6.):
        """The tuned CACC baseline (same spacing target and shield)."""
        return cls([], kp, kd)

    def raw(self, i: Inputs):
        if not self.layers:
            v, h = _a(i.speed), _a(i.time_gap_s)
            e = _a(i.gap_m) - target_gap(i)
            ed = _a(i.lead_speed) - v - h * _a(i.accel)
            ff = np.where(_a(i.lead_packet_age_s) <= .3 + 1e-4, _a(i.lead_packet_accel), 0.)
            u = _a(i.last_cmd) + DT / h * (-_a(i.last_cmd) + self.kp * e + self.kd * ed + ff)
            return np.clip(u, U_MIN, U_MAX)
        x = observe(i)
        for w, b in self.layers[:-1]:
            x = np.tanh(x @ w + b)
        a = np.clip((x @ self.layers[-1][0] + self.layers[-1][1])[..., 0], -1, 1)
        return np.where(a < 0, -a * U_MIN, a * U_MAX)

    def command(self, i: Inputs, shield=False):
        """Acceleration command within the car's braking limit. `shield=True` adds the worst-case backstop; it is off
        by default because on held-out sets it never prevented a collision and, at high packet loss, made both RL and
        CACC jerky and string-unstable (documentation/learned-close-following-v02.md)."""
        u = np.minimum(self.raw(i), shield_bound(i)) if shield else self.raw(i)
        return np.maximum(u, -_a(i.brake_limit))

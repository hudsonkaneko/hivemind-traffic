"""Hive-mind MAPPO plan v01, Phase 1: the benchmark's environment with two additions that are off by default.

`HivemindEnv` is `HighwayFlowRLV14Env`, the class the benchmark already runs (experiments/run_highway_flow_rl_v14.
env_for), and it changes nothing of it unless asked:

1. **The report carries the call measurements** when a cooperative driver has attached itself
   (`hivemind_attach`, called by traffic/hivemind_driver.RuleExpert at the start of an episode). With any other
   driver nothing attaches and the report is V14's, key for key.
2. **The gap table** (traffic/hivemind_gaps.py): the following bound between two of our cars. It is applied only
   when `hive_gaps` holds settings with `enabled` true. Decisions H-1 to H-3 are the user's and are not answered,
   so nothing in this repository sets it: it exists for the unit tests and for the day those are answered.

Messages between cars are not here. The status messages are V14's own, untouched. Calls travel on the driver's
traffic/hivemind_channel.Channel, which is a model of a radio, not a change to the simulator.

So an episode run in this class with expert v12, or with rule:hivemind-v01 with calls off, must give the same trace
as the same row in V14. The Phase 1 code check tests exactly that.
"""
from __future__ import annotations

from contextlib import contextmanager

import numpy as np

from environments import highway_environment_v05 as _v05_module
from environments import highway_flow_env as _flow_module
from environments.highway_flow_rl_v14_env import HighwayFlowRLV14Env
from traffic import hivemind_gaps as gaps

SCHEMA = 'hivemind_env_v01'


def pair_constraints(current, ours, age_of, settings):
    """`current` (an acceleration_constraints function) with the gap table's following bound for a pair of our
    cars. `ours()` gives the controlled cars now; `age_of(follower, leader)` the age in seconds of the leader's last
    message to the follower, or None. Any other pair, and every other bound, is `current`'s own."""
    def constraints(state, front, merge_distance):
        bounds, ceiling = current(state, front, merge_distance)
        cars = ours()
        if not front or state.get('id') not in cars or front.get('id') not in cars:
            return bounds, ceiling
        who = gaps.kind(front['id'], cars, age_of(state['id'], front['id']), settings)
        leader = max(0., state['speed'] + front['relative_speed_m_s'])
        bounds = dict(bounds, following=gaps.following_bound(state['speed'], leader, front['bumper_gap_m'], who,
                                                             settings))
        return bounds, float(np.clip(min(2., *(v for v in bounds.values() if v is not None)), -4.5, 2.))
    return constraints


class HivemindEnv(HighwayFlowRLV14Env):
    """V14, with the call measurements in its report and the gap table behind a switch. See the module text."""

    hive_driver = None           # the cooperative driver of this episode, once it has attached
    hive_gaps = None             # gap-table settings; None or enabled False: V14's own bound
    _hive_patched = False

    _hive_row_loss = None        # the row's own packet loss, while a driver's `status_loss` stands in for it

    def reset(self, seed=None, options=None):
        self.hive_driver, self.hive_gaps = None, None
        if self._hive_row_loss is not None:
            self.packet_loss, self._hive_row_loss = self._hive_row_loss[0], None
        return super().reset(seed=seed, options=options)

    def hivemind_attach(self, driver):
        """A cooperative driver announces itself for this episode; `report()` then carries its measurements. A
        driver that follows by the gap table brings the table's settings with it, and the environment's following
        bound between two of our cars then uses them (decision H-1, taken as recommended on November 30, 2026).
        Its `status_loss`, if set, is the share of status messages lost for the rest of the episode (V14's own
        packet loss, drawn as V14 draws it): the hard-braking test with lost messages."""
        self.hive_driver = driver
        gaps = (getattr(driver, 'hive', None) or {}).get('gaps')
        self.hive_gaps = dict(gaps) if gaps and gaps.get('enabled') else None
        loss = (self.hive_gaps or {}).get('status_loss')
        if loss is not None:
            if not 0. <= loss <= 1.:
                raise ValueError('status_loss is a share between 0 and 1')
            if self._hive_row_loss is None:
                self._hive_row_loss = (getattr(self, 'packet_loss', 0.),)
            self.packet_loss = float(loss)

    def report(self):
        result = super().report()
        if self.hive_driver is not None:
            result['hivemind'] = self.hive_driver.hive_report()
        return result

    def _message_age(self, follower, leader):
        """Seconds since `leader`'s last status message reached `follower` (V14's own inbox), or None."""
        message = (self.inbox.get(follower) or {}).get(leader)
        return None if message is None else self.time - message['time']

    @contextmanager
    def _drive_limited(self):
        """V14's guard, and with the gap table on, its following bound between two of our cars."""
        with super()._drive_limited():
            if not (self.hive_gaps or {}).get('enabled') or self._hive_patched:
                yield
                return
            before = (_v05_module.acceleration_constraints, _flow_module.acceleration_constraints)
            settings = dict(gaps.SETTINGS, **self.hive_gaps)
            self._hive_patched = True
            _v05_module.acceleration_constraints, _flow_module.acceleration_constraints = (
                pair_constraints(f, lambda: set(self.agents), self._message_age, settings) for f in before)
            try:
                yield
            finally:
                _v05_module.acceleration_constraints, _flow_module.acceleration_constraints = before
                self._hive_patched = False

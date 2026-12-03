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

Two more additions for the showcase's close line (the user, December 2, 2026: "Yes, build it"), both off unless
asked for:

3. **Staged traffic** (traffic/hivemind_stage.py). With `hive_stage` set, the episode's cars are the scene's, placed
   by hand, in place of the benchmark's seeded traffic. experiments/hivemind_pool sets it from a row that carries a
   `stage`. A staged episode is a demonstration, not a benchmark row.
4. **Status messages that arrive late or not at all**, for a check of the close line: the gap table's settings
   `status_delay_steps` and `status_silent`. They act on V14's own status messages as they are delivered, and only
   while a driver that set them is attached.
"""
from __future__ import annotations

import json
import math
from contextlib import contextmanager

import numpy as np

from environments import highway_environment_v05 as _v05_module
from environments import highway_flow_env as _flow_module
from environments.highway_flow_rl_v14_env import HighwayFlowRLV14Env
from traffic import hivemind_gaps as gaps

SCHEMA = 'hivemind_env_v01'


class _Held(dict):
    """One car's inbox while a status fault is staged: every delivery goes through the environment first."""

    def __init__(self, env, current):
        super().__init__(current)
        self._env = env

    def __setitem__(self, sender, message):
        self._env._hive_deliver(self, sender, message)


def pair_constraints(current, ours, age_of, settings):
    """`current` (an acceleration_constraints function) with the gap table's following bound for a pair of our
    cars. `ours()` gives the cars that follow by the table now (every controlled car, or the table's `members`);
    `age_of(follower, leader)` the age in seconds of the leader's last message to the follower, or None. Any other
    pair, and every other bound, is `current`'s own."""
    def constraints(state, front, merge_distance):
        bounds, ceiling = current(state, front, merge_distance)
        cars = ours()
        if not front or state.get('id') not in cars or front.get('id') not in cars:
            return bounds, ceiling
        age = age_of(state['id'], front['id'])
        who = gaps.kind(front['id'], cars, age, settings)
        leader = max(0., state['speed'] + front['relative_speed_m_s'])
        bounds = dict(bounds, following=gaps.following_bound(state['speed'], leader, front['bumper_gap_m'], who,
                                                             settings, age))
        return bounds, float(np.clip(min(2., *(v for v in bounds.values() if v is not None)), -4.5, 2.))
    return constraints


class HivemindEnv(HighwayFlowRLV14Env):
    """V14, with the call measurements in its report and the gap table behind a switch. See the module text."""

    hive_driver = None           # the cooperative driver of this episode, once it has attached
    hive_gaps = None             # gap-table settings; None or enabled False: V14's own bound
    hive_stage = None            # a staged scene (traffic/hivemind_stage.py); None: the benchmark's seeded traffic
    _hive_patched = False

    _hive_row_loss = None        # the row's own packet loss, while a driver's `status_loss` stands in for it
    _hive_faults = None          # staged status faults: dict(delay=decisions, silent=(cars, from s)), or None
    _hive_fault_log = None       # ...and what they did: messages withheld and messages delivered late

    def reset(self, seed=None, options=None):
        self.hive_driver, self.hive_gaps = None, None
        self._hive_faults, self._hive_fault_log, self._hive_pending, self._hive_advances = None, None, [], 0
        if self._hive_row_loss is not None:
            self.packet_loss, self._hive_row_loss = self._hive_row_loss[0], None
        return super().reset(seed=seed, options=options)

    def _write_demand(self, path, seed):
        """The benchmark's seeded traffic, or with `hive_stage` set, the staged scene's."""
        if self.hive_stage is None:
            return super()._write_demand(path, seed)
        from traffic import hivemind_stage
        self.population_manifest = hivemind_stage.write(
            path, self.graph, self.hive_stage, controlled_count=self.controlled_count,
            total_vehicles=self.total_vehicles, speed_limit_m_s=self.speed_limit_m_s,
            horizon_seconds=self.horizon * .1, seed=seed,
            controlled_car_follow_model=getattr(self, 'controlled_car_follow_model', 'ACC'))
        self.merge_agents = ()                               # a staged scene's cars all start on the main road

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
        delay, silent = (self.hive_gaps or {}).get('status_delay_steps'), (self.hive_gaps or {}).get('status_silent')
        if delay or silent:
            if isinstance(delay, bool) or (delay is not None and (not isinstance(delay, int) or not 0 <= delay <= 5)):
                raise ValueError('status_delay_steps is a whole number of decisions, 0 to 5')
            cars, start = silent if silent else ((), math.inf)
            self._hive_faults = dict(delay=int(delay or 0), silent=(frozenset(cars), float(start)))
            self._hive_fault_log = dict(withheld=0, late=0)
            self.inbox = {car: _Held(self, box) for car, box in self.inbox.items()}

    def hive_start(self):
        """A staged scene's start, once its close-following driver has attached and before its first step: the
        radios are on, and each car's limit is the gap table's.

        Every car is given one status message from every car of ours in range, as it would hold a step into any
        drive (V14 delivers the first only after the first step, so at the first decision every leader would count
        as silent). Returns {car: its acceleration limit now}, for the driver's first decision."""
        if self.hive_stage is None or self.steps:
            raise RuntimeError('Only a staged scene is started this way, and only before its first step')
        if self.communication != 'none':
            for receiver in self.agents:
                mine = self.states[receiver]
                for sender in self.agents:
                    other = self.states[sender]
                    if sender == receiver or math.hypot(other['x'] - mine['x'], other['y'] - mine['y']) > 150:
                        continue
                    first = dict(time=self.time, x=other['x'], y=other['y'], speed=other['speed'],
                                 acceleration=other['acceleration'],
                                 requires_merge=float(self.merge_distance(other) is not None), request=0.,
                                 lane_intent=0)
                    dict.__setitem__(self.inbox[receiver], sender, first)
                    self.stats['delivered_messages'] += 1
                    self.stats['delivered_bytes'] += len(json.dumps(first, sort_keys=True,
                                                                    separators=(',', ':')).encode())
        limits = {}
        with self._drive_limited():
            for agent in self.agents:
                state = self.states[agent]
                front = self._context(agent)['neighbors']['own']['front']
                limits[agent] = float(_flow_module.acceleration_constraints(state, front,
                                                                            self.merge_distance(state))[1])
        return limits

    def _hive_deliver(self, box, sender, message):
        """A status message on its way into a car's inbox while a fault is staged. A silent car's message is
        withheld: V14 has not counted it yet and counts it as delivered right after this call, so the counts are
        put right here. A late one waits `delay` more decisions (`_advance` hands it over)."""
        cars, start = self._hive_faults['silent']
        if sender in cars and message['time'] >= start - 1e-9:
            size = len(json.dumps(message, sort_keys=True, separators=(',', ':')).encode())
            self.stats['delivered_messages'] -= 1
            self.stats['delivered_bytes'] -= size
            self.stats['dropped_messages'] += 1
            self._hive_fault_log['withheld'] += 1
        elif self._hive_faults['delay']:
            self._hive_pending.append((self._hive_advances + self._hive_faults['delay'], box, sender, message))
            self._hive_fault_log['late'] += 1
        else:
            dict.__setitem__(box, sender, message)

    def _advance(self):
        """V14's step of SUMO. With late status messages staged, the ones now due reach their inboxes here: V14
        delivers a step's messages right after this call, so a message held one decision is read one decision
        later than usual."""
        result = super()._advance()
        if self._hive_faults is not None:
            self._hive_release()
        return result

    def _hive_release(self):
        """One more step of SUMO has run: the late messages now due go into their inboxes."""
        self._hive_advances += 1
        due = [item for item in self._hive_pending if item[0] <= self._hive_advances]
        self._hive_pending = [item for item in self._hive_pending if item[0] > self._hive_advances]
        for _, box, sender, message in due:
            dict.__setitem__(box, sender, message)

    def _hive_ours(self):
        """The cars that follow by the gap table now: every car of ours, or the table's `members`."""
        members = (self.hive_gaps or {}).get('members')
        return set(self.agents) if members is None else set(self.agents) & set(members)

    def report(self):
        result = super().report()
        if self.hive_driver is not None:
            result['hivemind'] = self.hive_driver.hive_report()
            if self._hive_fault_log is not None:
                result['hivemind']['status_faults'] = dict(self._hive_fault_log)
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
                pair_constraints(f, self._hive_ours, self._message_age, settings) for f in before)
            try:
                yield
            finally:
                _v05_module.acceleration_constraints, _flow_module.acceleration_constraints = before
                self._hive_patched = False

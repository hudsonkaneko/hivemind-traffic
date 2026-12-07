"""Ceiling probe (driver `rule:expert-v12-refprobe`): a ramp car that drives the merge gate's own band.

Not a candidate driver. It answers one question about rows of la-sections-01 that no driver has passed (56, 58,
59): can a ramp car that ignores expert v12's gap test and drives the middle of the gate's band (the follow-gate
reference and the environment's road target, traffic/highway_flow_rl_v14_follow_gate.py) pass the merge gate there,
with expert v12's following terms still in every decision and our other cars reacting as v12 does?

At a yield entry the ramp car is committed from its first decision (so v3's projections show it to our other cars as
a leader), with no rear car named (so v8's decide does not hold it at its speed), and its target is the middle of
the band. Everything else is expert v12's.

**What it showed** (development checks rp1 and rpall, December 6, 2026): on rows 56 and 64 every ramp car matches the
band for the first time, and the rows fail only on headway (our car behind the merging car keeps 1.19 and 1.29 s; 1.5 s
needed). On the 48 seed 1-4 merge rows it passes 23 (v12: 40), with collisions in 11 rows and emergency braking in 2 more.
"""
from __future__ import annotations

from traffic import v16_rule_expert_v12 as v12

DRIVER = 'rule:expert-v12-refprobe'


class RuleExpert(v12.RuleExpert):
    """rule:expert-v12-refprobe: see the module text."""

    def __init__(self, env_source, *, record=True, hive=None, name=DRIVER, settings=None):
        super().__init__(env_source, record=record)
        self.name = name

    @staticmethod
    def _gate(env, agent):
        cache = (getattr(env, '_v14_cache', None) or {}).get(agent) or {}
        return (cache.get('target') or {}).get('follow_gate') or {}

    def _target(self, env, agent, state):
        gate = self._gate(env, agent)
        low, high = gate.get('lower_m_s'), gate.get('upper_m_s')
        if gate.get('yield_entry') and isinstance(low, (int, float)) and isinstance(high, (int, float)):
            return .5 * (low + high), 'refprobe'
        return super()._target(env, agent, state)

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        decision = super()._junction(env, agent, state, entry, rears, in_maneuver)
        if decision is None or not self._gate(env, agent).get('yield_entry'):
            return decision
        out = dict(decision, committed=True, probe=True)
        self._commit[agent] = out
        return dict(out, rear=None)

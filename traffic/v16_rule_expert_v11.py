"""The v16 rule expert v11: expert v10 without its change 2 (v9 with only the shorter merge time gap).

Plan v16; the user's goal of November 28, 2026 (a /goal in the main Claude session): "using test benchmarks, keep going
until the vehicle can pass atleast 90%". v11 is a new driver id that imports experts v8 and v10 and changes neither.
Everything v11 doesn't name below is v10's: v10's change 1 (merge time gap 1.2 s while the car's merge is pending) and
v9's gap selection, run-up and following.

Why (v10's SUMO records, development steps dev-05, dev-b-03 and dev-c-02, re-graded). v10 passed 141 of 154, as v9
did: it gained development row 0 and lost development-b row 0. There agent_0 followed ramp_0 0.5 m/s under the
environment's following bound (v10's change 2); when ramp_0 braked hard at 11.6 s, the environment's drive ceiling
fell to -1.68 m/s^2 for one decision and the request followed it, a raw requested and realized jerk of 13.8 m/s^3 (the
gate allows 5). Under v9 (margin 1.0 m/s) the same brake left the ceiling at 1.75 m/s^2.

The change: v10's change 2 is reverted. `merge_bound_margin_m_s` is v3's `bound_margin_m_s` (1.0 m/s), so the bound
term is v3's while the car merges too, and the steady gap is the bound term's 1.5 v + 4.5 m, 1 m inside the band's
far edge. The earlier uncharged checks of change 1 alone (outputs/highway-merge-v16/code-check-v10-c and -d, run with
this rule under the id 'rule:expert-v10' before change 2 was added): development row 0 0.925 of samples (passes),
development row 14 0.846, development-c row 0 0.787 and development-c row 36 0.836 (fail).

v8's decide (the same code object) runs with v11's SETTINGS and a compose that passes them to v10's compose.

The driver id carries a version: change a rule or SETTINGS and the id must change with it, since results are keyed by
driver id.
"""
from __future__ import annotations

import types

from traffic import v15_rule_expert as v3
from traffic import v16_rule_expert_v8 as v8
from traffic import v16_rule_expert_v10 as v10

DRIVER = 'rule:expert-v11'
SETTINGS = dict(v10.SETTINGS, merge_bound_margin_m_s=v3.SETTINGS['bound_margin_m_s'])   # v11: v10's change 2 reverted
NEW_SETTINGS = v10.NEW_SETTINGS
CHANGED_SETTINGS = v10.CHANGED_SETTINGS


def compose(*args, s=SETTINGS, **kwargs):
    """v10's compose with v11's settings."""
    return v10.compose(*args, s=s, **kwargs)


def _with_v11_names(function):
    """The same code object with SETTINGS and compose resolved to v11's."""
    names = dict(function.__globals__, SETTINGS=SETTINGS, compose=compose)
    copy = types.FunctionType(function.__code__, names, function.__name__, function.__defaults__,
                              function.__closure__)
    copy.__doc__, copy.__qualname__ = function.__doc__, 'RuleExpert.decide'
    return copy


class RuleExpert(v10.RuleExpert):
    """Expert v11: v10's driver with v3's following-bound margin while merging."""

    decide = _with_v11_names(v8.RuleExpert.decide)

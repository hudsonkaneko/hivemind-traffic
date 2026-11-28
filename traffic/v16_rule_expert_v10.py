"""The v16 rule expert v10: expert v9 with closer following while the car's merge is pending.

Plan v16; the user's goal of November 28, 2026 (a /goal in the main Claude session): "using test benchmarks, keep going
until the vehicle can pass atleast 90%". v10 is a new driver id that imports experts v5, v8 and v9 and changes none of
them. Everything v10 doesn't name below is v9's (v7's gap selection, v8's run-up toward the planned arrival, v5's
following and free-road changes).

Why (v9's SUMO records on the 154 development rows, re-graded). Behind a leader, the gate's road target is the speed at
which the gap is the planner's required gap, (gap - 2.5) / 1.5 m/s, whatever the leader's speed, and the band reaches
2 m/s below it; a car at its leader's speed is inside the band only while the gap is at most 1.5 v + 5.5 m. v5's IDM
spacing while merging (`merge_time_gap_s` 1.6 s, `merge_min_gap_m` 3.0 m) holds s* = 3 + 1.6 v m, plus v dv / (2
sqrt(a b)) while closing: beyond 1.5 v + 5.5 m above about 25 m/s, and earlier when the leader is slower. On
development-c row 0 (I-110) agent_7 followed agent_0 and then main_0 at 25-35 m at 12.4-14.6 m/s, closing at about
2 m/s, with IDM the binding term; 67 of 161 samples missed, all below the band.

The changes, both only while the car's merge is pending (v5's `merging`):
1. **Merge time gap 1.2 s** (v5: 1.6; v3 outside a merge: 1.8). The minimum gap stays 3.0 m. In steady following
   s* = 3 + 1.2 v m is then below the gap at which v3's following-bound term holds the car, so that term sets the gap.
   Closing on a slower leader, IDM's dynamic term is unchanged.
2. **Following-bound margin 0.5 m/s** (v3: 1.0): the bound term keeps the speed 0.5 m/s under the environment's bound
   vL + 0.5 (gap - 2.5 - 1.5 v), so the steady gap is 1.5 v + 3.5 m, 2 m inside the band's far edge, with a time
   headway of 1.5 + 3.5 / v s (the per-car route gate needs 1.5 s). Closing on a slower leader, the band's near edge
   can sit within 0.5 m/s of the environment's bound (development-c row 0 at 30 s: 0.3 m/s).
Uncharged two-row checks, re-graded (outputs/highway-merge-v16/code-check-v10-*, change 1 alone, and
code-check-v10m-*, both): development row 0 0.596 (v9) to 0.925 and 1.0 of samples (passes with both), development
row 14 0.662 to 0.846 and 0.861, development-c row 0 0.591 to 0.787 and 0.849 (both still fail); development-c row 36
unchanged (0.836).

v8's decide (the same code object) runs with v10's SETTINGS and a compose that passes them to v5's compose; v8's
decide calls compose without settings, so v5's would otherwise apply. Every decision is recorded as v8's are.

The driver id carries a version: change a rule or SETTINGS and the id must change with it, since results are keyed by
driver id.
"""
from __future__ import annotations

import types

from traffic import v16_rule_expert_v5 as v5
from traffic import v16_rule_expert_v8 as v8
from traffic import v16_rule_expert_v9 as v9

DRIVER = 'rule:expert-v10'
SETTINGS = dict(v9.SETTINGS, merge_time_gap_s=1.2,   # v10 change 1 (v5: 1.6)
                merge_bound_margin_m_s=0.5)   # v10 change 2 (v3: 1.0)
NEW_SETTINGS = v9.NEW_SETTINGS + ('merge_bound_margin_m_s',)
CHANGED_SETTINGS = ('merge_time_gap_s',)


def compose(*args, s=SETTINGS, merge=False, **kwargs):
    """v5's compose with v10's settings (change 1) and, while the car merges, v10's following-bound margin (change 2)."""
    if merge:
        s = dict(s, bound_margin_m_s=s['merge_bound_margin_m_s'])
    return v5.compose(*args, s=s, merge=merge, **kwargs)


def _with_v10_names(function):
    """The same code object with SETTINGS and compose resolved to v10's."""
    names = dict(function.__globals__, SETTINGS=SETTINGS, compose=compose)
    copy = types.FunctionType(function.__code__, names, function.__name__, function.__defaults__,
                              function.__closure__)
    copy.__doc__, copy.__qualname__ = function.__doc__, 'RuleExpert.decide'
    return copy


class RuleExpert(v9.RuleExpert):
    """Expert v10: v9's driver with v10's merge time gap (change 1)."""

    decide = _with_v10_names(v8.RuleExpert.decide)

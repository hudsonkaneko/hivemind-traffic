"""The v16 rule expert v9: expert v7's front gap with expert v8's run-up toward the planned arrival.

Plan v16; the user's goal of November 28, 2026 (a /goal in the main Claude session): "using test benchmarks, keep going
until the vehicle can pass atleast 90%". v9 is a new driver id that imports experts v5, v7 and v8 and changes none of
them: its gap selection and junction are v7's (traffic/v16_rule_expert_v7.py: a car ahead of the gap holds the crossing
until its rear is the planner's required gap ahead, never longer than v3's 1.0 s after its front passes, and only for
the gap v3 would enter) and its decide is v8's (traffic/v16_rule_expert_v8.py: in the last 3.0 s before the planned
arrival, the constant acceleration that reaches the stop line at that arrival). Everything else is v5's.

Why. Both changes act on the one failure that dominates v5's records outside the original 70 development rows: of
v5's 13 merge-quality failures on the 154 development rows, 9 miss most of their samples between the commit and the
stop line, because the car is more than 2 m/s behind the gate's restarted follow reference when it commits and its
run-up is held to about the reference's own rate. v7 commits sooner behind a fast car (the reference has had less time
to rise); v8 starts moving toward the arrival instead of holding or braking. v7 was rejected after development step
dev-03 under the rule set before that run (it passed 63 of the 70 development rows, v5 64: on row 37 it finished the
merge 0.5 s sooner and the gate's window took in one more sample of the wait) and was never run on the other sets.
Uncharged two-row checks, re-graded: v7 passed development-b rows 36 and 38 and development-c row 39 (v5 failed all
three) and failed development-c row 11 (0.87 of samples); v8 alone passed development-c row 11 (0.994).

The driver id carries a version: change a rule or SETTINGS and the id must change with it, since results are keyed by
driver id.
"""
from __future__ import annotations

from traffic import v16_rule_expert_v5 as v5
from traffic import v16_rule_expert_v7 as v7
from traffic import v16_rule_expert_v8 as v8

DRIVER = 'rule:expert-v9'
SETTINGS = dict(v5.SETTINGS, **{k: v7.SETTINGS[k] for k in v7.NEW_SETTINGS},
                **{k: v8.SETTINGS[k] for k in v8.NEW_SETTINGS})
NEW_SETTINGS = v7.NEW_SETTINGS + v8.NEW_SETTINGS


class RuleExpert(v7.RuleExpert):
    """Expert v9: v7's gap selection and junction (its own module's settings) with v8's decide (v8's settings)."""

    decide = v8.RuleExpert.decide

"""Hive-mind MAPPO plan v01, Phase 1: the first batch of scenarios (P1), as rows the benchmark's runner can run.

The plan lists 26 scenarios. Phase 0 moved three, so the first batch is A1, A2, A5, B1, B2, B4, C1, C2, C3 and D4
(documentation/hivemind-mappo-plan-v01.md, "Scenarios"). This module turns the ones that can run today into rows of
a new row set, `hivemind-p1`, with their own seeds. They are never mixed into the benchmark's 14 cases.

What can run today, and what cannot:
- **A1, A2, A5 (calls) and C1 to C3 (radio faults): built.** They reuse the benchmark's own roads and its own
  demand generator. Only the number of our cars, the seed and the channel's faults differ. The demand generator
  nests its choices: the same seed gives the same traffic whatever share of it is ours, so A2's shares (4, 8, 12 and
  16 of 16) are the same cars on the same road.
- **D4 (who pays): a measurement, not a row.** Every row reports it (traffic/hivemind_metrics).
- **B1, B2, B4 (close following): specified, not runnable.** They need the gap table switched on, which waits for
  decisions H-1 to H-3, and B2 and B4 need a scripted leader and a scripted cut-in that are not built. They are
  listed in `BLOCKED` with what each needs; the arithmetic of B1 to B3 is tested on a kinematic line in
  tests/test_hivemind_gaps.py.

Seeds 7,400,001 to 7,499,999 are reserved for `hivemind-*` rows in the coordination master (November 29, 2026). No
other code or record uses them.

A row is the benchmark's own row dict (traffic/highway_flow_rl_v12_contract.la_row, or the I-110 validation row with
its count changed) with two extra keys: `scenario` (its id) and `hivemind` (the channel faults, read by
experiments/hivemind_pool when it builds the driver). A row whose road and share of our cars equal a benchmark case
keeps that case's own id (8 of 16 on each road), so it is graded as that case is; the row set and the seeds are what
keep it apart.
"""
from __future__ import annotations

from copy import deepcopy

ROW_SET = 'hivemind-p1'
SEEDS = tuple(range(7400001, 7400006))          # five seeds to start; inside the reserved 7,400,001 to 7,499,999
PASADENA, ADAMS = 'la-110-nb-pasadena-onramp', 'la-110-sb-adams-onramp'
I110 = 'v05-validation-i110-merge'
TOTAL = 16

# (scenario id, road, our cars of 16, channel faults)
SCENARIOS = (
    ('A1-pasadena-16of16', PASADENA, 16, {}),
    ('A1-adams-16of16', ADAMS, 16, {}),
    ('A2-pasadena-4of16', PASADENA, 4, {}),
    ('A2-pasadena-8of16', PASADENA, 8, {}),
    ('A2-pasadena-12of16', PASADENA, 12, {}),
    ('A2-adams-4of16', ADAMS, 4, {}),
    ('A2-adams-8of16', ADAMS, 8, {}),
    ('A2-adams-12of16', ADAMS, 12, {}),
    ('A5-i110-8of16', I110, 8, {}),
    ('A5-i110-16of16', I110, 16, {}),
    ('C1-pasadena-8of16-loss-10', PASADENA, 8, dict(loss=.1)),
    ('C1-pasadena-8of16-loss-30-late-300ms', PASADENA, 8, dict(loss=.3, delay_steps=4)),
    ('C1-i110-8of16-loss-10', I110, 8, dict(loss=.1)),
    ('C1-i110-8of16-loss-30-late-300ms', I110, 8, dict(loss=.3, delay_steps=4)),
    ('C2-pasadena-8of16-helper-goes-silent', PASADENA, 8, dict(silence_helper_after_s=1.)),
    ('C2-i110-8of16-helper-goes-silent', I110, 8, dict(silence_helper_after_s=1.)),
    ('C3-pasadena-8of16-no-messages-3s', PASADENA, 8, dict(outage=(50, 80))),
    ('C3-i110-8of16-no-messages-3s', I110, 8, dict(outage=(50, 80))),
)
BLOCKED = dict(
    B1='a line of our cars at 0.6, 0.4 and 0.3 s: needs the gap table on (decisions H-1 to H-3)',
    B2='the first car brakes as hard as it can: needs the gap table on and a scripted braking leader',
    B4='a human driver cuts into the line: needs the gap table on and a scripted cut-in',
)


def _la_row(road, controlled, seed):
    from traffic.highway_flow_rl_v12_contract import la_row
    return la_row((road, 'merge', 'medium', controlled, TOTAL, 2, 'local', 0., False, seed), 'validation',
                  'model_exact')


def _i110_row(cfg, controlled, seed):
    row = deepcopy(next(r for r in cfg['validation_rows'] if r['case']['id'] == I110))
    if row['total_vehicles'] != TOTAL:
        raise ValueError(f'{I110}: expected {TOTAL} vehicles')
    if controlled != row['controlled_count']:                  # the benchmark's own case keeps its own name
        row['case'] = dict(row['case'], id=f'{I110}-{controlled}of{TOTAL}')
    row.update(controlled_count=controlled, seed=seed)
    return row


def rows(cfg):
    """The `hivemind-p1` rows: every scenario at every seed. Row index = scenario index x seeds + seed index."""
    out = []
    for name, road, controlled, faults in SCENARIOS:
        for seed in SEEDS:
            row = _i110_row(cfg, controlled, seed) if road == I110 else _la_row(road, controlled, seed)
            row.update(scenario=name, hivemind={k: (list(v) if isinstance(v, tuple) else v)
                                                for k, v in faults.items()})
            out.append(row)
    return out


# --------------------------------------------------------------------------- Phase 3 and Phase 4 row sets
# Fresh seeds, all inside the reserved 7,400,001 to 7,499,999, and none shared between two sets:
# - `hivemind-train` (240 rows): the ten fault-free scenarios and the two with 10% of messages lost, at 20 seeds.
#   The learned call policy is trained on these and on nothing else.
# - `hivemind-val` (60 rows): the ten fault-free scenarios at 6 seeds. Phase 3's comparison of the learned
#   policies with the rule driver. Seen once per policy; it also picks the policy Phase 4 runs.
# - `hivemind-held-out` (100 rows): the ten fault-free scenarios at 8 seeds, and the four message-loss scenarios
#   at 5 of those seeds. Phase 4's fresh check, run once.
TRAIN_SET, VAL_SET, HELD_OUT_SET = 'hivemind-train', 'hivemind-val', 'hivemind-held-out'
# Plan v02 (documentation/hivemind-mappo-plan-v02.md), Phase 3's fresh validation set: the ten fault-free scenarios
# at 10 seeds no driver of this track has been run or shaped on. 100 rows, 30 traffic patterns. It runs in Phase 3's
# steps only and is used at most twice (experiments/hivemind_benchmark.py holds both guards).
VAL2_SET = 'hivemind-val2'
# Plan v02, decision H-23: the confirmation rows for the call's time limit. The I-110 lane end only, with 8 and 16
# of the 16 cars ours, at 20 seeds no driver of this track has been run or shaped on: 40 rows, 20 traffic patterns
# (rows 0 to 19 at 8 of 16, rows 20 to 39 at 16 of 16). They run once, in their own step
# (experiments/hivemind_benchmark.py holds the guards; experiments/hivemind_confirm.py fixes the test beforehand).
# Seeds 7,404,001 to 7,404,020 are left for the held-out set plan v02 names for its Phase 4.
CONFIRM_SET = 'hivemind-confirm-i110'
_CLEAN = tuple(s for s in SCENARIOS if not s[3])
_LOSS_10 = tuple(s for s in SCENARIOS if s[3] == dict(loss=.1))
_LOSS = tuple(s for s in SCENARIOS if 'loss' in s[3])
MORE = {
    TRAIN_SET: ((_CLEAN + _LOSS_10, tuple(range(7400101, 7400121))),),
    VAL_SET: ((_CLEAN, tuple(range(7401001, 7401007))),),
    # the message-loss rows reuse five of the fault-free seeds, so each has its fault-free twin for expert v12
    HELD_OUT_SET: ((_CLEAN, tuple(range(7402001, 7402009))), (_LOSS, tuple(range(7402001, 7402006)))),
    VAL2_SET: ((_CLEAN, tuple(range(7403001, 7403011))),),
    CONFIRM_SET: ((tuple(s for s in _CLEAN if s[1] == I110), tuple(range(7405001, 7405021))),),
}
# --------------------------------------------------------------------------- the showcase's staged scenes
# The user, December 2, 2026: "Yes, build it" (the close line; documentation/hivemind-showcase-driving-v01.md,
# piece 1). A staged row is a demonstration: its cars are placed by hand (traffic/hivemind_stage.py), not drawn from
# its seed, and its outcome is not a benchmark result. It is never mixed into another row set.
# The road is the benchmark's 60 mph cruise case: five through lanes, 2.3 km. No message is lost on a staged row
# unless a driver id asks for it (the cruise case's own rows lose 10%).
STAGE_SET = 'hivemind-stage'
CRUISE = 'v02-development-60mph-cruise'
STAGE_SPEED_M_S = 26.              # every staged car starts at this speed; the road's limit is 26.82 m/s (60 mph)
_LINE = dict(name='line', lane=2, cars=8, front_m=390., gap_s=.2, close=True)
# (scenario id, the scene's groups, seed, decisions). Row 0 is the line by itself, for the checks: 45 s. Row 1 adds
# four of our cars in the lane on each side, started 1.8 s apart and driven by the ordinary rule, for the picture:
# 25 s, which is all a steady picture needs (its 16 cars cost twice the SUMO time a second).
STAGES = (
    ('L1-close-line', (_LINE,), 7406001, 450),
    ('L1-close-line-beside', (_LINE, dict(name='left', lane=3, cars=4, front_m=390., gap_s=1.8),
                              dict(name='right', lane=1, cars=4, front_m=363., gap_s=1.8)), 7406002, 250),
)
# Piece 3 (the user, December 3, 2026: "Yes, start it", to "Start the merge into this line at the I-110 lane end,
# with up to 600 s of SUMO?"): one of our cars comes off the on-ramp and merges into a close line of seven before
# its lane ends. The road is the benchmark's I-110 lane end (v05-validation-i110-merge): the ramp joins an auxiliary
# lane at n2, 223 m along the main road's first edge, and that lane ends at n4, about 368 m on. The line is in the
# through lane beside it, 0.2 s apart at 17.5 m/s (the row's ceiling is 18.0 m/s); the ramp car starts at 13.0 m/s
# (the ramp's limit is 13.41). They start where, at constant speeds, the line's first car is 36 m before n2 when
# the ramp car is 4 s (52 m) from the end of its ramp, where it asks for a place (`ahead_s` 4). In the offline
# sketch every first-car position from 22 to 38 m before n2 put the place inside the line. 32 s: the change, ten
# seconds after it, and the line's first car still on the road at the end (751 m of road).
MERGE_SPEED_M_S = 17.5
MERGE_STAGES = (
    ('M1-line-merge', (dict(name='ramp', ramp=True, cars=1, front_m=221., gap_s=.2, close=True, speed_m_s=13.),
                       dict(name='line', lane=0, cars=7, front_m=155., gap_s=.2, close=True)), 7406003, 320),
)
ROW_SETS = (ROW_SET,) + tuple(MORE) + (STAGE_SET,)


def stage_rows(cfg):
    """The staged rows: a case's own row with the scene in place of its seeded traffic. Rows 0 and 1 are on the
    cruise case (`STAGES`), row 2 on the I-110 lane end (`MERGE_STAGES`)."""
    from traffic import hivemind_stage
    out = []
    for case, speed, stages in ((CRUISE, STAGE_SPEED_M_S, STAGES), (I110, MERGE_SPEED_M_S, MERGE_STAGES)):
        base = next(r for r in cfg['validation_rows'] if r['case']['id'] == case)
        for name, groups, seed, decisions in stages:
            stage = dict(schema=hivemind_stage.SCHEMA, name=name, speed_m_s=speed, groups=[dict(g) for g in groups])
            ours, everyone = hivemind_stage.counts(stage)
            row = deepcopy(base)
            row['case'] = dict(row['case'], id=f'{case}-staged-{name}')
            row.update(controlled_count=ours, total_vehicles=everyone, seed=seed, packet_loss=0.,
                       horizon_steps=decisions, scenario=name, hivemind={}, stage=stage)
            out.append(row)
    return out


def build(cfg, name):
    """The rows of one of this track's row sets: scenario by scenario, seed by seed."""
    if name == ROW_SET:
        return rows(cfg)
    if name == STAGE_SET:
        return stage_rows(cfg)
    out = []
    for group, seeds in MORE[name]:
        for scenario, road, controlled, faults in group:
            for seed in seeds:
                row = _i110_row(cfg, controlled, seed) if road == I110 else _la_row(road, controlled, seed)
                row.update(scenario=scenario, hivemind={k: (list(v) if isinstance(v, tuple) else v)
                                                        for k, v in faults.items()})
                out.append(row)
    return out


def index(scenario, seed_index=0):
    """The row index of a scenario at one of its seeds."""
    names = [s[0] for s in SCENARIOS]
    if scenario not in names or not 0 <= seed_index < len(SEEDS):
        raise ValueError(f'Unknown scenario {scenario!r} or seed index {seed_index}')
    return names.index(scenario) * len(SEEDS) + seed_index

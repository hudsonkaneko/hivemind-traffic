"""Hive-mind MAPPO plan v01, Phases 2 to 4: charged benchmark steps for the cooperative drivers.

A step runs one or more blocks (a driver on some rows of a row set) in one batch on the worker pool, charges the
run to the shared study ledger under this track's own phase, and writes a matched comparison with expert v12.

The budget (documentation/hivemind-mappo-plan-v01.md, decision H-7 and "Phase 2"):
- The user approved 1,300 s of SUMO time for Phase 2 on November 30, 2026 ("Yes, start Phase 2"). It is this
  track's own allowance: ledger phase `hivemind-2`, with a time cap of 1,300 s. The study's time cap rises by the
  same 1,300 s for this phase only, so the track cannot spend what plan v16 has left, and plan v16's remainder is
  the study total without this track's raises less everything charged outside the `hivemind-*` phases.
- The decision cap is a guard, not a separate approval: 2,360,000 decisions, which is 1,300 s at the ratio of plan
  v16's development phase (2,000,000 decisions for 1,100 s). The time cap is the limit the user approved.
- Every run takes the shared ledger's lock for its whole length (experiments/v15_ledger.py), so it cannot overlap a
  run of the main session's.

A step:
    python -m experiments.hivemind_benchmark resolve p2-01 --block rule:expert-v12@v15-development@all \
        --block rule:hivemind-v01@hivemind-p1@scenario:A5 [--baseline-step p2-01]
    python -m experiments.hivemind_benchmark run p2-01
    python -m experiments.hivemind_benchmark report p2-01
`resolve` writes the slim configuration (configs/evaluation/slim/hivemind-<step>.json) with the expected charge.
`run` refuses to start if the resolved configuration differs from the committed one, runs once into
outputs/hivemind-mappo/benchmark/<step>, and then writes the report. Results are keyed by driver id and not by the
code, so a changed driver gets a new id and a step never runs twice.

Before a step runs, every row's road file must be in this worktree and unchanged (`preflight`). Step p2-01 ran
without that check: 30 of its 185 tasks could not find their road files, the batch ended without a results table,
and the step was charged 169.3 s and its projected decisions. `recover` rebuilds that table from the 155 episodes
the step did complete, each from its own saved report and trace with the pool's own functions, and compares the
canary's two attempts. Nothing is simulated again.

Rows in a block: `all`, numbers and ranges (`0,14,28` or `0-9`), `case:<text>` (rows whose case id contains the
text), `scenario:<text>` (hivemind-p1 rows whose scenario name starts with the text) and `cars>=<n>`, joined by
commas (their union).

The report, for every driver other than expert v12, row by row against v12 on the same row and seed (for a
radio-fault row, v12's run of the same road, share and seed, since v12 does not use the channel):
- the gates four ways: as recorded, under v15's re-baselined rules, with plan v16's approved rule, and with decision
  v16-7 option 1 (the grading held-out-7 was reported with);
- safety events;
- movement: each merging car's merge time, lowest speed and seconds below 5 m/s, and every car's last decision;
- the calls: asked, confirmed, done, declined, timed out; what each cost its helper and the car behind it.
Gate counts and movement are reported side by side, because they disagreed in both directions in Phase 1's code
checks.

Phases 3 and 4 (the user, November 30, 2026: "continue working through the phases without needing my approval"),
each with its own ledger phase and the cap the plan lists: `hivemind-3` at 6,500 s and `hivemind-4` at 600 s.
- A learned call policy (traffic/hivemind_policy.py) is a driver id that carries the digest of its weights. Its
  weights file must be in the registry (outputs/hivemind-mappo/policies); `run` copies it into the step's pool.
- `hivemind-held-out` runs only in a Phase 4 step (`p4-`), and a step runs once.

A driver that follows by the gap table is also graded with decision H-3's following gate
(traffic/hivemind_follow_gate.py): today's headway and time-to-collision limits behind a human driver, the braking
arithmetic's smallest gap behind a car of ours. Each grading is reported both ways, with today's per-car check and
with H-3's in its place.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_runner as R           # noqa: E402

SCHEMA = 'hivemind_benchmark_v01'
CONFIG_DIR = ROOT / 'configs/evaluation/slim'
OUT_ROOT = ROOT / 'outputs/hivemind-mappo/benchmark'
EVIDENCE = ROOT / 'documentation/evidence/hivemind-benchmark'
DEV, P1 = 'v15-development', 'hivemind-p1'
TRAIN, VAL, HELD_OUT = 'hivemind-train', 'hivemind-val', 'hivemind-held-out'
VAL2, VAL2_USES = 'hivemind-val2', 2           # plan v02's fresh validation rows: Phase 3 only, at most twice
SECTIONS = 'la-sections-01'                             # traffic/la_sections.py: four parts of the LA model
SECTIONS_TRAIN, SECTIONS_CONFIRM = 'la-sections-train-01', 'la-sections-confirm-01'   # the learned go decision
SECTIONS_CONFIRM_USES = 1
CONFIRM, CONFIRM_USES = 'hivemind-confirm-i110', 1      # decision H-23's confirmation rows: their own step, once
REGISTRY = ROOT / 'outputs/hivemind-mappo/policies'     # every published call policy's weights, by digest
# Processes that read a finished step's episodes for its report, when no simulation is running. The user, November
# 30, 2026: "if necessary, you can run multiple instances of tests to speed up performance too. check my gpu and
# cpu to analyze how much you can push them". The machine has 16 cores and 32 threads; the simulation itself stays
# at 16 workers (experiments/v15_runner.check_limits), one to a core.
REPORT_PROCESSES = 20
V12 = 'rule:expert-v12'
WORKERS, PRIORITY, ROUND_INDEX, BACKGROUND = 16, 'below_normal', 24, 'idm'
START_S, SETTLE_S, PER_WORKER_RATE = 15., 10., 140.        # experiments/v16_benchmark's clock estimate
RATE = 1_866.6                                             # decisions per clock second: plan v16's dev-06 on 16 workers
# a step's prefix -> its ledger phase. `p0` is plan v02's Phase 0b and `d2` its Phase 2, the development comparison
# (documentation/hivemind-mappo-plan-v02.md; experiments/hivemind_phase2.py names that phase's rows and its report)
# `d3` is plan v02's Phase 3, the fresh validation (experiments/hivemind_phase3.py). `tl` is the test of the call's
# time limit by itself on development rows (decision H-22; experiments/hivemind_time_limit.py), and `tc` its
# confirmation on new I-110 rows (decision H-23; experiments/hivemind_confirm.py)
# `pw` is the cooperative planner's phase 1, the watch-only planner on development rows
# (documentation/hivemind-planner-build-v01.md; experiments/hivemind_planner_watch.py)
# `gw` is the lane-change gap rule at 1.0 s on the I-110 development rows (experiments/hivemind_gap_rule.py), and `rx`
# the same rule with the following rule relaxed for a few seconds after a change (experiments/hivemind_relax.py).
# `st` is the planner steering a lane-end merge and naming the helper (experiments/hivemind_steer.py)
PHASES = dict(p2='hivemind-2', p3='hivemind-3', p4='hivemind-4', p0='hivemind-5', d2='hivemind-6', d3='hivemind-7',
              tl='hivemind-8', tc='hivemind-9', pw='hivemind-10', gw='hivemind-11', rx='hivemind-12', st='hivemind-13',
              sd='hivemind-14', ls='hivemind-15', lg='hivemind-16')
# This track's own allowances. Each is also a raise of the study's time cap, for that phase only.
ALLOWANCE = {'hivemind-2': dict(decisions=2_360_000, seconds=1_300.),
             # Phases 3 and 4: the plan's caps, at Phase 2's ratio of decisions to seconds
             'hivemind-3': dict(decisions=11_800_000, seconds=6_500.),
             'hivemind-4': dict(decisions=1_090_000, seconds=600.),
             # plan v02, decision H-14 ("Start Phase 0"): 400 s, at the same ratio
             'hivemind-5': dict(decisions=726_000, seconds=400.),
             # plan v02, decision H-16 for Phase 2 ("Yes, start Phase 2"): 1,300 s, at the same ratio
             'hivemind-6': dict(decisions=2_360_000, seconds=1_300.),
             # plan v02, decision H-20 ("Yes, start Phase 3"): 600 s, at the same ratio
             'hivemind-7': dict(decisions=1_089_000, seconds=600.),
             # plan v02, decision H-22 ("Yes, test it", to a test of "about 210 s"). The charge of 125 episodes is
             # expected near 210 s (1.5 to 1.7 s an episode in steps d2-02, d2-05 and d3-01). The cap is 250 s
             # because `check_fit` sizes a step by the estimate below (1,866.6 decisions a second), which for
             # these rows is about 247 s; earlier steps were charged 0.75 to 0.93 of theirs. Same ratio
             'hivemind-8': dict(decisions=454_000, seconds=250.),
             # plan v02, decision H-23 ("Yes, confirm it", to "up to 300 s"): 300 s, at the same ratio. Step tl-01
             # ran over its cap on a machine in use, so this step is sized from measured task times: about 205 s
             # on a quiet machine and about 265 s under the load tl-01 had
             'hivemind-9': dict(decisions=545_000, seconds=300.),
             # the cooperative planner, phase 1 ("start 0 and 1", to "about a 120 s raise"): 120 s, at the same
             # ratio. Forty development rows are sized near 98 s by the estimate below; two code checks measured
             # the watch driver at 3 to 12% more worker time than driver v05
             'hivemind-10': dict(decisions=218_000, seconds=120.),
             # the gap rule at 1.0 s ("Yes, test 1.0 s", to "about 60 s"), raised to 75 s ("raise", to "Raise the cap
             # to 75 s for all 8 rows?": the longest row and the start-up set about 70 s), at the same ratio
             'hivemind-11': dict(decisions=136_000, seconds=75.),
             # option 1 of "do 1 4 5": the 1.0 s rule with the following rule relaxed after a change (quoted "about
             # 45 s"). The cap is 75 s because the estimate below sizes these eight rows at 70.5 s, as for gw-01, which
             # was charged 42.0 s on the same rows; at the same ratio
             'hivemind-12': dict(decisions=136_000, seconds=75.),
             # options 4 and 5 of "do 1 4 5", quoted "about 120 s plus code": 120 s, at the same ratio
             'hivemind-13': dict(decisions=218_000, seconds=120.),
             # the sensor driver against driver v05 ("Yes, run it", to "Should I run it with a 650 s cap?"): 650 s,
             # at the same ratio (branch 2026-12-03-isaac-live-test)
             'hivemind-14': dict(decisions=1_180_000, seconds=650.),
             # the competency rows on four parts of the LA model ("use the new model for a bunch of those tests
             # ... various parts of the highway model"): three drivers on 128 rows, 385 episodes; at step d2-02's
             # 1.6 s an episode about 620 s, so 750 s, at the same ratio (branch 2026-12-03-isaac-live-test)
             # The decision guard rose to 1,800,000 after step ls-01: its batch failed on one row the traffic generator
             # cannot build, so the ledger holds its projected 1,269,054 decisions (1,051,572 simulated); and to
             # 2,250,000 for step ls-03, since the estimate sizes one driver's 127 rows at 422,753 decisions where
             # ls-02 ran them in 121.7 s. The 750 s cap, the limit that counts, is unchanged
             'hivemind-15': dict(decisions=2_250_000, seconds=750.),
             # the learned go decision ("option 2", to "about 40 minutes of the full machine per training round, and
             # it would probably need several rounds"): three rounds, 7,200 s. The decision guard is the clock cap at
             # step ls-01's measured rate (about 1,800 decisions a second), with room (branch 2026-12-03-isaac-live-test)
             'hivemind-16': dict(decisions=14_000_000, seconds=7_200.)}
# Expert v11's decisions on the 70 development rows in plan v16's dev-06, as the mean of each case's five rows (the
# row's index modulo 14), and per car of ours on the three merge roads (the 8-of-16 cases): estimates for sizing only.
DEV_MEAN = {0: 3182, 1: 1648, 2: 1623, 3: 3080, 4: 779, 5: 6666, 6: 841, 7: 815, 8: 2216, 9: 2434, 10: 303, 11: 443,
            12: 2095, 13: 962}
PER_CAR = dict(pasadena=277., adams=304., i110=398.)
# The pool and the environment are checked against a saved run on every step: expert v12 on development row 28 must
# give the trace and the report of plan v16's dev-06 (expert v11's, whose decisions are v12's on a merge row), as it
# did in this track's code checks 3 to 5.
PARITY = dict(row_set=DEV, row=28, driver=V12,
              trace_sha='4c6ffd856ffb8f888e5b25b083702f220efca4138ea5ab2773668822f191e9eb',
              report_sha='a727c1dca6ac51258bea66d6e2be99c526b08af6e3a6565b2a452a2c1be6056f',
              source='plan v16 step dev-06 (rule:expert-v11, development row 28); reproduced by rule:expert-v12 in '
                     'HivemindEnv in code checks 3 to 5')
GRADINGS = (('option_1', dict(added_rule=True, wide=True)), ('approved_rule', dict(added_rule=True, wide=False)),
            ('v15_rules', dict(added_rule=False, wide=False)))
AUTHORIZATION = ('The user, November 30, 2026: "Yes, start Phase 2", in answer to "Approve 1,300 s of SUMO time for '
                 'Phase 2?" (hive-mind MAPPO plan v01, decision H-7); then "continue working through the phases without '
                 'needing my approval. stop when you get to the end of the planned phases. then make a new analysis of '
                 'performance, things to be improved, etc.". Development rows and this track\'s own rows only; no held-'
                 'out row of plan v15 or v16 is run.')
# A later phase's own approval, by ledger phase; a phase not named here was approved by AUTHORIZATION above.
AUTHORIZATIONS = {
    'hivemind-5': ('The user, November 30, 2026: "Start Phase 0", in answer to "Should I start Phase 0 (decision '
                   'H-14)? It means committed analysis scripts and the 400 s of re-runs; no driver code." (hive-mind '
                   'plan v02). Thirty rows of this track\'s validation set are run again under rule:hivemind-v05 with '
                   'a log (rule:hivemind-v05-probe); each trace must equal the one step p2-06 saved. No held-out row '
                   'is run.'),
    'hivemind-6': ('The user, December 1, 2026: "Yes, start Phase 2", in answer to "Start the charged Phase 2 (up to '
                   '1,300 s) to measure v06 against v05 on 120 development rows?" (hive-mind plan v02, decision H-16 '
                   'for Phase 2). Driver v06 and its variants are run against driver v05 on this track\'s development '
                   'rows (hivemind-train and hivemind-val), in at most three rounds. No held-out row is run.'),
    'hivemind-7': ('The user, December 1, 2026: "Yes, start Phase 3", in answer to "Start Phase 3 on fresh rows (up '
                   'to 600 s) with the two best variants against v05?" (hive-mind plan v02, decision H-20). '
                   'rule:hivemind-v06-first and rule:hivemind-v06-near are run against rule:hivemind-v05 on the '
                   'fresh validation rows hivemind-val2, which are used at most twice. No held-out row is run.'),
    'hivemind-8': ('The user, December 1, 2026: "Yes, test it", in answer to "Test v05 with 30-second requests on '
                   'the development rows (about 210 s): "Yes, test it" or "Stop and write up"?" (hive-mind plan v02, '
                   'decision H-22). rule:hivemind-v05-30s, driver v05 with an agreed call allowed 30 s in place of '
                   '15 s and nothing else changed, is run once on the 120 development rows of Phase 2, where driver '
                   'v05\'s own rows are saved (step d2-02). The allowance is 250 s: the size estimate for these rows, '
                   'with the charge expected near the 210 s quoted. No fresh validation row and no held-out row is '
                   'run.'),
    'hivemind-9': ('The user, December 1, 2026: "Yes, confirm it", in answer to "Confirm the 30-second limit on new '
                   'I-110 rows (up to 300 s): "Yes, confirm it" or "Stop and write up"?" (hive-mind plan v02, '
                   'decision H-23). rule:hivemind-v05 and rule:hivemind-v05-30s are each run once on the 40 rows of '
                   'hivemind-confirm-i110 (the I-110 lane end at 20 seeds no driver has been run on, with 8 and 16 '
                   'of the 16 cars ours). The rows run once. No fresh validation row and no held-out row is run.'),
    'hivemind-10': ('The user, December 3, 2026: "start 0 and 1 but also i want the projected path to be '
                    'visualized as well.", in answer to "Should I start phases 0 and 1 (an offline check of the '
                    'predictions, then the planner in watch-only mode with its first still, about a 120 s raise), '
                    'or change the plan first?" (cooperative planner plan v01, on branch '
                    '2026-11-17-policy-candidate). rule:hivemind-v07-watch, driver v05 with the planner riding '
                    'beside it and writing its predictions and plans, is run once on forty of the 120 development '
                    'rows of Phase 2 of plan v02 (the ten fault-free scenarios at their first four seeds), where the '
                    'traces of driver v05 are saved (step d2-02): each trace must equal the saved one. No fresh '
                    'validation row and no held-out row is run.'),
    'hivemind-11': ('The user, December 3, 2026: "Yes, test 1.0 s", in answer to "Test the 1.0 s rule in SUMO on the 8 '
                    'I-110 rows (about 60 s)?", after asking to "make the "safe" limit in a merge a bit tighter so the '
                    'cars can merge more freely" and an offline count. rule:hivemind-v07-watch-gap10, driver v05 with '
                    'the three 1.5 s lane-change checks at 1.0 s, is run once on the eight I-110 development rows of '
                    'step pw-01 (160-163 and 180-183 of hivemind-train), compared with driver v05 there. No fresh '
                    'validation row and no held-out row is run. Raised from 60 s to 75 s: "raise", to "Raise the cap '
                    'to 75 s for all 8 rows?".'),
    'hivemind-12': ('The user, December 3, 2026: "do 1 4 5", choosing from five fixes offered after step gw-01 ("ok '
                    'suggest some solutions"); option 1, a brief relaxation of the spacing after a lane change, was '
                    'quoted at about 45 s of SUMO. rule:hivemind-v07-watch-gap10-relax, the 1.0 s lane-change rule of '
                    'step gw-01 with the 1.5 s following rule (the guard of the environment and the own following term of v12) '
                    'relaxed to the entry headway of the car, never under 1.0 s, for 6 s after a lane change, is run once on '
                    'the same eight I-110 development rows (160-163 and 180-183 of hivemind-train), compared with driver '
                    'v05 (step pw-01) and with step gw-01. A labelled environment option, not adopted. No fresh '
                    'validation row and no held-out row is run.'),
    'hivemind-13': ('The user, December 3, 2026: "do 1 4 5", choosing from five fixes offered after step gw-01 ("ok '
                    'suggest some solutions"); options 4 and 5 were quoted together at about 120 s of SUMO plus code. '
                    'rule:hivemind-v08-steer is driver v05 with the cooperative planner beside it, where at a lane end '
                    'the plan chosen for a car of ours becomes a speed term that can only slow it (no lower than the '
                    'merge gate band allows) and, when the car behind the planned gap is ours, that car is the one '
                    'asked to make room. The lane-change rules stay at 1.5 s. It is run once on the eight I-110 '
                    'development rows (160-163 and 180-183 of hivemind-train), compared with driver v05 (step pw-01). '
                    'Not adopted. No fresh validation row and no held-out row is run.'),
    'hivemind-14': ('The user, December 4, 2026: "Yes, run it", in answer to "Should I run it with a 650 s cap? Yes, or '
                    'not now." (the scored comparison of the sensor driver, branch 2026-12-03-isaac-live-test, '
                    'documentation/sensor-driver-v01.md). rule:hivemind-v05-sensors, driver v05 deciding from the sensor tracks '
                    'of each car (traffic/sensor_driver.py), and rule:hivemind-v05 are each run once on the 140 '
                    'development rows of hivemind-train with 4, 8 or 12 of the 16 cars ours (rows 40-179: the Pasadena '
                    'and Adams ramps at 4, 8 and 12 of 16 and the I-110 lane end at 8 of 16, 20 seeds each). v05 is run '
                    'again because the environment and driver code changed since its saved runs (step d2-02). No fresh '
                    'validation row and no held-out row is run.'),
    'hivemind-15': ('The user, December 6, 2026: "remember the tests we used to run to prove competency? use the new '
                    'model for a bunch of those tests are various parts of the highway model not just one section" '
                    '(branch 2026-12-03-isaac-live-test). rule:hivemind-v09-ramp, the live scene driver, '
                    'rule:hivemind-v05 and rule:expert-v12 are each run once on the 128 rows of la-sections-01 '
                    '(traffic/la_sections.py): the merge rows at 4, 8, 12 and 16 of 16 cars ours and the dense '
                    'following case at 8 of 16 on three merges of the LA model (Adams, Pasadena, the centre), and the '
                    'following case on the NW-loop exit, whose ramp the traffic generator cannot start a car on; 8 '
                    'new seeds. Then step ls-02 (same allowance): rule:hivemind-v10-ramp, v09-ramp with the two faults ls-01 '
                    'showed fixed, on the same 128 rows; after ls-01 these rows are development rows for the ramp '
                    'driver. Step ls-03 likewise runs rule:hivemind-v11-ramp (v10 with its dilemma rule corrected after a '
                    'collision in ls-02). No fresh validation row and no held-out row of another set is run.'),
    'hivemind-16': ('The user, December 6, 2026: "option 2", in answer to "How do you want to go on? ... 2. Fund a large '
                    'SUMO training run: a learned correction on top of v12 with a safety supervisor, trained on fresh '
                    'seeds. It costs far more than the 172.5 s left ..." and, asked the difference, "about 40 minutes of '
                    'the full machine per training round, and it would probably need several rounds" (branch '
                    '2026-12-03-isaac-live-test). A go decision at yield lines is learned on top of expert v12 behind a '
                    'safety supervisor (traffic/learned_go_driver.py). Exploration runs on la-sections-train-01 (merge '
                    'rows, 48 new seeds); fitted policies run on la-sections-01 (development rows since ls-01) and once on '
                    'la-sections-confirm-01 (8 new seeds). No held-out row of another set is run.')}
SOURCES = ('traffic/hivemind_channel.py', 'traffic/hivemind_call.py', 'traffic/hivemind_group.py',
           'traffic/hivemind_ghost.py', 'traffic/hivemind_gaps.py', 'traffic/hivemind_metrics.py',
           'traffic/hivemind_driver.py', 'traffic/hivemind_scenarios.py', 'environments/hivemind_env.py',
           'experiments/hivemind_pool.py', 'experiments/hivemind_check.py', 'experiments/hivemind_benchmark.py',
           'traffic/v16_rule_expert_v12.py', 'traffic/v16_rule_expert_v11.py', 'traffic/v15_rule_expert.py',
           'experiments/v15_pool.py', 'experiments/v16_pool.py', 'experiments/v15_runner.py',
           'experiments/v15_regrade.py', 'experiments/v16_regrade.py', 'traffic/hivemind_policy.py',
           'traffic/hivemind_follow_gate.py', 'experiments/hivemind_room.py', 'traffic/hivemind_order.py',
           'traffic/hivemind_predict.py', 'traffic/hivemind_planner.py', 'experiments/hivemind_planner_watch.py', 'experiments/hivemind_gap_rule.py',
           'experiments/hivemind_relax.py', 'experiments/hivemind_steer.py', 'traffic/sensor_model.py',
           'traffic/sensor_tracker.py', 'traffic/sensor_driver.py', 'traffic/ramp_driver.py', 'traffic/la_sections.py',
           'traffic/learned_go_driver.py', 'traffic/slot_driver.py', 'traffic/envgap_driver.py')


class ParityMismatch(RuntimeError):
    """Expert v12 on the parity row differs from the saved run: the pool or the environment changed."""


def config_path(step):
    return CONFIG_DIR / f'hivemind-{step}.json'


def out_dir(step):
    return OUT_ROOT / step


def phase_of(step):
    prefix = step.split('-', 1)[0]
    if prefix not in PHASES or PHASES[prefix] not in ALLOWANCE:
        raise ValueError(f'Step {step!r}: no approved allowance for its phase (known: {sorted(ALLOWANCE)})')
    return PHASES[prefix]


# --------------------------------------------------------------------------- blocks and rows

def parse_block(text):
    """'driver@row_set@rows' -> dict(driver, row_set, rows)."""
    parts = text.split('@')
    if len(parts) != 3 or not all(parts):
        raise ValueError(f'A block is driver@row_set@rows, not {text!r}')
    return dict(driver=parts[0], row_set=parts[1], rows=parts[2])


def rows_of(spec, built):
    """The sorted row indices a block's `rows` names among a row set's built rows."""
    if isinstance(spec, (list, tuple)):
        chosen = {int(r) for r in spec}
    else:
        chosen = set()
        for atom in str(spec).split(','):
            atom = atom.strip()
            if atom == 'all':
                chosen |= set(range(len(built)))
            elif atom.startswith('case:'):
                chosen |= {i for i, row in enumerate(built) if atom[5:] in row['case']['id']}
            elif atom.startswith('scenario:'):
                chosen |= {i for i, row in enumerate(built) if str(row.get('scenario', '')).startswith(atom[9:])}
            elif atom.startswith('cars>='):
                chosen |= {i for i, row in enumerate(built) if row['controlled_count'] >= int(atom[6:])}
            elif '-' in atom:
                first, last = atom.split('-')
                chosen |= set(range(int(first), int(last) + 1))
            else:
                chosen.add(int(atom))
    chosen = sorted(chosen)
    if not chosen or chosen[0] < 0 or chosen[-1] >= len(built):
        raise ValueError(f'Rows {spec!r} name nothing, or lie outside 0..{len(built) - 1}')
    return chosen


def expected_decisions(row_set, index, row):
    """A row's expected decisions, for sizing: the development case's mean, or the road's mean per car of ours."""
    if row_set == DEV:
        return DEV_MEAN[index % len(DEV_MEAN)]
    case = row['case']['id']
    road = 'pasadena' if 'pasadena' in case else 'adams' if 'adams' in case else 'i110'
    return int(round(PER_CAR[road] * row['controlled_count']))


def tasks_of(blocks, built, phase=None):
    """(tasks, expected decisions per task): every block's rows, then the parity task if no block holds it."""
    tasks, decisions, seen = [], [], set()
    for block in blocks:
        if block['row_set'] not in built:
            raise ValueError(f'Unknown row set {block["row_set"]!r}; expected one of {sorted(built)}')
        if 'held-out' in block['row_set'] and phase != PHASES['p4']:
            raise ValueError('Held-out rows run once, in Phase 4, as their own step')
        if block['row_set'] == VAL2 and phase != PHASES['d3']:
            raise ValueError(f"{VAL2} is plan v02's fresh validation set: it runs in Phase 3's steps (d3-) only")
        if block['row_set'] == CONFIRM and phase != PHASES['tc']:
            raise ValueError(f"{CONFIRM} is decision H-23's confirmation set: it runs in its own step (tc-) only")
        if block['row_set'] in (SECTIONS_TRAIN, SECTIONS_CONFIRM) and phase != PHASES['lg']:
            raise ValueError(f"{block['row_set']} belongs to the learned go decision's phase (lg-) only")
        for r in rows_of(block['rows'], built[block['row_set']]):
            slot = (block['row_set'], r, block['driver'])
            if slot in seen:
                raise ValueError(f'{slot} is in two blocks')
            seen.add(slot)
            tasks.append(dict(row_set=block['row_set'], row=r, driver=block['driver']))
            decisions.append(expected_decisions(block['row_set'], r, built[block['row_set']][r]))
    slot = (PARITY['row_set'], PARITY['row'], PARITY['driver'])
    if slot not in seen:
        tasks.append(dict(row_set=slot[0], row=slot[1], driver=slot[2], parity=PARITY['source']))
        decisions.append(expected_decisions(slot[0], slot[1], built[slot[0]][slot[1]]))
    return tasks, decisions


def twin(row_set, index, built):
    """The row whose expert v12 run is the baseline for `index`: itself, except that a radio-fault row of this
    track's row sets is the fault-free row of the same road, share of our cars and seed (v12 never uses the
    channel)."""
    row = built[index]
    if not row.get('hivemind'):
        return index
    for other, candidate in enumerate(built):
        if (not candidate.get('hivemind') and candidate['seed'] == row['seed']
                and candidate['case']['id'] == row['case']['id']
                and candidate['controlled_count'] == row['controlled_count']):
            return other
    raise ValueError(f'{row_set} row {index} has no fault-free twin')


def preflight(tasks, built):
    """What would stop a task before it simulates anything: each row's frozen road file must be in this worktree
    with the digest its case records (experiments/run_highway_flow_rl_v14.env_for checks the same). Returns the
    problems, one line a road file; empty when every task can start."""
    from experiments import run_highway_flow_rl_v05 as base
    from traffic.highway_smooth_contract import file_digest
    seen, problems = set(), []
    for t in tasks:
        case = built[t['row_set']][t['row']]['case']
        if case['network'] in seen:
            continue
        seen.add(case['network'])
        path = base.project_path(case['network'])
        if not path.is_file():
            problems.append(f'{case["network"]} is missing (case {case["id"]})')
        elif file_digest(path) != case['network_sha256']:
            problems.append(f'{case["network"]} differs from its recorded digest (case {case["id"]})')
    return problems


# --------------------------------------------------------------------------- resolve

def _ledger_state(phase):
    """(seconds this phase has used, decisions it has used, segments, seconds charged outside this track's phases,
    the study's own time cap without this track's raises)."""
    from experiments import v15_ledger as L
    from experiments import v16_benchmark as V16
    from traffic import highway_flow_rl_v14_contract as contract
    ledger = json.loads((L.study_directory() / 'cost-ledger.json').read_text())
    totals = L.totals(ledger)
    mine = sum(v['seconds'] for k, v in totals['v15'].items() if str(k).startswith('hivemind-'))
    used = totals['v15'].get(phase, dict(segments=0, decisions=0, seconds=0.))
    cap = contract.build_config(ROUND_INDEX)['budget']['total_wall_seconds'] + V16.STUDY_RAISE_S
    return dict(seconds=used['seconds'], decisions=used['decisions'], segments=used['segments'],
                others=totals['total'] - mine, mine=mine, study_cap=cap)


def _built_rows():
    from experiments import hivemind_pool                     # noqa: F401  (registers the drivers and the row set)
    from experiments import v15_pool as P
    from traffic import highway_flow_rl_v14_contract as contract
    cfg = contract.build_config(ROUND_INDEX)
    return {name: P._row_set(cfg, name) for name in (DEV, P1, TRAIN, VAL, HELD_OUT, VAL2, CONFIRM, SECTIONS,
                                                    SECTIONS_TRAIN, SECTIONS_CONFIRM)}


def policy_file(driver):
    """The registry file of a learned call policy's weights, or None for a driver id that has none."""
    from experiments import hivemind_pool as H
    parsed = H.parse_policy(driver)
    if parsed is None or parsed[1] is None:
        return None
    return REGISTRY / f'hive-{parsed[1]}.json'


def driver_settings(driver):
    """What a driver id stands for, recorded in the configuration."""
    from experiments import hivemind_pool as H
    if H.parse_policy(driver) is not None:
        from traffic import hivemind_call, hivemind_driver, hivemind_ghost, hivemind_policy
        from traffic.highway_smooth_contract import file_digest
        path = policy_file(driver)
        if path is not None and not path.is_file():
            raise FileNotFoundError(f'{driver}: no weights at {path}')
        return dict(parent=H.V04, hive=dict(hivemind_driver.HIVE, **H._V04), call=dict(hivemind_call.SETTINGS),
                    ghost=dict(hivemind_ghost.SETTINGS), policy=dict(hivemind_policy.SETTINGS),
                    mode=H.parse_policy(driver)[0], weights_sha256=None if path is None else file_digest(path))
    if driver == H.GOEXPLORE or driver in H.LEARNGO:             # the learned go decision: its settings and model
        from traffic import learned_go_driver as LG
        from traffic.highway_smooth_contract import file_digest
        found = dict(parent=V12, learned_go=dict(LG.SETTINGS), features=list(LG.FEATURES))
        if driver in H.LEARNGO:
            path = LG.MODELS / f'learned_go_{driver[len(LG.LEARNED_PREFIX):]}.json'
            if not path.is_file():
                raise FileNotFoundError(f'{driver}: no model at {path}')
            found.update(model=str(path.relative_to(ROOT)), model_sha256=file_digest(path))
        return found
    if driver in H.DRIVERS:
        from traffic import hivemind_call, hivemind_driver, hivemind_ghost, hivemind_order
        found = dict(parent=V12, hive=dict(hivemind_driver.HIVE, **H.DRIVERS[driver]),
                     call=dict(hivemind_call.SETTINGS), ghost=dict(hivemind_ghost.SETTINGS))
        if H.DRIVERS[driver].get('order') is not None:       # v06: the settings its places are planned with
            found['order'] = dict(hivemind_order.SETTINGS, **H.DRIVERS[driver]['order'])
        return found
    return {}


def uses(row_set, prefix, step=None):
    """The finished steps with this prefix, other than `step`, that ran rows of a row set with a limit on its uses."""
    used = []
    for out in sorted(OUT_ROOT.glob(f'{prefix}-*')) if OUT_ROOT.is_dir() else []:
        saved = out / 'resolved-config.json'
        if out.name == step or not (out / 'results.jsonl').exists() or not saved.exists():
            continue
        if any(b['row_set'] == row_set for b in json.loads(saved.read_text(encoding='utf-8'))['blocks']):
            used.append(out.name)
    return used


def fresh_uses(step=None):
    """The finished steps, other than `step`, that ran rows of the fresh validation set."""
    return uses(VAL2, 'd3', step)


def resolve(step, blocks, baseline_step=None, measured_ratio=1.):
    """The step's resolved configuration and expected charge (no simulation)."""
    from traffic import highway_flow_contract as F
    phase = phase_of(step)
    built = _built_rows()
    if any(b['row_set'] == VAL2 for b in blocks) and len(fresh_uses(step)) >= VAL2_USES:
        raise ValueError(f'{VAL2} has been used {VAL2_USES} times ({fresh_uses(step)}): it is not run again')
    if any(b['row_set'] == CONFIRM for b in blocks) and len(uses(CONFIRM, 'tc', step)) >= CONFIRM_USES:
        raise ValueError(f'{CONFIRM} has been run ({uses(CONFIRM, "tc", step)}): it is not run again')
    if (any(b['row_set'] == SECTIONS_CONFIRM for b in blocks)
            and len(uses(SECTIONS_CONFIRM, 'lg', step)) >= SECTIONS_CONFIRM_USES):
        raise ValueError(f'{SECTIONS_CONFIRM} has been run ({uses(SECTIONS_CONFIRM, "lg", step)}): it is not run again')
    blocks = [dict(driver=b['driver'], row_set=b['row_set'], rows=rows_of(b['rows'], built[b['row_set']]))
              for b in blocks]
    tasks, decisions = tasks_of(blocks, built, phase)
    problems = preflight(tasks, built)
    if problems:
        raise FileNotFoundError('Road files this worktree lacks or has changed: ' + '; '.join(problems))
    horizons = [built[t['row_set']][t['row']]['horizon_steps'] for t in tasks]
    canary = min(range(len(tasks)), key=lambda i: (horizons[i], i))               # experiments/v15_pool's rule
    expected = sum(decisions) + decisions[canary]
    clock = START_S + max(expected * max(1., measured_ratio) / RATE, max(decisions) / PER_WORKER_RATE) + SETTLE_S
    state = _ledger_state(phase)
    allowance = ALLOWANCE[phase]
    total_wall = state['study_cap'] + sum(a['seconds'] for a in ALLOWANCE.values())
    seconds_left = allowance['seconds'] - state['seconds']
    charge = dict(expected_decisions=expected, projected_decisions=round(R.projected(expected, measured_ratio)),
                  measured_ratio=measured_ratio, expected_episodes=len(tasks) + 1,
                  expected_clock_seconds=round(clock, 1),
                  reserve_seconds=round(max(0., min(clock * 1.6 + 30., seconds_left)), 3), guard_margin=R.MARGIN,
                  decisions_left=allowance['decisions'] - state['decisions'], seconds_left=round(seconds_left, 3),
                  phase_used=dict(segments=state['segments'], decisions=state['decisions'],
                                  seconds=round(state['seconds'], 3)),
                  total_wall_seconds=total_wall, study_cap_without_this_track=state['study_cap'],
                  charged_outside_this_track=round(state['others'], 3),
                  estimate_source='plan v16 dev-06: each development case\'s mean decisions; on hivemind-p1 the '
                                  'road\'s mean per car of ours; 1,866.6 decisions per clock second',
                  canary=dict(task=canary, row_set=tasks[canary]['row_set'], row=tasks[canary]['row']))
    drivers = sorted({b['driver'] for b in blocks})
    return dict(schema=SCHEMA, step=step, phase=phase, blocks=blocks, baseline_step=baseline_step,
                drivers={d: driver_settings(d) for d in drivers}, round_index=ROUND_INDEX, backend='libsumo',
                workers=WORKERS, priority=PRIORITY, backgrounds=[BACKGROUND], mode='validate', allowance=allowance,
                sources={p: F.file_digest(ROOT / p) for p in SOURCES},
                rows=[dict(row_set=t['row_set'], row=t['row'], case=built[t['row_set']][t['row']]['case']['id'],
                           seed=built[t['row_set']][t['row']]['seed'],
                           scenario=built[t['row_set']][t['row']].get('scenario')) for t in tasks],
                batches=[dict(tasks=tasks, expected_decisions=expected)],
                parity={k: PARITY[k] for k in ('row_set', 'row', 'driver', 'trace_sha', 'report_sha', 'source')},
                charge=charge, authorization=AUTHORIZATIONS.get(phase, AUTHORIZATION),
                simulator='SUMO (libsumo); no physics',
                grading=[name for name, _ in GRADINGS] + ['recorded'],
                held_out='none: development rows and this track\'s own hivemind-p1 rows')


# --------------------------------------------------------------------------- run

def run(step):
    from experiments import hivemind_pool                     # noqa: F401
    from experiments import v15_pool as P
    form = R.read_slim(config_path(step))
    s = form['settings']
    resolved = json.loads(json.dumps(resolve(step, s['blocks'], s.get('baseline_step'),
                                             s['charge'].get('measured_ratio', 1.))))
    sha = R.pin(config_path(step), resolved)
    R.check_limits(resolved)
    R.check_fit(resolved['charge'])
    out = out_dir(step)
    if (out / 'results.jsonl').exists():
        raise ValueError(f'{out} already holds results: a step runs once (results are keyed without the code)')
    R.write_resolved(out, resolved)
    log = R.Log(out / 'benchmark-log.jsonl')
    batch = resolved['batches'][0]
    if P.set_priority(PRIORITY) != PRIORITY:
        raise RuntimeError(f'The learner does not run at {PRIORITY} priority')
    with R.session(resolved, sha, out, phase=resolved['phase'],
                   decision_allowance=resolved['allowance']['decisions']) as session:
        session.segment['hivemind_step'] = step
        with P.WorkerPool(WORKERS, out, backend='libsumo', round_index=ROUND_INDEX, priority=PRIORITY) as pool:
            session.segment['worker_priorities'] = sorted(set(pool.worker_priorities.values()))
            pool.charged_by = f'cost-ledger phase {resolved["phase"]} step {step}'
            for driver in resolved['drivers']:              # a learned call policy's weights, for the workers
                path = policy_file(driver)
                if path is not None:
                    (out / 'policies' / path.name).write_bytes(path.read_bytes())
            result, _ = R.dispatch(session, pool, batch['tasks'], index=0, run=f'hivemind-{step}',
                                   background=BACKGROUND, projected=R.projected(batch['expected_decisions']))
            log(dict(step=step, clock_seconds=result.clock_seconds, decisions=result.charged_decisions,
                     simulated_tasks=result.simulated_tasks, canary=result.canary))
            R.check_canary(result, 0)
            want = resolved['parity']
            parity = next(r for r, t in zip(result.records, batch['tasks'])
                          if (t['row_set'], t['row'], t['driver']) == (want['row_set'], want['row'], want['driver']))
            if (parity['report_sha'], parity['trace_sha']) != (want['report_sha'], want['trace_sha']):
                raise ParityMismatch(f'{want["driver"]} on {want["row_set"]} row {want["row"]} differs from '
                                     f'{want["source"]}')
    R.write_charge(out, session)
    return report(step)


def rebuild_record(key, fields, run_name, attempt, directory):
    """The pool's record of one completed episode, from what it saved (experiments/v15_pool._execute builds the
    same from the live episode): the hashes of its report and trace, its gates, events and decisions. The worker's
    own clock time is not saved, so `seconds` is None. None if the episode did not complete."""
    from experiments import v15_pool as P
    from experiments import v15_regrade as G
    from traffic import v15_events
    directory = Path(directory)
    traces = sorted(directory.glob('episode-*/actions.jsonl.gz'))
    if not (directory / 'report.json').is_file() or len(traces) != 1:
        return None
    report = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    trace = v15_events.read_trace(traces[0])
    gate = G.gates()(report)
    return dict(key=key, fields=fields, run=run_name, attempt=attempt, worker=None, pid=None, seconds=None,
                decisions=int(report.get('agent_transitions') or 0),
                simulated_seconds=float(report.get('simulation_time') or 0.),
                report_sha=P._sha(P._strip(report)), trace_sha=P._sha(P._strip(trace)),
                passed=bool(gate['passed']), failures=list(gate['failures']),
                events=v15_events.episode_events(report, trace)['events'],
                intervention_fraction=report.get('intervention_fraction'), reused=False, recovered=True)


def recover(step):
    """Rebuild the results table of a step whose batch failed before it reported (see the module text). Refuses a
    step that has a table. Returns what it found: the records rebuilt, the tasks with no completed episode, the
    canary's comparison and the parity check."""
    from experiments import hivemind_pool                     # noqa: F401
    from experiments import v15_ledger as L
    from experiments import v15_pool as P
    out = out_dir(step)
    if (out / 'results.jsonl').exists():
        raise ValueError(f'{out} already holds a results table')
    resolved = json.loads((out / 'resolved-config.json').read_text(encoding='utf-8'))
    built = _built_rows()
    records, missing = [], []
    for t in resolved['batches'][0]['tasks']:
        task = P.Task(t['row_set'], t['row'], t['driver'], background=BACKGROUND, run=f'hivemind-{step}')
        fields = P.key_fields(task, ROUND_INDEX, built[t['row_set']][t['row']])
        key = P.task_key(fields)
        record = rebuild_record(key, fields, task.run, 'first', out / 'episodes' / key[:16] / 'first')
        if record is None:
            missing.append(dict(row_set=t['row_set'], row=t['row'], driver=t['driver']))
        else:
            records.append(record)
    canaries = []
    for record in records:
        again = out / 'episodes' / record['key'][:16] / 'canary'
        if again.is_dir():
            second = rebuild_record(record['key'], record['fields'], record['run'], 'canary', again)
            canaries.append(dict(key=record['key'], row_set=record['fields']['row_set'], row=record['fields']['row'],
                                 driver=record['fields']['driver'],
                                 matched=second is not None and not P._differing(record, second)))
    want = resolved['parity']
    parity = next((r for r in records if (r['fields']['row_set'], r['fields']['row'], r['fields']['driver'])
                   == (want['row_set'], want['row'], want['driver'])), None)
    summary = dict(schema=SCHEMA, step=step, recovered=len(records), missing=missing, canary=canaries,
                   parity=None if parity is None else
                   (parity['report_sha'], parity['trace_sha']) == (want['report_sha'], want['trace_sha']),
                   decisions=sum(r['decisions'] for r in records),
                   simulated_seconds=round(sum(r['simulated_seconds'] for r in records), 1))
    if not canaries or not all(c['matched'] for c in canaries) or summary['parity'] is not True:
        raise ParityMismatch(f'Step {step} cannot be recovered: canary {canaries}, parity {summary["parity"]}')
    with open(out / 'results.jsonl', 'w', encoding='utf-8', newline='\n') as handle:
        for record in records:
            handle.write(json.dumps(record, sort_keys=True) + '\n')
    ledger = json.loads((L.study_directory() / 'cost-ledger.json').read_text())
    segment = next(s for s in reversed(ledger['segments']) if s.get('hivemind_step') == step)
    charge = {k: segment.get(k) for k in R.CHARGE_FIELDS}
    charge.update(ledger=str(L.study_directory() / 'cost-ledger.json'),
                  evaluation_episodes=len(records) + len(canaries), decisions_simulated=summary['decisions'],
                  note='the batch failed before it reported, so the ledger holds its projected decisions and no '
                       'episode count; the episodes counted here are the ones recovered from disk')
    R._write(out / 'charge.json', json.dumps(charge, indent=1))
    R._write(out / 'recovery.json', R.dumps(summary))
    return summary


# --------------------------------------------------------------------------- the report

def _records(out):
    """{(driver, row_set, row): first record} of a step's results."""
    found = {}
    for line in (Path(out) / 'results.jsonl').read_text(encoding='utf-8').splitlines():
        if line.strip():
            r = json.loads(line)
            f = r['fields']
            if r['attempt'] == 'first':
                found.setdefault((f['driver'], f['row_set'], f['row']), r)
    return found


def _episode(out, record):
    return Path(out) / 'episodes' / record['key'][:16] / 'first'


def following(driver, directory, report, failures):
    """A gap-table driver's row under decision H-3's following gate, or None for any other driver: each car's
    following record, the row's summary, and every grading's verdict with H-3's check in place of today's headway
    and time-to-collision check. `failures`: {grading: that grading's failures with today's check}."""
    from experiments import hivemind_pool as H
    from experiments import v15_regrade as G
    from traffic import hivemind_follow_gate as FG
    settings = (H.DRIVERS.get(driver) or {}).get('gaps')
    if not settings or not settings.get('enabled'):
        return None
    per_car = G.gates()(report)['per_car']
    cars = FG.episode(directory, per_car, settings, lossy=bool(settings.get('status_loss')))
    verdicts = {name: FG.verdict(dict(failures=list(found), per_car=per_car), cars)
                for name, found in failures.items()}
    return dict(cars=cars, summary=FG.summary(cars), lossy=bool(settings.get('status_loss')),
                gates={name: v['passed'] for name, v in verdicts.items()},
                failures={name: v['failures'] for name, v in verdicts.items()},
                changed=sorted({car for v in verdicts.values() for car in v['changed']}))


def _grade_job(job):
    """One driver's rows of a row set under one grading (a job for a report process)."""
    from experiments import v16_benchmark as V16
    out, driver, row_set, name, options = job
    return (driver, row_set, name), V16.grade_records(out, driver, row_set, **options)


def _row_job(job):
    """What a step recorded for one row (a job for a report process): see `read_step`."""
    from experiments import hivemind_check as K
    slot, record, g, directory = job
    directory = Path(directory)
    saved = json.loads((directory / 'report.json').read_text(encoding='utf-8'))
    hive = saved.get('hivemind')
    first = g['option_1']
    found = dict({name: g[name]['rebaselined_failures'] for name, _ in GRADINGS},
                 recorded=first['recorded_failures'])
    return slot, dict(case=first['case'], seed=first['seed'], decisions=record['decisions'],
                      trace_sha=record['trace_sha'], report_sha=record['report_sha'], events=first['events'],
                      gates=dict({name: g[name]['rebaselined'] for name, _ in GRADINGS}, recorded=first['recorded']),
                      failures=dict({name: g[name]['rebaselined_failures'] for name, _ in GRADINGS},
                                    recorded=first['recorded_failures']),
                      failing_cars=first['cars'], waived=first.get('waived'), movement=K.movement(directory),
                      follow=following(slot[0], directory, saved, found),
                      close=None if hive is None else hive.get('close_following'),
                      choices=None if hive is None else hive.get('choices'),
                      hivemind=None if hive is None else dict(
                          tally=hive['tally'], who_pays=hive['who_pays'], groups=hive['groups'],
                          group_asks=hive.get('group_asks'), messages=hive['channel']['counts'],
                          calls=hive['calls']))


def _report_start(priority):
    from experiments import hivemind_pool                     # noqa: F401  (the drivers' settings, for `following`)
    from experiments import v15_pool as P
    P.set_priority(priority)


def read_step(step, processes=None):
    """{(driver, row_set, row): what the step recorded for it}: the gates four ways, events, the trace, each car's
    movement and the cooperative driver's own report. Reading a row's trace takes most of a second, so with
    `processes` above 1 (the default is `REPORT_PROCESSES`) the rows are read by that many processes, at
    below-normal priority; nothing is simulated."""
    out = out_dir(step)
    records = _records(out)
    processes = REPORT_PROCESSES if processes is None else processes
    grade_jobs = [(str(out), driver, row_set, name, options)
                  for driver, row_set in sorted({(d, s) for d, s, _ in records}) for name, options in GRADINGS]

    def row_jobs(graded):
        return [(slot, record, graded[slot], str(_episode(out, record))) for slot, record in records.items()]

    def gather(results):
        graded = {}
        for (driver, row_set, name), rows in results:
            for row, g in rows.items():
                graded.setdefault((driver, row_set, row), {})[name] = g
        return graded
    if processes <= 1:
        graded = gather(map(_grade_job, grade_jobs))
        return dict(map(_row_job, row_jobs(graded)))
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(max_workers=processes, initializer=_report_start, initargs=(PRIORITY,)) as pool:
        graded = gather(pool.map(_grade_job, grade_jobs))
        return dict(pool.map(_row_job, row_jobs(graded), chunksize=4))


def compare(mine, base):
    """One row of a driver against expert v12's run of it: the gates gained and lost, events, and movement."""
    from experiments import hivemind_check as K
    moved = K.matched(base['movement'], mine['movement'])
    merging = [car for car, m in base['movement'].items() if m['merge_completed_t'] is not None
               and (mine['movement'].get(car) or {}).get('merge_completed_t') is not None]
    never = [car for car, m in base['movement'].items() if m['merge_completed_t'] is not None
             and (mine['movement'].get(car) or {}).get('merge_completed_t') is None]
    events = {k: mine['events'].get(k, 0) - base['events'].get(k, 0)
              for k in sorted(set(mine['events']) | set(base['events']))
              if mine['events'].get(k, 0) != base['events'].get(k, 0)}
    return dict(same_trace=mine['trace_sha'] == base['trace_sha'],
                gained=[g for g in mine['gates'] if mine['gates'][g] and not base['gates'][g]],
                lost=[g for g in mine['gates'] if base['gates'][g] and not mine['gates'][g]],
                events_changed=events, cars=moved, merging_cars=merging, merged_under_v12_only=never,
                merge_completed_s=round(sum(moved[c]['merge_completed_s'] for c in merging), 1),
                below_5_s=round(sum(v['below_5_s'] for v in moved.values()), 1),
                last_decision_s=round(sum(v['last_decision_s'] for v in moved.values()), 1))


def _baseline_rows(resolved, rows):
    """{(row_set, row): expert v12's row}: from the baseline step's saved evidence, then from this step's own rows
    (which win)."""
    found = {}
    for step in (resolved.get('baseline_step') or '').split(','):      # one finished step, or several: 'p2-01,p2-02'
        if not step:
            continue
        saved = R.read_results(EVIDENCE / step / 'rows.summary.json')
        for key, item in saved.items():
            driver, row_set, row = key.split('|')
            if driver == V12:
                found[(row_set, int(row))] = dict(item, step=step)
    for (driver, row_set, row), item in rows.items():
        if driver == V12:
            found[(row_set, row)] = dict(item, step=resolved['step'])
    return found


def summarize(rows, name):
    """A driver's rows in a row group, in a few numbers."""
    with_base = [r for r in rows if r.get('against_v12')]
    out = dict(group=name, rows=len(rows), compared=len(with_base),
               gates={g: sum(r['gates'][g] for r in rows) for g in ('option_1', 'approved_rule', 'v15_rules', 'recorded')},
               events={k: sum(r['events'].get(k, 0) for r in rows) for k in sorted({k for r in rows for k in r['events']})})
    if with_base:
        out['v12_gates'] = {g: sum(r['v12']['gates'][g] for r in with_base)
                            for g in ('option_1', 'approved_rule', 'v15_rules', 'recorded')}
        out['v12_events'] = {k: sum(r['v12']['events'].get(k, 0) for r in with_base)
                             for k in sorted({k for r in with_base for k in r['v12']['events']})}
        out['different_trace'] = sum(not r['against_v12']['same_trace'] for r in with_base)
        for g in ('option_1', 'approved_rule', 'v15_rules', 'recorded'):
            out[f'gained_{g}'] = [r['row'] for r in with_base if g in r['against_v12']['gained']]
            out[f'lost_{g}'] = [r['row'] for r in with_base if g in r['against_v12']['lost']]
        for key in ('merge_completed_s', 'below_5_s', 'last_decision_s'):
            out[key] = round(sum(r['against_v12'][key] for r in with_base), 1)
        out['merging_cars'] = sum(len(r['against_v12']['merging_cars']) for r in with_base)
    follow = [r['follow'] for r in rows if r.get('follow')]
    if follow:
        def low(key):
            values = [f['summary'][key] for f in follow if f['summary'][key] is not None]
            return min(values) if values else None
        short = sum(f['summary']['short_seconds'] for f in follow)
        close = [r['close'] for r in rows if r.get('close')]
        out['follow'] = dict(
            gates={g: sum(f['gates'][g] for f in follow) for g in ('option_1', 'approved_rule', 'v15_rules', 'recorded')},
            cars=sum(f['summary']['cars'] for f in follow), cars_passed=sum(f['summary']['passed'] for f in follow),
            lossy=any(f['lossy'] for f in follow), short_seconds=round(short, 1),
            short_mean_headway_s=None if not short else round(sum(
                f['summary']['short_mean_headway_s'] * f['summary']['short_seconds'] for f in follow
                if f['summary']['short_mean_headway_s'] is not None) / short, 3),
            margin_ours_m=low('margin_ours_m'), margin_silent_m=low('margin_silent_m'),
            headway_ours_s=low('headway_ours_s'), gap_ours_m=low('gap_ours_m'),
            headway_human_s=low('headway_human_s'), ttc_human_s=low('ttc_human_s'),
            decisions={k: sum(c[k] for c in close) for k in ('decisions', 'short', 'silent', 'easing', 'brake_test')})
    chosen = [r['choices'] for r in rows if r.get('choices')]
    if chosen:
        out['choices'] = {kind: {k: sum(c[kind][k] for c in chosen) for k in ('choices', 'chose_1', 'teacher_1', 'differs')}
                          for kind in ('ask', 'offer')}
    hive = [r['hivemind'] for r in rows if r.get('hivemind')]
    if hive:
        out['calls'] = {k: sum(h['tally'][k] for h in hive) for k in hive[0]['tally']}
        pays = [h['who_pays'] for h in hive]
        out['who_pays'] = dict(
            calls_measured=sum(p['calls_measured'] for p in pays),
            helper_lost_s=round(sum(p['helper_lost_s'] for p in pays), 2),
            behind_lost_s=round(sum(p['behind_lost_s'] for p in pays), 2),
            background_lost_s=round(sum(p['background_lost_s'] for p in pays), 2),
            behind_background=sum(p['behind_background'] for p in pays),
            hardest_helper_m_s2=min([p['hardest_helper_m_s2'] for p in pays if p['hardest_helper_m_s2'] is not None],
                                    default=None),
            hardest_behind_m_s2=min([p['hardest_behind_m_s2'] for p in pays if p['hardest_behind_m_s2'] is not None],
                                    default=None))
    return out


def group_name(row_set, row):
    return f'{row_set}: {row.get("scenario") or row["case"]}'


def report(step, built=None):
    resolved = json.loads((out_dir(step) / 'resolved-config.json').read_text(encoding='utf-8'))
    built = built or _built_rows()
    rows = read_step(step)
    base = _baseline_rows(resolved, rows)
    drivers = {}
    for (driver, row_set, row), item in sorted(rows.items()):
        entry = dict(item, row_set=row_set, row=row, scenario=built[row_set][row].get('scenario'))
        if driver != V12:
            b = base.get((row_set, twin(row_set, row, built[row_set])))
            if b is not None:
                entry['v12'] = dict(step=b['step'], gates=b['gates'], events=b['events'], trace_sha=b['trace_sha'],
                                    movement=b['movement'])
                entry['against_v12'] = compare(item, b)
        drivers.setdefault(driver, []).append(entry)
    summary = {}
    for driver, items in drivers.items():
        groups = {}
        for r in items:
            groups.setdefault(group_name(r['row_set'], r), []).append(r)
        by_set = {}
        for r in items:
            by_set.setdefault(r['row_set'], []).append(r)
        summary[driver] = dict(all=summarize(items, 'all rows'),
                               row_sets=[summarize(v, k) for k, v in sorted(by_set.items())],
                               groups=[summarize(v, k) for k, v in sorted(groups.items())])
    result = dict(schema=SCHEMA, step=step, phase=resolved['phase'], baseline_step=resolved.get('baseline_step'),
                  summary=summary)
    charge_path = out_dir(step) / 'charge.json'
    if charge_path.exists():
        charge = json.loads(charge_path.read_text())
        result['charge'] = {k: charge.get(k) for k in ('status', 'charged_seconds', 'decisions',
                                                        'evaluation_episodes', 'workers')}
    R.write_report(out_dir(step), result, _markdown)
    flat = {f'{d}|{r["row_set"]}|{r["row"]}': r for d, items in drivers.items() for r in items}
    R.write_results(EVIDENCE / step, 'rows', flat, summary=dict(step=step, phase=resolved['phase'],
                                                                charge=result.get('charge'), summary=summary))
    (EVIDENCE / step / 'report.md').write_text(_markdown(result), encoding='utf-8', newline='\n')
    return result


def _gates_line(s):
    def one(g):
        text = f'{s["gates"][g]}'
        if 'v12_gates' in s:
            text += f' (v12 {s["v12_gates"][g]}'
            gained, lost = s.get(f'gained_{g}'), s.get(f'lost_{g}')
            text += (f'; gained rows {gained}' if gained else '') + (f'; lost rows {lost}' if lost else '') + ')'
        return text
    return (f'option 1 {one("option_1")}, approved rule {one("approved_rule")}, v15 rules {one("v15_rules")}, '
            f'recorded {one("recorded")}')


def _markdown(result):
    lines = [f'# Hive-mind benchmark step {result["step"]} (ledger phase {result["phase"]})', '',
             'Development rows and this track\'s own rows, SUMO only. Gate counts and movement are side by side. '
             '"Against v12" is the same row and seed under expert v12: negative seconds are sooner.', '']
    if result.get('charge'):
        c = result['charge']
        lines += [f'- **Charged:** {c["charged_seconds"]:.1f} s and {c["decisions"]:,} decisions, '
                  f'{c["evaluation_episodes"]} episodes on {c["workers"]} workers ({c["status"]}).', '']
    for driver, s in result['summary'].items():
        lines += [f'## {driver}', '']
        for part in s['row_sets'] + s['groups']:
            lines.append(f'**{part["group"]}** ({part["rows"]} rows)')
            lines.append('')
            lines.append(f'- Gates passed: {_gates_line(part)}.')
            events = ', '.join(f'{k} {v}' for k, v in part['events'].items()) or 'none'
            if 'v12_events' in part:
                events += ' (v12: ' + (', '.join(f'{k} {v}' for k, v in part['v12_events'].items()) or 'none') + ')'
            lines.append(f'- Safety events: {events}.')
            if 'different_trace' in part:
                lines.append(f'- Rows whose driving differs from v12\'s: {part["different_trace"]} of {part["compared"]}. '
                             f'Over those rows: {part["merging_cars"]} merging cars finished their merges '
                             f'{part["merge_completed_s"]:+} s in all, our cars spent {part["below_5_s"]:+} s below '
                             f'5 m/s before merging, and made their last decisions {part["last_decision_s"]:+} s in all.')
            if 'follow' in part:
                f = part['follow']
                d = f['decisions']
                lines.append(
                    f'- Close following: {f["short_seconds"]} car-seconds under 1 s behind one of ours (mean headway '
                    f'{f["short_mean_headway_s"]} s; lowest {f["headway_ours_s"]} s, {f["gap_ours_m"]} m). Lowest margin '
                    f'over the braking arithmetic\'s smallest gap: {f["margin_ours_m"]} m'
                    + (' (graded with the longer delay of a silent leader: messages are lost on these rows)'
                       if f['lossy'] else f' ({f["margin_silent_m"]} m with the longer delay of a silent leader)')
                    + f'. Behind a human driver: lowest headway {f["headway_human_s"]} s, lowest time to collision '
                    f'{f["ttc_human_s"]} s. Decisions: {d["short"]} at the short gap, {d["silent"]} reopening behind a '
                    f'silent leader, {d["easing"]} easing off for the car behind, {d["brake_test"]} in the braking test.')
                g = f['gates']
                lines.append(f'- With decision H-3\'s following check in place of today\'s 1.5 s and 3 s: option 1 '
                             f'{g["option_1"]}, approved rule {g["approved_rule"]}, v15 rules {g["v15_rules"]}, '
                             f'recorded {g["recorded"]}; {f["cars_passed"]} of {f["cars"]} cars pass the check.')
            if 'choices' in part:
                a, o = part['choices']['ask'], part['choices']['offer']
                lines.append(f'- Choices: {a["choices"]} times a car could ask (it asked {a["chose_1"]}; the rules '
                             f'would have asked {a["teacher_1"]}; {a["differs"]} differ), and {o["choices"]} times a '
                             f'car could offer (it offered {o["chose_1"]}; the rules {o["teacher_1"]}; {o["differs"]} '
                             f'differ).')
            if 'calls' in part:
                c, p = part['calls'], part['who_pays']
                lines.append(f'- Calls: {c["calls"]} asked, {c["confirmed"]} confirmed, {c["done"]} done, '
                             f'{c["declined"]} declined, {c["helper_cannot"]} ended by the helper, {c["timed_out"]} timed '
                             f'out, {c["cancelled"]} cancelled, {c["not_worth"]} not worth it.')
                lines.append(f'- Who paid, over {p["calls_measured"]} measured calls: helpers {p["helper_lost_s"]} s, the '
                             f'cars behind them {p["behind_lost_s"]} s ({p["behind_background"]} of them background '
                             f'cars, {p["background_lost_s"]} s); hardest braking {p["hardest_helper_m_s2"]} m/s² by a '
                             f'helper and {p["hardest_behind_m_s2"]} m/s² behind one.')
            lines.append('')
    return '\n'.join(lines) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('resolve', 'run', 'report', 'recover'))
    parser.add_argument('step')
    parser.add_argument('--block', action='append', default=[], help='driver@row_set@rows (repeat)')
    parser.add_argument('--baseline-step', help='a finished step holding expert v12\'s runs of these rows')
    parser.add_argument('--measured-ratio', type=float, default=1.,
                        help='measured decisions over expected, from an earlier step (never below 1)')
    args = parser.parse_args(argv)
    if args.command == 'resolve':
        resolved = resolve(args.step, [parse_block(b) for b in args.block], args.baseline_step, args.measured_ratio)
        R.check_limits(resolved)
        form = R.write_slim(config_path(args.step), resolved)
        print(json.dumps(dict(config=config_path(args.step).relative_to(ROOT).as_posix(),
                              resolved_sha256=form['resolved_sha256'], tasks=len(resolved['batches'][0]['tasks']),
                              charge=resolved['charge']), indent=1))
    elif args.command == 'recover':
        print(json.dumps(recover(args.step), indent=1)[:3000])
    else:
        result = run(args.step) if args.command == 'run' else report(args.step)
        print(json.dumps({k: v for k, v in result.items() if k != 'summary'}, indent=1))
        for driver, s in result['summary'].items():
            print(driver, json.dumps(s['all'], sort_keys=True)[:1500])


if __name__ == '__main__':
    main()

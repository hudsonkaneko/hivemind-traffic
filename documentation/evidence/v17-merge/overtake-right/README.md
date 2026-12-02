# Passing on the right: the code checks

Decision v17-10 was answered "allow passing on the right" (December 2, 2026). It followed decision v17-9, which found
SUMO's rule against passing on the right behind the braking on 4 of the 6 failing I-110 rows.

All SUMO 1.27.1 (libsumo), no physics. These checks are uncharged and outside the ledger, as v17-8's was. They run no
study merge row and no held-out row. Study time left: 19.0 s.

## What is checked

The pool variant `idm-overtake-right` (`experiments/v15_pool.SUMO_OPTIONS`) keeps the recorded routes and background
drivers. It starts SUMO with `--lanechange.overtake-right true`, SUMO's own option, which is off by default.

Each check runs four kinds of episode, one at a time, on the pool's own code:
- **parity:** expert v3's parity row (development row 52) on the recorded setting;
- **off:** expert v11 on its rows on the recorded setting;
- **on:** the same rows with the option;
- **on again:** the first row with the option a second time.

A probe wraps the driver and only reads. At each decision it takes SUMO's value of the option and every background
car's speed and acceleration.

The pass rules, written in the script before check a ran:
- **parity:** the parity row matches Phase 2 run 3;
- **off_reproduces:** each off run matches the recorded run;
- **option:** SUMO reads `false` off and `true` on;
- **changes:** each on trace differs from its off trace;
- **band:** the off runs show at least once SUMO's rule's signature, a background car braking below −3 m/s² from
  16.67–16.97 m/s. The on runs show it less often;
- **repeat:** the second on run matches the first.

## Check a: failed one check

Study row 3 is the I-110 following case: the same road and background traffic, outside the 240 merge rows. It ran in
41 s.

| Check | Held |
|---|---|
| parity | yes |
| off_reproduces (study-01) | yes |
| option | yes |
| changes | yes |
| band | **no** |
| repeat | yes |

The band check failed because row 3 has 7 background cars and none of them brakes below −3 m/s², off or on. That row
can't show the rule. The rows for check b were then fixed before it ran. `code-check.json` was written by the first
version of the script. That version had the same checks and covered check a only.

## Check b: passed

Development rows 0 and 14 are the I-110 merge case (v15-development, not study rows). Expert v11 failed both in dev-06.
The check ran in 83 s, and all 6 checks held. The off runs match dev-06's traces.

Every background braking below −3 m/s² in check b:

| Row | Car | Time | Braked from | Off | On |
|---|---|---|---|---|---|
| 14 | main_13 | 3.7 s | 16.678 m/s | −4.5 | — |
| 14 | main_13 | 4.9 s | 16.691 m/s | −4.5 | — |
| 14 | ramp_0 | 19.5 s | 16.468 m/s | −4.5 | −4.5 |
| 14 | ramp_0 | 22.3 s | 9.93 m/s | −4.5 | −4.5 |
| 0 | main_11 | 7.0 s | 16.202 m/s | −4.5 | −4.5 |
| 0 | main_11 | 13.0 s | 14.151 m/s | −4.34 | −4.34 |
| 0 | main_11 | 13.6 s | 14.145 m/s | −3.18 | −3.18 |

What this shows:
- **The two brakes inside the rule's band go away.** The rest are unchanged: on row 14, the ramp car merging, and on
  row 0, braking from outside the band.
- **Row 0's trace still changes with the option, while its background braking doesn't.** Something else moved. This
  check doesn't say what.
- **Two rows are a small sample.** They show that the option reaches SUMO and removes the rule's braking where it
  happens. They don't show how often that happens on the study rows; only the run can.

## Who drives these cars

- **Ours:** in every run here, as in study-01, expert v11 drives every car of ours. That's a hand-written rule driver
  (`traffic/v16_rule_expert_v11.py` on top of `traffic/v15_rule_expert.py`'s `RuleExpert`, which "drives every
  controlled car"). No learned or MAPPO policy is in these runs.
- **Background:** SUMO's IDM drivers in three profiles.

## Files

- `code-check.json`: check a, written by `experiments/v17_overtake_right_check.py a` (first version of the script).
- `code-check-b.json`: check b, with every background car's hard braking in each run.
- The runs are in `outputs/highway-merge-v17/overtake-right/check/` and `check-b/` (not in Git).

# Moving left ahead of the ramp under a looser lane-change rule: a what-if in the live scene (v01)

December 7, 2026. Branch `2026-12-03-isaac-live-test`. All SUMO (kinematic, not physics), the live scene (2,000
cars, 24 ours, Adams on-ramp of the LA model), driver `rule:hivemind-v15-ramp`. Development runs outside the study
ledger. No benchmark row, no held-out row, nothing trained. **Nothing is adopted: the live app, the benchmark and
every environment rule are as they were.** The looser rule exists only as options of
`experiments/live_merge_check.py run`.

## What the user asked

After `documentation/ramp-commit-driver-v01.md` the question put to the user was "Test a looser lane-change gap
rule in the live scene only?", so that a main-road car of ours could move left ahead of the ramp instead of
slowing in the lane the ramp joins. The user: "yes test".

## In short

- **Shortening the rule's 1.5 s does almost nothing.** At 1.0 s, with the rule otherwise as it is, three cars of
  ours moved left in 16 runs of 180 s; with the unchanged rule none do.
- **The reason is the size of the holes, not the 1.5 s.** The next lane carries about 1,500 cars an hour at
  50 mph, so the hole beside a car of ours is 44 m at the median (34 to 58 m for the middle 80%). Today's rule
  needs about 80 m there, and at that speed its braking term decides, not its 1.5 s.
- **Only a rule a person would call a cut-in lets cars move:** the braking term dropped, the driver's own test
  skipped, and 1.0 s or 0.7 s asked each side. Then 16 and 31 cars move in 16 runs (one or two a run).
- **What that buys is small and it costs braking.** Delay through the merge area falls 3% (1.0 s) and 6% (0.7 s);
  the lane is still under 30 mph on 4 and 5 of the 16 seeds (5 before). Hard-braking steps by our cars go from 46
  to 71 and to 329. No collision in any run.
- **Read:** the lane-change rule is not the lever for the jams. There is no room in the next lane to move into.
  Not adopted, and no confirmation on unused seeds was run because there is no candidate to confirm (seeds 41
  on stay unused).

## 1. The rule, and which part of it decides

A lane change of ours must pass three checks, each with the gap to the car ahead and the car behind in the new
lane:

1. the environment's mask (`environments/i110_merge_env.I110MergeEnv._mask`): the gap now is at least
   2.5 m + the larger of 1.5 s at the follower's speed and a braking term (the follower stopping at 4.5 m/s²
   after 0.1 s, the leader at 9 m/s²);
2. the environment's projected check (`traffic/highway_flow_rl_v04_rewards.maneuver_gap_evidence`): the same
   with 0.3 s, for the gap now and 3.1 s on at constant speeds;
3. the driver's own test (`traffic/v15_rule_expert.lane_change_ok`): MOBIL's limit for the new follower
   (it must not need more than 1.5 m/s² of braking) and expert v12's following model behind the new leader.

At equal speeds of 50 mph the braking term asks 37 m each side and the 1.5 s asks 36 m: a hole of about 80 m
with the car between. With 1.0 s in place of 1.5 s the braking term still asks 37 m, so the hole needed is the
same 80 m. That is why shortening the time alone changes nothing at road speed.

Counted from the saved v15-ramp runs of seeds 9 to 24 (arithmetic on saved positions; nothing run), over
45,639 decisions of cars of ours in the joined lane 90 to 300 m before the conflict point, in 545 approaches:

| Rule | Decisions that pass | Approaches with 1 s or more open |
|---|---|---|
| Today (1.5 s) | 51 (0.11%) | 2 of 545 |
| 1.0 s, the rest as today | 61 (0.13%) | 3 |
| 1.0 s, and the leader assumed to brake no harder than the follower | 122 (0.27%) | 5 |
| 1.0 s time gap only (no braking term), the driver's test kept | 122 (0.27%) | 5 |
| 0.7 s time gap only, the driver's test kept | 123 (0.27%) | 5 |
| 1.0 s time gap only, the driver's test skipped | 361 (0.79%) | 12 |
| 0.7 s time gap only, the driver's test skipped | 2,082 (4.56%) | 54 |

The hole beside those cars (car ahead to car behind in the next lane, bumper to bumper) is 34 m at the 10th
percentile, 44 m at the median and 58 m at the 90th; 1% of holes are 80 m or longer, 14% are the 55 m a plain
1.0 s each side needs, 62% the 42 m of 0.7 s. A hole that is long enough must also be beside the car, and the
next lane is usually faster (the car behind there is a median 4 mph faster than ours, 25 mph at the 90th
percentile), which the 3.1 s projection counts against the change. Chart:
`outputs/live-loop/merge-room/charts/next-lane-holes.png` (`live_merge_check.py holes`).

## 2. What was run

`experiments/live_merge_check.py run` with v15-ramp's `make_room` on (a main-road car of ours that a ramp car's
plan puts behind it moves left between 300 and 90 m before the conflict point, when its own arrival is within
6 s after the ramp car's; settings chosen before any run and not tuned), seeds 9 to 24, 180 s each:

- **1.0 s:** `--lane-gap 1.0`: the three checks at 1.0 s through `experiments/hivemind_gap_rule` (the code of the
  I-110 test of December 3), everything else of the rule kept.
- **1.0 s time gap only:** `--lane-gap 1.0 --time-gap-only --no-driver-test`: the environment's two checks ask
  2.5 m + 1.0 s and nothing else; a move that makes room skips the driver's own test (v12's other lane changes
  keep it).
- **0.7 s time gap only:** the same at 0.7 s, the entry gap people were measured to accept (Schakel and others
  2012, in `documentation/merge-literature-v01.md`).

Checks of the machinery first, on seeds 9 and 11: the same code at 1.5 s gives v15-ramp's totals exactly; at
1.0 s with `make_room` off nothing changes either (no car of ours on the corridor has another reason to change
lanes in those runs).

## 3. What it measured (seeds 9 to 24, the same seeds for every column)

| | v15-ramp | 1.0 s | 1.0 s time gap only | 0.7 s time gap only |
|---|---|---|---|---|
| Cars of ours that moved left | 0 | 3 | 16 | 31 |
| Delay of every car through the merge area | 5,690 s | 5,587 s | 5,543 s | 5,369 s |
| Joined lane, last 160 m, mean of seeds | 35.8 mph | 36.5 mph | 37.9 mph | 37.6 mph |
| Seeds with that lane under 30 mph | 5 | 5 | 4 | 5 |
| Queue starts | 3 | 3 | 4 | 4 |
| Ramp passes under 11 mph | 14 of 179 | 14 of 178 | 8 of 179 | 16 of 178 |
| Hard-braking steps (4.5 m/s² or more), ours | 46 | 43 | 71 | 329 |
| Steps at 3 m/s² or more, ours | 913 | 883 | 897 | 1,182 |
| Hard-braking steps, SUMO's cars | 1,564 | 1,565 | 1,628 | 1,690 |
| Next lane, mean time through the area | 25.1 s | 25.1 s | 25.3 s | 25.5 s |
| Moves after which the car brakes at 3 m/s² or more | | 0 | 1 | 7 |
| Moves after which the car behind does | | 0 | 0 | 7 |
| Collisions | 0 | 0 | 0 | 0 |

- **The totals move on one or two seeds.** With 1.0 s only seeds 10 and 23 differ from v15-ramp at all, and the
  whole change in delay is seed 10 (35.6 to 46.6 mph in the joined lane after one car moved). With 1.0 s time gap
  only, seed 22 goes from 8 to 36 mph and seeds 14 and 16 get slower (41 to 37, 46 to 43 mph); at 0.7 s seed 22
  is back at 15 mph and seed 11 falls from 25 to 17. Differences of a few percent between columns are within what
  one car's move does to one seed, so they are not evidence of a gain.
- **Where the braking comes from at 0.7 s.** When the lane changes, the car is 1.5 to 2.2 s behind its new
  leader and the car behind is 1.0 to 2.5 s back (the cars adjust during the 3 s move). In 6 of the 7 moves where
  the car behind brakes at 3 m/s² or more it is a car of ours braking at the full 4.5 m/s²: the environment's
  1.5 s following rule answering a car that has come in closer than 1.5 s. The December 3 test on the I-110 rows
  found the same (`documentation/hivemind-planner-phase1-results-v01.md`, step gw-01).
- **The next lane is hardly slowed** (0.2 to 0.4 s more through the area at most).

## 4. Read

1. The lane-change gap rule is not what keeps the joined lane jammed. A rule loose enough to matter is no longer
   a safety rule (0.7 s each side, no braking term, no test of the car behind), it moves about two cars a run,
   and the jam seeds stay jam seeds.
2. The next lane has no room: about 1,500 cars an hour at 50 mph leaves about 2 s (44 m) between cars, and a
   car coming in needs its own length and a gap on each side out of that.
3. What is left is what `ramp-commit-driver-v01.md` section 7 already names, both the user's decisions: the
   traffic level (with 1,500 cars instead of 2,000 the merge area's delay was 44% less) and the 1.5 s following
   rule (SUMO's drivers here keep 1.1 s; after a close move it is also what turns into hard braking).
4. Not tried, and a driver change inside today's rules, not a rule change: 37% of the next lane's cars are ours,
   and one of them could open a hole for the car moving over (drop back about 36 m, for example 9 s at 9 mph
   less). It would cost the next lane time; whether it nets out is not measured.

## Files

- `experiments/live_merge_check.py`: `run --lane-gap H [--time-gap-only] [--no-driver-test] --settings JSON`
  (`_lane_gap`, `_time_gap_mask`); `area` now also gives the next lane's time through the area and every move left
  of a car of ours with its gaps and braking (`moves_left`; `area --moves` lists them); `holes` draws the chart
  (`next_lane_holes`, `hole_needed`).
- `tests/test_live_merge.py`: the moves and the next lane's time, the hole needed and the holes found, the
  time-gap mask against the rule's own form.
- Runs (untracked): `outputs/live-loop/merge-room/`: `chk15`, `gap10` (seeds 9, 11), `room10`, `tg10`, `tg07`
  (seeds 9 to 24); the comparison column is `outputs/live-loop/merge-why/ym1b-s*` (v15-ramp's settings; the
  committed driver reproduces them). 54 runs of 180 s, about five minutes a batch of 16, and one 120 s run
  that logged why `make_room` did not fire.

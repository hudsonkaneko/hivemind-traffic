# Release v4: tight following in lines (December 13, 2026)

What this release is: release v3 (`documentation/release-v3.md`: the frozen map `la-sandbox-net-04`, the hivemind
arm `av-hive`, the launcher, the live view) **plus one new hivemind arm, `av-tight-chain`**, and its no-link
control. Nothing in v3 changes: `av-hive` and every other v3 arm drive exactly as before, the default arms of `run`
are the same, and v3 cells stay comparable with cells run from this release. Read the v3 guide first; this page
only covers what is new.

**The sweep to report has not been run for this release.** The numbers below are three-seed runs made while
building. They tell the analysis what to expect and are not results.

## The new arm

| Arm | Treated cars are | Use |
| --- | --- | --- |
| `av-tight-chain` | `av-off` + tight following (a 0.4 s time-gap setting, only behind a hivemind car: `traffic.sumo_follow:TightFollow`) + rerouting as in `av-hive` (`traffic.sumo_reroute:RerouteSolo`) + lines forming (`traffic.sumo_chain:ChainFormEase`) | **the v4 hivemind arm** |
| `av-tight` | the same without lines forming | what the lines add (closeness, not distance) |
| `av-tight-app` | `av-off` + 0.4 s behind anyone, all the time (`traffic.sumo_queue:ShortGapTight`) + the navigation app (`RerouteAppAV`) | **the no-link control of v4**; command line only |

How it drives:

- **Tight following.** Behind another hivemind car, a hivemind car's time-gap setting goes to 0.4 s (0.8 s in v3).
  Behind a human, or with the link down, it opens to its own gap again. SUMO's own driver does the driving: there is
  no custom speed control, and SUMO's safety checks stay on for every car.
- **Lines forming.** SUMO's driver never closes on a car doing the same speed, so on open road the short setting
  alone leaves hivemind cars about 1.1 s apart. The head of a line therefore eases to 92% of its speed until the
  hivemind car behind has caught up. Nobody drives over the limit.
- **Rerouting** is v3's, unchanged.

**The link controller is not in this release.** A follower that takes its leader's acceleration over the link
(`traffic/sumo_link.py` on branch `tight-link-following-v4`) halved the hard braking of the tight setting, but had
low-speed rear-end collisions in three versions. Its code and arms (`av-link`, `av-link-chain`) are not in this
tree. Record: `documentation/tight-following-v4.md`.

## How to run it

Setup, commands and output files are those of release v3.

**Launcher** (`sweep-launcher.cmd`): under "More options", tick **Tight following (v4)**. It adds one run of
`av-tight-chain` beside `av-off` and `av-hive` on identical traffic, so v3 and v4 are compared within each seed.
The "Dense v4 test" preset fills in 2,000 cars, 80% share, 3 seeds with the box ticked (12 runs, about 1.3 hours at
14 jobs on the 16-core PC). "Chain forming (old)" in the same list is a different, earlier experiment (catching up
by driving 8% over the limit) that measured worse than not doing it; it is not v4.

**Command line:**

    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 60 --measure-from 1200 ^
        --jobs 14 --arms av-off av-hive av-gap-app av-tight-chain av-tight-app --tag <tag>

The no-link control `av-tight-app` is **not** in the launcher (as with `av-gap-app` in v3). Add it from the command
line under the same `--tag`, then `collect` again:

    python experiments/sumo_sweep.py run --totals 2000 --shares 0 80 --seeds 3 --minutes 60 --measure-from 1200 ^
        --jobs 14 --arms av-tight-app --tag <the launcher's name>
    python experiments/sumo_sweep.py collect --tag <the launcher's name>

`smoke` now also runs `av-tight-chain` and `av-tight-app`.

**Live view:** unchanged from v3 (it shows `av-hive`). Clips of v4 beside plain AVs at 2,000 cars were rendered from
recorded runs and are kept outside the repository.

## What is known so far (not results)

**One condition only: 2,000 cars, 80% share, 3 seeds**, frozen map `la-sandbox-net-04`, baseline-v4 drivers, 40
minutes measured after a 20-minute warm-up, on the PC (tags `v4-dense`, `v4-dense-fix2`; `av-off`, `av-hive` and
`av-gap-app` from `dense-v1`, and `av-off` re-run identical). Whole fleet, means of 3 seeds:

| Arm | Collisions | Vehicle-km vs `av-off` | vs v3 `av-hive` | L/100 km | Hard brakes over 3 m/s² per 1,000 car-steps | Missed splits | Median gap at speed |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `av-off` (plain AVs) | 0 | | | 11.52 | 0.05 | 48 | 1.84 s (40 m) |
| `av-hive` (v3) | 0 | +31.4% | | 10.20 | 0.29 | 57 | 1.44 s (36 m) |
| `av-gap-app` (v3's no-link control) | 0 | +22.8% | | 10.88 | 0.50 | 42 | |
| `av-tight` | 0 | +47.0% | +11.8% | 9.91 | 2.32 | 53 | 1.14 s (30 m) |
| **`av-tight-chain`** | **0** | **+47.0%** | **+11.9%** (+12.2, +10.0, +13.3) | 9.99 | 1.81 | 40 | **0.56 s (15.5 m)** |
| `av-tight-app` (v4's no-link control) | 0 | +36.7% | +4.0% | 10.62 | 5.05 | 48 | |

Gaps: a hivemind car behind a hivemind car on the same lane, follower at 20 m/s or more, within 45 m, seed 1, car
length taken as 5 m, positions sampled every 5 s. 62% of such pairs are under 0.6 s in `av-tight-chain` (1% in v3).

Reading:

- v4 drives about 12% more distance than v3 in every seed, and about 10 points more than its own no-link control,
  with less than half the control's hard braking.
- **The lines add closeness and fewer missed splits, not distance**: +47.0% with and without them. Capacity in this
  network is set at the junctions, not by the gap on open road. Do not write that platooning raised throughput.
- As in v3, most of the gain needs no link: the control reaches +36.7% of the +47.0%.

## Known limits (read before writing a claim)

Every limit in the v3 guide still applies. New or sharper in v4:

1. **Hard braking is 6 times v3's** (1.81 against 0.29 per 1,000 car-steps; 36 times `av-off`'s 0.05). This is the
   price of the arm, and it conflicts with the project's own bar of minimal hard braking. Report it beside every v4
   gain. The no-link control is worse still (5.05), which is the one place the link-shaped rule (short gap only
   behind a hivemind car) clearly helps.
2. **Measured at one condition.** 2,000 cars, 80% share, 3 seeds. `av-tight-chain` has no multi-seed run at 1,000 or
   1,400 cars or at any other share. Zero collisions is shown for that condition only; run `check --strict` on
   every sweep and treat a collision at another share or density as a finding, not a fluke.
3. **More time standing.** The fleet stands 27% of the time with v4, 26% with v3 and 16% with `av-off`:
   stop-and-go instead of slow rolling.
4. **Queues move.** v4 clears some roads and slows others (one I-10 approach ran at 10 mph with v4 against 16 mph
   with `av-off`, while the stretch before the I-10 merge went from a standing queue to free flow). Quote
   whole-fleet measures (`all_vkm_per_h`, `all_mean_speed_m_s`), never one road or one clip.
5. **The 0.4 s setting is not a 0.4 s gap.** The measured median at speed is 0.56 s with lines forming and 1.14 s
   without. Quote measured gaps.
6. **The safety of a 0.5 s gap is not shown in the loop.** SUMO's cars sense their leader exactly and react in
   0.1 s, so the gap is collision-free in SUMO with or without a link (the control has 0 collisions too). The
   separate braking model (`experiments/shared_brake_test.py`) says a 0.3 to 0.5 s gap is safe with the link and
   crashes on sensors alone from a 0.5 s lag on, and crashes even with the link when the follower brakes weaker
   than its leader. That model, not the loop, carries the safety claim.
7. **Three seeds give a direction, not an interval.** Plan for 10 or more.
8. **`av-hive` still means v3's arm.** v4 has its own arm name so that old and new cells never mix under one name.
9. **Not in this release:** the link controller, making room for a merging car (several variants, all worse than not
   doing it), tight following in the live view, every local car asset (never pushed).

## Checks for this release

See the pull request for the test and smoke output of the released commit.

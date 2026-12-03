# Paper and portfolio plan v01 (December 3, 2026)

Written by the main session on branch `2026-11-17-policy-candidate`. Nothing in it has been built or run; each phase
needs the user's go-ahead.

## What the user needs

On December 3, 2026 the user wrote: "i need both. basically i need the policy to function to the point where we can
change some variables like how many cars are affected by the hivemind policy and then be able to measure metrics.
then i also need visualizastions for my portfolio of things like the cooperation between hivemind vehicles like
merging and having close following distance. that is mandatory".

So there are two deliverables:
- **A. The paper:** a working hive-mind policy, and an experiment that changes how many cars it controls and measures
  what happens.
- **B. The portfolio (mandatory):** films where a viewer can see hive-mind cars cooperating, at least a cooperative
  merge and close following.

## Where things stand

Facts are from the hive-mind track (branch `2026-11-29-hivemind-mappo`, worktree `claude-mappo-2026-11-29`) unless
noted. File references are in that worktree.

**The policy:**
- `rule:hivemind-v05` is the track's final driver. It's a hand-written rule driver, not a learned one; the MAPPO
  training changed nothing (`documentation/hivemind-mappo-analysis-v02.md`).
- It passes 66 of 80 merge rows on its first held-out set (expert v12: 56) and 68 of 100 on fresh rows, with no
  collision. It misses its own end goal's 85% and 80% marks (`analysis-v02`, lines 20–25).
- It is never worse than v12 at any share of our cars, and helps more as the share grows: +1, +2, +3, +4 rows over
  v12 at 4, 8, 12 and 16 of 16 (`hivemind-end-goal-v01.md` mark C5).

**The variable the paper needs already exists, partly:**
- Each row has `controlled_count` of 16 cars. Same seed, same traffic at every share (`traffic/hivemind_scenarios.py`,
  lines 9–11 and 38–57).
- Pasadena and Adams ramps: 4, 8, 12 and 16 of 16 (25–100%). I-110 lane end: 8 and 16 only. Radio faults: 8 only.
- **Missing:** 0% (all SUMO's own drivers; no driver id or rows for it), other shares without new scenario entries,
  and a fresh test set: `held-out2` (60 traffic patterns, 200 rows plus 40 fault rows) is named but not built.

**Metrics already computed** (`experiments/hivemind_benchmark.py`, `experiments/hivemind_marks.py`,
`traffic/hivemind_metrics.py`):
- merge gates;
- safety events: collisions, emergency braking, cut-ins;
- merge time, lowest speed and seconds below 5 m/s;
- seconds on the road;
- what helping costs the helper and the car behind;
- sign tests over traffic patterns.

Throughput was left out on purpose: 16 cars for about 40 s is too little traffic.

**Baselines:** expert v12 (automated, not cooperative) runs on the same rows. SUMO's own drivers (0%) and a published
method (for example SUMO's built-in cooperative adaptive cruise control) are not built.

**Cost:** about 1.4 s per episode with 16 workers (step p4-01: 361.8 s for 262 episodes).

**The films:**
- The first four films (December 1) were kinematic replays, and the user rejected them. The "close" cars were 19–20 m
  apart, ramp cars entered slowly into big gaps, and nothing on screen showed a message
  (`documentation/hivemind-showcase-films-v01.md`).
- **Close following now works in SUMO:** eight of our cars at 7.9 m (1.6 car lengths) at 60 mph, through a hard brake
  (smallest gap 6.0 m) and one radio stopping, with no safety event (`documentation/hivemind-close-line-v01.md`). It
  is a staged scene, not seeded traffic.
- Its film clips were rendered on December 3 as kinematic replays (SUMO's motion drawn on the 3D LA road); they are
  not committed or reviewed yet.
- **A visible cooperative merge doesn't exist yet.** The ramps have a 45 mph limit, a slope and no acceleration lane,
  so a merge at stream speed is only possible at the I-110 lane end. That needs an environment change, gap rules on
  v05 and a helper opening a gap of about 17 m: "may not work the first time", up to 600 s of SUMO
  (`documentation/hivemind-showcase-driving-v01.md`, pieces 3 and 4).

**Physics** (main track): the physics server drives one PhysX car per run, and that car behaves like its SUMO run on
3 of 10 rows (`documentation/highway-physics-plan-v01.md`). Eight cooperating cars in physics would need a multi-car
server. That is not built or sized.

**Study time:** 67.2 s left on the shared ledger. Both deliverables need a raise.

## Deliverable A: the paper

**Question:** how does the share of cooperating cars change merging, its safety and its cost to the other cars?

**Policy:** `rule:hivemind-v05`, frozen. It is described as a rule-based cooperative policy, with the MAPPO run
reported as a null result. A learned policy would mean restarting training and is not in this plan unless the user
asks.

**Conditions:** for each road and traffic pattern, at each share of our cars:
1. **0%:** SUMO's own drivers only (the human-traffic reference);
2. **automated, not cooperative:** our cars driven by expert v12, no messages;
3. **cooperative:** our cars driven by v05.

Comparing 2 with 3 isolates the effect of cooperation from the effect of automation.

**Shares:** 0, 25, 50, 75 and 100% (0, 4, 8, 12 and 16 of 16) on the Pasadena and Adams ramps and at the I-110 lane
end (4 and 12 added there). Radio faults at 50%.

**Metrics:**
- **Primary:** merge success and safety events (collisions, emergency braking, cut-ins).
- **Secondary:**
  - merge time and seconds below 5 m/s;
  - delay (seconds on the road) for ramp cars and for main-road cars;
  - the helpers' cost;
  - the smallest headway and time to collision;
  - jerk.

**Statistics:** per traffic pattern, paired across conditions; bootstrap confidence intervals over patterns, and sign
tests. Figures: each metric against the share, one line per condition, with intervals.

**Phases:**
- **A1, build (code only, uncharged):**
  - 0% rows and a driver id for them;
  - shares 4 and 12 at I-110;
  - the `held-out2` rows (60 patterns) with every share;
  - a sweep runner, and the metrics table and figures.
- **A2, development pilot** (about 100 s): a few development patterns at every share. It checks that the metrics move
  and the runner works. No result is quoted from it.
- **A3, the sweep:** held-out2, run once. About 540 episodes, roughly 750–900 s at today's rate (an estimate, to be
  sized in A1).
- **A4, write-up:** figures, tables and the paper's results section.
- **Optional A5, a published baseline:** SUMO's built-in cooperative adaptive cruise control on the same rows, so a
  reviewer has an outside comparison. Sized in A1.
- **Optional, throughput:** a longer, denser traffic scenario, if the paper needs throughput. A new scenario, sized
  separately.

## Deliverable B: the portfolio (mandatory)

**B1, close following** (nearly there):
- Review the December 3 clips frame by frame before anyone sends them.
- Add what a viewer needs to see: on-screen marks when a message is sent, gap labels in metres, and a wider camera
  (piece 2).
- Assemble one film with three parts (steady line, hard brake, radio failure), each labelled as "SUMO motion replayed
  on the 3D LA road".

**B2, cooperative merge** (the hard part):
- At the I-110 lane end, one of our cars on the ending lane asks; a car in the line opens a gap of about 17 m; the car
  merges at stream speed; the line closes up again.
- It needs the environment change and gap rules (piece 3), and up to 600 s of SUMO checks. If it fails, piece 4 (a
  45 mph zipper at a ramp) is the fallback, and it's riskier.
- Same film treatment as B1.

**B3, physics (optional, decided separately):**
- A middle way that needs no new server: the merging car driven in PhysX, every other car from SUMO, as the physics
  server already does.
- Eight cooperating cars in physics needs a multi-car server, unsized.
- Physics on these roads matches SUMO on only 3 of 10 rows for one car. So every physics film must say what is
  physics and what isn't.

## Who does what

- The hive-mind session has the context, the code and the branch for A and for B1–B2. This plan is its brief, if the
  user agrees.
- The main session keeps physics (B3, and the road session's result) and the merge to main.
- One SUMO or Isaac Sim run at a time, through the coordination file, as today.

## Decisions for the user

1. **Go ahead with A1 and B1** (code, film review and edits; no study time).
2. **The policy:** rule-based v05 (recommended) or a learned one.
3. **The films:** labelled kinematic replays (recommended, since multi-car physics isn't built), or physics.
4. **Raises:** about 900 s for the sweep (A2–A3), plus up to 600 s for the merge scene (B2), when those phases start.
5. **Deadline:** when the paper and the portfolio are due, so the optional pieces can be cut to fit.

# Quiet mode v01: less debug output and report copying in share-sweep runs

Asked (December 11, 2026): "check how we can reduce the debug text and wtv of the cars to speed up performance",
with the car behaviour unchanged, and report the speed-up as numbers.

## What changed

`traffic/quiet_mode.py`, installed by `experiments/share_sweep.py` for every cell unless `--verbose`:

| Cut | What it was | Effect on driving |
|---|---|---|
| Per-car log off (`NullCarLog`) | one gzip'd JSON line per policy car per 0.1 s step, eight TraCI queries a car to fill it, running percentiles (`policy-cars.jsonl.gz`: 10 MB per 2 simulated minutes at 600 cars, about 150 MB for a 30-minute cell) | none: no metric or driver reads it |
| Merge tracker `observe()` returns nothing | every call ended in `summary()`, a deep copy of two metric rows per car per step, and the environment dropped the value | none: `summary()` is unchanged where reports call it |
| `plain_copy` for report copies | `copy.deepcopy` of plain dict/list/number targets and metric rows in the v05/v09/v14 environments and the merge metrics | none: same values, fresh containers; anything not plain still goes to `deepcopy` |
| Cooperation layer files | trace of up to 200,000 rows, and every file rewritten from scratch every 30 s of traffic | none: counts and event log unchanged; files written once at the end |

The share sweep now also writes the cooperation layer's files at the end of a run, quiet or not (before, the last
up to 30 s of a run were missing from them).

## Byte-identical check

Each pair below is the same cell (seed 1, 25% share, `hive` arm, cooperation layer and route layer, 2 simulated
minutes) run quiet and verbose side by side. A SHA-256 of every car's x, y, speed, acceleration, lane and lane
position after every step matched, and so did every metric file (`legs.csv`, `cars.csv`, `trips.csv`,
`samples.csv.gz`, `burden.json`, `goals.json`, `assignment.json`, `treated.json`, `intent_coop_log.csv`,
`intent_coop.json`, and `run.json` apart from its timings).

## Speed

Cloud container, 4 cores, quiet and verbose run at the same time (so both share the same load). ms a step excludes
the hash.

| Cars (policy cars) | Verbose ms/step | Quiet ms/step | Faster | State hash |
|---|---|---|---|---|
| 150 (38) | 92.3 | 86.6 | 6.6% | identical |
| 300 (75) | 232.1 | 218.5 | 6.2% | identical |
| 600 (150) | 656.3 | 633.2 | 3.6% | identical |

"Faster" is verbose time / quiet time - 1. The cooperation layer's 30 s rewrites grow with the length of a run, so
a 30-minute cell gains a little more than these 2-minute runs show; that was not measured.

## What the step time actually is

Profile of the 300-car cell (cProfile, so times are inflated about 2x): the environment's step is about 75% of a
policy step, the cooperative driver about 17%, SUMO itself about 2%. Inside the environment step the largest parts
are observations (about 23%, most of it the flow context the driver also reads), the reward and merge target (about
21%; the ramp driver reads the cached target, so it is on the decision path) and the merge-quality metrics (about
16% before this change, 11% after). Debug text proper was under 2%.

So the next real speed-up is not output: it is a lean environment step for batch runs that skips the training
reward terms and merge-quality grading that no driver reads. That needs care (the trackers' merge status and the v14
target cache are read by drivers) and its own identical-driving check, so it is left out of v01.

## How to run

```
python experiments/share_sweep.py cell --seed 1 --share 25 --arm hive --out outputs/share-sweep/x   # quiet
python experiments/share_sweep.py cell ... --verbose                                                 # as before
python -m pytest tests/test_quiet_mode.py
```

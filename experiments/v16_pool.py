"""The v15 worker pool (experiments/v15_pool.py, unchanged) with plan v16's two additions: expert v5 as a rule driver
and v16's held-out rows.

- **'rule:expert-v5'** (traffic/v16_rule_expert_v5.py), **'rule:expert-v6'** (traffic/v16_rule_expert_v6.py, added
  after dev-b-01, rejected after dev-02) and **'rule:expert-v7'** (traffic/v16_rule_expert_v7.py, added after dev-02)
  drive through the pool exactly as v15's rule drivers do (validate only).
- **'v16-held-out'**: the 14 benchmark cases (traffic/v15_benchmark.cases) at 3 seeds never used before
  (HELD_OUT_SEEDS), ordered as v15's rows are (row 14 * k + c is case c at the k-th seed). The user's goal of
  November 28, 2026 ("using test benchmarks, keep going until the vehicle can pass atleast 90%") is checked on them
  once, for the final driver (experiments/v16_benchmark.py refuses a second run). v15's held-out rows stay reserved
  and are never re-run.
- **'v16-development-b'** (added after development step dev-01): the same 14 cases at 3 more seeds never used before
  (DEV_B_SEEDS), ordered the same way. A second development set, so a driver is judged on 112 development rows rather
  than tuned to 70; it is run as often as development needs and is not held out.

Importing this module patches the pool module in this process (`install`). Workers start through this module's
`_worker_main`, so a spawned worker imports this module, and so the patch, before it takes a task. Nothing in
experiments/v15_pool.py changes, and without this import the pool behaves exactly as before.
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_pool as P                    # noqa: E402

V5 = 'rule:expert-v5'
V6 = 'rule:expert-v6'
V7 = 'rule:expert-v7'
DRIVERS = (V5, V6, V7)
HELD_OUT_ROW_SET = 'v16-held-out'
# Disjoint from the v15 development seeds (6,952,001-6,952,005), the v15 held-out seeds (6,953,001-6,953,003), the v14
# diagnosis seeds (6,951,001-6,951,011), the v02 held-out rows (8,500,000-8,500,005) and the training seeds (9,100,000
# and up); chosen on November 28, 2026 before any v16 run, never run before.
HELD_OUT_SEEDS = (6954001, 6954002, 6954003)
DEV_B_ROW_SET = 'v16-development-b'
# Disjoint from every set above and from HELD_OUT_SEEDS; chosen on November 28, 2026 after dev-01, before any run on them.
DEV_B_SEEDS = (6955001, 6955002, 6955003)

_ORIGINAL = dict(row_set=P._row_set, driver=P._driver, worker_main=P._worker_main)


def held_out_rows(cfg):
    """The 42 v16 held-out rows: v15's 14 cases with only the seed changed."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), HELD_OUT_SEEDS)


def dev_b_rows(cfg):
    """The 42 rows of the second development set: v15's 14 cases with only the seed changed."""
    from traffic import v15_benchmark
    return v15_benchmark._at(v15_benchmark.cases(cfg), DEV_B_SEEDS)


def _row_set(cfg, name):
    if name == HELD_OUT_ROW_SET:
        return held_out_rows(cfg)
    if name == DEV_B_ROW_SET:
        return dev_b_rows(cfg)
    return _ORIGINAL['row_set'](cfg, name)


def _driver(driver, task=None, key=None):
    if driver == V5:
        from traffic import v16_rule_expert_v5 as v5
        return v5.RuleExpert(lambda: P._W.get('env'))
    if driver == V6:
        from traffic import v16_rule_expert_v6 as v6
        return v6.RuleExpert(lambda: P._W.get('env'))
    if driver == V7:
        from traffic import v16_rule_expert_v7 as v7
        return v7.RuleExpert(lambda: P._W.get('env'))
    return _ORIGINAL['driver'](driver, task, key)


def _worker_main(*args, **kwargs):
    install()
    return _ORIGINAL['worker_main'](*args, **kwargs)


def install():
    """Register the v16 drivers and row set in the pool module (once per process)."""
    if getattr(P, '_v16_installed', False):
        return
    P.RULE_DRIVERS = tuple(P.RULE_DRIVERS) + DRIVERS
    P.ROW_SETS = tuple(P.ROW_SETS) + (HELD_OUT_ROW_SET, DEV_B_ROW_SET)
    P._row_set, P._driver, P._worker_main = _row_set, _driver, _worker_main
    P._v16_installed = True


install()

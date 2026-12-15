"""Shared test set-up: plan v15's and v16's tests see the benchmark's worker pool without the hive-mind registration.

experiments/hivemind_pool.py registers its drivers, row sets and environment class in experiments/v15_pool.py when it
is imported, over plan v16's registration (experiments/v16_pool.py), the way v16's sits over v15's own. A run of the
whole suite imports every test module before it runs any, so once one hive-mind test module had been collected, every
module saw the pool with the hive-mind registration over v16's, and tests/test_v16_rule_expert_v5.py's check that the
pool's hooks are v16's own failed (the clean-clone workflow, on every hive-mind branch from c4bbdc8 on).

So while one of plan v15's or v16's test modules runs (tests/test_v15_*.py, tests/test_v16_*.py: the tests of the
benchmark and of its pool), the registration is taken out of the pool (experiments/hivemind_pool.uninstall), and it
is put back after that module. Every other module sees the pool as before, registration and all: other tracks' code
may drive hive-mind drivers through the pool.
"""
from __future__ import annotations

import sys

import pytest

import traffic  # noqa: F401  (on Windows, puts eclipse-sumo's DLLs where `import libsumo` finds them)

BENCHMARK_TESTS = ('test_v15_', 'test_v16_')


@pytest.fixture(autouse=True, scope='module')
def _the_benchmark_tests_see_the_pool_as_v16_leaves_it(request):
    pool = sys.modules.get('experiments.hivemind_pool')
    if pool is None or not request.module.__name__.rsplit('.', 1)[-1].startswith(BENCHMARK_TESTS):
        yield
        return
    removed = pool.uninstall()
    try:
        yield
    finally:
        if removed:
            pool.install()

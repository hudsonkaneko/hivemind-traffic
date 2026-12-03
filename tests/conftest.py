"""Shared test set-up: the hive-mind track's registration in the benchmark's worker pool, for its own tests only.

experiments/hivemind_pool.py registers its drivers, row sets and environment class in experiments/v15_pool.py when it
is imported, over plan v16's registration (experiments/v16_pool.py), the way v16's sits over v15's own. A run of the
whole suite imports every test module before it runs any, so once one hive-mind test module had been collected, every
other module saw the pool with the hive-mind registration over its own, and tests/test_v16_rule_expert_v5.py's check
that the pool's hooks are v16's failed (the clean-clone workflow, on every hive-mind branch from c4bbdc8 on).

So while a test module that is not a hive-mind one runs (its name does not start with `test_hivemind`), the
registration is taken out of the pool (experiments/hivemind_pool.uninstall), and it is put back after that module:
each module sees the pool as its own track leaves it.
"""
from __future__ import annotations

import sys

import pytest


@pytest.fixture(autouse=True, scope='module')
def _hivemind_pool_for_hivemind_tests_only(request):
    pool = sys.modules.get('experiments.hivemind_pool')
    if pool is None or request.module.__name__.rsplit('.', 1)[-1].startswith('test_hivemind'):
        yield
        return
    removed = pool.uninstall()
    try:
        yield
    finally:
        if removed:
            pool.install()

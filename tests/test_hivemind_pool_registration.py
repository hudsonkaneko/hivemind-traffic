"""The hive-mind registration in the benchmark's worker pool comes out and goes back in (experiments/hivemind_pool.py).
tests/conftest.py takes it out around every other track's test module, so that each sees the pool as its own track
leaves it."""
import pytest

from experiments import hivemind_pool as H
from experiments import v15_pool as P
from experiments import v16_pool as V


def test_the_registration_comes_out_and_goes_back_in():
    assert P._worker_main is H._worker_main and H.V05 in P.RULE_DRIVERS        # a hive-mind module sees it in
    try:
        assert H.uninstall() is True
        assert P._worker_main is V._worker_main and P._driver is V._driver and P._row_set is V._row_set
        assert H.V05 not in P.RULE_DRIVERS and V.V5 in P.RULE_DRIVERS
        assert not set(H.scenarios.ROW_SETS) & set(P.ROW_SETS) and V.HELD_OUT_ROW_SET in P.ROW_SETS
        assert H.runner14.env_for is H._ORIGINAL['env_for']
        assert H.uninstall() is False                                       # nothing left to take out
    finally:
        H.install()
    assert P._worker_main is H._worker_main and P._driver is H._driver and P._row_set is H._row_set
    assert H.V05 in P.RULE_DRIVERS and H.runner14.env_for is H._env_for


def test_it_is_not_taken_out_from_under_a_later_registration():
    keep = P._driver
    P._driver = lambda *args, **kwargs: None                  # as a module registering over it would
    try:
        with pytest.raises(RuntimeError):
            H.uninstall()
        assert P._hivemind_installed
    finally:
        P._driver = keep
    assert P._driver is H._driver

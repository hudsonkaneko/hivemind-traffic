"""Quiet mode for batch runs of the LA sandbox: the per-car debug output and report bookkeeping that no metric reads
are switched off, and nothing a car decides changes.

The user, December 11, 2026: "check how we can reduce the debug text and wtv of the cars to speed up performance".

What a policy car's step spends (profiled: share sweep cell, 300 cars, 25% treated, 1 simulated minute, before this):
the environment's step is about 75% of it, and most of that is the training environment's own bookkeeping
(observations, reward targets, merge-quality metrics). The debug text proper (the per-car log, the cooperation trace)
is a few percent. What this module turns off or makes cheaper, each one checked not to change any car's motion
(tests/test_quiet_mode.py, and the identical-driving check in documentation/quiet-mode-v01.md):

1. **Per-car log** (traffic/live_carlog.CarLog): one gzip'd JSON line per policy car per step, eight TraCI queries a
   car to fill it, and running percentiles. Replaced by `NullCarLog` (counts stay 0, `health['carlog']` says so).
   The share sweep's metrics (goal legs, window burden) never read it.
2. **Merge tracker summaries** (traffic/highway_v05_metrics.PostMergeTracker.observe): every observe() ended in
   `return self.summary()`, a deep copy of two metric rows per car per step; the environment drops the value.
   Here observe() returns None; summary() itself is unchanged for the reports that do read it.
3. **Report copies** (`deepcopy` in the v05/v09/v14 environments and the merge metrics): the targets and metric rows
   they copy are plain dicts, lists and numbers. `plain_copy` copies those types directly (same values, a fresh
   object for every dict and list) and hands anything else to `copy.deepcopy`. The one difference from deepcopy: a
   sub-object that appears twice in the input is copied twice. Nothing in these modules relies on that.
4. **Cooperation layer files** (traffic/intent_coop.IntentCoop): its trace (one row per job per decision, up to 200,000)
   is not kept, and its files are written once at the end of a run instead of rewritten from scratch every 30 s of
   traffic. Its counts and event log are unchanged.

`install(box, layer=None)` is called by experiments/share_sweep.py unless `--verbose`. Everything is replaced for this
process only, as la_sandbox._install and traffic/fast_crossing.py do; no environment file is edited.
"""
from __future__ import annotations

import copy

_ORIGINAL = {}
_PLAIN = (str, int, float, bool, type(None))


def plain_copy(value, memo=None):
    """copy.deepcopy for plain data (dict, list, tuple, str, int, float, bool, None) without its bookkeeping; any
    other type (numpy arrays, dict subclasses, objects) goes to copy.deepcopy as before."""
    t = type(value)
    if t is dict:
        return {k: plain_copy(v) for k, v in value.items()}
    if t is list:
        return [plain_copy(v) for v in value]
    if t in _PLAIN:
        return value
    if t is tuple:
        return tuple(plain_copy(v) for v in value)
    return copy.deepcopy(value) if memo is None else copy.deepcopy(value, memo)


class NullCarLog:
    """Stands in for traffic/live_carlog.CarLog: records nothing (the scene's health reads its counts as 0)."""

    def __init__(self):
        self.count = dict(car_steps=0, overrides=0, safety_overrides=0, stopped=0, stopped_free=0, hard_brakes=0,
                          jerk_over_10=0, lane_rejected=0)
        self.written = 0
        self.motion = 'sumo'

    def record(self, t, conn, infos, agents):
        pass

    def close(self):
        pass


class _Dropped(list):
    """A list that keeps nothing (the cooperation layer's trace)."""

    def append(self, item):
        pass


def install_process():
    """The process-wide replacements (2 and 3). Idempotent."""
    if _ORIGINAL:
        return
    from traffic import highway_v05_metrics as metrics
    import environments.highway_flow_rl_v05_env as v05
    import environments.highway_flow_rl_v09_env as v09
    import environments.highway_flow_rl_v14_env as v14
    tracker = metrics.PostMergeTracker
    _ORIGINAL['observe'] = tracker.observe
    for module in (metrics, v05, v09, v14):
        _ORIGINAL[module.__name__] = module.deepcopy
        module.deepcopy = plain_copy
    observe, summary = tracker.observe, tracker.summary

    def quiet_observe(self, *args, **kwargs):
        self.summary = _none                     # observe's last line; the instance attribute is removed after
        try:
            observe(self, *args, **kwargs)
        finally:
            del self.summary
        return None

    tracker.observe = quiet_observe
    _ORIGINAL['summary'] = summary


def _none():
    return None


def uninstall_process():
    """Back to the originals (for tests that compare both in one process)."""
    if not _ORIGINAL:
        return
    from traffic import highway_v05_metrics as metrics
    import environments.highway_flow_rl_v05_env as v05
    import environments.highway_flow_rl_v09_env as v09
    import environments.highway_flow_rl_v14_env as v14
    metrics.PostMergeTracker.observe = _ORIGINAL['observe']
    for module in (metrics, v05, v09, v14):
        module.deepcopy = _ORIGINAL[module.__name__]
    _ORIGINAL.clear()


def install(box, layer=None):
    """Quiet mode for one sandbox run: call after the scene is set up (box.restart) and before its first step."""
    install_process()
    log = getattr(box, 'carlog', None)
    if log is not None and not isinstance(log, NullCarLog):
        log.close()
    box.carlog = NullCarLog()
    box.health['carlog'] = 'off (quiet mode)'
    if layer is not None and hasattr(layer, 'trace') and hasattr(layer, 'write'):
        layer.trace = _Dropped()
        layer.write_at_end = layer.write
        layer.write = _none                      # the periodic rewrite; the runner calls write_at_end once
    return box


def finish(layer):
    """The cooperation layer's files, once, at the end of a quiet run."""
    write = getattr(layer, 'write_at_end', None) or getattr(layer, 'write', None)
    if write is not None:
        write()

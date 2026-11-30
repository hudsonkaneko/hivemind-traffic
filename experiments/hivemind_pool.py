"""Hive-mind MAPPO plan v01, Phase 1: the cooperative driver and its scenarios, registered with the benchmark's
worker pool without editing it.

It follows experiments/v16_pool.py's pattern, from a new module, so neither experiments/v15_pool.py nor
experiments/v16_pool.py changes (v16_pool's digest is part of every plan v16 step's pinned configuration). Importing
this module:
- adds the driver ids below to the pool's rule drivers;
- adds the row set `hivemind-p1` (traffic/hivemind_scenarios.py);
- makes the pool build every episode's environment as `environments.hivemind_env.HivemindEnv`, which is the
  benchmark's own environment unless a cooperative driver attaches to it or the gap table is switched on.

Worker processes are spawned with this module's `_worker_main` as their target, so each one imports this module and
is set up the same way before it runs anything.

The driver ids. Results are keyed by driver id, so each variant has its own:
- `rule:hivemind-v01`: calls on, the plan's group rule, 250 m reach (decision H-8);
- `rule:hivemind-v01-nearest`: the same with the user's rule, the 5 nearest cars of ours;
- `rule:hivemind-v01-150m`: the same as the first with 150 m reach, for H-8's comparison;
- `rule:hivemind-v01-off`: calls off. Every decision is expert v12's, so its trace must equal v12's. It is the check
  that the new code changes nothing until it is asked to.

A row's own `hivemind` settings (channel faults for scenarios C1 to C3) are added to the variant's, and the row's
seed seeds the channel's loss.
"""
from __future__ import annotations

from experiments import v15_pool as P
from experiments import v16_pool                                  # noqa: F401  (plan v16's drivers and row sets first)
from experiments import run_highway_flow_rl_v14 as runner14
from traffic import hivemind_scenarios as scenarios

DRIVER = 'rule:hivemind-v01'
V04 = 'rule:hivemind-v04'
# Driver v02 (Phase 2): v01, and at a yield line the helper holds a gap for the asker's planned arrival while the
# asker counts on it. `-ahead` also asks before the car reaches the lane it will have to leave, and its asker keeps
# room behind the car ahead of its gap. (Plumbing checks 6 and 7 dropped two first ideas for the lane end: asking
# at the first refusal, and a helper that only holds the gap. Both missed the first moment the environment permits
# the change, 4 s after the car's speed starts to match its target.)
# Driver v03: v02's yield-line promise made safe (v12's own gap test decides when the asker goes; the promise only
# spares it the crawl), and the early ask at a lane end. `-t` approaches on the environment's own speed target
# instead of the plan's steady speed. The v02 ids are gone: their results (step p2-01, code at c04d2f9) include a
# collision, and results are keyed by driver id.
# Driver v04: v03, and the car behind a committed merge holds its speed until the merging car is out of the junction.
# The v03 ids are gone as v02's are: step p2-02 (code at ceaa9ae) recorded a collision under v03.
_V04 = dict(stream_calls=True, promise=True, ahead_s=6., rear_holds=True)
_GAP = dict(enabled=True, join_slow_m_s=2.)
DRIVERS = {
    DRIVER: {},
    f'{DRIVER}-nearest': dict(group_rule='nearest'),
    f'{DRIVER}-150m': dict(reach_m=150.),
    f'{DRIVER}-off': dict(calls=False),
    V04: dict(_V04),
    f'{V04}-lane': dict(_V04, stream_calls=False),          # the same with calls at a yield line switched off
    # no call is ever asked: only the car behind a committed merge holds its speed (the plan's "notice" message)
    f'{V04}-notice': dict(_V04, stream_calls=False, ahead_s=None, refused_s=1e9),
    f'{V04}-nearest': dict(_V04, group_rule='nearest'),     # the user's group rule: the 5 nearest cars of ours
    f'{V04}-150m': dict(_V04, reach_m=150.),                # calls reach 150 m, the status messages' range (H-8)
    # close following (decisions H-1 to H-3, taken as recommended): 0.6 s behind one of ours that is talking. The
    # car ahead drives 2 m/s under its target while the car behind closes up: the cruise rows last about 85 s, and
    # at 1 m/s a 60 m gap takes half of that to close
    f'{V04}-gap06': dict(_V04, gaps=dict(_GAP, short_gap_s=.6)),
    # scenario B2: the first car of every line brakes as hard as it can for 3 s, once, from 45 s into the episode
    f'{V04}-gap06-brake': dict(_V04, gaps=dict(_GAP, short_gap_s=.6, brake_test=(45., 3.))),
    # the same with 30% of the status messages lost
    f'{V04}-gap06-brake-loss': dict(_V04, gaps=dict(_GAP, short_gap_s=.6, brake_test=(45., 3.), status_loss=.3)),
    # 0.4 s: decision H-2's next step, run only after the braking tests at 0.6 s
    f'{V04}-gap04': dict(_V04, gaps=dict(_GAP, short_gap_s=.4)),
    f'{V04}-gap04-brake': dict(_V04, gaps=dict(_GAP, short_gap_s=.4, brake_test=(45., 3.))),
    f'{V04}-gap04-brake-loss': dict(_V04, gaps=dict(_GAP, short_gap_s=.4, brake_test=(45., 3.), status_loss=.3)),
}
ROW_SET = scenarios.ROW_SET

_ORIGINAL = dict(row_set=P._row_set, driver=P._driver, worker_main=P._worker_main, env_for=runner14.env_for)


def _row_set(cfg, name):
    if name == ROW_SET:
        return scenarios.rows(cfg)
    return _ORIGINAL['row_set'](cfg, name)


def hive_settings(driver, row):
    """A driver variant's settings with the row's channel faults and seed."""
    return dict(DRIVERS[driver], **(row.get('hivemind') or {}), seed=int(row.get('seed', 0)))


def _driver(driver, task=None, key=None):
    if driver in DRIVERS:
        from traffic import hivemind_driver
        row = P._W['rows'][task.row_set][task.row] if task is not None else {}
        return hivemind_driver.RuleExpert(lambda: P._W.get('env'), hive=hive_settings(driver, row), name=driver)
    return _ORIGINAL['driver'](driver, task, key)


def _env_for(cfg, row, directory, env_class=None, **extra):
    """The benchmark's environment builder with HivemindEnv as the class (V14 unless a driver asks for more)."""
    from environments.hivemind_env import HivemindEnv
    return _ORIGINAL['env_for'](cfg, row, directory, env_class=env_class or HivemindEnv, **extra)


def _worker_main(*args, **kwargs):
    install()
    return _ORIGINAL['worker_main'](*args, **kwargs)


def install():
    """Register the drivers, the row set and the environment class in this process (once)."""
    if getattr(P, '_hivemind_installed', False):
        return
    P.RULE_DRIVERS = tuple(P.RULE_DRIVERS) + tuple(DRIVERS)
    P.ROW_SETS = tuple(P.ROW_SETS) + (ROW_SET,)
    P._row_set, P._driver, P._worker_main = _row_set, _driver, _worker_main
    runner14.env_for = _env_for            # read by runner14.install() when a worker sets itself up
    P._hivemind_installed = True


install()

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

Phase 3 adds the learned call policies (traffic/hivemind_policy.py). Each is driver v04 with a chooser:
- `rule:hivemind-pol-teach`: the rules make both choices and every one is recorded. Its trace must equal
  `rule:hivemind-v04`'s; it is what the imitation step learns from.
- `rule:hivemind-pol-s-<16 hex>-<tag>`: choices drawn from the published policy with that digest, for training.
  The tag (a training seed and an iteration) only keeps one batch's draws apart from another's.
- `rule:hivemind-pol-g-<16 hex>`: the policy's likelier choice every time, for evaluation.
A policy's weights are a JSON file `hive-<16 hex>.json` in the pool's `policies` folder (`publish`), and the digest
in the id is checked against the file when a worker loads it.

It also adds this track's later row sets (`hivemind-train`, `hivemind-val`, `hivemind-held-out`), and the
showcase's staged rows (`hivemind-stage`): a row that carries a `stage` gets that scene's cars in place of the
benchmark's seeded traffic, and a close-following driver on it follows closely only in the scene's line.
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
# Driver v05: v04, and the car behind a committed merge follows the merging car only while that car is inside the
# junction (traffic/hivemind_driver._rear_hold). v04's ids stay: its results on the development rows and on
# `hivemind-p1` record no safety event, and the learned call policies were trained on it. Its flaw showed on the
# validation rows (step p3-04).
V05 = 'rule:hivemind-v05'
_V05 = dict(_V04, rear_follow='inside')
# Plan v02, Phase 0 (decision H-14): driver v05 with a log and nothing else (experiments/hivemind_room.Probe). Its
# settings are v05's and every decision is v05's; it has its own id because results are keyed by driver id, and its
# trace on a row must equal v05's.
PROBE = V05 + '-probe'
# The cooperative planner, watch mode (documentation/hivemind-planner-build-v01.md; the user, December 3, 2026: "start
# 0 and 1 but also i want the projected path to be visualized as well."): driver v05 with the planner riding beside it
# (experiments/hivemind_planner_watch.Watch). Every decision is v05's and its trace on a row must equal v05's; the
# planner only writes its predictions and plans to planner.jsonl. Its own id, because results are keyed by driver id.
WATCH = 'rule:hivemind-v07-watch'
# The watch driver with the lane-change gap rule's three 1.5 s checks at another headway (experiments/hivemind_gap_rule.py;
# the user, December 3, 2026: "Yes, test 1.0 s"). gap15 must drive exactly as v05; gap10 is the test.
WATCH_GAP15, WATCH_GAP10 = 'rule:hivemind-v07-watch-gap15', 'rule:hivemind-v07-watch-gap10'
WATCH_RELAX = 'rule:hivemind-v07-watch-gap10-relax'     # option 1: the 1.0 s rule, spacing relaxed after a change
STEER = 'rule:hivemind-v08-steer'    # options 4 and 5: the planner steers a lane-end merge and names the helper
# v05 deciding from each car's own tracks (traffic/sensor_driver.py): the cheap sensor model, the tracker with
# memory, our other cars by message. SENSE_TRUTH hands the same machinery the true state: it must equal v05.
SENSORS = 'rule:hivemind-v05-sensors'
SENSE_TRUTH = 'rule:hivemind-v05-sense-truth'
# v05 with a ramp merge that picks its gap early and never waits at the line (traffic/ramp_driver.py; the user: "yes
# build the ramp driver", December 4, 2026). Built for the live scene; not scored.
RAMP = 'rule:hivemind-v09-ramp'
RAMP20 = 'rule:hivemind-v20-ramp'     # v19-ramp, kept to 45 mph while the stream ahead is slower (development)
RAMP19 = 'rule:hivemind-v19-ramp'     # v18-ramp, the stream's pace read 420 m ahead (development)
RAMP18 = 'rule:hivemind-v18-ramp'     # v17-ramp, our main-road car keeps to the pace of the stream ahead (development)
RAMP17 = 'rule:hivemind-v17-ramp'     # v16-ramp, our main-road car follows the ramp car's plan early (development)
RAMP16 = 'rule:hivemind-v16-ramp'     # v15-ramp, only the slot's rear car and cars asked to slow give way (development)
RAMP15 = 'rule:hivemind-v15-ramp'     # v14-ramp, the ramp's order and slot kept, giving way at speed (development)
RAMP14 = 'rule:hivemind-v14-ramp'     # v09-ramp, planning for SUMO's zipper rule at a zipper merge node (development)
RAMP13 = 'rule:hivemind-v13-ramp'     # v12-ramp, driving to the environment's gap target before its stop line
RAMP12 = 'rule:hivemind-v12-ramp'     # v11-ramp, slowing planned before the stop line, full acceleration after it
RAMP11 = 'rule:hivemind-v11-ramp'     # v10-ramp, its dilemma judged to the conflict point, at 8 m/s or more
RAMP10 = 'rule:hivemind-v10-ramp'     # v09-ramp, braking no longer held up by its smoothing (traffic/ramp_driver.py)
# Expert v12 with our main-road cars opening the gap the environment picks (traffic/envgap_driver.py; the user,
# December 6, 2026: "Build on expert v12"). No call is modelled; its hive settings are not used.
ENVGAP = 'rule:expert-v12-envgap'
# Expert v12 with a reserved, binding merge slot (traffic/slot_driver.py; the user, December 6, 2026: "keep making
# changed that you think are best accordinng to real research and papers").
SLOT = 'rule:expert-v12-slot'
REFPROBE = 'rule:expert-v12-refprobe'
BAND = 'rule:expert-v12-band'
# the learned go decision (traffic/learned_go_driver.py): exploration, and one id per fitted round
GOEXPLORE = 'rule:expert-v12-goexplore'
LEARNGO = tuple(f'rule:expert-v12-learngo-r{i}' for i in range(1, 7))
# Driver v06, first part (plan v02, Phase 1; the user: "ok lets continuie while continually looking at the tests and
# metrics"): v05, and a ramp car behind another car of ours in its line plans its own place in the merge order and
# asks for it at once (traffic/hivemind_order.py, traffic/hivemind_driver._turn). The plan's name for this part is
# `-order`; `rule:hivemind-v06` itself is kept for the driver with the timed approach as well.
V06_ORDER = 'rule:hivemind-v06-order'
_V06_ORDER = dict(_V05, order={})
# Driver v06 (decision H-19, the user: "Yes, with commitment"): v06-order, and a helper that has agreed is bound. Its
# ramp car may run up once the cars ahead of its place are clear and the helper can be at the environment's following
# gap behind it with at most 1.5 m/s^2 of steady braking; the helper then may not withdraw and holds that gap, firmly
# if it must (traffic/hivemind_driver._bond). In the 6.3 s before the crossing it expects, a car with a place drives no
# more than 1.5 m/s under the environment's own target (code checks 24 and 25); `-early` is the same driver without
# that, slowing early for its place throughout as v06-order does. The other ids are checks of the bond, not ways to
# drive: the car that ran up brakes as hard as it can for 2 s once it has crossed its line; 30% of messages are lost
# and the rest are 0.4 s late (`-loss30`), or 30% are lost at the usual 0.1 s (`-loss`); the first helper's radio
# fails 1 s after it agrees (`-silent`) or 6.5 s after (`-silent-late`). Code check 27: with `-loss30` no call was
# ever agreed and with `-silent` the radio failed before any car had run up, so neither tried the bond itself; the
# two later ids are for that.
V06 = 'rule:hivemind-v06'
_BOND = dict(bond_m_s2=1.5, gate_slack_m_s=1.5)
_V06 = dict(_V05, order=dict(_BOND))
# Plan v02, decision H-22 (the user, December 1, 2026: "Yes, test it"): driver v05 with one setting changed. A call
# that has been agreed may last 30 s before its asker cancels it, where v05's lasts 15 s. Every call of a v06 driver
# already may last 30 s (traffic/hivemind_order.SETTINGS), and on Phase 3's fresh rows the v06 drivers' whole gain
# over v05 was at the I-110 lane end, where no car ran up on a commitment. This id is the time limit with nothing
# else of v06, so the two can be told apart (experiments/hivemind_time_limit.py).
V05_30S = V05 + '-30s'
CLOSE = V05 + '-close02'
# The line's own settings, after its first run and the offline copy of the loop (documentation/hivemind-close-line-
# v01.md): a quiet radio is answered over 0.5 s, not at the second lost message; only the line's first car eases off
# for a car that has fallen behind; a car of the line further ahead is not braked for where the road's edges join;
# and the follower pulls harder toward its gap and its leader's speed than the pairs of Phase 2 did (0.5 and 3 where
# they have 0.2 and 2), so a gap is back within a few seconds.
_CLOSE = dict(_GAP, short_gap_s=.2, delay_s=.1, stale_ease_m_s2=1.5, stale_ramp_s=.5, line_easing='head',
              line_ahead=True, k_gap=.5, k_speed=3.)
_BRAKE_AT = (20., 3.)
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
    V05: dict(_V05),
    f'{V05}-notice': dict(_V05, stream_calls=False, ahead_s=None, refused_s=1e9),     # no call is ever asked
    PROBE: dict(_V05),
    WATCH: dict(_V05),
    WATCH_GAP15: dict(_V05),
    WATCH_GAP10: dict(_V05),
    WATCH_RELAX: dict(_V05),
    STEER: dict(_V05),
    SENSORS: dict(_V05),
    SENSE_TRUTH: dict(_V05),
    RAMP: dict(_V05),
    RAMP10: dict(_V05),
    RAMP11: dict(_V05),
    RAMP12: dict(_V05),
    RAMP13: dict(_V05),
    RAMP14: dict(_V05),
    RAMP15: dict(_V05),
    RAMP16: dict(_V05),
    RAMP17: dict(_V05),
    RAMP18: dict(_V05),
    RAMP19: dict(_V05),
    RAMP20: dict(_V05),
    ENVGAP: dict(calls=False),
    SLOT: dict(calls=False),
    REFPROBE: dict(calls=False),
    BAND: dict(calls=False),
    GOEXPLORE: dict(calls=False),
    **{driver: dict(calls=False) for driver in LEARNGO},
    V05_30S: dict(_V05, call_timeout_s=30.),
    V06_ORDER: dict(_V06_ORDER),
    V06: dict(_V06),
    f'{V06}-early': dict(_V05, order=dict(bond_m_s2=1.5)),
    # Phase 2, round 2 (after step d2-02; documentation/hivemind-mappo-plan-v02.md, "Phase 2 results"). `-near`: a car
    # with a place keeps within 1.5 m/s of the environment's own target throughout its approach, not only in the last
    # 6.3 s. `-firm`: that, and a car asks its next choice at once when the car it asked is busy, keeps its call while
    # its helper could still be there with 2.5 m/s^2, and with a helper holding approaches its line able to stop at
    # 2.5 m/s^2 in place of expert v12's comfortable stop-line term.
    f'{V06}-near': dict(_V05, order=dict(_BOND, gate_window_s=None)),
    # `-near-fast`: `-near`, and a run-up on a bond starts only if the car would cross its line at 11 m/s or more
    # (round 1 and step d2-03: run-ups from 1 to 4 m/s within 8 m of the line cost the helper behind 9 to 13 s)
    f'{V06}-near-fast': dict(_V05, order=dict(_BOND, gate_window_s=None, bond_min_entry_m_s=11.)),
    # Phase 2, round 3 (after step d2-04). `-first`: only the first car in a line cooperates, and only while it could
    # still cross at 11 m/s or more; every other ramp car drives as v05 does. Round 2's run-ups that paid were the
    # first cars' (crossing at 11 to 15 m/s); the later cars' started from a crawl at the line.
    f'{V06}-first': dict(_V05, order=dict(_BOND, gate_window_s=None, bond_min_entry_m_s=11., places=False,
                                          bond_drop_early=True)),
    f'{V06}-firm': dict(_V05, order=dict(_BOND, gate_window_s=None, ask_again_s=3., bond_keep_m_s2=2.5,
                                         firm_stop_m_s2=2.5)),
    f'{V06}-brake': dict(_V05, order=dict(_BOND, brake_test_s=2.)),
    f'{V06}-loss30': dict(_V06, loss=.3, delay_steps=4),
    f'{V06}-loss': dict(_V06, loss=.3),
    f'{V06}-silent': dict(_V06, silence_helper_after_s=1.),
    f'{V06}-silent-late': dict(_V06, silence_helper_after_s=6.5),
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
    # The close line (the user, December 2, 2026: "Yes, build it"): driver v05, following 0.2 s behind a talking car
    # of ours, with 0.1 s allowed for the radio and the brakes where 0.3 s was. That is 7.9 m at 60 mph. A car that
    # stops hearing its leader opens the gap braking at most 1.5 m/s^2 for the radio's sake. These ids are for the
    # staged rows (`hivemind-stage`), whose line they follow closely in; the rest of each id is a check of the line:
    # the first car brakes as hard as it can for 3 s from 20 s; every status message one decision later than usual;
    # 10% of them lost, as on the cruise case's own rows (`-brakefirst-loss10`: there the test is named as the first
    # car's only); the fourth car's radio stops at 20 s (`-silent`), the same under the earlier rule that brakes at
    # once (`-silent-hard`), and every radio stops (`-silent-all`).
    CLOSE: dict(_V05, gaps=dict(_CLOSE)),
    f'{CLOSE}-brake': dict(_V05, gaps=dict(_CLOSE, brake_test=_BRAKE_AT)),
    f'{CLOSE}-brake-late': dict(_V05, gaps=dict(_CLOSE, brake_test=_BRAKE_AT, status_delay_steps=1)),
    # `-brake-loss10` is gone: with lost messages its braking test ran on several cars in turn (traffic/hivemind_gaps
    # `brake_car`), so its one run is not the check it was meant to be. Results are keyed by driver id.
    f'{CLOSE}-brakefirst-loss10': dict(_V05, gaps=dict(_CLOSE, brake_test=_BRAKE_AT, brake_car='agent_0',
                                                         status_loss=.1)),
    f'{CLOSE}-silent': dict(_V05, gaps=dict(_CLOSE, status_silent=(('agent_3',), 20.))),
    f'{CLOSE}-silent-hard': dict(_V05, gaps=dict(_CLOSE, stale_ease_m_s2=None, status_silent=(('agent_3',), 20.))),
    f'{CLOSE}-silent-all': dict(_V05, gaps=dict(_CLOSE, status_silent=(tuple(f'agent_{i}' for i in range(8)), 20.))),
}
ROW_SET = scenarios.ROW_SET
POLICY = 'rule:hivemind-pol-'
TEACH = POLICY + 'teach'
_HEX = set('0123456789abcdef')


def parse_policy(driver):
    """(mode, digest, tag) of a learned call policy's driver id, or None for any other id."""
    if not isinstance(driver, str) or not driver.startswith(POLICY):
        return None
    if driver == TEACH:
        return 'teacher', None, None
    parts = driver[len(POLICY):].split('-')
    if len(parts) in (2, 3) and parts[0] in ('s', 'g') and len(parts[1]) == 16 and set(parts[1]) <= _HEX \
            and (len(parts) == 3) == (parts[0] == 's') and all(parts):
        return ('sample' if parts[0] == 's' else 'greedy'), parts[1], (parts[2] if len(parts) == 3 else None)
    raise ValueError(f'Not a hive-mind policy id: {driver!r}')


def sampled(digest, tag):
    return f'{POLICY}s-{digest}-{tag}'


def greedy(digest):
    return f'{POLICY}g-{digest}'


def publish(policies_dir, weights):
    """Write a policy's weights where a pool's workers find them; returns its digest."""
    import json
    from pathlib import Path
    from traffic import hivemind_policy as POL
    name = POL.digest(POL.check(weights))
    path = Path(policies_dir) / f'hive-{name}.json'
    if not path.is_file():
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps(weights, sort_keys=True, separators=(',', ':')), encoding='utf-8')
        temporary.replace(path)
    return name


class _Drivers(tuple):
    """The pool's rule drivers, and every well-formed learned call policy id (they are made as training goes)."""

    def __contains__(self, item):
        if tuple.__contains__(self, item):
            return True
        try:
            return parse_policy(item) is not None
        except ValueError:
            return False


_ORIGINAL = dict(row_set=P._row_set, driver=P._driver, worker_main=P._worker_main, env_for=runner14.env_for)


def _row_set(cfg, name):
    if name in scenarios.ROW_SETS:
        return scenarios.build(cfg, name)
    return _ORIGINAL['row_set'](cfg, name)


def hive_settings(driver, row):
    """A driver variant's settings with the row's channel faults and seed. A learned call policy is driver v04."""
    base = DRIVERS[driver] if driver in DRIVERS else _V04
    settings = dict(base, **(row.get('hivemind') or {}), seed=int(row.get('seed', 0)))
    if row.get('stage') and settings.get('gaps'):          # a staged row: only the scene's line follows closely
        from traffic import hivemind_stage
        settings['gaps'] = dict(settings['gaps'], members=hivemind_stage.members(row['stage']))
    return settings


def _chooser(driver, key=None):
    """The chooser of a learned call policy's driver id: the published weights, checked against the id."""
    from traffic import hivemind_policy as POL
    mode, digest, _ = parse_policy(driver)
    policy = None
    if digest is not None:
        cache = P._W.setdefault('hive_policies', {})
        policy = cache.get(digest)
        if policy is None:
            policy = cache[digest] = POL.Policy.load(P._W['policy_dir'] / f'hive-{digest}.json')
            if policy.id != digest:
                raise ValueError(f'Published weights do not match {driver}')
    return POL.Chooser(policy, mode, seed=P.torch_seed(key) if key else 0)


def _driver(driver, task=None, key=None):
    if parse_policy(driver) is not None:
        from traffic import hivemind_driver
        row = P._W['rows'][task.row_set][task.row] if task is not None else {}
        return hivemind_driver.RuleExpert(lambda: P._W.get('env'), hive=hive_settings(driver, row), name=driver,
                                          chooser=_chooser(driver, key))
    if driver in DRIVERS:
        from traffic import hivemind_driver
        row = P._W['rows'][task.row_set][task.row] if task is not None else {}
        make = hivemind_driver.RuleExpert
        if driver == PROBE:
            from experiments.hivemind_room import Probe as make
        elif driver == WATCH:
            from experiments.hivemind_planner_watch import Watch as make
        elif driver in (WATCH_GAP15, WATCH_GAP10):
            from experiments.hivemind_gap_rule import GapWatch as make
        elif driver == WATCH_RELAX:
            from experiments.hivemind_relax import RelaxWatch as make
        elif driver == STEER:
            from experiments.hivemind_steer import Steer as make
        elif driver == SENSORS:
            from traffic.sensor_driver import Sensed as make
        elif driver == SENSE_TRUTH:
            from traffic.sensor_driver import SensedTruth as make
        elif driver == RAMP:
            from traffic.ramp_driver import RampMerge as make
        elif driver == RAMP10:
            from traffic.ramp_driver import RampMergeV10 as make
        elif driver == RAMP11:
            from traffic.ramp_driver import RampMergeV11 as make
        elif driver == RAMP12:
            from traffic.ramp_driver import RampMergeV12 as make
        elif driver == RAMP13:
            from traffic.ramp_driver import RampMergeV13 as make
        elif driver == RAMP14:
            from traffic.ramp_driver import RampMergeV14 as make
        elif driver == RAMP15:
            from traffic.ramp_driver import RampMergeV15 as make
        elif driver == RAMP16:
            from traffic.ramp_driver import RampMergeV16 as make
        elif driver == RAMP17:
            from traffic.ramp_driver import RampMergeV17 as make
        elif driver == RAMP18:
            from traffic.ramp_driver import RampMergeV18 as make
        elif driver == RAMP19:
            from traffic.ramp_driver import RampMergeV19 as make
        elif driver == RAMP20:
            from traffic.ramp_driver import RampMergeV20 as make
        elif driver == ENVGAP:
            from traffic.envgap_driver import RuleExpert as make
        elif driver == SLOT:
            from traffic.slot_driver import RuleExpert as make
        elif driver == REFPROBE:
            from traffic.reference_probe import RuleExpert as make
        elif driver == BAND:
            from traffic.band_driver import RuleExpert as make
        elif driver == GOEXPLORE or driver in LEARNGO:
            from traffic.learned_go_driver import RuleExpert as make
        return make(lambda: P._W.get('env'), hive=hive_settings(driver, row), name=driver)
    return _ORIGINAL['driver'](driver, task, key)


def _env_for(cfg, row, directory, env_class=None, **extra):
    """The benchmark's environment builder with HivemindEnv as the class (V14 unless a driver asks for more)."""
    from environments.hivemind_env import HivemindEnv
    env = _ORIGINAL['env_for'](cfg, row, directory, env_class=env_class or HivemindEnv, **extra)
    if row.get('stage') is not None:                       # a staged row's cars are the scene's, placed by hand
        env.hive_stage = row['stage']
    return env


def _worker_main(*args, **kwargs):
    install()
    return _ORIGINAL['worker_main'](*args, **kwargs)


_SWAPPED = {}      # what install() found in the pool and what it put there, for uninstall()


def _in_pool():
    return dict(rule_drivers=P.RULE_DRIVERS, row_sets=P.ROW_SETS, row_set=P._row_set, driver=P._driver,
                worker_main=P._worker_main, env_for=runner14.env_for)


def install():
    """Register the drivers, the row set and the environment class in this process (once)."""
    if getattr(P, '_hivemind_installed', False):
        return
    before = _in_pool()
    P.RULE_DRIVERS = _Drivers(tuple(P.RULE_DRIVERS) + tuple(DRIVERS))
    P.ROW_SETS = tuple(P.ROW_SETS) + tuple(scenarios.ROW_SETS)
    P._row_set, P._driver, P._worker_main = _row_set, _driver, _worker_main
    runner14.env_for = _env_for            # read by runner14.install() when a worker sets itself up
    P._hivemind_installed = True
    _SWAPPED.update(before=before, after=_in_pool())


def uninstall():
    """Take the registration out of this process again, leaving the pool as install() found it, and say whether there
    was one to take out. For the test suite (tests/conftest.py): a run of the whole suite imports every test module
    before it runs any, so without this plan v15's and v16's tests would see the pool with this registration over
    v16's (tests/test_v16_rule_expert_v5.py checks that the pool's hooks are v16's). Refused if anything this
    registration put in the pool has been replaced since, as that would be lost with it."""
    if not getattr(P, '_hivemind_installed', False):
        return False
    now, after = _in_pool(), _SWAPPED['after']
    if any(now[key] is not after[key] for key in after):
        raise RuntimeError('the worker pool has changed since the hive-mind registration; it cannot be taken out')
    before = _SWAPPED['before']
    P.RULE_DRIVERS, P.ROW_SETS = before['rule_drivers'], before['row_sets']
    P._row_set, P._driver, P._worker_main = before['row_set'], before['driver'], before['worker_main']
    runner14.env_for = before['env_for']
    P._hivemind_installed = False
    return True


install()

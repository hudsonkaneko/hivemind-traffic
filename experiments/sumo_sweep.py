"""The share sweep on the SUMO base: car count x share x arm x seed, every car one of SUMO's own drivers.

December 11, 2026, thread "Port sweep scoring to the SUMO build". The hivemind stack now runs on SUMO's driver
(traffic/sumo_hive.py, documentation/sumo-base-plan-v01.md) through experiments/goal_legs_run.py --driver sumo, which
has no whole-cohort ledger, draws hivemind cars with random.sample (not nested across shares) and saves no input
hashes (the atlas analysis). This runner is experiments/share_sweep.py's scoring on that base. It builds the
capability and the documented outputs; which cells to run and which outcome is primary are the analyst's to choose.

What a cell is (one SUMO run of the whole LA model, traffic/la_sandbox.py, `ours=0`):

- **Cohort.** `--total` cars placed from the seed. Every car, hivemind or not, drives to goal after goal for the
  whole run (the user, December 11: "the cars should be receiving a new goal point once they reach their
  destination. and this hsoul dbe running while all the other cars also have it running"): it gets the seed's goal
  sequence by its place (traffic/goal_legs.py through share_sweep.SlotGoalLegs), is routed to each goal by the
  fastest way, and gets the next goal the step it arrives. Places, starts and goals depend on the seed and the car
  count only, never on the share or the arm, and their hashes are saved (`inputs`, `inputs_sha` in burden.json;
  window_burden.paired refuses a pair whose inputs differ).
- **Goals** (the user: "new goals should be within reasonable distance and with reasonable distance from the exit"):
  `--goal-km 2 8`: a goal is 2 to 8 km of driving from where the car gets it. `--goal-notice 1000 500`: from there
  to the end of the first road of its route where the route chooses among roads there are at least 1,000 m plus
  500 m for each lane the worst-placed lane has to cross (at 27 m/s: 37 s, and 18 s more a lane). `GoalRule` below.
- **Share p.** The treated (hivemind) cars are the atlas's nested draw (share_sweep.nested_treated): the seed's one
  permutation of all places, the first k = floor(pN + .5) treated, N the cars asked for. Every car treated at 25%
  is treated at 50%. The whole ranking is saved (assignment.json).
- **Arms** (what the treated cars are; `--arm NAME=module:Class[+module:Class]` adds or replaces one):
    none        share 0: nobody treated. One run per seed and car count, the base of every pair.
    hive-off    treated cars are plain SUMO cars: no layer is built and no parameter of any car is touched. The A/A
                arm: it must drive as `none` does (the `check` command compares them trip by trip).
    hive        the hivemind stack, traffic.sumo_hive:SumoHive (or `--behaviour`)
    hive-silent traffic.sumo_hive:SumoHiveSilent: windows and needs counted, nobody helps
    null-nudge  traffic.intent_coop:NullNudge: one car, 0.3 m/s slower for one step. Not hivemind: the noise floor
                a difference between two arms has to exceed.
    av-off      treated cars are the one uniform automated type (traffic.driver_traits:UniformAV), no cooperation
    av-hive     av-off + close following (0.8 s only behind a hivemind car, traffic.sumo_follow:CloseFollow) +
                rerouting on the road speeds hivemind cars share (traffic.sumo_reroute:RerouteSolo). The hivemind
                result is av-hive against av-off of the same seed and share (`vsav_` in cells.csv).
    av-follow, av-reroute  the two parts of av-hive alone
    av-gap      av-off + 0.8 s behind anyone, all the time, no hivemind (traffic.sumo_queue:ShortGapAlways): the
                control that separates "a shorter gap" from "cooperation"
    av-app      av-off + the automated cars reroute alone with a navigation app; humans keep their routes
    av-gap-app  av-gap + av-app together: the control for av-hive as a whole
    av-nav, av-gap-nav  options: the same two with every human on the app as well
    av-gap-queue  av-off + 0.8 s behind anyone only when leaving a queue (traffic.sumo_queue:QueueAnyLeader)
    av-tight-chain  release v4: av-off + tight following (0.4 s setting behind a hivemind car,
                traffic.sumo_follow:TightFollow) + rerouting + lines forming (traffic.sumo_chain:ChainFormEase)
    av-tight    av-tight-chain without lines forming
    av-tight-brake-room  release v5: av-tight-chain + the link as earlier braking only (traffic.sumo_link:LinkBrake)
                + room for a blocked human car (traffic.sumo_room:MergeRoom); av-tight-brake, av-tight-room: its halves
    av-v6       release v6: av-tight-brake-room with a slow close-up (traffic.sumo_link:LinkBrakeSmooth)
    av-v7       release v7: av-v6 with the link's braking wound down instead of let off in one step
                (traffic.sumo_link:LinkBrakeEase)
    av-v8       release v8: av-v7 + merging while moving. The hivemind cars behind a car that needs their lane keep
                to the speed at which SUMO lets it in (traffic.sumo_merge:MergePactAll), and a hivemind car that would
                reach a zipper merge too soon behind a car from the other road eases off early
                (traffic.sumo_merge:ZipperSlots); the link sends those wishes (traffic.sumo_link:LinkBrakeWish)
    av-v8-next  a candidate, not a release: av-v8 with five corrections for hivemind cars that still halted with the
                road ahead open (traffic.sumo_merge:MergePactDropBack, ZipperSlotsLanes and
                traffic.sumo_link:LinkBrakeWishShort). Over thirty seeds no better than the one of the five alone:
    av-v8-room  a candidate, not a release: av-v8 where a regular car that asks is given more road than SUMO's rule
                (traffic.sumo_merge:MergePactRoom)
    av-v8-ahead a candidate, not a release: av-v8-room where a car before a lane that ends asks for the lanes its
                route needs ahead of time (traffic.sumo_merge:MergePactAhead)
    av-v8-own   a candidate, not a release: av-v8-ahead where the speed a car keeps to behind an asking car is
                worked out with the car's own braking figure, as SUMO has it (traffic.sumo_merge:MergePactOwn)
    av-v8-pace  a candidate, not a release: av-v8-ahead where a car that yields close behind the asking car goes no
                faster than it (traffic.sumo_merge:MergePactPace)
    av-v8-own-pace  a candidate, not a release: both of these (traffic.sumo_merge:MergePactOwnPace);
                documentation/moving-merge-v8.md
    av-tight-app  the no-link control of av-tight-chain: 0.4 s behind anyone + the navigation app
                (documentation/release-v4.md; none of the three is in the default arms)
    The default arms of `run` are av-off, av-hive, av-follow, av-gap, av-app and av-gap-app (release v3,
    documentation/release-v3.md).
  A layer is Class(env, legs, seed) with tick(), as in goal_legs_run.py; here `legs.hive` is the treated cars only
  (every car has goals; `legs.all_cars` is everyone) and several layers joined with + are ticked in order: that is
  how one layer at a time, or any stack, becomes an arm. Whatever a layer changes on a car is treatment and belongs
  inside the layer: the driver settings of every car are read before the layers are built and at the end, and the
  cars whose settings changed are counted (`driver_settings_changed` in run.json).
- **Scores**, per cell: every goal leg of every car with its travel time, delay, fuel, hard braking and jerk
  (leg_ledger.csv; the legs that start after the warm-up and can finish before the end are `counted`: the
  travel-time score); per-car fuel, hard braking (at -3 and -4.5 m/s^2), jerk and speed over the whole run by place
  (traffic/car_ledger.py: car_ledger.csv); collisions with ids; and the atlas's fixed-window burden J over
  H = `--minutes` from t = 0 with the whole-cohort ledger, on each car's first `--legs` goals
  (traffic/window_burden.py: burden.json, trips.csv). documentation/sumo-sweep-v01.md lists every file and column.

The seed is the statistical unit: compare arms and shares within a seed and car count, never pool cars across seeds.

    python experiments/sumo_sweep.py smoke                    # the release check: 300 cars, 6 min, every release arm
    python experiments/sumo_sweep.py plan  --totals 600 1000 1400 --shares 0 25 50 80 100 --seeds 10
    python experiments/sumo_sweep.py run   --totals 600 --shares 0 80 100 --arms hive-off hive --seeds 3 --minutes 15 --jobs 14 --tag v01
    python experiments/sumo_sweep.py cell  --seed 1 --total 600 --share 80 --arm hive --minutes 3 --out outputs/sumo-sweep/x
    python experiments/sumo_sweep.py check --tag v01          # records add up, hive-off drives as share 0, collisions
    python experiments/sumo_sweep.py collect --tag v01        # cells.csv: one row per cell, paired with its share 0
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import importlib
import json
import os
import subprocess
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

SCHEMA = 'sumo_sweep_v01'
OUT = ROOT / 'outputs' / 'sumo-sweep'
TOTALS = (600, 1000, 1400)
SHARES = (0, 25, 50, 80, 100)
SEEDS = 10
MINUTES = 30.        # 30 measured minutes count about 65% of the legs (documentation/travel-time-to-goal-v01.md)
LEGS = 1
MEASURE_FROM_S = 120.
GOAL_KM = (2., 8.)           # a goal is this far by its route from where the car gets it
GOAL_NOTICE_M = (1000., 500.)   # road before the first split of the route: base, plus this for each lane to cross
HIVE = 'traffic.sumo_hive:SumoHive'
FOLLOW = 'traffic.sumo_follow:CloseFollow'
REROUTE = 'traffic.sumo_reroute:RerouteSolo'
ARMS = {
    'hive-off': None,
    'hive': HIVE,
    'hive-silent': 'traffic.sumo_hive:SumoHiveSilent',
    'null-nudge': 'traffic.intent_coop:NullNudge',
    # hivemind cars as one uniform AV type (traffic/driver_traits.py): alone, and in front of the hivemind stack
    'av-off': 'traffic.driver_traits:UniformAV',
    # The hivemind arm (the user, December 12, 2026: rerouting "should still be under the hivemind toggle ... the
    # hivemind cars communicate which ways are busier and then tells others to reroute"): close following, 0.8 s only
    # behind a hivemind car, plus each hivemind car routing on the travel times the hivemind cars share.
    'av-hive': 'traffic.driver_traits:UniformAV+' + FOLLOW + '+' + REROUTE,
    # its two parts alone (av-follow is what av-hive was in release v2)
    'av-follow': 'traffic.driver_traits:UniformAV+' + FOLLOW,
    'av-reroute': 'traffic.driver_traits:UniformAV+' + REROUTE,
    # The rerouting control, no hivemind: the automated cars reroute alone with a navigation app (travel times from
    # every car, slower data). Humans keep their routes (the user, December 12, 2026): that is the default world.
    'av-app': 'traffic.driver_traits:UniformAV+traffic.sumo_reroute:RerouteAppAV',
    # OPTION: every car, humans included, uses the app. It did as well as hivemind rerouting (3 seeds, 50% and 80%).
    'av-nav': 'traffic.driver_traits:UniformAV+traffic.sumo_reroute:RerouteNavApp',
    # the short-gap controls, no hivemind: 0.8 s behind anyone all the time, and behind anyone when leaving a queue
    'av-gap': 'traffic.driver_traits:UniformAV+traffic.sumo_queue:ShortGapAlways',
    # both controls together: the comparison for av-hive as a whole (short gap + rerouting, no hivemind)
    'av-gap-app': 'traffic.driver_traits:UniformAV+traffic.sumo_queue:ShortGapAlways+traffic.sumo_reroute:RerouteAppAV',
    # ...and the same with humans on the app too (option)
    'av-gap-nav': 'traffic.driver_traits:UniformAV+traffic.sumo_queue:ShortGapAlways+traffic.sumo_reroute:RerouteNavApp',
    'av-gap-queue': 'traffic.driver_traits:UniformAV+traffic.sumo_queue:QueueAnyLeader',
    # RELEASE v4 (documentation/release-v4.md): tight following. Hivemind cars follow a hivemind car at a 0.4 s
    # time-gap setting on SUMO's own driver, reroute as in av-hive, and form lines: the head of a line eases to 92%
    # of its speed until the hivemind car behind has caught up (nobody over the limit). No custom speed control.
    'av-tight-chain': 'traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE + '+traffic.sumo_chain:ChainFormEase',
    # ...the same without lines forming (same distance driven, longer gaps at speed, more hard braking)
    'av-tight': 'traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE,
    # RELEASE v5 (documentation/release-v5.md): av-tight-chain + the link as earlier braking only (a hivemind car may be
    # sent a lower speed the step its hivemind leader brakes; SUMO's checks stay on, nothing handed over) + room for a
    # blocked human car beside a hivemind follower (its time gap opens, never a speed command).
    'av-tight-brake-room': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
                            + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_link:LinkBrake+traffic.sumo_room:MergeRoom'),
    # RELEASE v6 (documentation/release-v6.md): v5 with a slow close-up: a linked car closes on its hivemind leader only
    # as fast as it could stop closing at 1 m/s^2 before the tight gap (traffic.sumo_link:LinkBrakeSmooth).
    'av-v6': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
              + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_link:LinkBrakeSmooth+traffic.sumo_room:MergeRoom'),
    # RELEASE v7 (documentation/release-v7.md): v6 with an eased let-off: when the link stops braking a car, its braking
    # is wound down at 4 m/s^3 before SUMO takes over again, instead of let off in one step (traffic.sumo_link:LinkBrakeEase).
    'av-v7': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
              + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_link:LinkBrakeEase+traffic.sumo_room:MergeRoom'),
    # RELEASE v8 (documentation/release-v8.md): v7 + merging while moving (traffic/sumo_merge.py). Two rules that only
    # ever send a wish to go slower: the hivemind cars behind a car whose route needs their lane keep to the speed at
    # which SUMO's own lane-change check lets it in, and a hivemind car that would arrive at a zipper merge too soon
    # behind a car from the other road eases off early. LinkBrakeWish is v7's link, which also sends those wishes.
    'av-v8': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
              + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactAll+traffic.sumo_merge:ZipperSlots'
              + '+traffic.sumo_link:LinkBrakeWish+traffic.sumo_room:MergeRoom'),
    # CANDIDATE, not a release (documentation/moving-merge-v8.md, section 8): av-v8 with five corrections for hivemind
    # cars that still halted with the road ahead open. Same stack, the three v8 layers swapped for their corrected
    # classes. Command line and the 3D view only; compare it with av-v8 on the same seeds before adopting any of it.
    'av-v8-next': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
                   + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactDropBack'
                   + '+traffic.sumo_merge:ZipperSlotsLanes+traffic.sumo_link:LinkBrakeWishShort+traffic.sumo_room:MergeRoom'),
    # CANDIDATES, not releases (documentation/moving-merge-v8.md, section 9): av-v8 with the one correction of the five
    # that thirty seeds bore out (a regular car that asks is given more road than SUMO's rule), and the same with a
    # rule for what was still left (before a lane that ends, a car asks for the lanes its route needs ahead of time).
    'av-v8-room': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
                   + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactRoom+traffic.sumo_merge:ZipperSlots'
                   + '+traffic.sumo_link:LinkBrakeWish+traffic.sumo_room:MergeRoom'),
    'av-v8-ahead': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
                    + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactAhead+traffic.sumo_merge:ZipperSlots'
                    + '+traffic.sumo_link:LinkBrakeWish+traffic.sumo_room:MergeRoom'),
    'av-v8-own': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
                  + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactOwn+traffic.sumo_merge:ZipperSlots'
                  + '+traffic.sumo_link:LinkBrakeWish+traffic.sumo_room:MergeRoom'),
    'av-v8-pace': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
                   + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactPace+traffic.sumo_merge:ZipperSlots'
                   + '+traffic.sumo_link:LinkBrakeWish+traffic.sumo_room:MergeRoom'),
    'av-v8-own-pace': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
                       + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactOwnPace'
                       + '+traffic.sumo_merge:ZipperSlots+traffic.sumo_link:LinkBrakeWish+traffic.sumo_room:MergeRoom'),
    # ...the two halves of release v5 alone
    'av-tight-brake': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
                       + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_link:LinkBrake'),
    'av-tight-room': ('traffic.driver_traits:UniformAV+traffic.sumo_follow:TightFollow+' + REROUTE
                      + '+traffic.sumo_chain:ChainFormEase+traffic.sumo_room:MergeRoom'),
    # ...and its no-link control: 0.4 s behind anyone, all the time, plus the navigation app. Command line only.
    'av-tight-app': 'traffic.driver_traits:UniformAV+traffic.sumo_queue:ShortGapTight+traffic.sumo_reroute:RerouteAppAV',
    # av-hive as it was before release v2 (the v01 gap-request layer: worse than no layer, kept for old tags only)
    'av-hive-v01': 'traffic.driver_traits:UniformAV+' + HIVE,
}
RELEASE_ARMS = ('av-off', 'av-hive', 'av-follow', 'av-gap', 'av-app', 'av-gap-app')    # share 0 (arm `none`, every car human) is added to every seed
TIGHT = 'av-tight-chain'      # release v4's hivemind arm, run beside av-hive (never instead of it by default)
V5 = 'av-tight-brake-room'    # release v5's hivemind arm
V6 = 'av-v6'                  # release v6's hivemind arm (v5 + slow close-up; every arm runs with the junction hold)
V7 = 'av-v7'                  # release v7's hivemind arm (v6 + eased let-off of link braking)
V8 = 'av-v8'                  # release v8's hivemind arm (v7 + merging while moving)
V8_NEXT = 'av-v8-next'        # a candidate: av-v8 + five corrections (not a release, not in any default)
V8_ROOM = 'av-v8-room'        # a candidate: av-v8 + room for a regular car that asks (not a release)
V8_AHEAD = 'av-v8-ahead'      # a candidate: av-v8-room + asking ahead of time before a lane that ends (not a release)
V8_OWN = 'av-v8-own'          # a candidate: av-v8-ahead + each car's own braking figure in the legal speed (not a release)
V8_OWN_PACE = 'av-v8-own-pace'    # a candidate: both of the two below (not a release)
V8_PACE = 'av-v8-pace'        # a candidate: av-v8-ahead + a yielding car no faster than the asking car (not a release)
DRIVERS = 'baseline-v4'      # the trait set of SUMO's drivers (traffic/driver_traits.DEFAULT); 'v2' is the old scene
BASE = 'none'
# measured ms per 0.1 s step, one core, 4-core cloud container (documentation/sumo-sweep-v01.md); `plan` scales by it
MS_PER_STEP = {600: 22.3, 1000: 43.1, 1400: 66.6}   # 100% hive, first 2 minutes, 3 runs at once


# -------------------------------------------------------------------------------------------------- arms

def arm_table(extra=(), behaviour=None):
    """The arms of a run: the built-in ones, `hive` set to `behaviour` if given, plus NAME=module:Class[+...]."""
    arms = dict(ARMS)
    if behaviour:
        arms['hive'] = behaviour
        arms['av-hive'] = 'traffic.driver_traits:UniformAV+' + behaviour
    for item in extra or ():
        name, sep, spec = item.partition('=')
        if not sep or not name or name == BASE:
            raise ValueError(f'--arm wants NAME=module:Class[+module:Class] (or NAME=off), got {item!r}')
        arms[name] = None if spec in ('off', 'none', '') else spec
    return arms


class LegsView:
    """The run's GoalLegs as a behaviour layer sees it: `hive` is the treated cars (in the sweep every car has
    goals, so GoalLegs.hive is everyone); everything else is the GoalLegs itself."""

    def __init__(self, legs, treated):
        self._legs = legs
        self.hive = frozenset(treated)
        self.treated = self.hive
        self.all_cars = frozenset(legs.hive)

    def __getattr__(self, name):
        return getattr(self._legs, name)


def build_layers(spec, env, legs, seed, treated):
    if not spec or not treated:
        return []
    view = LegsView(legs, treated)
    layers = []
    for one in spec.split('+'):
        module, _, cls = one.strip().partition(':')
        layers.append(getattr(importlib.import_module(module), cls)(env, view, seed))
    return layers


# -------------------------------------------------------------------------------------------------- goals

def strict_goals():
    from traffic import goal_legs as G
    import bisect
    import random

    class GoalRule(G.GoalSequence):
        """traffic/goal_legs.GoalSequence with the notice rule made strict for every goal a car gets while driving.

        A goal k >= 1 is given where goal k-1 was reached. It is accepted only if (a) its route is `min_m` to
        `max_m` long, (b) where the route's first split needs a lane change from the worst-placed lane, the road
        before that split is at least base + per-lane x lanes, and (c) the goal itself leaves that much road before
        the next split, whichever way the next goal lies. The parent applies the base distance even where no lane
        has to be crossed and, when 400 draws all fail, takes the draw that falls least short of (b) and (c)
        together, which can be a goal with a lane change 150 m ahead (measured: 43 of 1,219 legs in a 600-car run).
        Here a split that needs no lane change needs no notice, and a fallback is ordered by (b) first.

        Goal 0 is given at the car's start place, which the scene chose: about half the start places are nearer a
        split than the rule asks, and no goal can change that. Goal 0 takes the least-short draw (`fallback_legs`
        records it). Leg 0 starts at t = 0, inside the warm-up, so it is never a counted leg."""

        def __init__(self, *a, **kw):
            super().__init__(*a, **kw)
            self.fallback_legs = []

        def _draw(self, k, origin):
            if self.notice is None:
                return super()._draw(k, origin)
            rng = random.Random(f'{G.SALT}:{self.seed}:{self.car}:{k}')
            base, per_lane = self.notice
            last = best = None
            for _ in range(400):
                e = self._cands[bisect.bisect_left(self._cum, rng.random() * self._cum[-1])]
                pos = rng.uniform(G.EDGE_MARGIN_M, self.roads.length[e] - G.EDGE_MARGIN_M)
                try:
                    ways, metres, _ = self.roads.route(origin[0], origin[1], e, pos)
                except ValueError:
                    continue
                last = G.Goal(e, round(pos, 2), k)
                if not self.min_m <= metres <= self.max_m:
                    continue
                room, lanes = self.roads.notice(ways, origin[1])
                ahead, ahead_lanes = self.roads.room_ahead(e, pos)
                now = max(base + per_lane * lanes - room, 0.) if lanes else 0.
                later = max(base + per_lane * ahead_lanes - ahead, 0.)
                if now <= 0. and later <= 0.:
                    return last
                self.rejected_notice += 1
                if best is None or (now, later) < best[0]:
                    best = ((now, later), last)
            if last is None:
                raise ValueError(f'No reachable goal from {origin}')
            self.fallbacks += 1
            self.fallback_legs.append((k, None if best is None else round(best[0][0], 1)))
            return best[1] if best is not None else last

    return GoalRule


# -------------------------------------------------------------------------------------------------- one cell

SETTINGS = ('type', 'tau', 'accel', 'decel', 'emergency_decel', 'min_gap', 'speed_factor', 'max_speed',
            'speed_mode', 'lane_change_mode', 'lcAssertive', 'lcStrategic', 'lcCooperative', 'lcSpeedGain',
            'imperfection', 'action_step')


def driver_settings(vehicle, cars):
    """What makes a SUMO car the driver it is: read for every car before the layers are built and at the end."""
    out = {}
    for car in cars:
        def lc(name):
            try:
                return vehicle.getParameter(car, f'laneChangeModel.{name}')
            except Exception:
                return ''
        out[car] = (vehicle.getTypeID(car), round(vehicle.getTau(car), 6), round(vehicle.getAccel(car), 6),
                    round(vehicle.getDecel(car), 6), round(vehicle.getEmergencyDecel(car), 6),
                    round(vehicle.getMinGap(car), 6), round(vehicle.getSpeedFactor(car), 6),
                    round(vehicle.getMaxSpeed(car), 6), vehicle.getSpeedMode(car), vehicle.getLaneChangeMode(car),
                    lc('lcAssertive'), lc('lcStrategic'), lc('lcCooperative'), lc('lcSpeedGain'),
                    round(vehicle.getImperfection(car), 6), round(vehicle.getActionStepLength(car), 6))
    return out


def settings_changed(before, after, treated):
    """Cars whose driver settings differ between two readings, hivemind and regular, and which settings."""
    out = dict(hivemind=0, regular=0, settings={})
    for car, was in before.items():
        now = after.get(car)
        if now is None or now == was:
            continue
        out['hivemind' if car in treated else 'regular'] += 1
        for name, a, b in zip(SETTINGS, was, now):
            if a != b:
                out['settings'][name] = out['settings'].get(name, 0) + 1
    return out


def code_version():
    def git(*a):
        try:
            return subprocess.run(['git', *a], cwd=ROOT, capture_output=True, text=True, timeout=20).stdout.strip()
        except Exception:
            return ''
    return dict(commit=git('rev-parse', 'HEAD'), dirty=bool(git('status', '--porcelain', '--untracked-files=no')))


def _sha(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True).encode()).hexdigest()[:16]


def run_cell(seed, share, arm, out, total=600, minutes=MINUTES, legs_per_trip=LEGS, arms=None,
             measure_from_s=MEASURE_FROM_S, sample_s=5., quiet=True, goal_km=GOAL_KM, goal_notice=GOAL_NOTICE_M,
             drivers=DRIVERS):
    from experiments import share_sweep as W
    from traffic import la_sandbox as S
    from traffic.car_ledger import CarLedger
    from traffic.goal_legs import RoadMap
    from traffic.window_burden import WindowBurden
    from traffic import driver_traits
    driver_set = driver_traits.resolve(drivers)

    arms = arm_table() if arms is None else arms
    if share == 0:
        arm = BASE
    elif arm not in arms:
        raise ValueError(f'Unknown arm {arm!r}: {sorted(arms)}')
    spec = None if share == 0 else arms[arm]
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    started = time.time()
    # the places asked for, kept as la_sandbox.place gives them (a car SUMO refuses is still a request)
    asked, original = [], S.place

    def place(*a, **kw):
        rows = original(*a, **kw)
        asked[:] = [dict(slot=r['slot'], edge=r['edge']) for r in rows]
        return rows

    S.place = place
    try:
        box = S.Sandbox(out / 'scene', total=total, ours=0, seed=seed, workers=0, drivers=driver_set)
        box.restart(total, 0, seed=seed)
    finally:
        S.place = original
    env = box.env
    slot_of = {r['vehicle_id']: r['slot'] for r in env.sandbox_rows}
    car_of = {s: c for c, s in slot_of.items()}
    placed = sorted(env.states)
    # the nested draw over every place asked for: it cannot depend on what SUMO then placed or on the arm
    slots = [a['slot'] for a in asked]
    ranking = W.nested_treated(slots, seed, len(slots))
    k = W.treated_count(share, len(slots))
    treated_slots = ranking[:k]
    treated = sorted(car_of[s] for s in treated_slots if s in car_of)
    env.committed = set(placed)                      # every car is routed to its goals, none by the sandbox's shares
    env.hive_treated = frozenset(treated)
    roads = RoadMap(env.network, keep=box.manifest['circulating_edges'])
    starts = {r['vehicle_id']: (r['edge'], float(r['position'])) for r in env.sandbox_rows}
    min_m, max_m = (1000. * x for x in goal_km)
    notice = None if goal_notice is None else tuple(float(x) for x in goal_notice)
    legs = W.SlotGoalLegs(env.conn, roads, placed, seed, out, starts=starts, warmup_s=measure_from_s,
                          sample_s=sample_s, slot_of=slot_of, treated=treated, min_m=min_m, max_m=max_m, notice=notice)
    GoalRule = strict_goals()
    legs.sequences = {car: GoalRule(roads, seed, slot_of[car], *starts[car], min_m=min_m, max_m=max_m, notice=notice)
                      for car in legs.sequences}
    final = {r['slot']: r for r in env.sandbox_rows}
    rows = [final.get(a['slot'], dict(slot=a['slot'], edge=a['edge'], vehicle_id=f"refused:{a['slot']}"))
            for a in asked]
    trip_goals = {slot_of[car]: [(g.edge, g.pos) for g in (legs.sequences[car][i] for i in range(legs_per_trip))]
                  for car in placed}
    H = minutes * 60.
    vehicle = env.conn.vehicle
    before = driver_settings(vehicle, placed)        # every car's driver, before any layer exists
    inputs = dict(drivers=driver_set['name'], drivers_sha=_sha(driver_set),
                  traits_sha=_sha(sorted((slot_of[c], *before[c][1:]) for c in placed)),
                  seed=seed, total=total, H_s=H, legs_per_trip=legs_per_trip,
                  network_sha=hashlib.sha256(Path(env.network).read_bytes()).hexdigest()[:16],
                  places_sha=_sha(sorted((a['slot'], a['edge']) for a in asked)),
                  starts_sha=_sha(sorted((slot_of[c], *starts[c]) for c in placed)),
                  goals_sha=_sha(sorted(trip_goals.items())), ranking_sha=_sha(ranking), events='none',
                  goal_m=[min_m, max_m], goal_notice_m=None if notice is None else list(notice),
                  goal_rule='sumo_sweep.GoalRule', warmup_s=measure_from_s)
    burden = WindowBurden(rows, placed, treated, legs=legs_per_trip, inputs=inputs, labels=dict(arm=arm, share=share))
    burden.goals = {slot: g[-1] for slot, g in trip_goals.items()}
    legs.listeners.append(burden.on_leg)
    ledger = CarLedger(env.conn, slot_of, treated, measure_from_s=measure_from_s)
    from traffic.bottleneck_flow import BottleneckFlow
    flow = BottleneckFlow(env.conn, treated, measure_from_s=measure_from_s)
    last = legs_per_trip - 1

    closing = []

    def trip_end(event, car, leg):
        if event == 'start':
            ledger.leg_start(car, leg.leg)
            return
        if event != 'end' or leg.end_t is None:
            return
        ledger.leg_end(car, leg.leg)
        if leg.leg == last and not closing:       # at the close every open leg is ended 'unfinished': not a trip's end
            ledger.trip_done(car)

    legs.listeners.append(trip_end)
    emission_class = vehicle.getEmissionClass(placed[0]) if placed else None
    layers = build_layers(spec, env, legs, seed, treated)
    if quiet:
        from traffic import quiet_mode
        quiet_mode.install(box, layers[0] if layers else None)
        for layer in layers[1:]:
            quiet_mode.install(box, layer)
    steps = int(round(H / .1))
    setup_s = time.time() - started
    t0 = time.time()
    for _ in range(steps):
        box.step()
        for layer in layers:
            layer.tick()
        t = round(env.time - env.start_time, 1)
        legs.tick(t, env.states)
        burden.tick(t, env.conn)
        ledger.tick(t)
        flow.tick(t)
    run_s = time.time() - t0
    changed = settings_changed(before, driver_settings(vehicle, [c for c in placed if c in set(vehicle.getIDList())]),
                               set(treated))
    for layer in layers:
        if hasattr(layer, 'write'):
            from traffic import quiet_mode
            quiet_mode.finish(layer)
    score = burden.close(H, out)
    ledger_rows = ledger.write(out)
    safety = ledger.summary(ledger_rows)
    extra = dict(
        runner='experiments/sumo_sweep.py', sweep_schema=SCHEMA, scene='la-sandbox', driver='sumo', share=share, arm=arm,
        total=total, placed=len(placed), treated=len(treated), behaviour=spec or 'none', drivers=driver_set['name'],
        layers=[getattr(x, 'name', type(x).__name__) for x in layers],
        layer_counts={getattr(x, 'name', type(x).__name__): {k_: int(v) for k_, v in dict(getattr(x, 'counts', {}) or {}).items()}
                      for x in layers},
        driver_settings_changed=changed, emission_class=emission_class, minutes=minutes, legs_per_trip=legs_per_trip,
        measure_from_s=measure_from_s, setup_s=round(setup_s, 1), run_s=round(run_s, 1),
        ms_per_step=round(1000. * run_s / max(steps, 1), 1), quiet=quiet,
        sumo_collisions_total=int(env.stats.get('collisions', 0)), sumo_teleports=int(env.stats.get('teleports', 0)),
        safety=safety, burden=score, bottlenecks=flow.write(out), code=code_version(),
        junction_hold=dict(on=bool(importlib.import_module('traffic.la_sandbox').JUNCTION_HOLD), **(env.__dict__.get('junction_hold_counts') or {})),
        sumo_version=_sumo_version(env.conn))
    closing.append(True)
    summary = legs.close(t_end=H, extra=extra)
    leg_rows = ledger.write_legs(out, _csv(out / 'legs.csv'))
    from traffic.car_ledger import leg_score
    short = 0
    for r in leg_rows:
        if notice is not None and int(r['leg']) >= 1 and r['first_split_notice_m'] != '' \
                and int(r['first_split_lanes']) >= 1 \
                and float(r['first_split_notice_m']) + 1. < notice[0] + notice[1] * int(r['first_split_lanes']):
            short += 1
    fallbacks = [k for q in legs.sequences.values() for k, _ in q.fallback_legs]
    summary.update(
        legs_score=dict(hivemind=leg_score(r for r in leg_rows if r['treated'] == 1),
                        regular=leg_score(r for r in leg_rows if r['treated'] == 0), all=leg_score(leg_rows)),
        legs_driven=len(leg_rows), legs_arrived=sum(r['status'] == 'arrived' for r in leg_rows),
        goal_rule=dict(goal_m=[min_m, max_m], notice_m=None if notice is None else list(notice),
                       first_goal_fallbacks=sum(k == 0 for k in fallbacks),
                       later_goal_fallbacks=sum(k > 0 for k in fallbacks),
                       driven_legs_short_of_notice=short))
    (out / 'run.json').write_text(json.dumps(summary, indent=1, default=str) + '\n', encoding='utf-8')
    (out / 'treated.json').write_text(json.dumps(sorted(treated_slots, key=lambda s: int(s.rsplit('_', 1)[1]))) + '\n',
                                      encoding='utf-8')
    (out / 'assignment.json').write_text(json.dumps(dict(
        rule='all places sorted by number, random.Random(f"{SALT}:assign:{seed}").shuffle, first k treated',
        salt=W.SALT, seed=seed, k=k, N=len(slots), treated_on_road=len(treated), ranking=ranking)) + '\n',
        encoding='utf-8')
    box.close()
    return summary


def _sumo_version(conn):
    try:
        return conn.simulation.getVersion()[1] if hasattr(conn.simulation, 'getVersion') else conn.getVersion()[1]
    except Exception:
        return None


# -------------------------------------------------------------------------------------------------- the sweep

def cells(totals, seeds, shares, arms):
    out = []
    for total in totals:
        for seed in seeds:
            for share in shares:
                for arm in ((BASE,) if share == 0 else arms):
                    out.append((total, seed, share, arm))
    return out


def cell_dir(tag, total, seed, share, arm):
    return OUT / tag / f'n{total:04d}' / f'seed-{seed:02d}' / f'p{share:03d}' / arm


def cell_dirs(tag):
    return sorted(d for d in (OUT / tag).glob('n*/seed-*/p*/*') if d.is_dir())


def cmd_smoke(a):
    """The release check: one seed, few cars, a short window, every release arm and the A/A arm; then `check
    --strict` (records add up, hive-off drives as share 0, no collisions or teleports) and `collect`."""
    a.seeds, a.totals, a.shares = 1, [a.total], [0, 50, 100]
    a.arms = ['hive-off', *RELEASE_ARMS, 'av-gap-queue', TIGHT, V5, V6, V7, V8, 'av-tight-app']
    cmd_run(a)
    cmd_collect(a)
    a.strict = True
    cmd_check(a)


def ms_per_step(total, known=None):
    """Step cost at `total` cars: measured where it was, else scaled by car count from the nearest measured one."""
    known = known or MS_PER_STEP
    if not known:
        return None
    if total in known:
        return known[total]
    near = min(known, key=lambda n: abs(n - total))
    return known[near] * total / near


def cost(cell_list, minutes, jobs, known=None):
    steps = minutes * 600.
    per = [ms_per_step(c[0], known) for c in cell_list]
    if any(p is None for p in per):
        return dict(cells=len(cell_list), jobs=jobs, cpu_hours=None, wall_hours=None,
                    note='no measured step time: run `bench` on the machine that will run the sweep')
    cpu_s = sum(steps * p / 1000. for p in per)
    return dict(cells=len(cell_list), jobs=jobs, cpu_hours=round(cpu_s / 3600., 1),
                wall_hours=round(cpu_s / 3600. / max(jobs, 1), 1))


def _measured(tag):
    """ms per step by car count from a tag's finished cells (the slowest arm at each count)."""
    out = {}
    for d in cell_dirs(tag) if (OUT / tag).exists() else ():
        if (d / 'run.json').exists():
            r = json.loads((d / 'run.json').read_text())
            out[r['total']] = max(out.get(r['total'], 0.), r['ms_per_step'])
    return out


def cmd_plan(a):
    c = cells(a.totals, range(1, a.seeds + 1), a.shares, a.arms)
    known = _measured(a.cost_from) if a.cost_from else None
    print(json.dumps(dict(totals=a.totals, seeds=a.seeds, shares=a.shares, arms=a.arms, minutes=a.minutes,
                          legs=a.legs, ms_per_step=known or MS_PER_STEP or None, **cost(c, a.minutes, a.jobs, known)),
                     indent=1))


def cmd_cell(a):
    try:
        s = run_cell(a.seed, a.share, a.arm, a.out, a.total, a.minutes, a.legs, arm_table(a.arm_spec, a.behaviour),
                     measure_from_s=a.measure_from, sample_s=a.sample_s, quiet=not a.verbose,
                     goal_km=a.goal_km, goal_notice=None if a.goal_notice == ['off'] else [float(x) for x in a.goal_notice],
                     drivers=a.drivers)
    except Exception as e:
        # a failed run is kept, with why (the atlas: every failed run stays in the inventory)
        Path(a.out).mkdir(parents=True, exist_ok=True)
        (Path(a.out) / 'failed.json').write_text(json.dumps(dict(
            seed=a.seed, share=a.share, arm=a.arm, total=a.total, error=repr(e), trace=traceback.format_exc(),
            code=code_version())) + '\n', encoding='utf-8')
        raise
    b, sf = s['burden'], s['safety']
    print(json.dumps(dict(arm=s['arm'], share=s['share'], total=s['total'], legs_score=s['legs_score'],
                          goal_rule=s['goal_rule'], J_per_request_s=b['J_per_request_s'],
                          completed=b['completed'], collisions=sf['collisions'], ms_per_step=s['ms_per_step'],
                          hivemind=sf['hivemind'], regular=sf['regular'],
                          driver_settings_changed=s['driver_settings_changed']), indent=1))


def cmd_run(a):
    todo = [c for c in cells(a.totals, range(1, a.seeds + 1), a.shares, a.arms)
            if not (cell_dir(a.tag, *c) / 'run.json').exists()]
    print(f'{len(todo)} cells to run, {a.jobs} at a time', flush=True)
    running = []
    for total, seed, share, arm in todo:
        while len(running) >= a.jobs:
            running = [p for p in running if p.poll() is None]
            if len(running) >= a.jobs:
                time.sleep(2)
        d = cell_dir(a.tag, total, seed, share, arm)
        d.mkdir(parents=True, exist_ok=True)
        (d / 'failed.json').unlink(missing_ok=True)
        log = open(d / 'cell.log', 'w')
        cmd = [sys.executable, str(Path(__file__).resolve()), 'cell', '--seed', str(seed), '--share', str(share),
               '--arm', arm, '--out', str(d), '--total', str(total), '--minutes', str(a.minutes),
               '--legs', str(a.legs), '--measure-from', str(a.measure_from),
               '--goal-km', *map(str, a.goal_km), '--goal-notice', *map(str, a.goal_notice),
               '--drivers', a.drivers]
        cmd += ['--behaviour', a.behaviour] if a.behaviour else []
        for spec in a.arm_spec or ():
            cmd += ['--arm-spec', spec]
        cmd += ['--verbose'] if a.verbose else []
        running.append(subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=ROOT,
                                        env=dict(os.environ, OMP_NUM_THREADS='1',
                                                 PYTHONHASHSEED=os.environ.get('PYTHONHASHSEED', '0'))))
    for p in running:
        p.wait()
    cmd_check(a, fail=False)


def _csv(path):
    with open(path, encoding='utf-8') as f:
        return list(csv.DictReader(f))


def _base_dir(d):
    return d.parent.parent / 'p000' / BASE


def same_driving(a_dir, b_dir):
    """Do two cells of a seed drive the same? Every trip's burden and every car's distance and fuel equal."""
    ta, tb = _csv(a_dir / 'trips.csv'), _csv(b_dir / 'trips.csv')
    if [(r['slot'], r['b_s'], r['state']) for r in ta] != [(r['slot'], r['b_s'], r['state']) for r in tb]:
        return False
    key = ('slot', 'distance_m', 'fuel_mg', 'hard_brakes_3', 'jerk_over_10')
    if [tuple(r[k] for k in key) for r in _csv(a_dir / 'car_ledger.csv')] != \
            [tuple(r[k] for k in key) for r in _csv(b_dir / 'car_ledger.csv')]:
        return False
    key = ('slot', 'leg', 'status', 'travel_s', 'fuel_mg')
    return [tuple(r[k] for k in key) for r in _csv(a_dir / 'leg_ledger.csv')] == \
        [tuple(r[k] for k in key) for r in _csv(b_dir / 'leg_ledger.csv')]


def cell_checks(d, tag_root):
    """Do one cell's records add up? Returns (row, problems, flags): problems are broken records, flags are
    what happened on the road (collisions, teleports) and are not bookkeeping faults."""
    problems, flags = [], []
    name = str(d.relative_to(tag_root))
    if not (d / 'run.json').exists():
        why = 'failed: ' + json.loads((d / 'failed.json').read_text())['error'] if (d / 'failed.json').exists() \
            else 'no run.json (not finished or killed: see cell.log)'
        return dict(cell=name, finished=0, ok=0), [why], flags
    run = json.loads((d / 'run.json').read_text())
    b, sf = run['burden'], run['safety']
    trips, ledger = _csv(d / 'trips.csv'), _csv(d / 'car_ledger.csv')
    treated = set(json.loads((d / 'treated.json').read_text()))
    states = b['checks']['states']
    finished = sum(r['state'] == 'finished' for r in trips)
    if len(trips) != b['requests'] or sum(states.values()) != b['requests']:
        problems.append(f"{len(trips)} trip rows, states {states}, for {b['requests']} requests")
    if finished != b['completed']:
        problems.append(f"{finished} finished trips in trips.csv, {b['completed']} in burden.json")
    if not b['checks'].get('J_matches') or not b['comparison_valid']:
        problems.append('burden J does not match its parts, or the comparison is not valid')
    if sum(r['treated'] == '1' for r in trips) != b['treated'] or b['treated'] > len(treated):
        problems.append(f"treated: {len(treated)} drawn, {b['treated']} in burden.json")
    if {r['slot'] for r in trips if r['treated'] == '1'} - treated:
        problems.append('a treated trip row is not in treated.json')
    done = sum(int(r['trip_done']) for r in ledger)
    if run['legs_per_trip'] == 1 and done != finished and not b.get('teleported'):
        problems.append(f'{finished} finished trips, {done} trips ended in car_ledger.csv')
    legs_log, leg_ledger = _csv(d / 'legs.csv'), _csv(d / 'leg_ledger.csv')
    if len(legs_log) != len(leg_ledger) or any(r['fuel_mg'] == '' for r in leg_ledger):
        problems.append(f'{len(legs_log)} legs in legs.csv, {len(leg_ledger)} in leg_ledger.csv (or a leg without fuel)')
    if run['goal_rule']['driven_legs_short_of_notice'] or run['goal_rule']['later_goal_fallbacks']:
        flags.append(f"goals given with too little notice before a split: {run['goal_rule']}")
    if len(ledger) != run['placed']:
        problems.append(f"car_ledger.csv has {len(ledger)} cars, {run['placed']} placed")
    ch = run['driver_settings_changed']
    if run['arm'] in (BASE, 'hive-off') and (ch['hivemind'] or ch['regular']):
        problems.append(f"driver settings changed in an untreated arm: {ch}")
    if ch['regular']:
        flags.append(f"{ch['regular']} regular cars had driver settings changed ({ch['settings']})")
    aa = None
    if run['arm'] == 'hive-off' and (_base_dir(d) / 'run.json').exists():
        base = json.loads((_base_dir(d) / 'burden.json').read_text())
        if base['inputs_sha'] != b['inputs_sha']:
            problems.append('inputs differ from the share-0 run of this seed')
        aa = same_driving(_base_dir(d), d)
        if not aa:
            problems.append('hive-off does not drive as share 0 (A/A check): something touches the cars')
    if sf['collisions'] or run.get('sumo_collisions_total', 0):
        flags.append(f"{sf['collisions']} collision steps, SUMO counts {run.get('sumo_collisions_total', 0)} "
                     f"({sf['collision_events'][:3]})")
    if run.get('sumo_teleports', 0) or b.get('teleported', 0):
        flags.append(f"{run.get('sumo_teleports', 0)} teleports")
    if run.get('reroute_failures', 0):
        flags.append(f"{run['reroute_failures']} reroute failures")
    row = dict(cell=name, finished=1, total=run['total'], seed=run['seed'], share=run['share'], arm=run['arm'],
               cars=b['requests'], treated=b['treated'], trips_done=b['completed'],
               legs_arrived=run['legs_arrived'], legs_counted=run['legs_score']['all'].get('legs', 0),
               legs_short_of_notice=run['goal_rule']['driven_legs_short_of_notice'],
               collisions=max(sf['collisions'], run.get('sumo_collisions_total', 0)),
               teleports=run.get('sumo_teleports', 0), missed_splits=run.get('missed_splits'),
               settings_changed_hivemind=ch['hivemind'], settings_changed_regular=ch['regular'],
               same_as_share_0='' if aa is None else int(aa), code=run['code']['commit'][:10],
               code_dirty=int(run['code']['dirty']), ms_per_step=run['ms_per_step'], ok=int(not problems))
    return row, problems, flags


def cmd_check(a, fail=True):
    """Every cell of a tag: records add up, hive-off drives as share 0, one code version. Collisions and teleports
    are listed (and fail the check with --strict). Writes checks.csv."""
    root = OUT / a.tag
    rows, bad, flagged = [], 0, 0
    for d in cell_dirs(a.tag):
        row, problems, flags = cell_checks(d, root)
        row['flags'] = '; '.join(flags)
        rows.append(row)
        for p in problems:
            bad += 1
            print(f"PROBLEM {row['cell']}: {p}")
        for f in flags:
            flagged += 1
            print(f"FLAG    {row['cell']}: {f}")
    if not rows:
        raise SystemExit(f'No cells under {root}')
    codes = {(r.get('code'), r.get('code_dirty')) for r in rows if r.get('finished')}
    if len(codes) > 1:
        bad += 1
        print(f'PROBLEM the cells were run on {len(codes)} code versions: {sorted(codes)}')
    if any(c[1] for c in codes):
        print('NOTE    cells were run with uncommitted changes to tracked files (code_dirty)')
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(root / 'checks.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} cells, {bad} problems, {flagged} flags; written {root / 'checks.csv'}")
    if fail and (bad or (flagged and getattr(a, 'strict', False))):
        raise SystemExit(1)


def _fleet_cols(prefix, f):
    keys = ('cars', 'car_steps', 'km', 'mean_speed_m_s', 'l_per_100km', 'accel_work_per_km', 'hard_brakes_3_per_1k',
            'hard_brakes_4_5_per_1k', 'jerk_over_10_per_1k', 'peak_decel_m_s2', 'standing_share', 'trips_done',
            'trip_s_mean', 'trip_l_per_100km')
    out = {f'{prefix}_{k}': f.get(k) for k in keys}
    # Whole-fleet measures that count every car, finished trip or not (goal-leg times only count legs that end, and
    # in standing queues those are a biased sample): vehicle-km an hour of the measured window, and the car-hours
    # spent in it. The window is every car's steps from --measure-from on (0.1 s each).
    hours = (f.get('car_steps') or 0) * .1 / 3600.
    cars = f.get('cars') or 0
    out[f'{prefix}_car_hours'] = round(hours, 2) if hours else None
    out[f'{prefix}_vkm_per_h'] = round(f['km'] / (hours / cars), 1) if hours and cars and f.get('km') is not None else None
    return out


def _leg_cols(prefix, f):
    keys = ('legs', 'travel_s_mean', 'delay_s_mean', 'tti_mean', 'delay_s_per_km', 'l_per_100km',
            'hard_brakes_3_per_1k', 'jerk_over_10_per_1k', 'peak_decel_m_s2', 'missed_splits')
    return {f'{prefix}_leg_{k}' if k != 'legs' else f'{prefix}_legs_counted': f.get(k) for k in keys}


def _pair_cols(prefix, base_dir, d, slots):
    """The same places in this cell and in `base_dir`: the legs counted and arrived in both, the whole window, and
    the first trips finished in both."""
    from traffic.car_ledger import matched, matched_legs
    base, run = _csv(base_dir / 'car_ledger.csv'), _csv(d / 'car_ledger.csv')
    base_legs, run_legs = _csv(base_dir / 'leg_ledger.csv'), _csv(d / 'leg_ledger.csv')
    out = {}
    for who, keep in dict(slots, all=None).items():
        lb, lr, ln = matched_legs(base_legs, run_legs, None if keep is None else set(keep))
        p = f'{prefix}_{who}'
        out[f'{p}_legs_both'] = ln
        for k in ('travel_s_mean', 'delay_s_mean', 'fuel_g', 'l_per_100km', 'hard_brakes_3_per_1k',
                  'jerk_over_10_per_1k'):
            out[f'{p}_leg_{k}_base'], out[f'{p}_leg_{k}'] = lb.get(k), lr.get(k)
    for who, keep in slots.items():
        b, r, n = matched(base, run, keep)
        tb, tr, tn = matched(base, run, keep, trips=True)
        p = f'{prefix}_{who}'
        out.update({f'{p}_places': n, f'{p}_l_per_100km_base': b['l_per_100km'], f'{p}_l_per_100km': r['l_per_100km'],
                    f'{p}_speed_base': b['mean_speed_m_s'], f'{p}_speed': r['mean_speed_m_s'],
                    f'{p}_hb3_per_1k_base': b['hard_brakes_3_per_1k'], f'{p}_hb3_per_1k': r['hard_brakes_3_per_1k'],
                    f'{p}_jerk_per_1k_base': b['jerk_over_10_per_1k'], f'{p}_jerk_per_1k': r['jerk_over_10_per_1k'],
                    f'{p}_trips_both': tn, f'{p}_trip_s_base': tb['trip_s_mean'], f'{p}_trip_s': tr['trip_s_mean'],
                    f'{p}_trip_fuel_g_base': tb['fuel_g'], f'{p}_trip_fuel_g': tr['fuel_g'],
                    f'{p}_trip_l_per_100km_base': tb['l_per_100km'], f'{p}_trip_l_per_100km': tr['l_per_100km']})
    return out


def cmd_collect(a):
    """cells.csv: one row per finished cell. Its own figures, then the same seed's share 0 as the pair (`vs0_`), then
    the hive-off cell of the same share (`vsoff_`) and the av-off cell of the same share (`vsav_`: what the hivemind
    layer adds to the same automated cars, the release's headline pair). No pooling over seeds and
    no statistics: those are the analysis's."""
    from traffic.window_burden import paired
    root = OUT / a.tag
    rows = []
    for d in cell_dirs(a.tag):
        if not (d / 'run.json').exists():
            continue
        run = json.loads((d / 'run.json').read_text())
        b, sf = run['burden'], run['safety']
        treated = set(json.loads((d / 'treated.json').read_text()))
        everyone = [r['slot'] for r in _csv(d / 'car_ledger.csv')]
        slots = dict(treated=[s for s in everyone if s in treated], untreated=[s for s in everyone if s not in treated])
        row = dict(total=run['total'], seed=run['seed'], share=run['share'], arm=run['arm'],
                   treated_share=b['treated_share'], H_s=b['H_s'], inputs_sha=b['inputs_sha'],
                   code=run['code']['commit'][:10], J_s=b['J_s'], J_per_request_s=b['J_per_request_s'],
                   completed=b['completed'], unfinished=b['requests'] - b['completed'],
                   valid=int(b['comparison_valid']), collisions=max(sf['collisions'], run.get('sumo_collisions_total', 0)),
                   teleports=run.get('sumo_teleports', 0), missed_splits=run.get('missed_splits'),
                   arrivals=run.get('arrivals'), ms_per_step=run['ms_per_step'],
                   **_fleet_cols('hm', sf['hivemind']), **_fleet_cols('reg', sf['regular']),
                   **_fleet_cols('all', sf['all']), legs_arrived=run['legs_arrived'],
                   **_leg_cols('hm', run['legs_score']['hivemind']), **_leg_cols('reg', run['legs_score']['regular']),
                   **_leg_cols('all', run['legs_score']['all']),
                   layer_counts=json.dumps(run.get('layer_counts') or {}, sort_keys=True))
        for name, spot in (run.get('bottlenecks') or {}).items():      # cars per hour through each bottleneck
            row.update({f'flow_{name}_per_h': spot['cars_per_hour'], f'flow_{name}_hm_per_h': spot['hivemind_per_hour'],
                        f'flow_{name}_reg_per_h': spot['regular_per_hour'], f'flow_{name}_queued': spot['queued_share']})
        for prefix, other in (('vs0', _base_dir(d)), ('vsoff', d.parent / 'hive-off'), ('vsav', d.parent / 'av-off')):
            if other == d or not (other / 'burden.json').exists():
                continue
            c = paired(json.loads((other / 'burden.json').read_text()), b)
            row.update({f'{prefix}_D_s_per_request': round(c['D_s_per_request'], 3), f'{prefix}_x': round(c['x'], 6),
                        f'{prefix}_percent': round(c['percent'], 4)})
            row.update(_pair_cols(prefix, other, d, slots))
        rows.append(row)
    if not rows:
        raise SystemExit(f'No finished cells under {root}')
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(root / 'cells.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} cells; written {root / 'cells.csv'}")
    show = ('total', 'seed', 'share', 'arm', 'all_legs_counted', 'all_leg_travel_s_mean', 'vs0_all_legs_both',
            'vs0_all_leg_travel_s_mean_base', 'vs0_all_leg_travel_s_mean', 'vs0_all_leg_l_per_100km_base',
            'vs0_all_leg_l_per_100km', 'collisions', 'all_hard_brakes_3_per_1k', 'all_l_per_100km', 'ms_per_step')
    print(' | '.join(show))
    for r in rows:
        print(' | '.join(str(r.get(k, '')) for k in show))


def cmd_window(a):
    """The window H before any treated run (the atlas: from untreated clearance): from a tag's share-0 runs, per car
    count, the first whole minute by which `--finished` of the trips are done in every seed. Writes window.json."""
    import math
    root, out = OUT / a.tag, {}
    for n_dir in sorted(root.glob('n*')):
        per_seed = []
        for f in sorted(n_dir.glob(f'seed-*/p000/{BASE}/trips.csv')):
            rows = _csv(f)
            done = sorted(float(r['finished_s']) for r in rows if r['finished_s'] not in ('', None))
            need = math.ceil(a.finished * len(rows))
            per_seed.append(math.ceil(done[need - 1] / 60.) if len(done) >= need else None)
        if per_seed:
            ok = [m for m in per_seed if m is not None]
            out[n_dir.name] = dict(seeds=len(per_seed), minutes_by_seed=per_seed,
                                   H_minutes=max(ok) if len(ok) == len(per_seed) else None)
    if not out:
        raise SystemExit(f'No share-0 runs under {root}')
    out = dict(tag=a.tag, finished_target=a.finished, by_car_count=out,
               note='H_minutes None: a seed never reached the target within its run; run share 0 longer')
    (root / 'window.json').write_text(json.dumps(out, indent=1) + '\n', encoding='utf-8')
    print(json.dumps(out, indent=1))


def cmd_bench(a):
    """Step time of the slowest arm at each car count on this machine: short cells under <tag>, then `plan
    --cost-from <tag>` prices a sweep with them."""
    a.seeds, a.shares, a.arms = 1, [100], [a.arm]
    cmd_run(a)
    print(json.dumps(dict(ms_per_step=_measured(a.tag)), indent=1))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)

    def common(p):
        p.add_argument('--minutes', type=float, default=MINUTES, help='the window H, from t = 0')
        p.add_argument('--legs', type=int, default=LEGS, help='goal legs in one trip')
        p.add_argument('--measure-from', type=float, default=MEASURE_FROM_S,
                       help='seconds of warm-up: legs that start before it are not counted, and the per-car '
                            'comfort and fuel window figures start here')
        p.add_argument('--goal-km', nargs=2, type=float, default=list(GOAL_KM), metavar=('MIN', 'MAX'),
                       help='a new goal is this far by its route from where the car gets it')
        p.add_argument('--goal-notice', nargs='+', default=[str(x) for x in GOAL_NOTICE_M], metavar='M',
                       help="BASE PER_LANE: road before the first split that needs a lane change; 'off' for none")
        p.add_argument('--behaviour', default=None, help=f'module:Class[+module:Class] for the hive arm ({HIVE})')
        p.add_argument('--arm-spec', action='append', default=[], metavar='NAME=module:Class[+...]',
                       help='add or replace an arm (one layer at a time, or any stack); repeatable')
        p.add_argument('--verbose', action='store_true', help='keep the debug output quiet mode drops')
        p.add_argument('--drivers', default=DRIVERS,
                       help="trait set of SUMO's drivers (traffic/driver_traits.py): baseline-v4, baseline-v3 (December 11 daytime), v2 (before December 11), ...")

    def grid(p):
        p.add_argument('--totals', type=int, nargs='+', default=[600], help=f'car counts, e.g. {TOTALS}')
        p.add_argument('--seeds', type=int, default=SEEDS, help='seeds 1..N')
        p.add_argument('--shares', type=int, nargs='+', default=list(SHARES))
        p.add_argument('--arms', nargs='+', default=list(RELEASE_ARMS))
        p.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 2))
        p.add_argument('--tag', default='v01')

    p = sub.add_parser('plan'); common(p); grid(p)
    p.add_argument('--cost-from', default=None, help='a tag whose finished cells give the step time (see bench)')
    p = sub.add_parser('run'); common(p); grid(p)
    p = sub.add_parser('cell'); common(p)
    p.add_argument('--seed', type=int, required=True)
    p.add_argument('--share', type=int, required=True)
    p.add_argument('--total', type=int, default=600)
    p.add_argument('--arm', default='hive')
    p.add_argument('--out', required=True)
    p.add_argument('--sample-s', type=float, default=5., help='seconds between position samples of every car')
    p = sub.add_parser('bench'); common(p)
    p.add_argument('--totals', type=int, nargs='+', default=list(TOTALS))
    p.add_argument('--arm', default='hive')
    p.add_argument('--jobs', type=int, default=1)
    p.add_argument('--tag', default='bench')
    p = sub.add_parser('smoke'); common(p)
    p.add_argument('--total', type=int, default=300)
    p.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 2))
    p.add_argument('--tag', default='smoke')
    p.set_defaults(minutes=6., measure_from=60.)
    p = sub.add_parser('check'); p.add_argument('--tag', default='v01')
    p.add_argument('--strict', action='store_true', help='collisions and teleports fail the check too')
    p = sub.add_parser('collect'); p.add_argument('--tag', default='v01')
    p = sub.add_parser('window'); p.add_argument('--tag', default='v01')
    p.add_argument('--finished', type=float, default=.9, help='share of trips done by H in every share-0 seed')
    a = ap.parse_args()
    if a.cmd in ('plan', 'run'):
        unknown = [x for x in a.arms if x not in arm_table(a.arm_spec, a.behaviour)]
        if unknown:
            raise SystemExit(f'Unknown arms {unknown}: add them with --arm-spec NAME=module:Class')
    dict(plan=cmd_plan, smoke=cmd_smoke, run=cmd_run, cell=cmd_cell, check=cmd_check, collect=cmd_collect, window=cmd_window,
         bench=cmd_bench)[a.cmd](a)


if __name__ == '__main__':
    main()

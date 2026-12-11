"""Driver v09-ramp: v05, with a ramp merge that picks its gap early and never waits at the line.

The user, December 4, 2026: "when i merge on a highway i usually go up the ramp pretty fast then when i see a car i
can calculate if i need to speed up or slow down to get through the merge and i never have to stop", then "yes build
the ramp driver".

v05 (expert v12's gap test, v3's `select_gap`) judges the gap at the stop line, at the speed the car would cross it.
At the live scene's Adams merge the junction lane from the line to the right lane is 43 m long, so a car that has
slowed near the line needs a gap long enough for its whole run-up, the right lane's 2-3 s gaps never are, and it
holds at the line (documentation/live-scene-smoothness-v01.md).

Here a car on a ramp, from as far as it sees the stream (`range_m`), plans when its front reaches the merge point P
(the start of the lane it merges into, past the junction lane):

1. every car that will pass P (on the main road, on the junction's other lane, just past P, or ahead of it on its own
   ramp) gets a predicted time at P: constant speed, or the plan of a car of ours ahead on the ramp;
2. each window between two such cars is a slot: arrive at least `front_s` after the front car's rear has passed P and
   leave `rear_s` (more when the rear car is faster) before the rear car arrives;
3. for each arrival time T inside a slot, the smooth (constant-jerk) speed profile that reaches P at T at the slot's
   speed has a start acceleration a0 = 2 (3D - 2 v0 T - vf T) / T^2 and an end acceleration; a T is possible when
   both are within [-`brake_m_s2`, `accel_m_s2`] and the speed stays between `min_speed_m_s` and the car's
   speed target;
4. the car takes the possible T with the smallest acceleration (a little weight on arriving earlier), keeps its slot
   unless another is clearly gentler, and asks for a0 at this decision. Re-planned every 0.1 s.

The plan's acceleration is one more term in v12's composition, so following the car ahead, the environment's bound,
the curve cap and the rate band still apply. Cars behind the chosen slot are no longer projected leaders (v3 would
brake for a car this car has planned to merge ahead of). The car is marked committed, so the cars of ours on the main
road treat it as a projected leader and make room. Only when no slot is possible and the car is at its stop line's
approach does v05's own junction rule (hold, crawl, calls) take over.
"""
import math

from traffic import hivemind_driver as H
from traffic import v15_rule_expert as v3

NAME = 'rule:hivemind-v09-ramp'
OURS = frozenset(v3.AGENTS)

RAMP = dict(
    range_m=250.,            # plan from this far before P
    stream_back_m=300.,      # stream cars up to this far before P are predicted
    stream_past_m=80.,       # and cars up to this far past it (the front of the first slot)
    front_s=1.0,             # time gap behind the front car of the slot at P
    rear_s=1.0,              # time gap ahead of the rear car at P
    closing_m_s2=1.5,        # a faster rear car needs (dv^2 / (2 x this)) more room
    accel_m_s2=2.0,          # plan limits
    brake_m_s2=2.5,
    min_speed_m_s=1.5,       # never planned below this before P (slow, never stopped)
    speed_steps=6,           # arrival speeds tried, from the slot's speed down to min_speed_m_s
    slow_weight=0.15,        # cost per m/s of arrival under the slot's speed (the user: "go up the ramp pretty fast")
    # a car of ours behind a slot can give way: its arrival may be put back by up to this share of its time to the
    # point, at most give_max_s (it eases off through `_yield_term`)
    give_share=0.4, give_max_s=3.0,
    give_weight=0.5,         # cost per second a car of ours is asked to give (it slows for the ramp car)
    # a ramp car plans a slot ahead of a car of ours only arriving at this speed or more, and a car of ours eases off
    # only for such a plan: a ramp car planned to arrive at 1.5 m/s ahead of a car of ours, which crawled behind it and
    # stopped when they came level (live physics run goal-ramp-08, 172.2 s and 246.0 s); a car of ours waited behind
    # a ramp car planned to stop at the point and a queue formed (SUMO check la-ramp9w-24-s2, from 124 s)
    give_min_speed_m_s=4.0,
    # unless that car is no more than this faster than the arrival (a crawling queue: one car in turn from each way;
    # without it a ramp car waited for a whole slow line of ours and a queue grew, SUMO check la-ramp9x-24-s2, 124 s)
    crawl_match_m_s=2.0,
    hold_m_s2=1.5, hold_m=10., hold_short_m=1.0,
    hold_go_s=4.0,           # a held car with no slot creeps on (v3's floor) once the next main-road car is this far off (`_held`)   # with no slot, hold short of the point once it is within this stopping reach
    # a stopped car does not creep: a request under this from under stop_m_s is 0, so the physics controller keeps the
    # brake on (a PhysX car asking 0.002-0.04 m/s^2 on the junction's 6.4% upgrade rolled back: goal-ramp-10, 151 s)
    creep_m_s2=0.25, stop_m_s=0.3,
    horizon_s=30.,
    step_s=0.1,
    early_weight=0.03,       # cost per second of later arrival, against |acceleration|
    keep_margin=0.25,        # a new slot must be this much gentler (m/s^2) to replace the kept one
    min_distance_m=1.0,      # at the conflict point the plan ends
    through_early_s=0.5,     # unless the planned arrival is more than this far off (see `_junction`)
    # where the two ways start to share road: at the live scene's Adams junction the ramp's junction lane and the
    # main road's are 4.1 m apart at the line and closer than a car's width (1.9 m) 25 m before P (measured on the
    # corridor network's lane shapes). Times are planned at this point, P less `conflict_m`, at the stream's speed.
    # 34 m: the lanes are 2.9 m apart there, about 1 m between two 1.9 m-wide cars. At 25 m (zero room) SUMO cars
    # passed ramp cars holding there with 0.01-0.41 m side clearance; at 34 m the least was 0.94 m in 7 SUMO runs
    # (December 4; documentation/ramp-driver-v01.md).
    # None: each corridor's own, from its lane shapes (`conflict_from_geometry`, the same 2.9 m rule: Adams 34,
    # Pasadena 16, centre 35, NW loop 17; on Pasadena 16 m did better than 34 m in 8 SUMO runs, December 5).
    conflict_m=None,
    yield_floor_m_s2=3.0,    # a car of ours behind a planned slot brakes at most this hard to make room
    # when no slot passes the limits above, a second search with firmer ones before v05's own rule
    firm=dict(accel_m_s2=2.5, brake_m_s2=4.0, min_speed_m_s=0.5),
    # and a last one at the environment's own limits, slowing to a stop if it must, before v05's rule (whose dilemma
    # rule sent a car at 19 m/s into the junction behind a car of ours at 3 m/s: a live run, 114.4 s)
    hard=dict(accel_m_s2=2.5, brake_m_s2=4.5, min_speed_m_s=0.),
    # two cars already alongside in the conflict zone: the one further from P follows the other (v3 leaves out a
    # projected leader whose gap at the shared lane would be under zero, so neither yielded: a live run, 139.2 s)
    side_zone_m=10.,         # applies while both cars are within conflict_m + this of the shared lane
    side_gap_floor_m=0.5,
    side_zone_s=2.0,         # and at least this many seconds at this car's speed
    side_keep_s=1.0,         # a pair's order is kept while either car checked it within this time
    side_switch_m=2.5,       # past the conflict point a kept order changes only when the other car is this much nearer
    target_hold_s=1.0,       # the environment's speed target is kept this long when it drops out (see `_target`)
    landing_jerk_m_s3=2.0,   # acceleration eases off at this rate before the speed target (see `_landing`)
    free_rate_m_s2=0.05,     # change per decision while only the free-road term binds (see `_smooth`)
    # whether `_smooth` also slows a rise that ends below zero (v09: yes). It then held cars braking with nothing
    # ahead: a ramp car came out of a one-step hold at -2.6 m/s^2 and kept braking for 4.5 s, 13.8 to 5.5 m/s,
    # inside the merge (competency rows la-sections-01, step ls-01, row 9; 769 car runs held below zero for 10,815
    # decisions). Driver v10-ramp: no
    smooth_below_zero=True,
    # a car that could not stop short of the conflict point even at this braking is not held there (v09: None, always
    # held). Braking cannot stop it; it only enters the gap slower in front of the main-road car: a ramp car 7 m from
    # the point at 13.5 m/s (13 m/s^2 needed) braked to 9.7 m/s and entered 6 m/s under the road's reference
    # (la-sections-01 row 9, December 6). Driver v10-ramp: 4.5 m/s^2, the environment's hardest braking
    dilemma_m_s2=None,
    # v10 measured that need to its hold mark (min_distance_m + hold_short_m short of the point) at any speed: a ramp
    # car at 5.2 m/s 4.3 m from the point (3.1 m/s^2 to stop there) went on and met a car of ours at 13 m/s
    # (la-sections-01 row 103, step ls-02). Driver v11-ramp: to the point itself, and only at `dilemma_min_m_s` or more
    dilemma_at_point=False, dilemma_min_m_s=0.,
    # v3's coasting (a gap correction IDM asks at most 0.6 m/s^2 for coasts at -0.19) is a step: with IDM near
    # -0.6 the command jumped by the rate band every few decisions (live physics run goal-ramp-05: 414 of 1,104
    # flags). Here it blends: -0.19 down to IDM -coast_blend_m_s2, then linearly to IDM itself at -0.6 (see `_coast`)
    coast_blend_m_s2=0.4,
    # the request's upper limit. The PhysX car (1,800 kg, 700 N*m on each of 2 driven wheels) delivers about 1.7 m/s^2
    # at 10 m/s on a 2% grade; v12's following term asks up to 1.8 after a merge and missed it at the drive limit
    # (live physics run goal-ramp-05: 196 flags, IDM binding, 8-12 m/s). None: no limit
    accel_cap_m_s2=1.5,
    # v3's rate band lets braking build by 0.3 m/s^2 per decision. When the side or yield term (a car alongside, or a
    # ramp car to let in) asks for more than `urgent_below_m_s2` of braking, the band holds the request back by more
    # than `urgent_gap_m_s2` and the car moves at `urgent_min_m_s` or more, braking builds by `urgent_rate_m_s2` per
    # decision instead: a car of ours on the main road told to follow a ramp car alongside asked -0.2, -0.8, ...
    # -4.1 m/s^2 over 1.3 s while its side term asked -400 to -3,700, and met the ramp car at 4.2 m/s (SUMO
    # mo-pasadena-51-s1, 296.2 s, December 6). Not for a stopped car (it cancelled v3's pull-away and a ramp car stood
    # 56 s at the line: ua-adams-36-s1), nor for IDM and the bound (with them hard brakes rose by about 40%). None: off
    urgent_below_m_s2=3.0, urgent_gap_m_s2=1.0, urgent_rate_m_s2=1.0, urgent_min_m_s=3.0,
    # Driver v12-ramp (`choose_line`, `past_line`): the plan does all its slowing before the stop line and then
    # accelerates at `after_m_s2` to the conflict point, braking into the line at most `line_brake_m_s2`; past the
    # line a car keeps accelerating while its arrival at that rate still fits a slot. Earlier drivers: off
    line_plan=False, after_m_s2=1.4, line_brake_m_s2=0.1,
    # `_smooth` slows a free-road rise only at this speed or more (None: at any speed). It was made for PhysX cars at
    # cruise (above 24 m/s); a ramp car pulling away from its stop line at 0.5 m/s^3 lost about 1.8 m/s against the
    # merge gate's reference, which rises at 2.5 m/s^3 (la-sections-01, step ls-03). Driver v12-ramp: 15 m/s
    smooth_min_m_s=None,
    # after its plan ends at the merge, a car keeps aiming at its free-road speed this long instead of the
    # environment's merge target, which can be under its speed and the merge gate's reference: a ramp car at 13.8 m/s
    # braked for that target (12.4 m/s) right after merging and never caught the reference again (la-sections-01 row
    # 9, December 6). Driver v12-ramp: 10 s; earlier drivers: 0 (the environment's target at once)
    keep_target_s=0.,
    # before the line, a plan's speed must stay within `keep_margin_m_s` of the gate's reference (as the environment
    # has it now, rising to its road target) over the last `keep_window_s` before its arrival: the gate grades the 8 s
    # before a merge completes, and a ramp car that spawned inside it planned 0.4 m/s^2 for its slot while the
    # reference rose at 1.5 (la-sections-01 row 64, December 6). With no such plan the check is dropped. Driver
    # v12-ramp: 9 s and 1.5 m/s; earlier drivers: 0 (no check)
    keep_window_s=0., keep_margin_m_s=1.5,
    # At a SUMO zipper node (the live scene's merge: traffic/la_live.merge_network) a main-road car follows a ramp
    # car that is nearer the junction than it is (SUMO's MSLink::getZipperSpeed: a foe that is ahead and that it could
    # brake for is its leader; it starts once it is within its braking distance of the junction). So a slot there
    # needs no whole gap behind it. Before the rear car is that near, the plan's front end must reach the conflict
    # point `zip_rear_s` before that car's would; once it is that near and this car is `zip_ahead_m` or more nearer the
    # junction (more by any speed difference over `zip_decel_m_s2`), SUMO has it following this car and the slot is
    # kept however late the arrival (up to `zip_follow_s`). The rest of the gap is asked of the rear car at the cost
    # `give_weight` per second, as for a car of ours. `zip_front_s`: the gap planned behind the slot's front car.
    # Without this the stream's 1.0-2.0 s gaps held no slot (`front_s` + `rear_s` + two car lengths is about 2.5 s):
    # the ramp car slowed to 3 mph and let 3-8 cars by, 12 to 23 s lost, in 12 of the merge drive's 16 staged scenes
    # (fix-v09, December 6). With the first rule alone a car held back by the environment's following bound fell out
    # of its slot 1 m before the conflict point, with the rear car right behind it, and braked at 3.8 m/s^2 for the
    # next slot (zip-e, slow lane, 1.4 s gaps). None: off (drivers v09-ramp to v13-ramp)
    zip_rear_s=None, zip_front_s=None, zip_ahead_m=1.0, zip_decel_m_s2=4.5, zip_follow_s=4.0,
    # SUMO's order there is by place, not by plan: a main-road car starts to adjust `zip_zone_m` before the junction
    # (a car at 52 mph began to slow for a ramp car ahead of it between 101.6 and 94.5 m before it: the fast lane with
    # 2.0 s gaps, December 6) and from then follows the ramp car if that is nearer the junction, or expects to go first
    # if it is not. So a plan keeps that order: when a main-road car comes within the zone, the plan has this car
    # `zip_order_m` or more behind it to merge behind it, or that much ahead of it to merge ahead (`in_order`).
    # Without it a car at 35 mph planned to let a 52 mph car by and merge behind it, that car braked at 2.3 m/s^2 for
    # the ramp car 9 m ahead of it, the plan lost its slot, and the ramp car slowed to 4 mph while 2 more cars braked
    # behind (7 of the 16 fast-lane scenes, 7 to 14 s lost)
    # None: off (the arrival-time rule above alone)
    zip_zone_m=100., zip_order_m=3.0,
    # a kept slot whose rear car is already within the zone stays possible while this car is still `zip_keep_m`
    # nearer: with the 3 m of `zip_order_m` a car level with a 26 mph lane gave its place up 50 m before the
    # conflict point, when the car behind drew within 3 m of it and had begun to slow for it, braked to 5 mph and let
    # five cars by (slow lane, 1.0 s gaps, a quarter back: 6.4 s lost; December 7). None: `zip_order_m` always
    zip_keep_m=None,
    # the cost of a plan counts the braking it asks of the slot's rear car, a SUMO car at a zipper (`rear_brake`):
    # an IDM driver's braking behind this car (m/s^2, at most `zip_brake_cap_m_s2`; time gap `zip_headway_s`,
    # acceleration `zip_idm_accel_m_s2`, and `zip_idm_m_s2` the root of acceleration times braking: the middle one
    # of the live scene's three drivers, traffic/live_profiles.py). Weight 1: as much as this car's own
    # acceleration. None: off
    zip_brake_weight=None, zip_headway_s=1.1, zip_gap_m=2.5, zip_brake_cap_m_s2=6.,
    zip_idm_accel_m_s2=2.6, zip_idm_m_s2=3.42,
    # the line plan also tries a run-up: these accelerations to the line speed, then steady (None: the constant-jerk
    # profile alone, which reaches the line speed only at the line: beside a 56 mph lane a car took 9 s to reach
    # the ramp's 45 mph, and the car behind, closing at 15 mph, braked at 4.3 m/s^2; fast lane, 3.0 s gaps)
    run_up_m_s2=None,
    # a plan arrives no more than this much faster than its slot's front car (None: at any speed up to the car's own
    # target). v12-ramp's line plan crosses its line as fast as the car may go: beside a 28 mph lane it planned to
    # reach 46 mph and pass the car 7 m ahead of it, the environment's following bound held it at 30 mph alongside
    # that car, and 55 m before the merge the plan fell back to the gap behind and braked at 3.6 m/s^2 (zip-k, slow
    # lane, 1.4 s gaps, December 6)
    over_front_m_s=None,
    # one lane on the ramp: the cars on it reach the merge in the order they are in (first in, first out, as the
    # merging-control papers fix it for cars on the same road; documentation/merge-literature-v01.md). True: a car
    # on this car's own lane behind it is not in its stream, and no plan arrives before the car ahead of it on its
    # way does. Without it a ramp car planned to merge behind a car of ours 43 m behind it on the ramp and braked
    # for it (live scene, seed 1, 10.8 s), or ahead of the car in front of it, and ran into the environment's
    # following bound (240 of 3,803 decisions behind a planning ramp car, eight seeds; December 7). False: off
    ramp_order=False,
    # the slot once chosen is kept (the papers set a car's place in the merge once, when it enters the control
    # zone, and it then follows the car ahead of that place). True: when the kept slot's pair of cars is no longer
    # a slot (a car came between them, or one of them changed), the slot that shares its front or rear car and is
    # nearest the planned arrival carries on as the kept one (`successor`); and within `commit_final_s` of the
    # planned arrival the kept slot stands whenever it has a possible plan, whatever another would cost. In the
    # live scene the plan changed slot up to 38 times on one pass: a third of the changes for a lower cost, over a
    # third because the pair had changed (eight seeds, December 7). Holding the slot did not by itself speed the
    # cars; it pays together with `yield_match` and `yield_one` (documentation/ramp-commit-driver-v01.md, section
    # 4.1). False: the pair itself, and `keep_margin` alone
    commit=False, commit_final_s=0.,
    # a car of ours on the main road that a ramp car's plan merges ahead of moves to the lane on its left when it
    # can, instead of slowing in the lane the ramp joins (`_make_room`): between `room_far_m` and `room_near_m`
    # before the conflict point, when its own arrival there is within `room_window_s` after the ramp car's. People
    # do this ahead of an on-ramp, and the merging-control papers plan it for automated cars on roads with more
    # than one lane (documentation/ramp-commit-driver-v01.md). On the live scene's jammed seeds the lane the ramp
    # joins ran at 21 to 27 mph beside two lanes at 47 to 52 mph, and no car of ours changed lane (December 7).
    # The change is the environment's own: it starts only where its lane-change mask and v05's safety test allow,
    # and in the live scene the mask allowed it at 2 of 8,404 decisions (the next lane's holes are 44 m at the
    # median; the mask's gap rule needs about 77 m at 50 mph), so it is built and off: with it on, two seeds
    # drove exactly as without. False: off
    make_room=False, room_far_m=300., room_near_m=90., room_window_s=6.,
    # a car of ours on the main road that a ramp car's plan merges ahead of slows early, holds, and is back at the
    # ramp car's speed when it reaches the merge point, the environment's following gap behind it (`ease_in`; the
    # merging-control papers have each car reach the merge at the speed of the car it follows, and follow that car
    # from before the lanes meet: documentation/ramp-commit-driver-v01.md). False (v09 to v14): one steady
    # acceleration to the point 1 s behind the ramp car, which is slowest at the point itself: on 16 seeds of the
    # live scene every queue in the lane the ramp joins began with a car of ours crossing the point at 15 to 26 mph
    # behind a ramp car that crossed at 35 mph or more, 12 of 12 (December 7).
    # `yield_tries`: the (braking, share of the ramp car's speed it is back at) pairs tried in turn: the full speed
    # first, then a lower one before harder braking;
    # `yield_regain_m_s2`: the speeding up before the point; `yield_gap_s`, `yield_gap_m`: the gap at the point
    # (the environment's own following bound)
    yield_match=False, yield_regain_m_s2=1.5, yield_gap_s=1.5, yield_gap_m=2.5,
    # a main-road car of ours that is giving way to one ramp car is not asked again by another: the other ramp cars
    # see it arrive when it means to (`_yield_term`'s target), with nothing more to give, so the next ramp car goes
    # behind it, one from each road in turn. False (v09 to v14): each ramp car reads that car's arrival off its
    # speed now, so the more it slowed for the first the more room the second found ahead of it: a main-road car
    # at 46 mph, 117 m out, let two ramp cars at 27 and 33 mph in and crossed at 19 mph, 4.5 s late (live scene,
    # seed 12, 32 to 42 s, December 7)
    yield_one=False,
    yield_tries=((1.5, 1.), (2., 1.), (1.5, .85), (2., .85), (2., .7), (3., .85), (3., .7), (3., .5)),
    floor_spare_s=5.,        # `ramp_order`'s earliest arrival (`_earliest`) is at most the planning horizon less this
    # the line plan also tries easing off: these brakings to a steady speed, held to the line, the speed solved so
    # that the car arrives when its slot opens (`ease_to_line`). None: the constant-jerk profile and the run-up
    # alone, which have no plan for "a second later, a little slower": the first may not brake into the line and
    # must not speed up at more than `accel_m_s2`, and the second only speeds up. At 1,500 cars (the main road at
    # 50 to 60 mph beside the 45 mph ramp) a ramp car at 35 mph, 106 m out, held the slot behind a main-road car of
    # ours that was itself slowing for the ramp car ahead; when that slot opened 0.3 s later than a profile could
    # reach, the only plan left was two slots back at 12 mph, it braked for that, changed slot five more times as
    # each was lost in turn, had none 24 m out and stopped at the end of the ramp for 18 s (live scene, seed 44,
    # 131.8 to 168 s, December 7; documentation/ramp-stall-driver-v01.md). Tried at (1.0, 2.0) and not kept: it
    # ends that stop, but over 16 seeds our hard-braking steps rose (251 to 306 alone, 157 to 280 on top of
    # `yield_rear_only`), since a ramp car arriving at a steady lower speed asks more of the cars behind it
    ease_m_s2=None,
    # `yield_one` marks a main-road car of ours as giving way to a ramp car, so that no second ramp car asks it
    # again. False (v15): every car behind that ramp car's slot is marked, also those that need not slow for it at
    # all, and none of them gives to the next ramp car (seed 44, 137.0 s: the car behind the stalled car's slot,
    # 4 s behind the first ramp car's, was marked for it, its 2 s of give went, and the slot closed). True: the
    # slot's own rear car, and a car further back only while it is asked to slow (v16-ramp)
    yield_rear_only=False,
    # within `commit_final_s` of its planned arrival a kept slot counts the room its rear car needs to slow to this
    # car's speed at this braking, not at `closing_m_s2` (None: at `closing_m_s2` always). The rear car is by then
    # slowing for this car (a car of ours through `_yield_term`, a SUMO car by the zipper rule), and the room at
    # 1.5 m/s^2 grows as this car loses speed behind a slot whose front car is itself slowing: a ramp car 32 m out
    # at 29 mph, 2.5 s from its slot with the rear car 3.6 s out, lost the slot to that room by 0.1 s, had no plan,
    # and with no plan the rear car stopped giving way; it stopped at the end of the ramp for 5.6 s and three
    # main-road cars of ours braked at 4.5 m/s^2 (live scene, seed 42, 117.5 s, with `ease_m_s2` and
    # `yield_rear_only` on, December 7). Tried at 3.0 and not kept: it ends that stop, but the stop came with
    # `ease_m_s2`; with `yield_rear_only` alone no car stopped, and this added 17 hard-braking steps over 16 seeds
    commit_closing_m_s2=None,
    # a main-road car of ours that a ramp car's plan merges ahead of takes its place behind that car from the plan,
    # early and at speed (documentation/merge-slowdowns-v01.md, step B). With `yield_match` alone it is told of the
    # plan as soon as the ramp car has one, about 10 s before the merge, and then did nothing while it had time in
    # hand (`ease_in`: "it brakes later"); at 150 m from the shared lane v3's projection of the ramp car at constant
    # speeds bound instead, as a car 13 m ahead and 15 mph slower, and it braked at the limit: 60 to 42 mph in 2.5 s
    # with the car behind it down to 46 mph (live scene, seed 73 with the timed ramp entry, agent_4, 145.5 s; on 16
    # seeds 39 of the 227 passes that lost 10 mph or more began this way). True:
    # - it may arrive faster than the ramp car, the room behind it that the environment's following bound asks at
    #   that speed (`follow_room`: `yield_bound_s` and 2 s of the speed difference, less what the ramp car gains at
    #   `yield_lead_m_s2` once it is on the main road, plus `yield_room_m`); of `yield_speeds` arrival speeds from
    #   its own down to the ramp car's, the one that costs it the least speed (`yield_aim`);
    # - it must be at that speed when it arrives (within `yield_over_m_s`), so a car with time in hand slows now, at
    #   the least braking that does it (`yield_early`), not later at `yield_tries`' braking;
    # - v3's projection of that ramp car is left out of its leaders while the plan names it and it has a way to
    #   arrive so (`projections`); the plan, not a constant-speed guess, says when and how fast the ramp car merges;
    # - the ramp car is taken to speed up after the point only when its slot's front car is more than
    #   `yield_free_s` ahead of it, else to stay within `over_front_m_s` of that car's speed.
    # False (v15, v16): at the ramp car's speed, `yield_gap_s` behind it
    yield_follow=False, yield_early=False, yield_bound_s=1.5, yield_lead_m_s2=1.0, yield_room_m=2.,
    yield_speeds=4, yield_over_m_s=0.5, yield_free_s=3.0,
    # following a car of ours that is speeding up (None: off; 'ours': behind our cars; 'all': behind any car): the
    # following term is Kesting, Treiber and Helbing's ACC model (Phil. Trans. R. Soc. A 368, 2010, equations 3 and
    # 4): IDM's own term where it is the milder, else eased towards the constant-acceleration heuristic, the
    # braking that just avoids the car ahead if both keep their accelerations, with the paper's coolness
    # `follow_cool`. IDM alone asks 99 m behind a car 15 mph slower at 60 mph and brakes at 2.8 m/s^2 with 62 m,
    # whether or not that car is speeding up; the environment's following bound, which still holds here as its own
    # term and as the environment's ceiling, needs 62 m. Only the IDM term changes (`_relaxed`)
    follow_cah=None, follow_cool=0.99,
    # a plan counts what it really asks of a car of ours behind its slot: the seconds that car must lose to have
    # `follow_room` behind this car at its own speed, not the seconds past `rear_s` (1 s). False: `rear_s`
    own_need=False,
    # a line plan arrives behind its slot's front car with the gap the environment's following bound asks at the
    # two cars' speeds, this many m/s to spare (None: `front_s` alone, 0.8 s at a zipper). The front car becomes
    # this car's leader in the environment the moment it is on the shared lane, and the environment's ceiling
    # brakes a car over the bound at the limit, at once: a ramp car at 44 mph that came through the point 24 m
    # behind a car at 52 mph, 0.8 s as planned, was 0.8 m/s over (the bound asks 25.6 m there), was braked at
    # 4.5 m/s^2 to 36 mph in the junction, and the three cars of ours behind it came down to 38 mph in turn (live
    # scene with the timed entry, seed 88, agent_4, 81.4 s). With the timed entry, which lets a ramp car in when a
    # plan close behind a main-road car is cheap, this happened 32 to 44 times on 16 seeds (16 without it)
    front_bound_m_s=None,
    # a car of ours not planning a merge goes no faster than the slowest car within `pace_range_m` ahead on its own
    # way plus this many m/s (None: off, it runs at its free-road speed until its following terms bind). An upper
    # bound on its acceleration, `pace_gain_per_s` times the speed still to gain, and never a braking harder than
    # `pace_ease_m_s2`: the following terms still do the braking. At 60 mph in a lane whose SUMO cars run at 48 to
    # 54 mph a car of ours came up on the car ahead and settled behind it 10 to 12 mph slower, up to 250 m past the
    # merge: 5 of the 13 passes that still lost 10 mph or more on 96 seeds of the live scene with the hole check
    # `pace_min_m_s`: only while that slowest car is at this speed or more, a stream near its free speed. Without
    # it the scene's start from 12 m/s took longer and SUMO cars cut in ahead of the slower cars of ours: the
    # environment braked a car of ours at the limit 57 times in the first 30 s of 32 runs, 6 without the term
    pace_over_m_s=None, pace_range_m=250., pace_gain_per_s=.5, pace_ease_m_s2=.3, pace_min_m_s=20.,
    # `pace_floor_cap`: while the slowest car ahead is under `pace_min_m_s`, the car keeps to `pace_min_m_s` plus
    # the margin (False: the rule is off there and the car runs up to its free-road speed). In a run's first minute
    # the stream is still under 45 mph: our cars ran to 60 mph past it and eased 5 to 12 mph off when it got there
    pace_floor_cap=False,
    # `pace_approach_m_s2`: the pace bound behind each car ahead is the speed that comes down to that car's speed at
    # this deceleration by the time it is `pace_gap_s` behind it, not that car's speed at any distance (None: off).
    # On the whole LA loop the plain rule held cars at the slowest of every car within 420 m, policy cars included,
    # so the fleet ratcheted down to 45 mph (documentation/policy-speed-parity-v01.md)
    pace_approach_m_s2=None, pace_gap_s=2.,
)
URGENT_TERMS = ('side', 'yield_ramp')


CONFLICT_SPACING_M = 2.9   # the merge's conflict point: where the ramp and the right lane are this far apart


def conflict_from_geometry(network, spacing_m=CONFLICT_SPACING_M):
    """The conflict point of a corridor network's merge, in metres before P (rounded up to a whole metre): the first
    point, walking back along the ramp's path from P, where the ramp's centreline is `spacing_m` or more from the right
    lane's (about 1 m between two 1.9 m-wide cars). Paths: mlk_on_0 then its junction lane into sb2_0; sb1_0 then its
    junction lane into sb2_0. On the four LA corridors (December 5): Adams 34 (the tested value), Pasadena 16, centre
    35, NW loop 17 (scripts/build_la_live_corridors.py)."""
    import xml.etree.ElementTree as ET
    root = ET.parse(network).getroot()
    shapes = {lane.get('id'): [tuple(map(float, p.split(',')[:2])) for p in lane.get('shape').split()]
              for lane in root.iter('lane')}
    via = {(c.get('from'), c.get('fromLane'), c.get('to'), c.get('toLane')): c.get('via') for c in root.iter('connection')}

    def path(edge):
        junction = via.get((edge, '0', 'sb2', '0'))
        if junction is None:
            raise ValueError(f'{network}: no link from {edge}_0 to sb2_0')
        return shapes[f'{edge}_0'] + shapes[junction]

    ramp, main = path('mlk_on'), path('sb1')
    cum = [0.]
    for a, b in zip(ramp, ramp[1:]):
        cum.append(cum[-1] + math.dist(a, b))

    def point(d):                      # d metres before the end of the ramp's path
        s = cum[-1] - d
        for i in range(len(ramp) - 1):
            if cum[i] <= s <= cum[i + 1]:
                f = (s - cum[i]) / max(cum[i + 1] - cum[i], 1e-9)
                return ramp[i][0] + f * (ramp[i + 1][0] - ramp[i][0]), ramp[i][1] + f * (ramp[i + 1][1] - ramp[i][1])
        return None

    def spacing(q):
        best = math.inf
        for a, b in zip(main, main[1:]):
            ax, ay = b[0] - a[0], b[1] - a[1]
            t = max(0., min(1., ((q[0] - a[0]) * ax + (q[1] - a[1]) * ay) / max(ax * ax + ay * ay, 1e-12)))
            best = min(best, math.dist(q, (a[0] + t * ax, a[1] + t * ay)))
        return best

    d = 0.
    while d < cum[-1]:
        if spacing(point(d)) >= spacing_m:
            return float(math.ceil(d - 1e-9))
        d += .1
    return float(math.floor(cum[-1]))


CONFLICT_FALLBACK_M = 34.   # when a network has no ramp path to measure (the Adams value)
_CONFLICT_CACHE = {}


def _conflict_for(network):
    if network is None:
        return CONFLICT_FALLBACK_M
    key = str(network)
    if key not in _CONFLICT_CACHE:
        try:
            _CONFLICT_CACHE[key] = conflict_from_geometry(key)
        except (OSError, KeyError, ValueError):
            _CONFLICT_CACHE[key] = CONFLICT_FALLBACK_M
    return _CONFLICT_CACHE[key]


def profile(distance, v0, vf, T):
    """The constant-jerk profile reaching `distance` at time T with speed vf: (a0, a_end, v_min, v_max)."""
    a0 = 2. * (3. * distance - 2. * v0 * T - vf * T) / (T * T)
    jerk = 2. * (vf - v0 - a0 * T) / (T * T)
    a_end = a0 + jerk * T
    speeds = [v0, vf]
    if abs(jerk) > 1e-9:
        t = -a0 / jerk
        if 0. < t < T:
            speeds.append(v0 + a0 * t + .5 * jerk * t * t)
    return a0, a_end, min(speeds), max(speeds)


def slots(stream, length, s=RAMP):
    """(front id, rear id, earliest T, latest T, slot speed) for each window of `stream`, a list of
    (time at P, speed, length, id[, time the car can give]) sorted by time, then the latest T without that give and
    the front car's speed. The last window is open."""
    out, previous = [], None
    floor = s.get('floor_s')
    for item in list(stream) + [None]:
        lo = -math.inf if previous is None else \
            previous[0] + previous[2] / max(previous[1], 1.) + s['front_s']
        if floor is not None:
            lo = max(lo, floor)                 # never before the car ahead on this car's own way (`ramp_order`)
        give = 0.
        if item is None:
            hi, speed, rear = math.inf, None if previous is None else previous[1], None
        else:
            t, v, vid = item[0], item[1], item[3]
            give = item[4] if len(item) > 4 else 0.
            speed, rear = v, vid
            hi = t + give - s['rear_s'] - length / max(v, 1.)      # my rear leaves P before the rear car's gap ends
        out.append((None if previous is None else previous[3], rear, lo, hi, speed, hi - give if item else hi,
                    None if previous is None else previous[1]))
        previous = item
    return out


def successor(kept, windows, due=None):
    """The slot of `windows` (as `slots` lists them) that carries on the kept slot `kept` (front id, rear id), or
    None (RAMP's `commit`): the same pair; else the one sharing its front car or its rear car, and of two such (a
    car came between the pair) the one whose window holds the planned arrival `due`, or is nearest to it."""
    if kept is None:
        return None
    shared = []
    for window in windows:
        if (window[0], window[1]) == tuple(kept):
            return window[0], window[1]
        if (kept[0] is not None and window[0] == kept[0]) or (kept[1] is not None and window[1] == kept[1]):
            shared.append(window)
    if not shared:
        return None
    if due is None or len(shared) == 1:
        return shared[0][0], shared[0][1]
    nearest = min(shared, key=lambda w: 0. if w[2] <= due <= w[3] else min(abs(due - w[2]), abs(due - w[3])))
    return nearest[0], nearest[1]


def ease_in(distance, v, arrive, vt, s=RAMP):
    """The acceleration now of a car `distance` m before the conflict point at speed `v` that is to reach it no
    sooner than `arrive` s from now, at speed `vt` (RAMP's `yield_match`): it brakes to a lower speed, holds it, and
    speeds up again at `yield_regain_m_s2` to be at `vt` at the point. `yield_tries` lists the (braking, share of
    `vt` to arrive at) pairs tried in turn. Returns (acceleration, low speed); (None, None) when it arrives late
    enough without slowing; (False, None) when no pair does it (the caller's one steady acceleration then stands)."""
    up = s['yield_regain_m_s2']
    reach = max(v, vt)
    gain = min(arrive, (reach - v) / up)                      # driving on: speeding up to `vt` if it is slower
    # `yield_follow`: a car faster than `vt` is to be at `vt` when it arrives, however late that is
    strict = bool(s.get('yield_follow')) and v > vt + s['yield_over_m_s']
    if not strict and v * gain + .5 * up * gain * gain + reach * (arrive - gain) <= distance:
        return None, None
    steady = 2. * (distance - v * arrive) / (arrive * arrive)
    for brake, share in s['yield_tries']:
        if share < 1. and v <= vt and steady >= 0.:
            return min(steady, up), v                        # past its low speed: it gains speed to be there on time
        end = vt * share
        top = min(v, end)

        def covered(low):
            slowing, regaining = (v - low) / brake, (end - low) / up
            return ((v * v - low * low) / (2. * brake) + low * (arrive - slowing - regaining)
                    + (end * end - low * low) / (2. * up))
        # the lowest speed with time left to hold it: slowing and regaining take the whole of `arrive`
        floor = max(0., (v / brake + end / up - arrive) / (1. / brake + 1. / up))
        if floor > top or covered(floor) > distance:
            continue
        lo, hi = floor, top
        if covered(hi) > distance:
            for _ in range(30):
                mid = .5 * (lo + hi)
                lo, hi = (mid, hi) if covered(mid) <= distance else (lo, mid)
        elif v > end and (distance - covered(hi)) / (v - end) > .2:
            if s.get('yield_early'):
                # with time in hand it slows now, at the least braking that has it at `end` at the point: steadily
                # all the way there when that is late enough, else to `end` and then holding it
                if (v + end) * arrive < 2. * distance:
                    return -(v * v - end * end) / (2. * distance), end
                return -(v - end) ** 2 / (2. * (distance - end * arrive)), end
            return 0., top                                   # faster than `vt` with time in hand: it brakes later
        low = hi if covered(hi) <= distance else lo
        if v > low:
            return -min(brake, (v - low) / .5), low          # the last 0.5 s of slowing eases off
        return (up if arrive - (end - v) / up <= .3 else 0.), low
    return False, None


def follow_room(v, pace, s=RAMP):
    """The gap (m) a car at speed `v` needs behind a car at `pace` that then speeds up at `yield_lead_m_s2`, to stay
    inside the environment's following bound without slowing (RAMP's `yield_follow`). The bound is
    v <= vL + 0.5 (gap - 2.5 - 1.5 v), so the gap must be 2.5 + 1.5 v + 2 (v - vL) at every moment, while it closes
    at v - vL: the most that asks, over the time the car ahead takes to gain the speed difference."""
    dv, lead = max(0., v - pace), s['yield_lead_m_s2']
    t = max(0., dv / lead - 2.) if lead > 0. else 0.
    closing = 2. * dv if lead <= 0. else 2. * (dv - lead * t) + dv * t - .5 * lead * t * t
    return s['yield_gap_m'] + s['yield_bound_s'] * v + closing + s['yield_room_m']


def yield_aim(distance, v, clear, pace, cap, s=RAMP):
    """How a car of ours `distance` m before the conflict point at speed `v` takes its place behind a ramp car whose
    rear passes the point `clear` s from now at speed `pace` (RAMP's `yield_follow`): (acceleration now, its arrival
    time, its arrival speed) for the arrival speed, of `yield_speeds` from its own (at most `cap`) down to the ramp
    car's, that costs it the least speed on the way. Faster than the ramp car it arrives `follow_room` behind; at
    the ramp car's speed, `yield_gap_s` behind as before. The acceleration is `ease_in`'s: None when it need not
    slow, False when no way was found."""
    match = min(cap, pace)
    matched = clear + (s['yield_gap_m'] + s['yield_gap_s'] * match) / pace
    top, best = min(cap, v), None
    steps = s['yield_speeds'] if top > match + s['yield_over_m_s'] else 0
    for k in range(steps + 1):
        vt = match if k == steps else top - k * (top - match) / steps
        when = matched if k == steps else clear + follow_room(vt, pace, s) / max(vt, 1.)
        a, low = ease_in(distance, v, when, vt, s)
        worth = v if a is None else -1. if a is False else min(low, vt)
        if best is None or worth > best[0] + 1e-6:
            best = worth, a, when, vt
    return best[1:]


def acc_term(idm, v, leader, leader_acceleration, gap, s=RAMP, a_max=None, b=None):
    """The following term of Kesting, Treiber and Helbing's ACC model (2010, equations 3 and 4) from IDM's term
    `idm` behind a car at speed `leader` and acceleration `leader_acceleration`, `gap` m ahead (RAMP's `follow_cah`).
    The constant-acceleration heuristic: the braking that just avoids the car ahead if both keep their
    accelerations."""
    a_max = v3.SETTINGS['idm_max_m_s2'] if a_max is None else a_max
    b = v3.SETTINGS['idm_comfort_m_s2'] if b is None else b
    al, gap = min(leader_acceleration, a_max), max(gap, .1)
    if leader * (v - leader) <= -2. * gap * al and leader * leader - 2. * gap * al > 1e-9:
        cah = v * v * al / (leader * leader - 2. * gap * al)
    else:
        cah = al - (v - leader) ** 2 * (1. if v > leader else 0.) / (2. * gap)
    if idm >= cah:
        return idm
    cool = s['follow_cool']
    return (1. - cool) * idm + cool * (cah + b * math.tanh((idm - cah) / b))


def asked_of(T, unasked, closing, rear, slot_speed, arrival, s=RAMP):
    """The seconds a plan arriving at `T` at speed `arrival` asks of its slot's rear car: past `unasked`, the latest
    arrival that asks nothing, less the `closing` room a faster rear car needs. With RAMP's `own_need`, of a rear
    car of ours: the seconds it must lose to have `follow_room` behind this car at its own speed (its own arrival
    is `unasked` + `rear_s` after this car's rear has passed)."""
    if s.get('own_need') and rear in OURS and slot_speed is not None:
        return max(0., T + follow_room(slot_speed, arrival, s) / max(slot_speed, 1.) - s['rear_s'] - unasked)
    return max(0., T - (unasked - closing))


def front_wait(front_speed, arrival, s=RAMP):
    """The seconds past `front_s` a plan arriving at speed `arrival` leaves behind its slot's front car, which
    passed at `front_speed` (RAMP's `front_bound_m_s`): the environment's following bound,
    gap >= 2.5 + 1.5 v + 2 (v - vL), with that margin on the speed, as a time behind the front car's rear."""
    margin = s.get('front_bound_m_s')
    if margin is None or front_speed is None:
        return 0.
    need = s['yield_gap_m'] + s['yield_bound_s'] * arrival + 2. * (arrival - front_speed + margin)
    return max(0., need / max(front_speed, 1.) - s['front_s'])


def choose(distance, v0, vcap, stream, length, kept=None, s=RAMP, order=None):
    """The best (cost, T, a0, slot, vf) over every slot and arrival speed, or None. `kept` (front, rear) is the slot
    held last decision. The arrival speed is the slot's speed or, where that cannot be reached smoothly, slower, with
    room behind for the faster rear car to close (`closing_m_s2`) and a cost per m/s under the slot's speed."""
    best, held = None, None
    for front, rear, lo0, hi0, slot_speed, unasked, front_speed in slots(stream, length, s):
        top = max(min(_front_cap(vcap, front_speed, s), slot_speed if slot_speed is not None else vcap),
                  s['min_speed_m_s'])
        for k in range(s['speed_steps']):
            vf = top - k * (top - s['min_speed_m_s']) / max(1, s['speed_steps'] - 1)
            lo, hi = lo0, hi0
            if rear is not None and slot_speed is not None:
                dv = max(0., slot_speed - vf)           # the rear car closes on a slower merging car
                hi -= dv * dv / (2. * s['closing_m_s2']) / max(slot_speed, 1.)
            lo, hi = max(lo, s['step_s']), min(hi, s['horizon_s'])
            if hi < lo:
                continue
            T = math.ceil(lo / s['step_s']) * s['step_s']
            while T <= hi + 1e-9:
                a0, a_end, v_min, v_max = profile(distance, v0, vf, T)
                if -s['brake_m_s2'] <= min(a0, a_end) and max(a0, a_end) <= s['accel_m_s2'] \
                        and v_min >= min(s['min_speed_m_s'], v0) - .05 and v_max <= max(vcap, v0) + .5 \
                        and in_order(lambda at: distance - travelled(v0, a0, a_end, T, at), front, rear, order, s,
                                     vf if s.get('order_room', True) else None, (front, rear) == kept):
                    asked = asked_of(T, unasked, hi0 - hi, rear, slot_speed, vf, s)   # what the rear car of ours must give
                    if (rear in OURS and vf < s['give_min_speed_m_s'] and slot_speed is not None
                            and slot_speed > vf + s['crawl_match_m_s']):
                        T += s['step_s']
                        continue                       # never planned to crawl in ahead of a faster car of ours
                    cost = max(abs(a0), abs(a_end)) + s['early_weight'] * T + s['slow_weight'] * (top - vf) \
                            + s['give_weight'] * asked
                    if order and s.get('zip_brake_weight') is not None:
                        cost += s['zip_brake_weight'] * rear_brake(
                            lambda at: distance - travelled(v0, a0, a_end, T, at),
                            lambda at: speed_on(v0, a0, a_end, T, at), rear, order, length, s, T)
                    candidate = (cost, T, a0, (front, rear), vf)
                    if best is None or cost < best[0]:
                        best = candidate
                    if kept is not None and (front, rear) == kept and (held is None or cost < held[0]):
                        held = candidate
                T += s['step_s']
    if held is not None and best is not None and held[0] <= best[0] + s['keep_margin']:
        return held
    return best


def travelled(v0, a0, a_end, T, t):
    """Metres covered by time t on the constant-jerk profile (v0, a0 to a_end over T); after T, at its end speed."""
    if T <= 0.:
        return v0 * max(0., t)
    jerk = (a_end - a0) / T
    u = max(0., min(t, T))
    x = v0 * u + .5 * a0 * u * u + jerk * u ** 3 / 6.
    if t > T:
        x += max(0., v0 + a0 * T + .5 * jerk * T * T) * (t - T)
    return x


def run(v, a, vcap, t):
    """Metres covered in t seconds from speed v accelerating at `a` up to `vcap`."""
    t = max(0., t)
    if v >= vcap or a <= 0.:
        return v * t
    rise = (vcap - v) / a
    return v * t + .5 * a * t * t if t <= rise else v * rise + .5 * a * rise * rise + vcap * (t - rise)


def in_order(remaining, front, rear, order, s, speed=None, kept=False):
    """Whether a candidate plan keeps SUMO's zipper order (RAMP's zip_zone_m). `order`: for a main-road SUMO car,
    (the time it comes within the zone, its distance to the conflict point then, its speed); `remaining(t)`: this
    car's distance to the conflict point at time t on the plan. The slot's front car must then be `zip_order_m`
    nearer than this car, and its rear car that much further, with the room it needs to slow to this car's arrival
    `speed` at `closing_m_s2` (None: without that room, the firmer searches). `kept`: the slot held last decision,
    whose rear car is already within the zone and following this car: it stays possible while this car is still
    `zip_keep_m` nearer (SUMO decides the order again every step by who is nearer)."""
    if not order:
        return True
    ahead, behind = order.get(front), order.get(rear)
    if ahead is not None and remaining(ahead[0]) < ahead[1] + s['zip_order_m']:
        return False
    if behind is None:
        return True
    if kept and s.get('zip_keep_m') is not None and behind[0] <= 0.:
        return remaining(0.) <= behind[1] - s['zip_keep_m']
    room = s['zip_order_m']
    if speed is not None:
        room += max(0., behind[2] - speed) ** 2 / (2. * s['closing_m_s2'])
    return remaining(behind[0]) <= behind[1] - room


def _front_cap(vcap, front_speed, s):
    """The fastest planned arrival behind a slot's front car (RAMP's `over_front_m_s`)."""
    if s.get('over_front_m_s') is None or front_speed is None:
        return vcap
    return min(vcap, front_speed + s['over_front_m_s'])


def speed_on(v0, a0, a_end, T, t):
    """The speed at time t on the constant-jerk profile (v0, a0 to a_end over T); after T, its end speed."""
    if T <= 0.:
        return v0
    u = max(0., min(t, T))
    return max(0., v0 + a0 * u + .5 * (a_end - a0) / T * u * u)


def rear_brake(remaining, speed, rear, order, length, s, T):
    """The braking (m/s^2) a plan asks of its slot's rear car at a zipper (RAMP's zip_brake_weight): what a SUMO IDM
    driver would brake at behind this car, were it to drive on at its speed until then, when it comes within the
    zone (`order[rear]`) and when this car reaches the conflict point (T); the larger. `remaining(t)` and
    `speed(t)`: this car's distance to the conflict point and speed on the plan."""
    behind = (order or {}).get(rear)
    if behind is None or s.get('zip_brake_weight') is None:
        return 0.
    at, d, v = behind
    worst = 0.
    for t in (at, max(at, T)):
        mine = speed(t)
        gap = max(1., d - v * (t - at) - remaining(t) - length - s['zip_gap_m'])
        want = s['zip_gap_m'] + v * s['zip_headway_s'] + v * max(0., v - mine) / (2. * s['zip_idm_m_s2'])
        worst = max(worst, s['zip_idm_accel_m_s2'] * ((want / gap) ** 2 - 1.))
    return min(s['zip_brake_cap_m_s2'], worst)


def after_line(v, length, a, vcap):
    """(time, speed) to drive `length` metres from speed v accelerating at `a` up to `vcap`, then at `vcap`."""
    length = max(0., length)
    if v >= vcap or a <= 0.:
        return length / max(v, .5), v
    run_up = (vcap * vcap - v * v) / (2. * a)
    if length <= run_up:
        end = math.sqrt(v * v + 2. * a * length)
        return (end - v) / a, end
    return (vcap - v) / a + (length - run_up) / vcap, vcap


def ease_to_line(distance, line, v0, cap, after, brake, T, floor=0.):
    """The steady speed from which a car arrives at the conflict point, `distance` ahead, at time T (RAMP's
    `ease_m_s2`): it brakes at `brake` from v0 to that speed, holds it to the stop line `line` metres ahead, then
    accelerates at `after` up to `cap`. Returns (steady speed, time to the line, arrival speed), or None when no
    speed between `floor` and the car's own (at most `cap`) does it: T is sooner than driving on allows, or later
    than the slowest steady speed it can reach before the line."""
    def times(u):
        slowing = max(0., v0 - u) / brake
        used = max(0., v0 * v0 - u * u) / (2. * brake)
        t1 = slowing + max(0., line - used) / max(u, .1)
        t2, v2 = after_line(u, distance - line, after, cap)
        return t1 + t2, t1, v2

    top = min(v0, cap)
    low = max(floor, math.sqrt(max(0., v0 * v0 - 2. * brake * line)))      # all its slowing is done before the line
    if low > top or times(top)[0] > T + 1e-9 or times(low)[0] < T - 1e-9:
        return None
    lo, hi = low, top
    for _ in range(40):
        mid = .5 * (lo + hi)
        lo, hi = (mid, hi) if times(mid)[0] >= T else (lo, mid)
    return (lo,) + times(lo)[1:]


def keeps_up(v0, a0, a_end, T, start, keep, s=RAMP):
    """Whether the constant-jerk profile (v0, a0 -> a_end over T) stays within `keep_margin_m_s` of the merge
    gate's reference from time `start` on. `keep` is (reference now, road target now, rise rate): the reference
    rises at that rate to the road target (or falls to it at 2 m/s^2), as the environment's follow gate moves it
    (traffic/highway_flow_rl_v14_follow_gate.py); None: no check."""
    jerk = (a_end - a0) / T if T > 0. else 0.
    return keeps_up_at(lambda tau: v0 + a0 * tau + .5 * jerk * tau * tau, T, start, keep, s)


def keeps_up_at(speed, T, start, keep, s=RAMP):
    """`keeps_up` for any plan: `speed(t)` its speed at time t."""
    if keep is None:
        return True
    ref, road, rise = keep
    tau = max(0., start)
    while tau <= T + 1e-9:
        r = min(road, ref + rise * tau) if ref <= road else max(road, ref - 2. * tau)
        if speed(tau) < r - s['keep_margin_m_s']:
            return False
        tau += .5
    return True


def choose_line(distance, line, v0, vcap, stream, length, kept=None, s=RAMP, keep=None, order=None):
    """`choose` with every slowing done before the stop line, `line` metres ahead (driver v12-ramp): the car reaches
    the line at a speed vc with no braking into it, then accelerates at `after_m_s2` (up to `vcap`) to the conflict
    point, `distance` ahead. The environment's merge gate grades a ramp car on a speed reference that restarts at
    the stop line from the car's speed and then rises at up to 1.5 m/s^2, the car's own top acceleration, so a car
    that slows after the line never catches up (la-sections-01, step ls-03: 121 failing ramp cars of v11-ramp, most
    of their missed samples on a free road at full acceleration). Returns (cost, T, a0, slot, arrival speed, vc)."""
    best, held = None, None
    after = s['after_m_s2']
    for front, rear, lo0, hi0, slot_speed, unasked, front_speed in slots(stream, length, s):
        top = max(min(vcap, slot_speed if slot_speed is not None else vcap), s['min_speed_m_s'])
        cap = max(_front_cap(vcap, front_speed, s), s['min_speed_m_s'])
        for k in range(s['speed_steps']):
            vc = cap - k * (cap - s['min_speed_m_s']) / max(1, s['speed_steps'] - 1)
            t2, v2 = after_line(vc, distance - line, after, cap)
            lo, hi = lo0 + front_wait(front_speed, v2, s), hi0
            if rear is not None and slot_speed is not None:
                dv = max(0., slot_speed - v2)
                hi -= dv * dv / (2. * s['closing_m_s2']) / max(slot_speed, 1.)
            lo, hi = max(lo, t2 + s['step_s']), min(hi, s['horizon_s'])
            if hi < lo:
                continue
            T = math.ceil(lo / s['step_s']) * s['step_s']
            while T <= hi + 1e-9:
                a0, a_end, v_min, v_max = profile(line, v0, vc, T - t2)
                if (-s['brake_m_s2'] <= min(a0, a_end) and max(a0, a_end) <= s['accel_m_s2']
                        and a_end >= -s['line_brake_m_s2']
                        and v_min >= min(s['min_speed_m_s'], v0) - .05 and v_max <= max(vcap, v0) + .5
                        and keeps_up(v0, a0, a_end, T - t2, T - s['keep_window_s'], keep, s)
                        and in_order(lambda at: distance - (travelled(v0, a0, a_end, T - t2, at) if at <= T - t2
                                                            else line + run(vc, after, cap, at - (T - t2))),
                                     front, rear, order, s, v2, (front, rear) == kept)):
                    asked = asked_of(T, unasked, hi0 - hi, rear, slot_speed, v2, s)
                    if (rear in OURS and v2 < s['give_min_speed_m_s'] and slot_speed is not None
                            and slot_speed > v2 + s['crawl_match_m_s']):
                        T += s['step_s']
                        continue
                    cost = max(abs(a0), abs(a_end)) + s['early_weight'] * T + s['slow_weight'] * (top - v2) \
                        + s['give_weight'] * asked
                    if order and s.get('zip_brake_weight') is not None:
                        t1 = T - t2
                        cost += s['zip_brake_weight'] * rear_brake(
                            lambda at: distance - (travelled(v0, a0, a_end, t1, at) if at <= t1
                                                   else line + run(vc, after, cap, at - t1)),
                            lambda at: (speed_on(v0, a0, a_end, t1, at) if at <= t1
                                        else min(cap, vc + after * (at - t1))), rear, order, length, s, T)
                    candidate = (cost, T, a0, (front, rear), v2, vc)
                    if best is None or cost < best[0]:
                        best = candidate
                    if kept is not None and (front, rear) == kept and (held is None or cost < held[0]):
                        held = candidate
                T += s['step_s']
            for a in (s.get('run_up_m_s2') or ()) if vc > v0 + .25 else ():
                # the run-up: `a` to the line speed, steady to the line, then as above
                t1, v1 = after_line(v0, line, a, vc)
                t3, v4 = after_line(v1, distance - line, after, cap)
                T, lo, hi = t1 + t3, lo0 + front_wait(front_speed, v4, s), hi0
                if rear is not None and slot_speed is not None:
                    dv = max(0., slot_speed - v4)
                    hi -= dv * dv / (2. * s['closing_m_s2']) / max(slot_speed, 1.)
                if a > s['accel_m_s2'] or not max(lo, s['step_s']) <= T <= min(hi, s['horizon_s']):
                    continue

                def place(at, a=a, t1=t1, v1=v1):
                    return distance - (run(v0, a, vc, at) if at <= t1 else line + run(v1, after, cap, at - t1))

                def pace(at, a=a, t1=t1, v1=v1):
                    return min(vc, v0 + a * max(0., at)) if at <= t1 else min(cap, v1 + after * (at - t1))

                if not (keeps_up_at(pace, t1, T - s['keep_window_s'], keep, s)
                        and in_order(place, front, rear, order, s, v4, (front, rear) == kept)):
                    continue
                cost = a + s['early_weight'] * T + s['slow_weight'] * (top - v4) \
                    + s['give_weight'] * asked_of(T, unasked, hi0 - hi, rear, slot_speed, v4, s)
                if order and s.get('zip_brake_weight') is not None:
                    cost += s['zip_brake_weight'] * rear_brake(place, pace, rear, order, length, s, T)
                candidate = (cost, T, a, (front, rear), v4, vc)
                if best is None or cost < best[0]:
                    best = candidate
                if kept is not None and (front, rear) == kept and (held is None or cost < held[0]):
                    held = candidate
        for b in s.get('ease_m_s2') or ():
            # easing off: `b` down to a steady speed held to the line, arriving as the slot opens or a little after
            first = math.ceil(max(lo0, s['step_s']) / s['step_s']) * s['step_s']
            for T in (first, first + .5, first + 1.):
                if T > min(hi0, s['horizon_s']) + 1e-9:
                    break
                eased = ease_to_line(distance, line, v0, cap, after, b, T, s['min_speed_m_s'])
                if eased is None:
                    continue
                u, t1, v4 = eased
                hi = hi0
                if rear is not None and slot_speed is not None:
                    dv = max(0., slot_speed - v4)
                    hi -= dv * dv / (2. * s['closing_m_s2']) / max(slot_speed, 1.)
                if T > min(hi, s['horizon_s']) + 1e-9:
                    continue
                if (rear in OURS and v4 < s['give_min_speed_m_s'] and slot_speed is not None
                        and slot_speed > v4 + s['crawl_match_m_s']):
                    continue
                slowing = max(0., v0 - u) / b

                def place(at, u=u, t1=t1, b=b, slowing=slowing):
                    if at <= slowing:
                        return distance - (v0 * at - .5 * b * at * at)
                    if at <= t1:
                        return distance - (v0 * slowing - .5 * b * slowing * slowing + u * (at - slowing))
                    return distance - (line + run(u, after, cap, at - t1))

                def pace(at, u=u, t1=t1, b=b):
                    return max(u, v0 - b * max(0., at)) if at <= t1 else min(cap, u + after * (at - t1))

                if not (keeps_up_at(pace, t1, T - s['keep_window_s'], keep, s)
                        and in_order(place, front, rear, order, s, v4, (front, rear) == kept)):
                    continue
                now = -min(b, (v0 - u) / .5)             # the last 0.5 s of slowing eases off
                cost = abs(now) + s['early_weight'] * T + s['slow_weight'] * (top - v4) \
                    + s['give_weight'] * asked_of(T, unasked, hi0 - hi, rear, slot_speed, v4, s)
                if order and s.get('zip_brake_weight') is not None:
                    cost += s['zip_brake_weight'] * rear_brake(place, pace, rear, order, length, s, T)
                candidate = (cost, T, now, (front, rear), v4, u)
                if best is None or cost < best[0]:
                    best = candidate
                if kept is not None and (front, rear) == kept and (held is None or cost < held[0]):
                    held = candidate
    if held is not None and best is not None and held[0] <= best[0] + s['keep_margin']:
        return held
    return best


def past_line(distance, v0, vcap, stream, length, kept=None, s=RAMP):
    """A car past its stop line (driver v12-ramp): the slot its arrival at full acceleration (`after_m_s2`) falls
    in, the kept slot first, as (cost, T, a0, slot, arrival speed, vc), or None."""
    found = []
    for front, rear, lo, hi, slot_speed, _, front_speed in slots(stream, length, s):
        T, v2 = after_line(v0, distance, s['after_m_s2'], _front_cap(vcap, front_speed, s))
        if rear is not None and slot_speed is not None:
            dv = max(0., slot_speed - v2)
            hi -= dv * dv / (2. * s['closing_m_s2']) / max(slot_speed, 1.)
        if lo <= T <= hi:
            found.append((0. if (front, rear) == kept else 1., T, s['accel_cap_m_s2'] or s['after_m_s2'],
                          (front, rear), v2, v0))
    return min(found) if found else None


class RampMerge(H.RuleExpert):
    """v05, with the ramp merge above (`NAME`)."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser)
        self.ramp = dict(RAMP, **(ramp or {}))
        self._conflict_setting = self.ramp['conflict_m']
        if self._conflict_setting is None:
            self.ramp['conflict_m'] = CONFLICT_FALLBACK_M
        self._ramp_lane, self._ramp_plan, self._why, self._held_target = {}, {}, {}, {}
        self._last_request, self._side_order, self._plan_seen = {}, {}, {}
        self._order_at, self._ahead, self._yield_at = {}, [], {}

    def _new_episode(self, env):
        if str(getattr(env, 'directory', id(env))) != self._episode:     # called at every act; a new episode only
            self._ramp_lane, self._ramp_plan, self._why, self._held_target = {}, {}, {}, {}
            self._last_request, self._side_order, self._plan_seen = {}, {}, {}
            self._yield_at = {}
            if self._conflict_setting is None:
                self.ramp['conflict_m'] = _conflict_for(getattr(env, 'network', None))
        super()._new_episode(env)

    # ------------------------------------------------------------------ the stream at P

    def _stream(self, env, agent, lane, s=None):
        """(time at P, speed, length, id) of every other car that will pass the start of `lane`, sorted."""
        s, me = s or self.ramp, env.states[agent]
        zipper = self._zipper(env, lane) if s['zip_rear_s'] is not None else None
        self._order_at, self._ahead = {}, []
        way = self._distances(env, agent) if s.get('ramp_order') else None
        if zipper is not None:
            via = zipper.get('via')
            junction = env.graph.lanes[via]['length'] if via in getattr(env.graph, 'lanes', {}) else 0.
            mine = self._distances(env, agent).get(lane)
        out = []
        for vehicle, other in env.states.items():
            if vehicle == agent:
                continue
            theirs = self._distances(env, vehicle)
            if me['lane_id'] in theirs and theirs[me['lane_id']] >= 0.:
                continue                                  # behind this car on its own way
            if (way is not None and other['lane_id'] == me['lane_id']
                    and other['lane_position'] < me['lane_position']):
                continue                                  # and behind it on its own lane (`ramp_order`)
            d = theirs.get(lane)
            if d is None:
                continue
            d -= s['conflict_m']
            if d > s['stream_back_m'] or d < -s['stream_past_m']:
                continue
            speed = max(other['speed'], .5)
            plan = self._ramp_plan.get(vehicle)
            planned = plan is not None and abs(plan['t'] - env.time) < .15 and d > 0.
            if planned:
                t = plan['T'] - (env.time - plan['t'])     # a car of ours ahead on the ramp: its own plan
            else:
                t = d / speed
            waits = self._yield_at.get(vehicle) if s['yield_one'] and d > 0. else None
            waits = waits if waits is not None and env.time - waits[0] < .15 and waits[2] != agent else None
            if waits is not None:
                t = max(t, waits[1] - env.time)            # a car of ours giving way to another ramp car: when it
            if (way is not None and other['lane_id'] in way and way[other['lane_id']] < way.get(lane, -math.inf)
                    and (other['lane_id'] != me['lane_id'] or other['lane_position'] > me['lane_position'])):
                # ahead of this car on its own way, before the shared lane: this car arrives after it (`_earliest`)
                self._ahead.append((d, other['speed'], t if planned else None))
            give = 0.
            if vehicle in OURS and vehicle not in self._ramp_plan and d > 0. and waits is None:
                give = min(s['give_max_s'], s['give_share'] * t)
            elif zipper is not None and vehicle not in OURS and d > 0.:
                # hi = t + give - rear_s - length / v in `slots`: with this give, t - zip_rear_s
                give = max(0., s['rear_s'] + other.get('length', 5.) / speed - s['zip_rear_s'])
                reach = max(s['zip_zone_m'] or 0., other['speed'] ** 2 / (2. * s['zip_decel_m_s2']))
                ahead = s['zip_ahead_m'] + max(0., other['speed'] - me['speed'] - s['zip_decel_m_s2'])
                if s['zip_zone_m'] is not None:
                    # its place when it comes within the zone decides (`in_order`), not its arrival time: it will
                    # follow this car. When that is, its distance to the conflict point then, its speed
                    give = max(give, s['zip_follow_s'])
                    zone = min(d, reach + junction - s['conflict_m'])
                    self._order_at[vehicle] = ((d - zone) / speed, zone, other['speed'])
                elif mine is not None and theirs[lane] - junction <= reach and mine + ahead <= theirs[lane]:
                    give = max(give, s['zip_follow_s'])      # SUMO has it following this car
            if s.get('no_give'):
                give = 0.                                 # the entry check (`entry_cost`): a hole nobody has to open
            out.append((t, speed, other.get('length', 5.), vehicle, give))
        out.sort()
        return out

    def _earliest(self, s, vcap):
        """The earliest this car can reach the conflict point behind the cars ahead of it on its own way (RAMP's
        `ramp_order`; None: no such car): after each one's planned arrival if it has a plan, and otherwise after the
        soonest it could get there, at full acceleration from its speed now. Its place over its speed now made a
        car that had slowed for a moment look 25 s away, and the car behind it planned to crawl from the top of
        the ramp (live scene, seed 1, 143.7 s: 16 s lost)."""
        floor = None
        for d, speed, planned in self._ahead:
            if planned is None:
                planned = after_line(speed, d, s['after_m_s2'], max(vcap, speed))[0] if d > 0. else d / max(speed, .5)
            floor = planned if floor is None else max(floor, planned)
        return floor

    @staticmethod
    def _zipper(env, lane):
        """The ramp's entry into `lane` when it is at a SUMO zipper node (marked by la_live.declare_ramp_entries)."""
        entries = getattr(getattr(env, 'graph', None), 'yield_entries', None) or {}
        return next((entry for entry in entries.values() if entry.get('zipper') and entry.get('target') == lane), None)

    def _plan(self, env, agent, state, lane, distance, line=None):
        s = self.ramp
        if s['zip_rear_s'] is not None and s['zip_front_s'] is not None and self._zipper(env, lane) is not None:
            s = dict(s, front_s=s['zip_front_s'])
        vcap = min(self._cap(env, state, lane), self._reach_cap(env, state, distance))
        previous = self._ramp_plan.get(agent)
        kept = previous['slot'] if previous else None
        found, vc, firm = None, None, False
        stream = self._stream(env, agent, lane, s)
        order = self._order_at
        floor = self._earliest(s, vcap)
        if floor is not None:
            s = dict(s, floor_s=min(floor, s['horizon_s'] - s['floor_spare_s']))
        if s.get('commit') and previous is not None:
            due = previous['T'] - (env.time - previous['t'])
            kept = successor(kept, slots(stream, state.get('length', 5.), s), due)
            if kept is not None and due <= s['commit_final_s']:
                s = dict(s, keep_margin=math.inf)
                if s.get('commit_closing_m_s2') is not None:
                    s['closing_m_s2'] = max(s['closing_m_s2'], s['commit_closing_m_s2'])
        if s['line_plan'] and line is not None:
            if line > 0.:
                keep = self._keep(env, agent, state) if s['keep_window_s'] else None
                if keep is not None:
                    found = choose_line(distance, min(line, distance), state['speed'], vcap, stream,
                                        state.get('length', 5.), kept, s, keep, order)
                if found is None:
                    found = choose_line(distance, min(line, distance), state['speed'], vcap, stream,
                                        state.get('length', 5.), kept, s, order=order)
            else:
                found = past_line(distance, state['speed'], vcap, stream, state.get('length', 5.), kept, s)
            if found is not None:
                found, vc = found[:5], found[5]
        if found is None:
            found = choose(distance, state['speed'], vcap, stream, state.get('length', 5.), kept, s, order)
        for tier in ('firm', 'hard'):
            if found is None:
                found = choose(distance, state['speed'], vcap, stream, state.get('length', 5.), kept,
                               dict(s, order_room=False, **s[tier]), self._order_at)
                firm = tier
        if found is None:
            return None, stream
        cost, T, a0, slot, vf = found
        behind, seen, front = set(), False, None
        for item in stream:                              # the slot's rear car and every car after it
            if item[3] == slot[0]:
                front = T - item[0], item[1]             # how far behind its slot's front car it arrives, that car's speed
            if item[3] == slot[1]:
                seen = True
            if seen:
                behind.add(item[3])
        return dict(t=round(env.time, 3), T=T, a0=a0, slot=slot, cost=cost, behind=behind,
                    distance=distance, lane=lane, length=state.get('length', 5.), speed=state['speed'], firm=firm,
                    vf=vf, vc=vc, line=line, front=front), stream

    def entry_cost(self, env, agent, lane_id, position, speed, route, length=5., settings=None):
        """What entering the ramp now would cost: the cost of the best merge plan of a car of ours, were it at
        `position` m on the ramp lane `lane_id` at `speed` now, less the cost of the same car's plan on an empty
        road. The plan is this driver's own (`_plan`), so the cost counts the car's own speed changes, lateness,
        the seconds asked of cars of ours and the braking expected of the SUMO car behind the gap. math.inf: no
        plan within the ordinary limits. None: no opinion (the lane is no ramp entry, or this driver has no line
        plan). The live scene times a car's entry with it (traffic/live_loop.py, SETTINGS' rejoin_cost); nothing
        here drives a car. `settings`: settings of this driver that hold for this check alone (the scene's
        `rejoin_entry`), e.g. wider gaps at the conflict point and `no_give` (no car is asked to give way), so that
        a car enters only for a hole it fits by the environment's following bound; once on the ramp it drives by
        the driver's own settings."""
        entry = (getattr(getattr(env, 'graph', None), 'yield_entries', None) or {}).get(lane_id)
        if entry is None or not self.ramp['line_plan']:
            return None
        target = entry['target']
        state = dict(id=agent, lane_id=lane_id, lane_position=float(position), speed=float(speed), length=length,
                     route=tuple(route), acceleration=0.)
        there, ramp = env.states.get(agent), self.ramp
        self._ramp_plan.pop(agent, None)                     # its last trip's plan, if any
        env.states[agent] = state
        try:
            # the follow gate has no reference for a car not on the road
            self.ramp = dict(ramp, keep_window_s=0., **(settings or {}))
            distance = self._distances(env, agent).get(target)
            if distance is None:
                return None
            distance -= self.ramp['conflict_m']
            line = min(env.graph.lanes[lane_id]['length'] - position, distance)
            plan, _ = self._plan(env, agent, state, target, distance, line)
            s = self.ramp
            if s['zip_rear_s'] is not None and s['zip_front_s'] is not None and self._zipper(env, target) is not None:
                s = dict(s, front_s=s['zip_front_s'])
            vcap = min(self._cap(env, state, target), self._reach_cap(env, state, distance))
            clear = choose_line(distance, line, state['speed'], vcap, [], length, None, s)
            if plan is None or plan.get('firm') or clear is None:
                return math.inf
            return max(0., plan['cost'] - clear[0])
        finally:
            self.ramp = ramp
            if there is None:
                env.states.pop(agent, None)
            else:
                env.states[agent] = there
            getattr(self, '_dist', {}).pop(agent, None)
            self._order_at, self._ahead = {}, []

    def _keep(self, env, agent, state):
        """(reference, road target, rise rate) of the environment's follow gate for this car now, or None when it has
        none or the car is already more than `keep_margin_m_s` under it (no profile could keep up)."""
        cached = ((getattr(env, '_v14_cache', None) or {}).get(agent) or {}).get('target') or {}
        gate = cached.get('follow_gate') or {}
        ref, road, rise = gate.get('reference_m_s'), gate.get('road_target_m_s'), gate.get('rise_m_s2')
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (ref, road, rise)):
            return None
        if state['speed'] < ref - self.ramp['keep_margin_m_s']:
            return None
        return float(ref), float(road), float(rise)

    def _reach_cap(self, env, state, distance):
        """The fastest a car can be at the conflict point `distance` ahead when it may not pass its own lane's speed
        limit before that lane ends: that limit, plus what `accel_m_s2` adds over the road after the lane's end. A plan
        on the Pasadena ramp (limit 20.1 m/s) needed more speed than the limit allowed, lost its slot 54 m before the
        point, braked from 20 m/s into the junction and was hit by a SUMO car (ua-pasadena-36-s2, 96.5-100.5 s)."""
        try:
            limit = env.conn.lane.getMaxSpeed(state['lane_id'])
            remaining = env.conn.lane.getLength(state['lane_id']) - state['lane_position']
        except Exception:
            return math.inf
        after = max(0., distance - remaining)
        return max(0., math.sqrt(limit * limit + 2. * self.ramp['accel_m_s2'] * after) - v3.SETTINGS['speed_margin_m_s'])

    def _cap(self, env, state, lane):
        """The speed a planning car may reach: its free-road speed on the lane it merges into (the user: "go up the
        ramp pretty fast")."""
        try:
            allowed = env.conn.lane.getMaxSpeed(lane)
        except Exception:
            allowed = state.get('allowed_speed', v3.SETTINGS['free_road_m_s'])
        return max(0., min(v3.SETTINGS['free_road_m_s'], allowed) - v3.SETTINGS['speed_margin_m_s'])

    def _pace_term(self, env, agent, state):
        """RAMP's `pace_over_m_s`: the acceleration that brings this car to the speed of the slowest car within
        `pace_range_m` ahead on its own way, plus the margin, eased at `pace_ease_m_s2` at most. None: the setting
        is off, no car is that near, or that car is under `pace_min_m_s` (no stream near its free speed)."""
        s = self.ramp
        over = s.get('pace_over_m_s')
        if over is None:
            return None
        mine, slowest = self._distances(env, agent), None
        approach = s.get('pace_approach_m_s2')
        for vehicle, other in env.states.items():
            start = mine.get(other['lane_id']) if vehicle != agent else None
            if start is None:
                continue
            distance = start + other['lane_position']
            if 0. < distance <= s['pace_range_m']:
                pace = other['speed']
                if approach:
                    # the speed from which this car comes down to that car's speed at `approach` m/s^2 by the time
                    # it is `pace_gap_s` behind it: full speed while the slower car is far, a gentle coast in as it
                    # nears. The bound grows with the distance, so it does not chase whichever car is slowest
                    room = max(0., distance - other.get('length', 5.) - s['pace_gap_s'] * pace)
                    pace = math.sqrt(pace * pace + 2. * approach * room)
                slowest = pace if slowest is None else min(slowest, pace)
        if slowest is None:
            return None
        if slowest < s['pace_min_m_s']:
            if not s.get('pace_floor_cap'):
                return None
            slowest = s['pace_min_m_s']
        return max(-s['pace_ease_m_s2'], s['pace_gain_per_s'] * (slowest + over - state['speed']))

    def _current(self, env, agent):
        plan = self._ramp_plan.get(agent)
        return plan if plan is not None and env.time - plan['t'] < .15 else None

    def _yield_term(self, env, agent, state):
        """A car of ours that a ramp car's plan merges ahead of: the steady acceleration that brings it to the merge
        point no sooner than `rear_s` after that car's rear has passed. None when no plan names it."""
        term, latest, _ = self._yield_calc(env, agent, state)
        self._yield_at.pop(agent, None)
        if latest is not None:
            self._yield_at[agent] = env.time, env.time + latest[0], latest[1]      # for `_stream` (`yield_one`)
        return term

    def _yield_calc(self, env, agent, state):
        """`_yield_term`'s (term, (latest arrival asked, by which ramp car), the ramp cars it takes its place behind
        from their plans). It changes nothing: `projections` needs the last before `_junction` asks for the term."""
        s, term, latest, followed = self.ramp, None, None, set()
        for other, plan in self._ramp_plan.items():
            if other == agent or agent not in plan['behind'] or self._current(env, other) is None:
                continue
            if not plan.get('through') and plan.get('vf', math.inf) < s['give_min_speed_m_s']:
                continue                                 # a slow arrival goes behind this car, not ahead
            distance = self._distances(env, agent).get(plan['lane'])
            distance = None if distance is None else distance - s['conflict_m']
            if distance is None or distance <= 0.:
                continue
            if plan.get('through'):
                # A car driving through goes by where it is now, not by its old plan: its rear clears the conflict
                # point (it is `plan['distance']` from it, negative past it) and then `rear_s`. By the plan's arrival
                # time a car already 31 m past the point at 9 m/s still held the main-road car of ours behind it to a
                # stop (SUMO run fin-adams-24-s1, 43-49 s: 14 of 52 main-road trips stopped, each for about 1.5 s).
                arrive = (plan['distance'] + plan['length']) / max(plan['speed'], 1.) + s['rear_s']
            else:
                arrive = plan['T'] - (env.time - plan['t']) + plan['length'] / max(plan['speed'], 1.) + s['rear_s']
            if arrive <= s['step_s']:
                continue
            a = False
            if s['yield_match']:
                # behind the ramp car at its speed, the environment's following gap after its rear has passed
                pace = max(plan['speed'] if plan.get('through') else plan.get('vf') or plan['speed'], 1.)
                match = min(self._cap(env, state, plan['lane']), pace)
                if s.get('yield_follow'):
                    cap, front = self._cap(env, state, plan['lane']), plan.get('front')
                    if front is not None and front[0] <= s['yield_free_s']:
                        cap = min(cap, max(pace, front[1] + (s['over_front_m_s'] or 0.)))
                    a, arrive, _ = yield_aim(distance, state['speed'], arrive - s['rear_s'], pace, cap, s)
                    if a is not False:
                        followed.add(other)
                else:
                    arrive += (s['yield_gap_m'] + s['yield_gap_s'] * match) / pace - s['rear_s']
                    a, _ = ease_in(distance, state['speed'], arrive, match, s)
            marked = (not s['yield_rear_only'] or a is not None
                      or (plan.get('slot') or (None, None))[1] == agent)
            if marked and (latest is None or arrive > latest[0]):
                latest = arrive, other
            if a is None:
                continue
            if a is False:
                a = 2. * (distance - state['speed'] * arrive) / (arrive * arrive)
            a = max(-s['yield_floor_m_s2'], a)
            term = a if term is None else min(term, a)
        return term, latest, followed

    # ------------------------------------------------------------------ hooks into v05

    def _landing(self, env, agent, state):
        """An upper bound that eases acceleration off before the car reaches its speed target or the car's top speed:
        at most sqrt(2 j dv) with dv the speed still to gain. Without it a car accelerating at 1.3 m/s^2 reached
        26.8 m/s and the environment's ceiling cut the command to -0.1 in one decision, which a PhysX car cannot
        follow (live physics run goal-ramp-03: most flags above 24 m/s)."""
        target, _ = self._target(env, agent, state)
        top = min(target, v3.SETTINGS['free_road_m_s'])
        return math.sqrt(2. * self.ramp['landing_jerk_m_s3'] * max(0., top - state['speed']))

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        s = self.ramp
        if H._NOW.get('agent') in (None, agent):
            self._add(landing=self._landing(env, agent, state))
        lane = entry.get('target_lane') if entry.get('known') and entry.get('entry_active') else None
        lane = lane or self._ramp_lane.get(agent)
        distance = self._distances(env, agent).get(lane) if lane else None
        distance = None if distance is None else distance - s['conflict_m']
        if lane is None or in_maneuver or distance is None or state['lane_id'] == lane:
            self._why[agent] = dict(lane=lane, maneuver=bool(in_maneuver), distance=distance,
                                    on=state['lane_id'], kept=self._ramp_lane.get(agent))
            self._ramp_lane.pop(agent, None)
            self._ramp_plan.pop(agent, None)
            term = self._yield_term(env, agent, state)
            if term is not None:
                self._add(yield_ramp=term)
            pace = self._pace_term(env, agent, state)
            if pace is not None:
                self._add(pace=pace)
            return super()._junction(env, agent, state, entry, rears, in_maneuver)
        self._why.pop(agent, None)
        if distance > s['range_m']:
            return self._fallback(env, agent, state, entry, rears, in_maneuver, 'far')
        self._ramp_lane[agent] = lane
        previous = self._ramp_plan.get(agent)
        if distance <= s['min_distance_m']:
            # Short of the point with its slot still ahead in time, a car holds there and keeps its plan: a car planned
            # to stop at the point behind a car of ours (the 'hard' tier, arrival speed 0) crept to 0.8 m, counted as
            # past, drove through and met that car at 26 m/s (SUMO uc-centre-24-s1, 250.8-254.8 s, December 6).
            remaining = None if previous is None else previous['T'] - (env.time - previous['t'])
            if (distance > 0. and previous is not None and not previous.get('through')
                    and remaining > s['through_early_s']):
                plan = dict(previous, t=round(env.time, 3), T=remaining, speed=state['speed'], distance=distance)
                self._ramp_plan[agent] = plan
                self._add(ramp_hold=v3.idm_interaction(state['speed'], 0., max(distance, s['side_gap_floor_m'])))
                self._why[agent] = dict(hold=True, early=round(remaining, 2), to_conflict_m=round(distance, 2),
                                        on=state['lane_id'])
                return self._decision(env, agent, state, entry, plan, distance, None)
            # past the conflict point: the slot is taken, the car drives through on its leaders (never v05's stop)
            if previous is None:                         # it came in without a plan: through, on its leaders and
                previous = dict(t=env.time, T=0., a0=0., slot=(None, None), cost=0., behind=set(),   # `_alongside`
                                distance=distance, lane=lane, length=state.get('length', 5.), speed=state['speed'])
            plan = dict(previous, t=round(env.time, 3), T=max(0., previous['T'] - (env.time - previous['t'])),
                        speed=state['speed'], through=True, distance=distance)
            self._ramp_plan[agent] = plan
            return self._decision(env, agent, state, entry, plan, distance, None)
        plan, stream = self._plan(env, agent, state, lane, distance, entry.get('distance_to_start_m'))
        if plan is None:
            self._ramp_plan.pop(agent, None)
            decision = self._fallback(env, agent, state, entry, rears, in_maneuver, 'no slot', stream,
                                      inputs=dict(d=round(distance, 2), v=round(state['speed'], 2),
                                                  cap=round(self._cap(env, state, lane), 2),
                                                  cars=[(round(a, 2), round(b, 2), round(c, 1), d, round(g, 2))
                                                        for a, b, c, d, g in stream]))
            # With no slot and the conflict point within comfortable stopping reach (`hold_m_s2`, plus `hold_m`), the
            # car slows to hold short of it: past its stop line v05 has no rule and a car drove on into the point
            # ahead of a car of ours at 16 m/s (SUMO check la-ramp9v-36-s2, 87.7 s), and v05's rule before the line
            # let a car at 13 m/s run on towards a crawling queue until it was too late to stop (la-ramp9w-36-s2,
            # 265.3 s). Both junction collisions. Holding from any distance stopped PhysX cars on the junction's 6.4%
            # upgrade (live physics run goal-ramp-10: 322 stalled decisions, one car rolling back).
            reach = state['speed'] ** 2 / (2. * s['hold_m_s2']) + s['hold_m']
            room = distance - s['min_distance_m'] - s['hold_short_m']
            stop_room = distance if s['dilemma_at_point'] else room
            if (s['dilemma_m_s2'] is not None and state['speed'] > max(0., s['dilemma_min_m_s'])
                    and state['speed'] ** 2 / (2. * max(stop_room, 1e-3)) > s['dilemma_m_s2']):
                # it cannot stop short: through on its leaders, as a car past the point (see RAMP's dilemma_m_s2)
                plan = dict(t=round(env.time, 3), T=0., a0=0., slot=(None, None), cost=0., behind=set(), distance=distance,
                            lane=lane, length=state.get('length', 5.), speed=state['speed'], through=True, dilemma=True)
                self._ramp_plan[agent] = plan
                self._why[agent] = dict(dilemma=True, to_conflict_m=round(distance, 2), on=state['lane_id'])
                return self._decision(env, agent, state, entry, plan, distance, None)
            if decision is None or distance <= reach:
                # short of `min_distance_m` plus `hold_short_m`: a hold aimed 0.5 m short of the point let a ramp car
                # creep to 0.55 m, inside the 1 m where a car counts as past the point and drives through, in front of a
                # car of ours on the main road at 16.8 m/s (SUMO ub-adams-24-s1, 77.1-81.2 s, December 6: a collision)
                room = distance - s['min_distance_m'] - s['hold_short_m']
                self._add(ramp_hold=v3.idm_interaction(state['speed'], 0., max(room, s['side_gap_floor_m'])))
                due = [item[0] for item in stream if item[0] > -1.]
                self._why[agent] = dict(hold=True, to_conflict_m=round(distance, 2), on=state['lane_id'],
                                        next_s=round(min(due), 2) if due else None)
            return decision
        self._ramp_plan[agent] = plan
        self._add(ramp=plan['a0'])
        return self._decision(env, agent, state, entry, plan, distance, stream)

    def _decision(self, env, agent, state, entry, plan, distance, stream):
        decision = dict(committed=True, dilemma=False, arrive_s=round(plan['T'], 2), go_s=0.,
                        entry_m_s=round(state['speed'], 2), hold_m_s=None, stop_need=None, rear=None,
                        gap_at_entry=None, response=None, waited_for=None, kept=False,
                        stop_line=entry.get('distance_to_start_m') or 0.,
                        ramp=dict(to_conflict_m=round(distance, 2), T=round(plan['T'], 2), a0=round(plan['a0'], 3),
                                  front=plan['slot'][0], rear=plan['slot'][1], cost=round(plan['cost'], 3),
                                  stream=None if stream is None else len(stream), through=plan.get('through', False),
                                  firm=plan.get('firm', False), vf=round(plan.get('vf', 0.), 2)))
        self._commit[agent] = decision
        return decision

    def _fallback(self, env, agent, state, entry, rears, in_maneuver, why, stream=None, inputs=None):
        """v05's own junction rule, with the reason in its record."""
        decision = super()._junction(env, agent, state, entry, rears, in_maneuver)
        if decision is not None:
            decision = dict(decision, ramp=dict(none=why, stream=None if stream is None else len(stream),
                                                **(inputs or {})))
            if self._commit.get(agent) is not None:
                self._commit[agent] = decision
        return decision

    def _add(self, **terms):
        H._NOW['extra'] = dict(H._NOW.get('extra') or {}, **terms)
        self._ramp_extra = True

    def _target(self, env, agent, state):
        """A car with a ramp plan aims at its free-road speed: the plan sets how fast it reaches the merge point. The
        environment's merge speed target asks a car near its line for almost nothing (a live run: 0.01 m/s, the car
        stood with a plan to go)."""
        plan = self._current(env, agent)
        if plan is not None:
            self._plan_seen[agent] = (env.time, plan['lane'])
            return self._cap(env, state, plan['lane']), 'ramp'
        seen = self._plan_seen.get(agent)
        if seen is not None and self.ramp['keep_target_s'] > 0. and env.time - seen[0] <= self.ramp['keep_target_s']:
            return self._cap(env, state, seen[1]), 'ramp-kept'
        target, source = super()._target(env, agent, state)
        # The environment's speed target drops out for single decisions (its cache not eligible), and v3's
        # free-road speed is 0.3 m/s lower, so the command jumped by 0.6 m/s^2 and back at cruise: about 7% of
        # PhysX decisions above 24 m/s missed the command by more than 0.05 m/s^2 (live physics run goal-ramp-01).
        # The last target from the environment is kept for `target_hold_s` when it drops out.
        if source == 'v14':
            self._held_target[agent] = (env.time, target)
        else:
            held = self._held_target.get(agent)
            if held is not None and env.time - held[0] <= self.ramp['target_hold_s'] + 1e-9:
                return held[1], 'v14-held'
        return target, source

    def _alongside(self, env, agent):
        """The following term behind every car that is nearer than this car to a lane both will drive onto, while this
        car is within conflict_m + side_zone_m of it, at any speed (v3's projections leave out cars under 3 m/s and
        any whose gap at the shared lane would be under zero: two cars of ours met alongside in the junction)."""
        s, me = self.ramp, env.states[agent]
        reach = s['conflict_m'] + max(s['side_zone_m'], s['side_zone_s'] * me['speed'])
        mine = self._distances(env, agent)
        ahead = sorted((d, lane) for lane, d in mine.items() if 0. <= d <= reach and lane != me['lane_id'])
        if not ahead:
            return None
        side = None
        for vehicle, other in env.states.items():
            if (vehicle == agent or other['lane_id'] == me['lane_id']
                    or math.hypot(other['x'] - me['x'], other['y'] - me['y']) > 2. * reach):
                continue
            theirs = self._distances(env, vehicle)
            if me['lane_id'] in theirs:
                continue                                  # behind this car on its own way
            shared = next((lane for _, lane in ahead if lane in theirs), None)
            if shared is None or theirs[shared] > reach:
                continue
            # The order of a pair is settled once and kept while both are in the zone: two cars crawling side by side
            # swapped order as one crept ahead, and the one now behind stopped (live physics run goal-ramp-06, 111.5 s
            # and 246.5 s: each yielded in turn).
            # Only between two cars of ours, which both read the same order; a SUMO car is followed whenever it is
            # nearer, since it yields to nothing.
            nearer = theirs[shared] < mine[shared] or (theirs[shared] == mine[shared] and vehicle < agent)
            leader = vehicle if nearer else agent
            # A ramp plan of either car settles it first (the car of ours on the main road is easing off for it in
            # `_yield_term`; the kept order alone made the ramp car wait for a car that was waiting for it: SUMO
            # check la-ramp9s-24, 46.9 s).
            # Both only while both cars are short of the conflict point: past it the lanes overlap, and a car there
            # that yielded stopped across the other's lane (SUMO check la-ramp9u-36, 183.5 s: a junction collision).
            # Past it, the car nearer the shared lane goes first.
            if vehicle in OURS:
                pair = frozenset((agent, vehicle))
                kept = self._side_order.get(pair)
                before = min(mine[shared], theirs[shared]) > s['conflict_m']
                planned = self._planned_order(env, agent, vehicle) if before else None
                recent = kept is not None and env.time - kept[1] <= s['side_keep_s'] + 1e-9
                if planned is not None:
                    leader = planned
                elif before and recent:
                    leader = kept[0]
                elif recent and leader != kept[0] and abs(mine[shared] - theirs[shared]) < s['side_switch_m']:
                    # past the point the nearer car goes first, but a pair level within side_switch_m keeps its order:
                    # nearness flipped as the faster car drew level, each had braked or sped up for the other, the rate
                    # band held both, and they met at 2.6 and 3.8 m/s (SUMO rq-nwloop-36-s1, 276.2-276.8 s, December 6)
                    leader = kept[0]
                self._side_order[pair] = (leader, env.time)
            if leader != vehicle:
                continue                                  # this car goes first
            gap = mine[shared] - theirs[shared] - other.get('length', 5.)
            # the road left before the two ways meet is room too: the order has to be sorted out by then
            gap += max(0., mine[shared] - s['conflict_m'])
            term = v3.idm_interaction(me['speed'], other['speed'], max(gap, s['side_gap_floor_m']))
            side = term if side is None else min(side, term)
        return side

    def _planned_order(self, env, a, b):
        """Which of two cars goes first by a current ramp plan of either (None when neither plans the other)."""
        for x, y in ((a, b), (b, a)):
            plan = self._ramp_plan.get(x)
            if plan is None or env.time - plan['t'] > 0.3:
                continue
            if y in plan['behind']:
                return x
            if plan['slot'][0] == y:
                return y
        return None

    def projections(self, env, agent):
        leaders, rears = super().projections(env, agent)
        side = self._alongside(env, agent)
        if side is not None and H._NOW.get('agent') in (None, agent):    # only for the car being decided
            self._add(side=side)
        plan = self._ramp_plan.get(agent)
        if plan is not None and leaders:
            leaders = [leader for leader in leaders if leader[3] not in plan['behind']]
        elif plan is None and leaders and self.ramp.get('yield_follow') and H._NOW.get('agent') in (None, agent):
            # it takes its place behind these ramp cars from their plans (`_yield_term`), not from v3's projection
            followed = self._yield_calc(env, agent, env.states[agent])[2]
            if followed:
                leaders = [leader for leader in leaders if leader[3] not in followed]
        return leaders, rears

    def _smooth(self, env, agent, request, record):
        """When only the free-road term binds (no car to follow, no merge plan, nothing braking), the command rises
        by at most `free_rate_m_s2` per decision: a PhysX car missed small steps of the free-road command at cruise
        (live physics run goal-ramp-02: 4% of its decisions above 24 m/s). A falling command is never held up (the
        first version slowed falls too and kept a car at +1.2 m/s^2 into its top speed: run goal-ramp-04). Any
        other binding term keeps v12's band."""
        terms = record.get('terms') or {}
        previous = self._last_request.get(agent)
        self._last_request[agent] = (env.time, request)
        if not terms or previous is None or env.time - previous[0] > .15:
            return request, record
        binding = min(terms, key=terms.get)
        low = self.ramp['smooth_min_m_s']
        if low is not None and env.states[agent]['speed'] < low:
            return request, record
        if binding != 'free' or request <= previous[1] + self.ramp['free_rate_m_s2']:
            return request, record                       # only a rise is slowed; v12's band brings a command down
        smoothed = previous[1] + self.ramp['free_rate_m_s2']
        if not self.ramp['smooth_below_zero']:
            smoothed = max(smoothed, min(request, 0.))   # braking eases off as v12's band allows; only a rise above 0 is slowed
            if smoothed >= request:
                return request, record
        self._last_request[agent] = (env.time, smoothed)
        return smoothed, dict(record, request=round(smoothed, 4), smoothed_from=round(request, 4))

    def _coast(self, request, record):
        """v3's coasting without its step (`coast_blend_m_s2`). Applies only where v12's compose coasted and nothing
        after it changed the request; the result is never above v3's (it brakes the same or a little more)."""
        s = H.v11.SETTINGS
        terms = record.get('terms') or {}
        idm, measured, ceiling = terms.get('idm'), record.get('a'), record.get('ceiling')
        knee = -self.ramp['coast_blend_m_s2']
        if (idm is None or measured is None or ceiling is None or record.get('pull_away')
                or not -s['gentle_brake_m_s2'] <= idm < knee
                or any(v < -s['coast_m_s2'] for k, v in terms.items() if k != 'idm')):
            return request, record

        def finish(wanted):                       # v5's compose after `wanted`: the rate band, the ceiling, limits
            banded = max(measured - s['rate_m_s2'], min(measured + s['rate_m_s2'], wanted))
            return max(-4.5, min(2., min(banded, ceiling - s['ceiling_margin_m_s2'])))

        if abs(finish(-s['coast_m_s2']) - request) > 1e-3:
            return request, record                 # something after compose set the request: left as it is
        share = (knee - idm) / (knee + s['gentle_brake_m_s2'])
        blended = finish(-s['coast_m_s2'] + share * (idm + s['coast_m_s2']))
        return blended, dict(record, request=round(blended, 4), coast_from=round(request, 4))

    def _relaxed(self, env, agent, request, record):
        """RAMP's `follow_cah`: the request with IDM's term behind each leader replaced by the ACC model's
        (`acc_term`), where that is what set it. Every other term stands, the environment's following bound among
        them, and so do v12's coasting, rate band and ceiling. Left alone when the leaders in the record do not give
        the IDM term back, or when something after v12's compose set the request."""
        s, v = self.ramp, H.v11.SETTINGS
        terms, named = record.get('terms') or {}, record.get('leaders') or []
        idm, measured, ceiling = terms.get('idm'), record.get('a'), record.get('ceiling')
        if not s.get('follow_cah') or idm is None or not named or measured is None or ceiling is None:
            return request, record
        speed, plain, eased = env.states[agent]['speed'], [], []
        for _, vehicle, gap in named:
            other = env.states.get(vehicle)
            if other is None:
                return request, record
            base = v3.idm_interaction(speed, other['speed'], gap, s=v)
            plain.append(base)
            eased.append(acc_term(base, speed, other['speed'], other.get('acceleration', 0.), gap, s,
                                  v['idm_max_m_s2'], v['idm_comfort_m_s2'])
                         if s['follow_cah'] == 'all' or vehicle in OURS else base)
        if abs(min(plain) - idm) > .01 * max(1., abs(idm)) or min(eased) <= idm + 1e-3:
            return request, record

        def finish(values):                       # v11's compose from its terms on
            wanted = min(values.values())
            if (-v['gentle_brake_m_s2'] <= values['idm'] < -v['coast_m_s2']
                    and all(x >= -v['coast_m_s2'] for k, x in values.items() if k != 'idm')):
                wanted = -v['coast_m_s2']
            if record.get('pull_away'):
                wanted = max(wanted, v['pull_away_m_s2'])
            banded = max(measured - v['rate_m_s2'], min(measured + v['rate_m_s2'], wanted))
            return max(-4.5, min(2., min(banded, ceiling - v['ceiling_margin_m_s2'])))

        if abs(finish(terms) - request) > 1e-3:
            return request, record                 # something after compose set the request: left as it is
        new = dict(terms, idm=round(min(eased), 4))
        relaxed = finish(new)
        if relaxed <= request + 1e-6:
            return request, record
        return relaxed, dict(record, terms=new, request=round(relaxed, 4), idm_plain=idm,
                             relaxed_from=round(request, 4))

    def _held(self, agent, request, record):
        """v3's pull-away floor (`pull_away_m_s2` once a car has stood 1 s with a free road ahead) does not see this
        layer's hold short of the conflict point. With no slot, a ramp car held 1.3 m short (ramp_hold -237 m/s^2)
        crept on at 0.6 m/s^2 into the 1 m where a car counts as past the point, entered the main road's lane 2.5 s
        before a car at 20 m/s and was hit (SUMO check fz-nwloop-24-s1, agent_15, 241 s). While the hold asks for less
        than the floor, the request is the hold itself (at most 4.5 m/s^2 of braking, under the ceiling; the rate band
        left out, since from 0.9 m/s it could not stop the car in 1.3 m), unless the hold has no slot and the next
        main-road car is due at the point more than `hold_go_s` away: then v3's floor stands. Holding always left ramp
        cars standing up to 32 s, since a car stopped at the point rarely finds the gap its slow entry needs (a 20 m/s
        car closing on it); v3's creep was what let them in (32-run check, December 6). Letting this layer's side and
        plan terms beat the floor too left cars standing up to 198 s (two cars each waiting for the other)."""
        s = H.v11.SETTINGS
        terms = record.get('terms') or {}
        hold, ceiling = terms.get('ramp_hold'), record.get('ceiling')
        if not record.get('pull_away') or hold is None or hold >= s['pull_away_m_s2'] or ceiling is None:
            return request, record
        why = self._why.get(agent) or {}
        if 'next_s' in why and (why['next_s'] is None or why['next_s'] > self.ramp['hold_go_s']):
            return request, record
        wanted = min(v for v in terms.values() if v is not None)
        held = max(-4.5, min(2., wanted, ceiling - s['ceiling_margin_m_s2']))
        if held >= request:
            return request, record
        return held, dict(record, request=round(held, 4), held_from=round(request, 4))

    def _pull_away(self, env, agent, request, record):
        """A stopped car that no term holds asks at least `creep_m_s2`. v12's rate band anchors the request on the
        measured acceleration, which on a stopped PhysX car is noise: a car on Pasadena's 5.5% downgrade measured
        -0.05 to -0.96 m/s^2 while pulling away, so the band gave 0.24 (zeroed by the creep rule) or less, the brake
        hold came back on and it stood 20 s with the road clear (live physics run fix2-pasadena-01, agent_20, 274 s)."""
        s = self.ramp
        if env.states[agent]['speed'] >= s['stop_m_s'] or request >= s['creep_m_s2']:
            return request, record
        terms = record.get('terms') or {}
        ceiling = record.get('ceiling')
        wanted = min((v for v in terms.values() if v is not None), default=None)
        if (wanted is None or wanted < s['creep_m_s2'] or ceiling is None
                or ceiling - H.v11.SETTINGS['ceiling_margin_m_s2'] < s['creep_m_s2']):
            return request, record
        return s['creep_m_s2'], dict(record, request=s['creep_m_s2'], start_from=round(request, 4))

    def _make_room(self, env, agent, record):
        """The ramp car this car of ours should move left for (RAMP's `make_room`), or None."""
        s = self.ramp
        if (not s['make_room'] or record.get('lane') or record.get('maneuver') or record.get('mandatory') is not None
                or not (record.get('mask') or [0, 1, 0])[2] or agent in self._ramp_plan):
            return None
        state, mine = env.states[agent], self._distances(env, agent)
        for other, plan in self._ramp_plan.items():
            if other == agent or agent not in plan['behind'] or self._current(env, other) is None:
                continue
            distance = mine.get(plan['lane'])
            if distance is None or env.states[other]['lane_id'] in mine:
                continue                                 # not on its way to that lane, or behind the ramp car itself
            distance -= s['conflict_m']
            if not s['room_near_m'] <= distance <= s['room_far_m']:
                continue
            after = distance / max(state['speed'], 1.) - (plan['T'] - (env.time - plan['t']))
            if not -s['rear_s'] <= after <= s['room_window_s']:
                continue
            from traffic.highway_flow_context import flow_context
            context = env._context(agent)
            if not context['lane_exists']['left']:
                return None
            left = flow_context(env.graph, state, env.states)['corridors']['left']
            if left['lane_id'] is None or not left['route'].get('reachable'):
                return None
            neighbors = context['neighbors']['left']
            ok, detail = v3.lane_change_ok(state['speed'], neighbors['front'], neighbors['rear'])
            return dict(for_car=other, to_conflict_m=round(distance, 1), after_s=round(after, 2), **detail) if ok else None
        return None

    def _urgent(self, env, agent, request, record):
        """Braking past the rate band when a following term asks for hard braking (see RAMP's urgent_below_m_s2)."""
        s = self.ramp
        if s['urgent_below_m_s2'] is None or env.states[agent]['speed'] < s['urgent_min_m_s']:
            return request, record
        terms = record.get('terms') or {}
        wanted = min((v for k, v in terms.items() if k in URGENT_TERMS and v is not None), default=None)
        if wanted is None or wanted >= -s['urgent_below_m_s2'] or wanted >= request - s['urgent_gap_m_s2']:
            return request, record
        measured = env.states[agent].get('acceleration', 0.)
        urgent = max(wanted, measured - s['urgent_rate_m_s2'], -4.5)
        if urgent >= request:
            return request, record
        return urgent, dict(record, request=round(urgent, 4), urgent_from=round(request, 4))

    def decide(self, env, agent, ceiling):
        self._ramp_extra = False
        try:
            request, lane, record = super().decide(env, agent, ceiling)
            request, record = self._relaxed(env, agent, request, record)
            request, record = self._held(agent, request, record)
            request, record = self._coast(request, record)
            request, record = self._smooth(env, agent, request, record)
            request, record = self._urgent(env, agent, request, record)
            request, record = self._pull_away(env, agent, request, record)
            if (env.states[agent]['speed'] < self.ramp['stop_m_s']
                    and 0. < request < self.ramp['creep_m_s2']):
                request, record = 0., dict(record, request=0., creep_from=round(request, 4))
            # nor asks for more braking than its speed allows in one decision: a PhysX car standing still that asked
            # -0.3 m/s^2 was flagged at every decision while it waited (254 of the NW-loop run's 1,030 flags were on
            # stopped cars; slip-nwloop-01, December 6). The physics controller holds a car on the brake at 0.
            floor = -env.states[agent]['speed'] / self.ramp['step_s']
            if request < floor:
                request, record = floor, dict(record, request=round(floor, 4), stopped_from=round(request, 4))
            cap = self.ramp['accel_cap_m_s2']
            if cap is not None and request > cap:
                request, record = cap, dict(record, request=cap, capped_from=round(request, 4))
            room = self._make_room(env, agent, record)
            if room is not None:
                lane, record = 1, dict(record, lane=1, reason='make room', room=room)
            why = self._why.get(agent)
            if why is not None and env.states[agent]['lane_id'].startswith(':'):
                record = dict(record, ramp_why=why)
            return request, lane, record
        finally:
            if self._ramp_extra:
                H._NOW.pop('extra', None)
                self._ramp_extra = False


NAME_V10 = 'rule:hivemind-v10-ramp'
RAMP_V10 = dict(smooth_below_zero=False, dilemma_m_s2=4.5)


class RampMergeV10(RampMerge):
    """Driver v10-ramp: v09-ramp, with `_smooth` slowing only a rise above zero (RAMP's `smooth_below_zero`) and no
    hold for a car that cannot stop short of the conflict point at 4.5 m/s^2 (RAMP's `dilemma_m_s2`)."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V10, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V10, **(ramp or {})))


NAME_V11 = 'rule:hivemind-v11-ramp'
RAMP_V11 = dict(RAMP_V10, dilemma_at_point=True, dilemma_min_m_s=8.)


class RampMergeV11(RampMerge):
    """Driver v11-ramp: v10-ramp, with the dilemma judged to the conflict point itself and only at 8 m/s or more."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V11, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V11, **(ramp or {})))


NAME_V12 = 'rule:hivemind-v12-ramp'
RAMP_V12 = dict(RAMP_V11, line_plan=True, smooth_min_m_s=15., urgent_rate_m_s2=0.49, keep_target_s=10.,
                keep_window_s=9.)


class RampMergeV12(RampMerge):
    """Driver v12-ramp: v11-ramp, with its slowing planned before the stop line and full acceleration after it
    (RAMP's `line_plan`), and no smoothing of a free-road rise under 15 m/s (RAMP's `smooth_min_m_s`)."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V12, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V12, **(ramp or {})))


NAME_V13 = 'rule:hivemind-v13-ramp'
RAMP_V13 = dict(RAMP_V12, gate_before_line=True)


class RampMergeV13(RampMergeV12):
    """Driver v13-ramp (development): v12-ramp, but before its stop line a ramp car drives to the environment's own
    gap target (the follow gate's road target, the speed the merge gate's reference rises to) instead of its own
    slot plan or v05's wait at the line; past the line it is v12-ramp. The merge gate grades the approach against
    that target, and expert v12 and v05 fail where they wait at the line while it says go (la-sections-01, step
    ls-01: 918 of v05's 952 missed samples, before the line)."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V13, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V13, **(ramp or {})))

    @staticmethod
    def _gate(env, agent):
        cached = ((getattr(env, '_v14_cache', None) or {}).get(agent) or {}).get('target') or {}
        return cached.get('follow_gate') or {}

    def _target(self, env, agent, state):
        gate = self._gate(env, agent)
        road = gate.get('road_target_m_s')
        if gate.get('yield_entry') and isinstance(road, (int, float)) and math.isfinite(road):
            return float(road), 'gate'
        return super()._target(env, agent, state)

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        line = entry.get('distance_to_start_m') if entry.get('known') and entry.get('entry_active') else None
        if line is not None and line > 0. and self._gate(env, agent).get('yield_entry'):
            if H._NOW.get('agent') in (None, agent):
                self._add(landing=self._landing(env, agent, state))
            self._ramp_plan.pop(agent, None)
            self._why[agent] = dict(gate=True, line=round(line, 2))
            return None
        return super()._junction(env, agent, state, entry, rears, in_maneuver)


NAME_V14 = 'rule:hivemind-v14-ramp'
# give_max_s 2.0, not v12's 3.0: in the live scene (2,000 cars, 24 ours, eight seeds of 180 s) a main-road car of ours
# asked for up to 3 s held the right lane at 21 to 23 mph for one ramp car after another, and the ramp jammed behind
# it; with 2 s the ramp passes under 11 mph are as few as before the zipper planning (3, against 11 with 3 s)
RAMP_V14 = dict(RAMP_V12, zip_rear_s=0.5, zip_front_s=0.8, over_front_m_s=2.0, zip_keep_m=0.5, zip_brake_weight=1.0,
                run_up_m_s2=(1.5, 1.0), give_max_s=2.0)


class RampMergeV14(RampMerge):
    """Driver v14-ramp (development): v12-ramp, planning for SUMO's zipper rule where the merge node is one (RAMP's
    `zip_rear_s` and the settings after it): it takes its place by where it is when a main-road car comes within
    reach of the junction, keeps a place once taken, runs up to the ramp's speed early and counts the braking it
    asks of the car behind. Where the merge node is not a zipper its plans are v12-ramp's, but for the run-up and
    the arrival no more than 2 m/s faster than the car ahead. Staged merges on the Adams ramp (SUMO, 48 scenes,
    documentation/ramp-zipper-driver-v01.md): against v09-ramp as the live scene ran it, hard-braking steps 323 to
    12, lowest speed 7 to 20 mph. The live SUMO scene's driver at a zipper node (traffic/live_loop.ZIPPER_DRIVER);
    not tested on benchmark rows or in physics."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V14, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V14, **(ramp or {})))


NAME_V15 = 'rule:hivemind-v15-ramp'
# yield_gap_s 1.1, not the environment's 1.5: the ramp car is speeding up as it merges, so the gap behind it opens by
# itself, and the environment's own bound still holds the car behind to 1.5 s. At 1.5 the main-road car gave up
# 0.4 s more at every merge and the cars through the merge area fell from 1,185 to 1,150 an hour (16 seeds of the live
# scene, December 7); at 1.1 they were 1,188 and the area's delay 5,690 s against 6,161 s.
RAMP_V15 = dict(RAMP_V14, ramp_order=True, commit=True, keep_margin=1.0, commit_final_s=4.0,
                yield_match=True, yield_one=True, yield_gap_s=1.1)


class RampMergeV15(RampMerge):
    """Driver v15-ramp (development): v14-ramp, with the ramp's own order kept (RAMP's `ramp_order`), the slot once
    chosen held (`commit`), and a main-road car of ours giving way to one ramp car at a time and back at that car's
    speed by the merge point (`yield_one`, `yield_match`). documentation/ramp-commit-driver-v01.md."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V15, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V15, **(ramp or {})))


NAME_V16 = 'rule:hivemind-v16-ramp'
RAMP_V16 = dict(RAMP_V15, yield_rear_only=True)


class RampMergeV16(RampMerge):
    """Driver v16-ramp (development): v15-ramp, with a main-road car of ours counted as giving way to a ramp car
    only when it is the rear car of that ramp car's slot or is asked to slow for it (RAMP's `yield_rear_only`).
    v15-ramp counted every car of ours behind the slot, so the next ramp car found none of them willing to give
    and, beside a line of our cars, lost slot after slot and stopped at the end of the ramp.
    documentation/ramp-stall-driver-v01.md."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V16, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V16, **(ramp or {})))


NAME_V17 = 'rule:hivemind-v17-ramp'
# front_bound_m_s 0.0, not 1.0: with a 1 m/s margin the ramp cars slowed more on the ramp for the wider gap (16 seeds
# of the live scene, December 8: ramp passes that lost 20 mph or more 14 against 2, passes under 30 mph 75 against 65)
RAMP_V17 = dict(RAMP_V16, yield_follow=True, yield_early=True, follow_cah='ours', own_need=True, front_bound_m_s=0.)


class RampMergeV17(RampMerge):
    """Driver v17-ramp (development): v16-ramp, with a main-road car of ours taking its place behind a ramp car from
    that car's plan, early and at the least braking, in place of the base driver's late constant-speed projection
    (RAMP's `yield_follow`, `yield_early`); its following term behind a car of ours eased as the ACC model of
    Kesting, Treiber and Helbing (2010) eases it (`follow_cah`); a plan counting what it really asks of a car of
    ours behind its slot (`own_need`); and a line plan leaving the gap the environment's following bound needs
    behind the slot's front car (`front_bound_m_s`). The live SUMO scene's driver at a zipper node, together with
    the scene's timed entry (traffic/live_loop.SETTINGS' rejoin_cost). On 16 seeds of that scene no setting was
    chosen on, against v16-ramp: passes through the merge area that lost 10 mph or more 370 to 243, firm braking
    178 to 73, hard braking 61 to 25 (ramp cars 15 to 0), no collision. documentation/merge-slowdowns-v01.md.
    Not tested on benchmark rows or in physics."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V17, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V17, **(ramp or {})))


NAME_V18 = 'rule:hivemind-v18-ramp'
RAMP_V18 = dict(RAMP_V17, pace_over_m_s=.5)


class RampMergeV18(RampMerge):
    """Driver v18-ramp (development): v17-ramp, with a car of ours that is not planning a merge keeping to the pace
    of the stream ahead of it (RAMP's `pace_over_m_s`): no faster than the slowest car within 250 m ahead on its own
    way plus 0.5 m/s, while that car is at 45 mph or more. v17-ramp's main-road cars ran at 60 mph into a lane whose
    SUMO cars run at 48 to 54 mph and settled behind them 10 mph or more slower, at the merge or just past it. The
    idea is speed harmonisation, an equipped car taking the speed of the traffic ahead early instead of closing on
    it and braking (Malikopoulos, Hong, Park, Lee and Ryu 2019; FHWA-HRT-16-023, 2016). The live SUMO scene's
    driver at a zipper node. On 64 seeds of that scene no setting was chosen on (297 to 360), against v17-ramp with
    the same scene settings: passes through the merge area that lost 5 mph or more 205 to 62 (44 seeds lower, 12
    higher), 10 mph or more 7 to 2 (main-road cars of ours 5 to 0), hard-braking passes 44 to 28, no collision; the
    cost is speed, 53.0 to 51.7 mph through the area, and 7% fewer passes through the joined lane.
    documentation/merge-slowdowns-v01.md. Not tested on benchmark rows or in physics."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V18, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V18, **(ramp or {})))


NAME_V19 = 'rule:hivemind-v19-ramp'
RAMP_V19 = dict(RAMP_V18, pace_range_m=420.)


class RampMergeV19(RampMerge):
    """Driver v19-ramp (development): v18-ramp looking 420 m ahead for the stream's pace, not 250 m (RAMP's
    `pace_range_m`). Under v18-ramp a car of ours with the nearest car 250 to 370 m ahead ran up to 60 mph, came
    into view of it and eased 5 to 9 mph off at the merge: most of the 21 passes of our main-road cars that still
    lost 5 mph or more on 64 seeds. 420 m is as far as the scene's entry check looks up the main road. The live
    SUMO scene's driver at a zipper node, together with the scene's 4 s between ramp entries
    (traffic/live_loop.SETTINGS' rejoin_ramp_headway_s). The two together, on 64 seeds of that scene no setting
    was chosen on (361 to 424), against v18-ramp: passes through the merge area that lost 5 mph or more 51 to 25
    (24 seeds lower, 11 higher), main-road cars of ours 19 to 4, ramp cars 15 to 5, none that lost 10 mph in
    either, no collision. documentation/merge-slowdowns-v01.md. Not tested on benchmark rows or in physics."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V19, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V19, **(ramp or {})))


NAME_V20 = 'rule:hivemind-v20-ramp'
RAMP_V20 = dict(RAMP_V19, pace_floor_cap=True)


class RampMergeV20(RampMerge):
    """Driver v20-ramp (development): v19-ramp keeping to 45 mph and its margin while the stream ahead is slower
    than that (RAMP's `pace_floor_cap`), where v19-ramp's pace rule is off and the car runs up to 60 mph. In a
    run's first minute the stream is still at 44 to 51 mph: v19-ramp's cars came off the open end of the road at
    58 to 60 mph, went back in, kept gaining and then eased 5 to 12 mph off at the merge. The live SUMO scene's
    driver at a zipper node. On 128 seeds of that scene no setting was chosen on (681 to 808), against v19-ramp:
    passes through the merge area that lost 5 mph or more 9 to 1 (8 seeds lower, 1 higher), 3 mph or more 22 to
    10 (11 lower, 5 higher), braking of a car of ours at the environment's limit 2 to 0, no collision, ramp
    entries 1,356 to 1,377. documentation/merge-slowdowns-v01.md, section 34. Not tested on benchmark rows or in
    physics."""

    def __init__(self, env_source, *, record=True, hive=None, name=NAME_V20, chooser=None, ramp=None):
        super().__init__(env_source, record=record, hive=hive, name=name, chooser=chooser,
                         ramp=dict(RAMP_V20, **(ramp or {})))

"""A learned driver for the LA loop, by imitation of the rule driver (documentation/learned-driver-goal-v01.md).

The rule driver (traffic/ramp_driver, `rule:hivemind-v20-ramp`) decides for one car at a time:
`decide(env, agent, ceiling) -> (request m/s^2, lane -1/0/1, record)`. This module puts a `Hook` in front of one
driver object's `decide` (the object's attribute, as experiments/live_merge_check._why_log does; no project file is
edited):

- the rule driver is always asked first. Its answer is the label, and its messages to the other policy cars go out
  as before: the calls between cars stay rules;
- every decision can be kept as a sample: what the network is given, the rule driver's request and lane, and which
  of the rule driver's terms set the request;
- for the cars and moments chosen, the network's request and lane are returned in place of the rule driver's. The
  environment's guard and lane-change rule then treat them as they treat the rule driver's.

**What the network is given** is the environment's own observation of the car (121 values, the actor input of
environments/highway_flow_rl_v12_env: its speed, the cars around it in its lane and the lanes beside it, the road
and its limits, the merge ahead, the ceiling the guard allows, and the last status messages of policy cars near
it), made from current positions, nothing from the future and no rule-driver value. `INPUTS` names the variants:
'plain' leaves out the car's own last acceleration and last request (fields 1 and 5), as plan v15's network did;
'full' keeps them; 'history' adds the observation of 0.5 s and 1.0 s earlier.

**What it gives:** the acceleration request, as a regression in units of 4.5 m/s^2, and the lane request as one
of three classes, masked by the observation's allowed moves (fields 30 to 32).
"""
from __future__ import annotations

import json
import math
import random
from pathlib import Path

import numpy as np

SCHEMA = 'learned_driver_v01'
OBSERVATION = 121
SCALE = 4.5                    # m/s^2 a unit of the network's request
ALLOWED = (30, 31, 32)         # the observation's allowed lane moves: right, keep, left
LANES = (-1, 0, 1)
INPUTS = dict(plain=dict(drop=(1, 5), back=()), full=dict(drop=(), back=()),
              accel=dict(drop=(5,), back=()), request=dict(drop=(1,), back=()),
              history=dict(drop=(), back=(5, 10)),
              near=dict(drop=(), back=(5, 10), near=True),
              road=dict(drop=(), back=(5, 10), road=True),
              scene=dict(drop=(), back=(5, 10), scene=(6, 4)),
              scene8=dict(drop=(), back=(5, 10), scene=(8, 6)),
              scene9=dict(drop=(), back=(5, 10), scene=(8, 6), extra=True),
              scene10=dict(drop=(), back=(5, 10), scene=(8, 6), extra=True, curves=7),
              scene8c=dict(drop=(), back=(5, 10), scene=(8, 6), curves=7),
              scene11=dict(drop=(), back=(5, 10), scene=(8, 6), extra=True, curves=8),
              scene12=dict(drop=(), back=(5, 10), scene=(8, 6), extra=True, curves=8, speeds=True),
              scene13=dict(drop=(), back=(5, 10), scene=(8, 6), extra=True, curves=8, speeds=True, own=True),
              scene14=dict(drop=(), back=(5, 10), scene=(8, 6), extra=True, curves=8, speeds=True, own=True,
                           merge=True),
              **{'scene14-route': dict(drop=(), back=(5, 10), scene=(8, 6), extra=True, curves=8, speeds=True,
                                       own=True, merge=True, route=True)},
              **{'plain-near': dict(drop=(1, 5), back=(), near=True)})
# What the network's first output means. 'request': the request itself, in units of SCALE. 'change': the request
# less the car's own measured acceleration (observation field 1), in units of BAND. The rule driver keeps its request
# within 0.3 m/s^2 of the measured acceleration (v15_rule_expert's `rate_m_s2`), so from one decision to the next the
# request hardly moves: repeating the last request explains 96 to 98% of it (seed 841, both scenes), and a network
# fitted on the request itself did worse than that. Fitted on the change, the same network is judged on what the
# rule driver decides at each step. Either way the output is not clamped.
OWN_ACCELERATION = 1
CEILING = 43                    # the guard's ceiling on this car's acceleration, as the observation gives it
BAND = .3
# The nearest cars around the car, whatever road they are on (INPUTS 'near'). The observation holds the cars in the
# car's own lane and the lanes beside it; at a merge the car that matters is on the other road, and the rule
# driver's `side` and `ramp` terms read it from the full state (development runs of round 1: the network did not
# follow those terms and collided at the merge point).
NEAR = dict(cars=24, radius_m=300.)
# The road ahead of the car beyond its own lane (INPUTS 'road'), from true positions and the map's distances along
# each car's route (`env.graph.distances`, through the driver's per-step cache; geometry, no rule-driver answer):
# - the traffic ahead on its own way, any lane, in bands of `band_m` up to `ahead_m`: whether a band has a car, and
#   the slowest there (the rule driver's `pace` term reads the slowest car within 250 m);
# - the `merging` cars nearest a lane this car will also drive onto, coming from another road: this car's distance
#   to that lane, theirs, their speed, whether it is a policy car (its `side` term; round 2's two collisions on
#   development seeds were cars that did not follow that term).
ROAD = dict(band_m=50., ahead_m=250., merging=3, reach_m=250., look_m=200., no_car_m_s=30.)
ROAD_SIZE = 2 * int(ROAD['ahead_m'] / ROAD['band_m']) + 6 * ROAD['merging']
# The scene around the car (INPUTS 'scene'), kept whole with each sample so that a fit can take fewer rows of it:
# the same bands as ROAD, then
# - `way` rows, nearest first: each car ahead on this car's own way, any lane, within `ahead_m`: 1, the gap to its
#   rear / ahead_m, the same gap / close_m (at most 1), its speed, policy car, in this car's lane, its acceleration, the order. Round 3's
#   road-ahead input showed no car in 78% of the decisions the rule driver's `side` term set (measured on the
#   round 3 rollouts): that term also follows a car already on a lane ahead on this car's way, which the bands
#   place only to 50 m.
# - `merging` rows, nearest the shared lane first: each car coming from another road onto a lane this car will
#   drive onto: 1, this car's distance to that lane, theirs, its speed, policy car, (theirs - own) / close_m, its acceleration, the order.
# The order: between two policy cars the rule driver's cooperative layer settles who goes first at a merge (a ramp
# car's plan, or the order the pair keeps: `_planned_order`, `_side_order` in traffic/ramp_driver.py, read, never
# written). That layer still runs and its answer is a message between the two cars: 1 that car goes first, -1 this
# car does, 0 nothing settled or not a policy car. Round 3's collisions at Pasadena were a main-road policy car
# not giving way to the ramp policy car the plan put ahead of it; positions alone do not say what was agreed.
# A row with no car reads as a car far ahead and fast: 0, 1, 1, 1, 0, 0, 0, 0.
# The inputs name how many rows of each a network takes, e.g. scene=(6, 4).
SCENE = dict(way=24, merging=8, close_m=50.)
SCENE_BANDS = 2 * int(ROAD['ahead_m'] / ROAD['band_m'])
SCENE_ROW = 8
SCENE_SIZE = SCENE_BANDS + SCENE_ROW * (SCENE['way'] + SCENE['merging'])
NO_CAR = (0., 1., 1., 1., 0., 0., 0., 0.)


# Kept beside the scene from round 5 on (INPUTS 'scene9'), in the same row order:
# - for each `way` and `merging` row, the plan a policy car there has sent: 1 it has a current ramp plan, 1 it is
#   already driving through, the time left to its planned arrival at the merge point / 10 s (at most 3), its
#   planned arrival speed. Zeros for a SUMO car or a car with no current plan. The plan is the rule driver's
#   cooperative layer (`_ramp_plan` in traffic/ramp_driver.py, read, never written): the rule driver's
#   `yield_ramp` term is computed from exactly these values of the other car's plan, and the network guessed that
#   term 0.9 to 1.0 m/s^2 off without them (rounds 3 and 4, held-back seeds and its own states).
# - the speeds the road gives: the environment's speed target for this car (1 if it has one, then the value), the
#   allowed speed of its lane, that lane's posted speed, and for the four next lanes on its way: 1, the distance
#   to the lane, its posted speed. In round 4's own states a straight-line fit of the rule driver's target speed
#   on the whole observation was off by 0.53 m/s on average (over 1 m/s in 12% of decisions): the observation
#   does not carry it.
EXTRA_ROW = 4
EXTRA_SPEEDS = 4 + 3 * 4
EXTRA_SIZE = EXTRA_ROW * (SCENE['way'] + SCENE['merging']) + EXTRA_SPEEDS


# The curves of the road ahead on the car's way (INPUTS 'scene10'): the sharpest curvature (1/m, times 50, at most
# 3) in each band of distance ahead, the bands ending at CURVE_EDGES metres. The rule driver lowers its target speed
# for curves within 150 m (`curve_cap` in traffic/v15_rule_expert.py; "the environment reads speed limits only"),
# from the map's geometry (`_curve_points`, read, never written). Without it the environment's speed target was
# within 0.35 m/s of the rule driver's target in only 56% of decisions (round 5 rollouts). One more value is kept
# after the bands: the speed those curves allow, by the rule driver's own curve formula (`curve_cap`, m/s / 30).
# 'scene10' takes the bands only; 'scene11' takes that speed too, as a speed the map gives, like the environment's
# speed target: the bands place a curve only to 15-25 m, which leaves the allowed speed open by up to about
# 1.5 m/s, and with the bands alone the free-road term was still guessed 0.55 m/s^2 off on held-back runs. With
# 'scene11' the curve formula stays a rule; the record says so.
CURVE_EDGES = (15., 30., 50., 75., 100., 125., 150.)
CURVE_SIZE = len(CURVE_EDGES) + 1


# Speed differences (INPUTS 'scene12'): how far the car's own speed is from each speed the road gives, in m/s,
# kept to 2 m/s either way and halved: the environment's speed target (its allowed speed less 0.3 where it has
# none), the curve speed, the lower of those two, and the posted speed of each of the next four lanes on its way
# (2 m/s over where there is none). Nothing new is read: these are differences of inputs 'scene11' already has.
# The rule driver's free-road term is 2 a second times such a difference, so 0.1 m/s matters; fed the raw speeds
# (each divided by about 30) the network guessed that term 0.11 to 0.40 m/s^2 off on held-back ramp runs where
# "twice the third difference, inside the term's limits" is within 0.1 m/s^2 in 95 to 100% of decisions (measured,
# round 5). The network still has to learn the gain, the limits and which difference counts when.
SPEED_UNIT = 26.8224            # observation field 0 is the car's speed over this (measured: slope 26.822)
SPEED_DIFFS = 7


def speed_part(observation, extra, curves):
    obs, c = np.asarray(observation, np.float32), np.asarray(curves, np.float32)
    e = np.asarray(extra, np.float32)[..., -EXTRA_SPEEDS:]
    top, v = ROAD['no_car_m_s'], obs[..., 0] * SPEED_UNIT
    target = np.where(e[..., 0] > 0, top * e[..., 1], top * e[..., 2] - .3)
    curve = top * c[..., len(CURVE_EDGES)]
    columns = [target - v, curve - v, np.minimum(target, curve) - v]
    columns += [np.where(e[..., 4 + 3 * k] > 0, top * e[..., 6 + 3 * k] - v, 2.) for k in range(4)]
    return (np.clip(np.stack(columns, axis=-1), -2., 2.) / 2.).astype(np.float32)


# The car's own merge plan (INPUTS 'scene13'), as the rule driver's cooperative layer made it this step. That layer
# stays rules: it picks the slot a ramp car merges into and tells the cars around; the network is given the plan
# (where, when, how fast), never the acceleration the rule driver works out from it. In round 5's development
# drive a network car on a ramp, not given its plan, ran about 0.3 m/s^2 under the plan for ten seconds, lost its
# slot and was hit from behind 0.8 s after entering the main road (loop, seed 873, 121.2 s); the plan's term was
# the worst guessed of all (0.57 m/s^2 off on held-back runs, right direction in 68%).
#   0-4   approaching a merge: 1, distance to the merge point / 250, the same / 50 (at most 1), the speed allowed
#         on the lane it merges into / 30, that speed less its own (2 m/s either way, halved)
#   5-11  a plan this step: 1, driving through (no slot), time to the planned arrival / 10 (at most 3), the same
#         / 2 (at most 1), planned arrival speed / 30, a firm plan, and the steady acceleration that covers the
#         distance in that time, 2 (d - v T) / T^2 (3 m/s^2 either way, / 4.5): arithmetic on the values before it
#   12-15 asked by a ramp car's plan to arrive behind it: 1, the latest arrival asked / 10 (at most 3), its own
#         distance to that merge point / 250, and the same steady acceleration for that distance and time
#   16-18 the environment's yield-entry gate: at a yield entry, its road speed target / 30, that less its own speed
#   19-20 the speed that ramp car plans to arrive at / 30, and that less its own speed (2 m/s either way, halved)
OWN_SIZE = 21


# Where the two ways of a merge meet (INPUTS 'scene14'). The rule driver's `side` term follows a car on another road
# that is nearer the lane both will drive onto, once both are within the merge's conflict distance plus
# max(10 m, 2 s of this car's speed) of that lane, and counts the road left before that distance as room
# (`_alongside` in traffic/ramp_driver.py). The conflict distance is map geometry: how far before the shared lane
# the two lanes first run within 2.9 m of each other. At the four ramps it is one number a scene (Adams 34 m,
# centre 35, Pasadena 16, NW loop 17); in the loop every merge has its own and the car is given the one of the merge
# nearest along its path (`_driver` in traffic/la_sandbox.py). It was not among the inputs: on development loop 880
# (rounds 8 and 9) a network car drove beside a SUMO car for 55 m of a junction where the rule driver braked from
# 65 m out, and ran into it. Kept with each sample as `conflict` (read from the rule driver's settings after it
# decides, never written); the inputs are, for each merging row taken, in metres and at a finer scale than the scene:
# how far the other car leads (/10), the road this car and the other have left before the conflict distance (/20),
# how fast this car closes (/5 m/s), the room behind the other car by the rule driver's count (their lead less a
# 5 m car, plus this car's road left; /10), and how far inside the zone both are (/10); first the distance itself
# (/50, 0 with no merging car shown). Last, over all the merging cars kept (SCENE['merging']), the one the rule driver's count leaves least room
# behind among those nearer the shared lane with both inside the zone: 1 if there is one, that room (/10; 3 if
# none), the closing speed, whether it is a policy car, and the order settled with it. Measured on two rule-driver
# loop runs of round 10: where the side term asks for more than 1 m/s^2 of braking, such a car is among the merging
# rows in 0% and 67% of decisions; the rest are cars already ahead on a lane this car will drive onto, which the
# way rows show (gap and speed) but without this car's distance to that lane.
# Geometry and positions only: no answer of the rule driver.
MERGE_ROW, MERGE_LEAST = 6, 5


def merge_part(scene, speed, conflict, rows):
    """The merge inputs (see above) from whole scene vectors (last axis SCENE_SIZE), this car's speed (m/s) and the
    conflict distance (m); `rows` as in scene_part."""
    scene = np.asarray(scene, np.float16).astype(np.float32)          # as the samples store it
    lead_shape = scene.shape[:-1]
    v = np.broadcast_to(np.asarray(speed, np.float32), lead_shape)[..., None]
    c = np.broadcast_to(np.asarray(conflict, np.float32).reshape(-1)[0] if np.size(conflict) == 1
                        else np.asarray(conflict, np.float32), lead_shape)[..., None]
    a = SCENE_BANDS + SCENE_ROW * SCENE['way']
    block = scene[..., a:a + SCENE_ROW * rows[1]].reshape(lead_shape + (rows[1], SCENE_ROW))
    there = block[..., 0] > .5
    own, their, other = ROAD['reach_m'] * block[..., 1], ROAD['reach_m'] * block[..., 2], ROAD['no_car_m_s'] * block[..., 3]
    room = own - their - 5. + np.maximum(0., own - c)
    zone = c + np.maximum(10., 2. * v) - np.maximum(own, their)
    parts = np.stack([np.clip((own - their) / 10., -2., 2.), np.clip((own - c) / 20., -1., 3.),
                      np.clip((their - c) / 20., -1., 3.), np.clip((v - other) / 5., -2., 2.),
                      np.clip(room / 10., -1., 3.), np.clip(zone / 10., -2., 2.)], axis=-1)
    parts = np.where(there[..., None], parts, 0.).astype(np.float32)
    every = scene[..., a:a + SCENE_ROW * SCENE['merging']].reshape(lead_shape + (SCENE['merging'], SCENE_ROW))
    own, their = ROAD['reach_m'] * every[..., 1], ROAD['reach_m'] * every[..., 2]
    leads = (every[..., 0] > .5) & (their < own) & (np.maximum(own, their) <= c + np.maximum(10., 2. * v))
    room = np.where(leads, own - their - 5. + np.maximum(0., own - c), np.inf)
    pick = np.argmin(room, axis=-1)[..., None]
    one = np.take_along_axis(every, pick[..., None], axis=-2)[..., 0, :]
    found = leads.any(axis=-1, keepdims=True)
    least = np.concatenate([found.astype(np.float32),
                            np.where(found, np.clip(np.take_along_axis(room, pick, axis=-1) / 10., -1., 3.), 3.),
                            np.where(found, np.clip((v - ROAD['no_car_m_s'] * one[..., 3:4]) / 5., -2., 2.), 0.),
                            np.where(found, one[..., 4:5], 0.), np.where(found, one[..., 7:8], 0.)], axis=-1)
    # the distance itself only where a merging car is shown: a decision with none has the same inputs whatever it is
    # (and a loop sample kept before the distance was, with no merging car, can still be fitted on)
    shown = (every[..., 0] > .5).any(axis=-1, keepdims=True)
    return np.concatenate([np.where(shown, np.clip(c / 50., 0., 3.), 0.).astype(np.float32),
                           parts.reshape(lead_shape + (-1,)), least.astype(np.float32)], axis=-1)


# Where the car's route needs it to be (INPUTS 'scene14-route'; December 11, 2026). A car with a goal has to be in
# one of the lanes that lead to it before the road splits; the route-aware teacher (the rule driver with a
# navigation layer over traffic/goal_legs.GoalLegs.lanes_ahead) changes lanes toward them, and the plain rule
# driver never did. Kept with each sample as `route`, raw: (lanes to move to the nearest lane that leads on, left
# positive as LANES; metres along the road until it must be there). No route, or no split ahead: (0, inf).
# The network is given two values, last of its inputs: the lanes to move / 2 (4 lanes either way at most), and how
# near the split is, 1 - metres / `far_m` (0 from `far_m` out and with no route, 1 at the split). So a car without a
# route reads (0, 0), as does every sample kept before routes existed.
# `far_m` is 1,500 m because the teacher starts to act 600 m plus 400 m for each lane change before a split
# (traffic/route_guard.py on the route thread's branch); a nearer limit would read 0 while it is already moving.
# The values come from that module's `route_of(RouteLanes(...))`, the same reading the teacher uses.
# Map and goal only: no answer of the teacher.
ROUTE = dict(far_m=1500., lanes=4.)
ROUTE_SIZE = 2
NO_ROUTE = (0., float('inf'))


def route_part(route):
    """The route inputs (see ROUTE) from raw rows of (lanes to move, metres until it must be there)."""
    route = np.asarray(route, np.float32)
    lanes = np.clip(np.nan_to_num(route[..., 0]), -ROUTE['lanes'], ROUTE['lanes']) / 2.
    metres = np.where(np.isnan(route[..., 1]), np.inf, route[..., 1])
    near = 1. - np.clip(metres / ROUTE['far_m'], 0., 1.)
    return np.stack([lanes, near], axis=-1).astype(np.float32)


def extra_part(extra, rows):
    """The part of whole extra vectors a network with scene=(way rows, merging rows) takes."""
    extra = np.asarray(extra, np.float32)
    a, b = EXTRA_ROW * SCENE['way'], EXTRA_ROW * (SCENE['way'] + SCENE['merging'])
    return np.concatenate([extra[..., :EXTRA_ROW * rows[0]], extra[..., a:a + EXTRA_ROW * rows[1]], extra[..., b:]],
                          axis=-1)


def scene_part(scene, rows):
    """The part of whole scene vectors (last axis SCENE_SIZE) a network with scene=(way rows, merging rows) takes."""
    scene = np.asarray(scene, np.float32)
    a = SCENE_BANDS + SCENE_ROW * SCENE['way']
    return np.concatenate([scene[..., :SCENE_BANDS + SCENE_ROW * rows[0]], scene[..., a:a + SCENE_ROW * rows[1]]],
                          axis=-1)
MIXING = dict(learner_probability=.7, segment_decisions=5)     # plan v15's DAgger mixing
PLAIN_TERMS = ('idm', 'free', 'bound', 'other')     # following and open road; any other term is a merge moment
TERMS = PLAIN_TERMS + ('ramp', 'side', 'yield_ramp')


def features(observation, past, inputs='plain', near=None, road=None, scene=None, extra=None, curves=None,
             own=None, merge=None, route=None):
    """The network's input for one car: its observation (some fields left out), then earlier observations, then
    the nearest cars (`near`, as Hook._near gives them) or the road ahead (`road`, Hook._road) where the inputs
    use them.
    `past`: the car's earlier observations, newest last (the current one not among them)."""
    spec = INPUTS[inputs]
    keep = [i for i in range(OBSERVATION) if i not in spec['drop']]
    now = np.asarray(observation, np.float32)
    parts = [now[keep]]
    for back in spec['back']:
        parts.append(np.asarray(past[-back], np.float32)[keep] if len(past) >= back else now[keep])
    if spec.get('near'):
        parts.append(np.asarray(near, np.float16).astype(np.float32).reshape(-1))     # as the samples store them
    if spec.get('road'):
        parts.append(np.asarray(road, np.float32))
    if spec.get('scene'):
        parts.append(scene_part(scene, spec['scene']))
    if spec.get('extra'):
        parts.append(extra_part(extra, spec['scene']))
    if spec.get('curves'):
        parts.append(np.asarray(curves, np.float32)[..., :spec['curves']])
    if spec.get('speeds'):
        parts.append(speed_part(observation, np.asarray(extra, np.float16), curves))
    if spec.get('own'):
        parts.append(np.asarray(own, np.float32))
    if spec.get('merge'):                                 # `merge`: (this car's speed in m/s, the conflict distance)
        parts.append(merge_part(scene, merge[0], merge[1], spec['scene']))
    if spec.get('route'):                                 # `route`: (lanes to move, metres); None: no route
        parts.append(route_part(NO_ROUTE if route is None else route))
    return np.concatenate(parts)


def input_size(inputs='plain'):
    spec = INPUTS[inputs]
    return ((OBSERVATION - len(spec['drop'])) * (1 + len(spec['back']))
            + (NEAR['cars'] * 4 if spec.get('near') else 0) + (ROAD_SIZE if spec.get('road') else 0)
            + (SCENE_BANDS + SCENE_ROW * sum(spec['scene']) if spec.get('scene') else 0)
            + (EXTRA_ROW * sum(spec['scene']) + EXTRA_SPEEDS if spec.get('extra') else 0)
            + spec.get('curves', 0) + (SPEED_DIFFS if spec.get('speeds') else 0)
            + (OWN_SIZE if spec.get('own') else 0)
            + (1 + MERGE_ROW * spec['scene'][1] + MERGE_LEAST if spec.get('merge') else 0)
            + (ROUTE_SIZE if spec.get('route') else 0))


WANTED_RANGE = (-4.5, 2.)       # the rule driver's own limits on a request (v15_rule_expert's compose)


def _run(layers, h):
    for w, b in layers[:-1]:
        h = np.maximum(h @ w + b, 0.)
    w, b = layers[-1]
    return h @ w + b


class Network:
    """The fitted network, run with numpy: layers of (weight, bias), ReLU between; the last layer gives the first
    output (see `target`) and the lane scores (3).

    With a first stage (`first`): the inputs first go through layers that give the acceleration the rule driver
    wants before its 0.3 m/s^2 step limit (fitted to the lowest of its terms, which its record carries). That value
    and its distance from the car's measured acceleration are then two more inputs of the main layers. Both
    stages are fitted by imitation; nothing between them is a hand-written rule."""

    def __init__(self, layers, meta, first=None):
        self.layers = [(np.asarray(w, np.float32), np.asarray(b, np.float32)) for w, b in layers]
        self.first = None if not first else [(np.asarray(w, np.float32), np.asarray(b, np.float32)) for w, b in first]
        self.meta = dict(meta)
        self.inputs = meta['inputs']
        self.target = meta.get('target', 'request')
        self.mean = np.asarray(meta['mean'], np.float32)
        self.std = np.asarray(meta['std'], np.float32)

    @classmethod
    def load(cls, path):
        data = np.load(path, allow_pickle=False)
        meta = json.loads(str(data['meta']))
        count = len([k for k in data.files if k.startswith('w')])
        first = len([k for k in data.files if k.startswith('f')])
        return cls([(data[f'w{i}'], data[f'b{i}']) for i in range(count)], meta,
                   [(data[f'f{i}'], data[f'g{i}']) for i in range(first)])

    def save(self, path):
        arrays = {}
        for i, (w, b) in enumerate(self.layers):
            arrays[f'w{i}'], arrays[f'b{i}'] = w, b
        for i, (w, b) in enumerate(self.first or ()):
            arrays[f'f{i}'], arrays[f'g{i}'] = w, b
        np.savez(path, meta=json.dumps(self.meta), **arrays)

    def outputs(self, x, observations):
        """(first output, lane scores, wanted acceleration in m/s^2 or None) for rows of inputs."""
        h = (np.asarray(x, np.float32) - self.mean) / self.std
        wanted = None
        if self.first:
            own = np.asarray(observations, np.float32)[..., OWN_ACCELERATION]
            w = _run(self.first, h)[..., 0]
            ceiling = (np.asarray(observations, np.float32)[..., CEILING] if self.meta.get('stage_ceiling')
                       else None)
            h = np.concatenate([h, stage_inputs(w, own, ceiling)], axis=-1)
            wanted = w * SCALE
        out = _run(self.layers, h)
        return out[..., 0], out[..., 1:4], wanted

    def requests(self, x, observations):
        """The requests (m/s^2) and lane scores for rows of inputs and their observations."""
        out, scores, _ = self.outputs(x, observations)
        if self.target == 'change':
            out = np.asarray(observations, np.float32)[..., OWN_ACCELERATION] + out * (BAND / SCALE)
        return np.clip(out, -1., 1.) * SCALE, scores

    def decide(self, x, observation):
        """(request m/s^2, lane) for one car. A lane move the observation does not allow is not asked for."""
        request, scores = self.requests(x, observation)
        allowed = np.asarray(observation, np.float32)[list(ALLOWED)] > .5
        allowed[1] = True
        lane = LANES[int(np.argmax(np.where(allowed, scores, -np.inf)))]
        return float(request), lane


def stage_inputs(wanted, own, ceiling=None):
    """The inputs the first stage adds for the main layers: the wanted acceleration (units of SCALE) and how far
    it is from the car's measured acceleration, in steps of BAND, kept to four steps either way. With `ceiling`
    (the guard's ceiling from the observation): also how far that is from the measured acceleration, the same
    way. The rule driver keeps its request 0.05 m/s^2 under the ceiling; round 3's network was above it in 1.4%
    of loop decisions, by 0.07 m/s^2 at the median, each one a guard step (measured, loop seed 873)."""
    wanted, own = np.asarray(wanted, np.float32), np.asarray(own, np.float32)
    parts = [wanted, np.clip((wanted - own) * (SCALE / BAND), -4., 4.)]
    if ceiling is not None:
        parts.append(np.clip((np.asarray(ceiling, np.float32) - own) * (SCALE / BAND), -4., 4.))
    return np.stack(parts, axis=-1)


# The rule driver's terms kept with each sample, one column each (NaN where the record has none): the lowest is
# its wanted acceleration, the others say what each part of the rule asked for at that moment.
TERM_COLUMNS = ('free', 'idm', 'bound', 'pace', 'ramp', 'side', 'yield_ramp', 'ramp_hold', 'ghost')


def terms_of(record):
    terms = (record or {}).get('terms') or {}
    return [float(terms[k]) if isinstance(terms.get(k), (int, float)) else float('nan') for k in TERM_COLUMNS]


def wanted_of(record):
    """The acceleration the rule driver wants before its step limit: the lowest of its terms, inside its own
    limits. NaN when the record has no terms."""
    terms = [v for v in ((record or {}).get('terms') or {}).values() if isinstance(v, (int, float))]
    return float(np.clip(min(terms), *WANTED_RANGE)) if terms else float('nan')


def binding_term(record):
    """The name of the rule driver's term that set its request (the lowest of its acceleration terms), or 'other'
    when the record has none."""
    terms = {k: v for k, v in ((record or {}).get('terms') or {}).items() if isinstance(v, (int, float))}
    return min(terms, key=terms.get) if terms else 'other'


# Hand-back rules: the rule driver keeps the cars a rule names, the network drives the rest. A run with one of them
# on is a HYBRID ("network + rule"), not the network alone, and its results are labelled so.
#
# giveway-v1 (December 10, 2026; documentation/learned-driver-giveway-v01.md). At a true give-way line the network
# creeps or stands with the road open (documentation/learned-driver-share-v01.md): the rule driver's go from a
# standstill comes from a one-second timer the network cannot see, and the fit holds no standing car at the line
# that failed. The rule: a car slower than `zone_speed_m_s` on a give-way lane or its junction lane is the rule
# driver's, and stays so until it is at `release_m_s` or more and off those lanes. The lanes: every entry of the
# scene's `yield_entries` that is marked not a zipper, has a conflict point (another lane leads into its target)
# and is not a stretch where the scene's guard has SUMO drive the car (`graph.guarded`), with its junction lane.
# In the loop scene that is eight lanes; in the ramp scenes, whose entries are all zippers, none.
HAND_BACK = {
    'giveway-v1': dict(zone_speed_m_s=3., release_m_s=5.),
}


def hand_back_lanes(graph):
    """The lanes of the hand-back rule's zone on this scene's lane graph (see HAND_BACK); empty for a graph that
    does not mark its entries."""
    entries = getattr(graph, 'yield_entries', None)
    guarded = getattr(graph, 'guarded', None) or {}
    conflicts = getattr(graph, 'conflict_m', None) or {}
    lanes = set()
    if isinstance(entries, dict) and isinstance(conflicts, dict):
        for source, entry in entries.items():
            if (not isinstance(entry, dict) or entry.get('zipper') is not False or source in guarded
                    or entry.get('target') not in conflicts):
                continue
            lanes.add(source)
            if entry.get('via'):
                lanes.add(entry['via'])
    return frozenset(lanes)


class Hook:
    """In front of one driver's `decide`. `observation_of(agent)` gives the environment's current observation of a
    car. `network` None: the rule driver drives every car (recording only). `cars`: the cars the network may
    drive (None: every car). `probability`: the share of a car's decisions the network drives, in segments of
    MIXING['segment_decisions'] (1.: all of them). `keep`: False keeps no samples. `hand_back`: the name of a
    HAND_BACK rule (None, the default: none, and nothing here differs from before the rules existed).
    `route_of(env, agent)`: where the car's route needs it, as (lanes to move, metres until it must be there) or
    None for a car with no route (see ROUTE); without it (the default) no route is kept and a network that takes
    the route inputs reads 'no route'."""

    def __init__(self, driver, observation_of, network=None, cars=None, probability=1., seed=0, keep=True,
                 near=False, road=False, scene=False, hand_back=None, route_of=None):
        self.driver, self.observation_of = driver, observation_of
        self.network, self.cars, self.probability = network, None if cars is None else set(cars), float(probability)
        needs = network is not None and bool(INPUTS[network.inputs].get('near'))
        self.keep, self.near = keep, near or needs      # `near`: also keep the nearest cars with each sample
        self.road = road or (network is not None and bool(INPUTS[network.inputs].get('road')))
        self.scene = scene or (network is not None and bool(INPUTS[network.inputs].get('scene')))
        self.route_of = route_of
        # (time, the states they were read from, names, x, y) of every car, gathered once for each set of states.
        # The loop scene (traffic/la_sandbox.py) gives the driver its own nearby set of cars for each car it decides
        # for, in the same step: until December 10, 2026 this was kept by time alone, so in the loop every car but
        # the first of a step was shown the first car's surroundings and its scene read 'no car' (measured on the
        # saved loop runs of rounds 5 to 8: no car ahead in 74 to 98% of the decisions where the rule driver was
        # braking behind a leader; 0% at the ramps, where all cars share one set).
        self._where = None
        self._teacher = driver.decide
        self._rng = random.Random(0x1ea5ed ^ int(seed))
        self._past, self._segment, self._seen = {}, {}, {}
        self.rows = dict(x=[], request=[], lane=[], term=[], car=[], t=[], driven=[], applied=[], applied_lane=[],
                         speed=[], give_way=[], near=[], wanted=[], road=[], terms=[], scene=[], extra=[], curves=[],
                         own=[], conflict=[])
        if route_of is not None:
            self.rows['route'] = []
        self._posted = {}                               # lane -> its posted speed (m/s), asked once
        self._place = {}
        self.driven_cars = set()
        self.term_names = list(TERMS)              # grows with the names the rule driver's records bring
        self.count = dict(decisions=0, network=0, lane_differs=0)
        self.hand_back = None if hand_back is None else dict(HAND_BACK[hand_back], name=hand_back)
        if self.hand_back is not None:
            self.count['handed'] = 0
            self.rows.update(handed=[], asked=[])
            self._zone = None                           # (the lane graph it was read from, its lanes)
            self._held = set()                          # the cars the rule driver holds now
            self.handed = []                            # (time, car, lane, speed, the network's request, the rule's)
            self.handed_cars = set()
        driver.decide = self.decide

    def release(self):
        self.driver.decide = self._teacher

    def forget(self, agent):
        self._past.pop(agent, None)
        self._segment.pop(agent, None)
        if self.hand_back is not None:
            self._held.discard(agent)

    def _hands_back(self, env, agent, state, speed):
        """Whether the rule driver keeps this car now (HAND_BACK): slow on a zone lane, or held since and not yet
        fast and clear of the zone."""
        graph = getattr(env, 'graph', None)
        if self._zone is None or self._zone[0] is not graph:
            self._zone = (graph, hand_back_lanes(graph))
        inside = state.get('lane_id') in self._zone[1]
        if agent in self._held:
            if speed >= self.hand_back['release_m_s'] and not inside:
                self._held.discard(agent)
                return False
            return True
        if inside and speed < self.hand_back['zone_speed_m_s']:
            self._held.add(agent)
            return True
        return False

    def _drives(self, agent):
        if self.network is None or (self.cars is not None and agent not in self.cars):
            return False
        if self.probability >= 1.:
            return True
        left, learner = self._segment.get(agent, (0, False))
        if left <= 0:
            left, learner = MIXING['segment_decisions'], self._rng.random() < self.probability
        self._segment[agent] = (left - 1, learner)
        return learner

    def decide(self, env, agent, ceiling):
        request, lane, record = self._teacher(env, agent, ceiling)
        observation = np.asarray(self.observation_of(agent), np.float32)
        if env.time - self._seen.get(agent, -1e9) > .15:   # put back on the road, or new: its past is not this trip's
            self.forget(agent)
        self._seen[agent] = env.time
        past = self._past.setdefault(agent, [])
        applied, applied_lane, driven = float(request), int(lane or 0), False
        around = self._near(env, agent, env.states.get(agent) or {}) if self.near else None
        ahead = self._road(env, agent, env.states.get(agent) or {}) if self.road else None
        whole, more = self._scene(env, agent, env.states.get(agent) or {}) if self.scene else (None, None)
        bends = self._curves(env, agent, env.states.get(agent) or {}) if self.scene else None
        mine = self._own(env, agent, env.states.get(agent) or {}) if self.scene else None
        # the conflict distance the rule driver has just used for this car (see MERGE_ROW); 0 for a driver without one
        conflict = float((getattr(self.driver, 'ramp', None) or {}).get('conflict_m') or 0.)
        speed = float((env.states.get(agent) or {}).get('speed', 0.))
        asked, handed = None, False
        way = NO_ROUTE
        if self.route_of is not None:
            found = self.route_of(env, agent)
            if found is not None:
                way = (float(found[0]), float(found[1]))
        if self._drives(agent):
            asked = self.network.decide(
                features(observation, past, self.network.inputs, around, ahead, whole, more, bends, mine,
                         (speed, conflict), way), observation)
            handed = self.hand_back is not None and self._hands_back(env, agent, env.states.get(agent) or {}, speed)
        if handed:
            # the rule driver's answer stands, untouched, and so does its own memory of the command it gave
            self.count['handed'] += 1
            self.handed_cars.add(agent)
            self.handed.append((round(float(env.time), 1), agent, (env.states.get(agent) or {}).get('lane_id'),
                                round(speed, 3), round(float(asked[0]), 4), round(float(request), 4)))
            record = dict(record or {}, learned=dict(
                handed=True, rule=self.hand_back['name'], request=round(applied, 4), lane=applied_lane,
                rule_request=round(float(request), 4), rule_lane=int(lane or 0),
                network_request=round(float(asked[0]), 4), network_lane=int(asked[1])))
        elif asked is not None:
            applied, applied_lane = asked
            driven = True
            self.driven_cars.add(agent)
            # the rule driver slows a rising free-road command against the last command it gave this car
            # (ramp_driver's `_smooth`). The command this car was given is the network's, so its memory is set to
            # that: its next answer is then for this car's own history. Nothing else of the rule driver is touched.
            last = getattr(self.driver, '_last_request', None)
            if isinstance(last, dict):
                last[agent] = (env.time, applied)
            self.count['network'] += 1
            self.count['lane_differs'] += applied_lane != int(lane or 0)
            record = dict(record or {}, learned=dict(request=round(applied, 4), lane=applied_lane,
                                                    rule_request=round(float(request), 4), rule_lane=int(lane or 0)))
        self.count['decisions'] += 1
        if self.keep:
            state = env.states.get(agent) or {}
            r = self.rows
            r['x'].append(observation)                    # the whole observation; `features` is applied at the fit
            r['request'].append(float(request))
            r['lane'].append(int(lane or 0))
            name = binding_term(record)
            if name not in self.term_names:
                self.term_names.append(name)
            r['term'].append(self.term_names.index(name))
            r['wanted'].append(wanted_of(record))
            r['terms'].append(terms_of(record))
            r['car'].append(int(agent.rsplit('_', 1)[-1]))
            r['t'].append(round(float(env.time), 1))
            r['driven'].append(driven)
            r['applied'].append(applied)
            r['applied_lane'].append(applied_lane)
            r['speed'].append(float(state.get('speed', 0.)))
            r['give_way'].append(state.get('lane_id') in getattr(env.graph, 'yield_entries', ()))
            if self.near:
                r['near'].append(around)
            if self.road:
                r['road'].append(ahead)
            if self.scene:
                r['scene'].append(whole)
                r['extra'].append(more)
                r['curves'].append(bends)
                r['own'].append(mine)
                r['conflict'].append(conflict)
            if self.route_of is not None:
                r['route'].append(way)
            if self.hand_back is not None:
                r['handed'].append(handed)
                r['asked'].append(float(asked[0]) if asked is not None else float(request))
        past.append(observation)
        del past[:-max(INPUTS['history']['back'])]
        return applied, applied_lane, record

    def _nearby(self, env, x, y, reach):
        """The names of the cars within `reach` of a point either way (positions gathered once a step)."""
        names, xs, ys = self._positions(env)
        return [names[k] for k in np.flatnonzero((np.abs(xs - x) <= reach) & (np.abs(ys - y) <= reach))]

    def _positions(self, env):
        """(names, x, y) of the cars in the states the driver is deciding from now."""
        states = env.states
        if self._where is None or self._where[0] != env.time or self._where[1] is not states:
            names = [name for name, o in states.items() if 'x' in o]
            self._where = (env.time, states, names, np.array([states[n]['x'] for n in names], np.float64),
                           np.array([states[n]['y'] for n in names], np.float64))
        return self._where[2:]

    def _order(self, env, agent, other):
        """Who goes first of two policy cars, as the rule driver's cooperative layer has it now: 1 the other car,
        -1 this car, 0 nothing settled (or not two policy cars, or a driver without that layer)."""
        if not (other.startswith('agent_') and agent.startswith('agent_')):
            return 0.
        first = None
        planned = getattr(self.driver, '_planned_order', None)
        if planned is not None:
            first = planned(env, agent, other)
        if first is None:
            kept = (getattr(self.driver, '_side_order', None) or {}).get(frozenset((agent, other)))
            keep = (getattr(self.driver, 'ramp', None) or {}).get('side_keep_s', 0.)
            if kept is not None and env.time - kept[1] <= keep + 1e-9:
                first = kept[0]
        return 1. if first == other else -1. if first == agent else 0.

    def _own(self, env, agent, state):
        """The car's own merge plan this step: see OWN_SIZE. Read from the rule driver after it has decided for this
        car; nothing is written. Zeros where the driver keeps no such plan."""
        out = np.zeros(OWN_SIZE, np.float32)
        d, top = self.driver, ROAD['no_car_m_s']
        s = getattr(d, 'ramp', None) or {}
        v = float(state.get('speed', 0.))

        def steady(distance, seconds):
            return float(np.clip(2. * (distance - v * seconds) / (seconds * seconds), -3., 3.)) / SCALE

        def to_point(lane):
            try:
                distance = d._distances(env, agent).get(lane)
            except Exception:
                return None
            return None if distance is None else float(distance) - (s.get('conflict_m') or 0.)

        plan = (getattr(d, '_ramp_plan', None) or {}).get(agent)
        if plan is not None and env.time - plan.get('t', -1e9) >= .15:
            plan = None
        lane = (getattr(d, '_ramp_lane', None) or {}).get(agent) or (plan or {}).get('lane')
        distance = to_point(lane) if lane else None
        if distance is not None:
            cap = max(0., min(SPEED_UNIT, self._posted_speed(env, lane, state.get('allowed_speed', top))) - .3)
            out[0:5] = (1., float(np.clip(distance / 250., -.2, 1.)), float(np.clip(distance / 50., -1., 1.)),
                        cap / top, float(np.clip(cap - v, -2., 2.)) / 2.)
        if plan is not None:
            left, through = float(plan.get('T', 0.)), bool(plan.get('through'))
            speed = plan.get('speed', 0.) if through else plan.get('vf') or plan.get('speed', 0.)
            out[5:11] = (1., float(through), min(3., left / 10.), min(1., left / 2.), speed / top,
                         float(bool(plan.get('firm'))))
            if not through and left > .2 and distance is not None:
                out[11] = steady(distance, left)
        asked = (getattr(d, '_yield_at', None) or {}).get(agent)
        if asked is not None and abs(asked[0] - env.time) < .15:
            left = float(asked[1] - env.time)
            theirs = (getattr(d, '_ramp_plan', None) or {}).get(asked[2]) or {}
            point = to_point(theirs.get('lane')) if theirs.get('lane') else None
            out[12:14] = (1., float(np.clip(left / 10., 0., 3.)))
            pace = theirs.get('speed', 0.) if theirs.get('through') else theirs.get('vf') or theirs.get('speed', 0.)
            out[19:21] = (float(pace) / top, float(np.clip(pace - v, -2., 2.)) / 2.)
            if point is not None:
                out[14] = float(np.clip(point / 250., -.2, 1.))
                if left > .2:
                    out[15] = steady(point, left)
        gate = (((getattr(env, '_v14_cache', None) or {}).get(agent) or {}).get('target') or {}).get('follow_gate') or {}
        road = gate.get('road_target_m_s')
        if gate.get('yield_entry') and isinstance(road, (int, float)) and np.isfinite(road):
            out[16:19] = (1., float(road) / top, float(np.clip(road - v, -2., 2.)) / 2.)
        return out

    def _curves(self, env, agent, state):
        """The curves ahead on the car's way: see CURVE_EDGES. Zeros where the driver has no map of them."""
        out = np.zeros(CURVE_SIZE, np.float32)
        out[-1] = 2.
        points = getattr(self.driver, '_curve_points', None)
        if points is None or 'lane_id' not in state:
            return out
        try:
            found = list(points(env, agent, state))
        except Exception:
            return out
        for distance, curvature in found:
            k = int(np.searchsorted(CURVE_EDGES, distance))
            if k < len(CURVE_EDGES):
                out[k] = max(out[k], min(3., 50. * abs(curvature)))
        try:
            from traffic.v15_rule_expert import curve_cap
            out[-1] = min(2., curve_cap(found) / ROAD['no_car_m_s'])
        except Exception:
            pass
        return out

    def _plan_sent(self, env, other):
        """The plan a policy car has sent, as EXTRA's rows hold it (zeros: none)."""
        if not other.startswith('agent_'):
            return (0., 0., 0., 0.)
        plan = (getattr(self.driver, '_ramp_plan', None) or {}).get(other)
        if plan is None or env.time - plan.get('t', -1e9) >= .15:
            return (0., 0., 0., 0.)
        left = plan.get('T', 0.) - (env.time - plan['t'])
        speed = plan.get('speed', 0.) if plan.get('through') else plan.get('vf') or plan.get('speed', 0.)
        return (1., float(bool(plan.get('through'))), max(0., min(3., left / 10.)), speed / ROAD['no_car_m_s'])

    def _posted_speed(self, env, lane, fallback):
        if lane not in self._posted:
            try:
                self._posted[lane] = float(env.conn.lane.getMaxSpeed(lane))
            except Exception:
                self._posted[lane] = None
        value = self._posted[lane]
        return fallback if value is None else value

    def _scene(self, env, agent, state):
        """(the scene around the car, what is kept beside it): see SCENE and EXTRA. From true positions and the
        map's distances along each car's route (the rule driver's per-step cache); nothing is written. No
        positions: bands and rows read 'no car'."""
        bands, far, close = SCENE_BANDS // 2, ROAD['ahead_m'], SCENE['close_m']
        out = np.empty(SCENE_SIZE, np.float32)
        out[:SCENE_BANDS] = np.tile((0., 1.), bands)
        out[SCENE_BANDS:] = np.tile(NO_CAR, SCENE['way'] + SCENE['merging'])
        more = np.zeros(EXTRA_SIZE, np.float32)
        distances = getattr(self.driver, '_distances', None)
        if distances is None or 'x' not in state:
            return out, more
        mine = distances(env, agent)
        lane, reach = state['lane_id'], ROAD['reach_m']
        ways = sorted((d, name) for name, d in mine.items() if 0. <= d <= ROAD['look_m'] and name != lane)
        slowest, way, merging = [None] * bands, [], []
        for other in self._nearby(env, state['x'], state['y'], reach):
            o = env.states.get(other)
            if other == agent or o is None:
                continue
            ours = float(other.startswith('agent_'))
            accel = max(-1., min(1., o.get('acceleration', 0.) / SCALE))
            start = mine.get(o['lane_id'])
            if start is not None:                                 # on this car's own way
                d = start + o['lane_position']
                if 0. < d <= far:
                    k = min(bands - 1, int(d / ROAD['band_m']))
                    slowest[k] = o['speed'] if slowest[k] is None else min(slowest[k], o['speed'])
                    gap = max(0., d - o.get('length', 5.))
                    way.append((gap, (1., gap / far, min(1., gap / close), o['speed'] / ROAD['no_car_m_s'], ours,
                                      float(o['lane_id'] == lane), accel, self._order(env, agent, other)), other))
                continue
            if not ways:
                continue
            theirs = distances(env, other)
            if lane in theirs:
                continue                                          # behind this car on its own way
            shared = next((name for _, name in ways if name in theirs), None)
            if shared is not None and theirs[shared] <= reach:
                own, their = mine[shared], theirs[shared]
                merging.append((their, (1., own / reach, their / reach, o['speed'] / ROAD['no_car_m_s'], ours,
                                        max(-2., min(2., (their - own) / close)), accel,
                                        self._order(env, agent, other)), other))
        for k, v in enumerate(slowest):
            if v is not None:
                out[2 * k], out[2 * k + 1] = 1., v / ROAD['no_car_m_s']
        way.sort()
        merging.sort()
        for k, (_, row, other) in enumerate(way[:SCENE['way']]):
            out[SCENE_BANDS + SCENE_ROW * k:SCENE_BANDS + SCENE_ROW * (k + 1)] = row
            more[EXTRA_ROW * k:EXTRA_ROW * (k + 1)] = self._plan_sent(env, other)
        base, shift = SCENE_BANDS + SCENE_ROW * SCENE['way'], EXTRA_ROW * SCENE['way']
        for k, (_, row, other) in enumerate(merging[:SCENE['merging']]):
            out[base + SCENE_ROW * k:base + SCENE_ROW * (k + 1)] = row
            more[shift + EXTRA_ROW * k:shift + EXTRA_ROW * (k + 1)] = self._plan_sent(env, other)
        top = ROAD['no_car_m_s']
        at = EXTRA_ROW * (SCENE['way'] + SCENE['merging'])
        allowed = state.get('allowed_speed', top)
        cached = ((getattr(env, '_v14_cache', None) or {}).get(agent) or {}).get('target') or {}
        target = cached.get('target_m_s') if cached.get('eligible') else None
        if target is not None and math.isfinite(target):
            more[at], more[at + 1] = 1., target / top
        more[at + 2], more[at + 3] = allowed / top, self._posted_speed(env, lane, allowed) / top
        for k, (d, name) in enumerate(ways[:4]):
            more[at + 4 + 3 * k:at + 7 + 3 * k] = (1., d / reach, self._posted_speed(env, name, allowed) / top)
        return out, more

    def _road(self, env, agent, state):
        """The road ahead beyond the car's own lane: see ROAD. Zeros where the scene gives no positions."""
        bands = int(ROAD['ahead_m'] / ROAD['band_m'])
        out = np.zeros(ROAD_SIZE, np.float32)
        out[1:2 * bands:2] = 1.                                   # no car in a band: as a car at `no_car_m_s`
        distances = getattr(self.driver, '_distances', None)
        if distances is None or 'x' not in state:
            return out
        mine = distances(env, agent)
        x, y, lane, reach = state['x'], state['y'], state['lane_id'], ROAD['reach_m']
        ways = sorted((d, name) for name, d in mine.items() if 0. <= d <= ROAD['look_m'] and name != lane)
        slowest, merging = [None] * bands, []
        names, xs, ys = self._positions(env)
        for k in np.flatnonzero((np.abs(xs - x) <= reach) & (np.abs(ys - y) <= reach)):
            other = names[k]
            o = env.states.get(other)
            if other == agent or o is None:
                continue
            start = mine.get(o['lane_id'])
            if start is not None:                                 # on this car's own way
                d = start + o['lane_position']
                if 0. < d <= ROAD['ahead_m']:
                    k = min(bands - 1, int(d / ROAD['band_m']))
                    slowest[k] = o['speed'] if slowest[k] is None else min(slowest[k], o['speed'])
                continue
            if not ways:
                continue
            theirs = distances(env, other)
            if lane in theirs:
                continue                                          # behind this car on its own way
            shared = next((name for _, name in ways if name in theirs), None)
            if shared is not None and theirs[shared] <= reach:
                merging.append((theirs[shared], mine[shared], o['speed'], float(other.startswith('agent_'))))
        for k, v in enumerate(slowest):
            if v is not None:
                out[2 * k], out[2 * k + 1] = 1., v / ROAD['no_car_m_s']
        merging.sort()
        for k, (theirs, own, speed, ours) in enumerate(merging[:ROAD['merging']]):
            out[2 * bands + 6 * k:2 * bands + 6 * k + 6] = (1., own / reach, theirs / reach, speed / ROAD['no_car_m_s'],
                                                           ours, max(-2., min(2., (theirs - own) / 50.)))
        return out

    def _near(self, env, agent, state):
        """The nearest cars within NEAR['radius_m'], nearest first, each as (metres ahead, metres to the left, its
        speed, 1 for a policy car), in the car's own frame; rows of zeros after the last. The car's heading is the
        direction it last moved in. Read from the positions the rule driver is given; nothing is written."""
        out = np.zeros((NEAR['cars'], 4), np.float32)
        if 'x' not in state:
            return out
        x, y = float(state['x']), float(state['y'])
        px, py, hx, hy = self._place.get(agent, (x, y, 1., 0.))
        moved = math.hypot(x - px, y - py)
        if .05 < moved < 10.:
            hx, hy = (x - px) / moved, (y - py) / moved
        self._place[agent] = (x, y, hx, hy)
        found = []
        for other, o in env.states.items():
            if other == agent or 'x' not in o:
                continue
            dx, dy = o['x'] - x, o['y'] - y
            if abs(dx) <= NEAR['radius_m'] and abs(dy) <= NEAR['radius_m']:
                d = dx * dx + dy * dy
                if d <= NEAR['radius_m'] ** 2:
                    found.append((d, dx * hx + dy * hy, dy * hx - dx * hy, o['speed'], float(other.startswith('agent_'))))
        found.sort()
        for k, row in enumerate(found[:NEAR['cars']]):
            out[k] = row[1:]
        return out

    def save(self, path):
        r = self.rows
        np.savez_compressed(
            path, x=np.asarray(r['x'], np.float32).reshape(-1, OBSERVATION), request=np.asarray(r['request'], np.float32),
            lane=np.asarray(r['lane'], np.int8), term=np.asarray(r['term'], np.int8),
            car=np.asarray(r['car'], np.int16), t=np.asarray(r['t'], np.float32),
            driven=np.asarray(r['driven'], bool), applied=np.asarray(r['applied'], np.float32),
            applied_lane=np.asarray(r['applied_lane'], np.int8), speed=np.asarray(r['speed'], np.float32),
            give_way=np.asarray(r['give_way'], bool), term_names=np.asarray(self.term_names),
            wanted=np.asarray(r['wanted'], np.float32),
            terms=np.asarray(r['terms'], np.float32).reshape(-1, len(TERM_COLUMNS)),
            **(dict(near=np.asarray(r['near'], np.float16).reshape(-1, NEAR['cars'], 4)) if self.near else {}),
            **(dict(road=np.asarray(r['road'], np.float32).reshape(-1, ROAD_SIZE)) if self.road else {}),
            **(dict(scene=np.asarray(r['scene'], np.float16).reshape(-1, SCENE_SIZE),
                    extra=np.asarray(r['extra'], np.float16).reshape(-1, EXTRA_SIZE),
                    curves=np.asarray(r['curves'], np.float32).reshape(-1, CURVE_SIZE),
                    own=np.asarray(r['own'], np.float32).reshape(-1, OWN_SIZE),
                    conflict=np.asarray(r['conflict'], np.float32)) if self.scene else {}),
            **(dict(route=np.asarray(r['route'], np.float32).reshape(-1, 2)) if self.route_of is not None else {}),
            **(dict(handed=np.asarray(r['handed'], bool), asked=np.asarray(r['asked'], np.float32))
               if self.hand_back is not None else {}))


def windows(data, inputs):
    """The fit's inputs from one run's samples: `features` for every row, a car's earlier rows as its past."""
    spec = INPUTS[inputs]
    keep = [i for i in range(OBSERVATION) if i not in spec['drop']]
    x = data['x'][:, keep]
    around = [data['near'].astype(np.float32).reshape(len(x), -1)] if spec.get('near') else []
    around += [data['road'].astype(np.float32)] if spec.get('road') else []
    around += [scene_part(data['scene'], spec['scene'])] if spec.get('scene') else []
    around += [extra_part(data['extra'], spec['scene'])] if spec.get('extra') else []
    around += [data['curves'][:, :spec['curves']].astype(np.float32)] if spec.get('curves') else []
    around += [speed_part(data['x'], data['extra'], data['curves'])] if spec.get('speeds') else []
    around += [data['own'].astype(np.float32)] if spec.get('own') else []
    around += [merge_part(data['scene'], data['speed'], data['conflict'], spec['scene'])] if spec.get('merge') else []
    if spec.get('route'):         # a run that kept no route (the rule driver without goals): 'no route' in every row
        around += [route_part(data['route']) if 'route' in data
                   else np.zeros((len(x), ROUTE_SIZE), np.float32)]
    if not spec['back']:
        return np.concatenate([x] + around, axis=1)
    car, t = data['car'], data['t']
    order = np.lexsort((t, car))
    parts = [x]
    for back in spec['back']:
        earlier = np.arange(len(x))
        position = np.empty(len(x), np.int64)
        position[order] = np.arange(len(x))
        source = position - back
        ok = source >= 0
        candidate = order[np.clip(source, 0, len(x) - 1)]
        # the same car, and that many decisions earlier (a car put back on the road starts afresh)
        ok &= (car[candidate] == car) & (np.abs(t - t[candidate] - back * .1) < .051)
        earlier = np.where(ok, candidate, earlier)
        parts.append(x[earlier])
    return np.concatenate(parts + around, axis=1)


def before_split(data, within_m=None):
    """The decisions before a split the car's route cares about: it has lanes to move, or is within `within_m`
    (default ROUTE['far_m']) of where it must be in its lane. All False for samples kept without a route."""
    if 'route' not in data:
        return np.zeros(len(data['request']), bool)
    route = np.asarray(data['route'], np.float32)
    reach = ROUTE['far_m'] if within_m is None else float(within_m)
    return (np.nan_to_num(route[:, 0]) != 0) | (np.nan_to_num(route[:, 1], nan=np.inf) < reach)


def weights(data, event=5., urgent=1., urgent_below=-1., split=1.):
    """A sample's weight in the fit: `event` for a merge moment (a term of the merge set the rule driver's request,
    a lane move was asked, or the car was on a give-way lane), 1 otherwise. `urgent`: that weight times this where
    the rule driver was making room for another car at a merge and wanted to brake by 1 m/s^2 or more (its `side`
    or `yield_ramp` term set the request): a few hundred decisions in a loop run of 144,000, and the ones a
    network-driven car collided in (development loop 880, rounds 8 and 9). `urgent_below`: the wanted acceleration
    at or under which that holds (-1 as first used; -0.3 takes in the gentle braking before a ramp car merges ahead,
    where the round 10 network braked 0.2 m/s^2 too little in 19% of decisions at the NW loop). `split`: the weight
    times this for the decisions `before_split` names (the lane moves a route asks for are few among all decisions)."""
    names = [str(n) for n in data['term_names']] if 'term_names' in data else list(TERMS)
    terms = np.array([name not in PLAIN_TERMS for name in names])
    is_event = terms[data['term']] | (data['lane'] != 0) | data['give_way']
    weight = np.where(is_event, float(event), 1.).astype(np.float32)
    if urgent != 1. and 'wanted' in data:
        making_room = np.array([name in ('side', 'yield_ramp') for name in names])[data['term']]
        weight = np.where(making_room & (data['wanted'] <= float(urgent_below)), weight * float(urgent), weight).astype(np.float32)
    if split != 1.:
        weight = np.where(before_split(data), weight * float(split), weight).astype(np.float32)
    return weight, is_event


def load(path):
    """A samples file as a dict of arrays. Curves worked out afterwards for a run that did not record them
    (experiments/learned_driver_curves.py writes `curves.npy` beside the samples) are added as `curves`, and a ramp
    scene's conflict distance (`conflict.npy` beside the samples) as `conflict`."""
    data = np.load(path)
    out = {name: data[name] for name in data.files}
    side = Path(path).with_name('curves.npy')
    if 'curves' not in out and side.exists():
        curves = np.load(side)
        if len(curves) != len(out['request']):
            raise ValueError(f'{side} does not have one row for each sample')
        out['curves'] = curves
    side = Path(path).with_name('conflict.npy')
    if 'conflict' not in out and side.exists():           # a ramp run made before it was kept: one number for the scene
        conflict = np.load(side).astype(np.float32).reshape(-1)
        if len(conflict) not in (1, len(out['request'])):
            raise ValueError(f'{side} holds neither one value nor one for each sample')
        out['conflict'] = np.broadcast_to(conflict, (len(out['request']),)).copy()
    if 'conflict' not in out and 'scene' in out:          # not kept and not one number: unknown (the loop before round 10)
        out['conflict'] = np.full(len(out['request']), np.nan, np.float32)
    return out


def _train(x, heads, weight, sizes, epochs, batch, rate, seed, log, name, start=None, device='cpu'):
    """Fit one stack of layers, from random weights or from `start` (layers of (weight, bias) as Network keeps
    them, of the same sizes). `heads(model output, picked rows)` gives each row's loss. `device`: where the layers
    and each batch are put ('cpu', or 'cuda' with a PyTorch built for it); the samples stay in main memory.
    Returns the torch model, on the CPU."""
    import torch
    torch.manual_seed(seed)
    layers = []
    for a, b in zip(sizes[:-2], sizes[1:-1]):
        layers += [torch.nn.Linear(a, b), torch.nn.ReLU()]
    model = torch.nn.Sequential(*layers, torch.nn.Linear(sizes[-2], sizes[-1]))
    if start is not None:
        linear = [m for m in model if isinstance(m, torch.nn.Linear)]
        if [tuple(m.weight.shape) for m in linear] != [np.asarray(w).T.shape for w, _ in start]:
            raise ValueError(f'{name}: the network to start from does not have these layers')
        with torch.no_grad():
            for m, (w, b) in zip(linear, start):
                m.weight.copy_(torch.tensor(np.asarray(w, np.float32).T))
                m.bias.copy_(torch.tensor(np.asarray(b, np.float32)))
    model.to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=rate)
    generator = torch.Generator().manual_seed(seed)
    steps = epochs * ((len(x) + batch - 1) // batch)
    schedule = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=rate, total_steps=max(steps, 1))
    for epoch in range(epochs):
        order = torch.randperm(len(x), generator=generator)
        total = 0.
        for i in range(0, len(x), batch):
            pick = order[i:i + batch]
            loss = (weight[pick].to(device) * heads(model(x[pick].to(device)), pick)).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            schedule.step()
            total += float(loss.detach()) * len(pick)
        if epoch in (0, epochs - 1) or (epoch + 1) % 10 == 0:
            log(f'  {name} epoch {epoch + 1}: loss {total / len(x):.5f}')
    return model.to('cpu')


def _layers(model):
    import torch
    return [(m.weight.detach().numpy().T.copy(), m.bias.detach().numpy().copy())
            for m in model if isinstance(m, torch.nn.Linear)]


def fit(files, out, inputs='full', hidden=(256, 256), epochs=30, batch=1024, rate=1e-3, seed=0, event=5.,
        lane_weight=1., target='change', huber=2., wanted=False, forced=False, threads=1, aux=0., ceiling=False,
        urgent=1., urgent_below=-1., log=print, init=None, split=1., thin=1, device='cpu'):
    """Fit a network to the rule driver's requests in the sample files, from random weights or from another
    network (`init`). Plain PyTorch, CPU, one thread, deterministic for a seed. Loss: Huber on the first output (see `target`) plus cross-entropy on the
    lane, each sample weighted by `weights`. `wanted`: fit a first stage to the rule driver's wanted acceleration
    (samples that carry it), and give its answer to the main layers (see Network). `forced`: while fitting, the
    main layers are given the rule driver's own wanted value where a sample carries it, not the first stage's
    answer, so they learn what the rule driver does with that value (its step limit and what follows) and do not
    learn to distrust it; when driving they get the first stage's answer. `threads`: CPU threads for the fit.
    `aux` above 0: the first stage also gives each of the rule driver's terms (TERM_COLUMNS), fitted with that
    weight where a sample carries the term; a term is present far more often than it is the lowest (side: 26% of
    round 4's decisions against 5%), so the layers see more of each rule. Only the wanted value is used on.
    `urgent`: see `weights`. A sample whose inputs cannot be worked out (a merging car shown but the merge's conflict
    distance not kept) is left out.
    `init`: a Network (or its file) to go on from, with the same inputs (see `widen` for one that gains the route
    inputs): its layers are the starting weights of both stages, and its input means and spreads are kept, so that
    before the first step the fitted network answers exactly as `init` does. `hidden`, `wanted`, `ceiling` and
    `aux` are then `init`'s. `split`: see `weights`. `thin` above 1: of the decisions that are neither a merge moment
    nor before a split, one in `thin` is kept (by row number within each file, the same for a seed), each with
    `thin` times its weight: fewer rows a pass, the same total weight. `device`: see `_train` ('cuda' is not
    deterministic to the last bit)."""
    import torch
    torch.set_num_threads(int(threads))
    torch.use_deterministic_algorithms(device == 'cpu')
    started_from = None
    if init is not None:
        if not isinstance(init, Network):
            started_from, init = str(init), Network.load(init)
        if init.inputs != inputs or init.target != target:
            raise ValueError(f"the network to go on from takes '{init.inputs}' and gives '{init.target}'")
        hidden = tuple(len(b) for _, b in init.layers[:-1])
        wanted, ceiling = bool(init.first), bool(init.meta.get('stage_ceiling'))
        aux = float(init.meta.get('aux', 0.)) if init.first and len(init.first[-1][1]) > 1 else 0.
    xs, ys, ls, ws, wants, owns, parts, tops, left_out = [], [], [], [], [], [], [], [], 0
    for path in files:
        data = load(path)
        rows = windows(data, inputs)
        good = ~np.isnan(rows).any(axis=1)
        left_out += int((~good).sum())
        row_weight, is_event = weights(data, event, urgent, urgent_below, split)
        if thin > 1:
            plain = ~is_event & ~before_split(data)
            kept = (np.arange(len(plain)) + seed) % int(thin) == 0
            good &= ~plain | kept
            row_weight = np.where(plain, row_weight * float(thin), row_weight).astype(np.float32)
        xs.append(rows[good])
        if target == 'change':
            ys.append(((data['request'] - SCALE * data['x'][:, OWN_ACCELERATION]) / BAND)[good])
        else:
            ys.append(np.clip(data['request'] / SCALE, -1., 1.)[good])
        ls.append(data['lane'].astype(np.int64)[good] + 1)
        ws.append(row_weight[good])
        wants.append((data['wanted'] if 'wanted' in data else np.full(len(data['request']), np.nan, np.float32))[good])
        owns.append(data['x'][good, OWN_ACCELERATION])
        tops.append(data['x'][good, CEILING])
        parts.append((data['terms'] if 'terms' in data
                      else np.full((len(data['request']), len(TERM_COLUMNS)), np.nan, np.float32))[good])
    x, y, lane, w, want, own, part = (np.concatenate(a) for a in (xs, ys, ls, ws, wants, owns, parts))
    if left_out:
        log(f'  {left_out} samples left out: inputs not known')
    if init is not None:
        mean, std = init.mean, init.std
        if len(mean) != x.shape[1]:
            raise ValueError('the network to go on from has another number of inputs')
    else:
        mean, std = x.mean(0), x.std(0)
        std = np.where(std < 1e-6, 1., std).astype(np.float32)
    tx = torch.tensor((x - mean) / std, dtype=torch.float32)
    ty, tl, tw = torch.tensor(y, dtype=torch.float32), torch.tensor(lane), torch.tensor(w)
    first = None
    if wanted:
        known = ~np.isnan(want)
        if not known.any():
            raise ValueError('no sample carries the wanted acceleration')
        tt = torch.tensor(np.where(known, want, 0.) / SCALE, dtype=torch.float32)
        loss_w = torch.nn.HuberLoss(reduction='none', delta=.2)
        has = ~np.isnan(part)
        tp = torch.tensor(np.clip(np.where(has, part, 0.), *WANTED_RANGE) / SCALE, dtype=torch.float32)
        th = torch.tensor(has, dtype=torch.float32)

        def first_loss(o, pick):
            loss = loss_w(o[:, 0], tt[pick].to(o.device))
            if aux > 0.:
                loss = loss + aux * (th[pick].to(o.device) * loss_w(o[:, 1:], tp[pick].to(o.device))).sum(1)
            return loss

        stage = _train(tx, first_loss, tw * torch.tensor(known, dtype=torch.float32),
                       (x.shape[1],) + tuple(hidden) + (1 + (len(TERM_COLUMNS) if aux > 0. else 0),), epochs, batch,
                       rate, seed, log, 'wanted', start=init.first if init is not None else None, device=device)
        first = _layers(stage)
        with torch.no_grad():
            guess = np.concatenate([stage(tx[i:i + 65536])[:, 0].numpy() for i in range(0, len(tx), 65536)])
        if forced:
            guess = np.where(known, want / SCALE, guess).astype(np.float32)
        tops = np.concatenate(tops) if ceiling else None
        tx = torch.cat([tx, torch.tensor(stage_inputs(guess, own, tops))], dim=1)
    loss_of = torch.nn.HuberLoss(reduction='none', delta=float(huber) if target == 'change' else .1)

    def heads(o, pick):
        return (loss_of(o[:, 0], ty[pick].to(o.device))
                + lane_weight * torch.nn.functional.cross_entropy(o[:, 1:], tl[pick].to(o.device), reduction='none'))

    model = _train(tx, heads, tw, (tx.shape[1],) + tuple(hidden) + (4,), epochs, batch, rate, seed + 1, log, 'request',
                   start=init.layers if init is not None else None, device=device)
    meta = dict(schema=SCHEMA, inputs=inputs, target=target, hidden=list(hidden), epochs=epochs, batch=batch, rate=rate,
                seed=seed, event_weight=event, lane_weight=lane_weight, huber=huber, wanted=bool(wanted),
                forced=bool(forced), threads=int(threads), aux=float(aux), stage_ceiling=bool(ceiling and wanted),
                urgent_weight=float(urgent), urgent_below=float(urgent_below), left_out=left_out, samples=int(len(x)), files=[str(f) for f in files], mean=np.asarray(mean).tolist(), std=np.asarray(std).tolist())
    if init is not None or split != 1. or thin > 1 or device != 'cpu':
        meta.update(split_weight=float(split), thin=int(thin), device=str(device),
                    started_from=started_from, fine_tuned=init is not None)
    network = Network(_layers(model), meta, first)
    if out is not None:
        Path(out).parent.mkdir(parents=True, exist_ok=True)
        network.save(out)
    return network


def widen(network, inputs='scene14-route'):
    """The same network with the inputs `inputs` adds after its own (today: the route inputs after 'scene14'). The
    new inputs get weights of zero in both stages, a mean of 0 and a spread of 1, so the widened network answers
    exactly as the one given whatever the new inputs hold; a fit that goes on from it (`fit(..., init=...)`) is
    what gives them weights."""
    added = input_size(inputs) - input_size(network.inputs)
    old, new = INPUTS[network.inputs], INPUTS[inputs]
    if added <= 0 or {k: v for k, v in new.items() if k != 'route'} != dict(old) or not new.get('route'):
        raise ValueError(f"'{inputs}' is not '{network.inputs}' with the route inputs added")
    at = input_size(network.inputs)

    def wider(layers):
        (w, b), rest = layers[0], layers[1:]
        if w.shape[0] < at:
            raise ValueError('the first layer is narrower than the inputs')
        w = np.concatenate([w[:at], np.zeros((added, w.shape[1]), np.float32), w[at:]])     # stage inputs stay last
        return [(w, b)] + list(rest)

    meta = dict(network.meta, inputs=inputs, widened_from=network.inputs,
                mean=np.concatenate([network.mean, np.zeros(added, np.float32)]).tolist(),
                std=np.concatenate([network.std, np.ones(added, np.float32)]).tolist())
    return Network(wider(network.layers), meta, wider(network.first) if network.first else None)


def score(network, files):
    """How well a network repeats the rule driver's answers on sample files (no driving): the share of the
    request's variance it explains, its mean absolute error in m/s^2, for all samples and for merge moments, and
    the lane answers it gets right among those where the rule driver asked for a move."""
    out = {}
    request, predicted, lane, lane_predicted, event, own, want, guess = [], [], [], [], [], [], [], []
    for path in files:
        data = load(path)
        inputs = windows(data, network.inputs)
        p, scores = network.requests(inputs, data['x'])
        if network.first and 'wanted' in data:
            want.append(data['wanted'])
            guess.append(network.outputs(inputs, data['x'])[2])
        else:
            want.append(np.full(len(p), np.nan, np.float32))
            guess.append(np.full(len(p), np.nan, np.float32))
        allowed = data['x'][:, list(ALLOWED)] > .5
        allowed[:, 1] = True
        request.append(data['request'])
        predicted.append(p)
        own.append(SCALE * data['x'][:, OWN_ACCELERATION])
        lane.append(data['lane'])
        lane_predicted.append(np.array(LANES)[np.argmax(np.where(allowed, scores, -np.inf), axis=1)])
        event.append(weights(data)[1])
    request, predicted, lane, lane_predicted, event, own, want, guess = (
        np.concatenate(a) for a in (request, predicted, lane, lane_predicted, event, own, want, guess))
    for name, pick in (('all', np.ones(len(request), bool)), ('merge_moments', event), ('other', ~event)):
        if pick.sum() < 2:
            continue
        r, p, a = request[pick], predicted[pick], own[pick]
        moved = np.abs(r - a) >= .05               # the rule driver moved its request off the measured acceleration
        out[name] = dict(samples=int(pick.sum()),
                         explained=round(float(1. - ((r - p) ** 2).mean() / max(r.var(), 1e-9)), 4),
                         explained_by_repeating=round(float(1. - ((r - a) ** 2).mean() / max(r.var(), 1e-9)), 4),
                         change_explained=round(float(1. - ((r - p) ** 2).mean() / max(((r - a) ** 2).mean(), 1e-9)), 4),
                         mean_abs_error_m_s2=round(float(np.abs(r - p).mean()), 4),
                         moved=int(moved.sum()),
                         moved_direction_right=round(float((np.sign(p - a)[moved] == np.sign(r - a)[moved]).mean()), 4)
                         if moved.any() else None,
                         still_kept_within_0p05=round(float((np.abs(p - a)[~moved] < .05).mean()), 4)
                         if (~moved).any() else None)
        known = pick & ~np.isnan(want) & ~np.isnan(guess)
        if known.any():
            miss = np.abs(want - guess)[known]
            out[name].update(wanted_mean_abs_error_m_s2=round(float(miss.mean()), 4),
                             wanted_within_0p3=round(float((miss <= .3).mean()), 4))
    moves = lane != 0
    out['lane'] = dict(moves_asked=int(moves.sum()),
                       moves_matched=int((lane_predicted[moves] == lane[moves]).sum()),
                       moves_added=int((lane_predicted[~moves] != 0).sum()))
    return out

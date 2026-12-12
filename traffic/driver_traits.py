"""Driver traits on the SUMO base: human drivers with IDM parameters calibrated to trajectory data, and one uniform AV type.

December 11, 2026, thread "Add realistic driver variation to SUMO cars" (the user: "add variation to the sumo vehicles
so they act more similar to real drivers ... some accelerate faster, brake sooner or later, average higher or lower
speeds"; and "wouldn't it make sense for the hivemind cars to be uniform base drivers? since realistically they would
be autonomous and probably use the same policy"). documentation/driver-traits-v01.md has the sources, the runs and
what is not known.

What was there. traffic/la_sandbox.DRIVERS ('sandbox-drivers-v2') already gives every SUMO car its own speed, time
gap, acceleration, braking and lcSpeedGain, as shares of three driver types whose acceleration is 2.2 to 3.0 m/s^2
with braking 4.5 m/s^2, deterministic, deciding every 0.1 s. Fits of the IDM to measured trajectories give an
acceleration of about 1.0 to 1.6 m/s^2 and the IDM does not amplify a disturbance above about 1.5 m/s^2 (sources in
the note), so that population cannot grow a stop-and-go wave.

What this adds.

- `SETS`: named trait sets. A set is a `drivers` dict for traffic/la_sandbox.Sandbox; one with `traits=True` is drawn
  here (`draw`), through la_sandbox.sumo_driver. Every value of a car depends on (set name, seed, place slot, trait
  name) only: never on the share, the arm, the car's id or which cars are hivemind, and adding a trait to a set does
  not move the other draws. `road_share` and `pass_on_right` are la_sandbox.DRIVERS's, so a seed's start places are
  the same under every set.
- `UniformAV`: a behaviour layer (Class(env, legs, seed) + tick(), as traffic/sumo_hive's) that gives every treated
  car the one AV parameter set `AV`, once, when it is built. Alone it is the sweep's `av-off` arm (a uniform AV, no
  cooperation); in front of a cooperation layer it is `av-hive`. The difference between those two arms is what
  cooperation adds; the difference between `av-off` and share 0 is what replacing human drivers with a uniform AV
  adds. A cooperation layer after it may still change a setting deliberately, inside its own code.

`DEFAULT` ('baseline-v4': baseline-v3 plus human-like perception and the start fix) is the SUMO build's baseline
since the user approved it on the evening of December 11, 2026; baseline-v3 was the baseline for some hours before;
`--drivers v2` is the scene every earlier run used. la_sandbox.Sandbox's own default is still v2 (the policy-driver
scenes are not changed).
"""
from __future__ import annotations

import math
import random

from traffic.highway_v05_demand import CAP

SALT = 20261211
DIGITS = 3

# la_sandbox.DRIVERS's scene settings, kept so that a seed's start places do not depend on the trait set
_SCENE = dict(road_share=(.5, 1.5), pass_on_right=True)

# A trait is (median, sigma of ln, low, high): lognormal, drawn again outside [low, high]. Sources (the note has the
# links and the tables):
# These are IDM parameters calibrated to trajectory data, not averages of what human drivers do: `accel` is the
# model's acceleration on an empty road from standstill, and a driver uses less than it nearly all the time.
#   tau      IDM time gap T. Kesting & Treiber 2008 (three drivers followed by radar): 1.03 to 1.51 s. Treiber &
#            Kesting, Traffic Flow Dynamics, table 11.2: 1.0 s. Median 1.2 s here; with length + gap of 7.3 m a lane
#            of such drivers carries about 2,400 cars an hour at 60 mph (Highway Capacity Manual: 2,300).
#   accel    IDM acceleration a. Kesting & Treiber 2008: 0.96 to 1.58 m/s^2; book: 1.0; Treiber, Hennecke & Helbing
#            2000: 0.73.
#   decel    IDM comfortable braking b. Kesting & Treiber 2008: 0.61 to 3.73 m/s^2; book: 1.5 ("below 2").
#   min_gap  IDM standstill gap s0. Kesting & Treiber 2008: 1.04 to 3.40 m; book: 2 m.
#   speed    desired speed as a share of the limit: normal, deviation 0.10, cut at 0.8 and 1.2: SUMO's own default
#            for passenger cars (unchanged from sandbox-drivers-v2).
#   action_step  seconds between a driver's decisions (SUMO's actionStepLength): a reaction time. A choice of
#            mechanism, not a calibrated value (see the note); None leaves SUMO's every-step decisions.
#   lc_speed_gain, lc_assertive  SUMO lane-change model settings, uniform. No calibration was found for them: a
#            choice, and lc_assertive is narrow on purpose.
# The widths (sigma of ln) are a choice: the sources give ranges over a few drivers, not a population's spread.
HUMAN_V3 = dict(_SCENE, name='human-drivers-v3', traits=True, model='IDM', speed_dev=.10, speed_cut=(.8, 1.2),
                tau=(1.2, .25, .7, 2.2), accel=(1.2, .25, .7, 2.0), decel=(1.8, .25, 1.0, 3.5),
                min_gap=(2.5, .20, 1.5, 4.0), action_step=None, lc_speed_gain=(0., 1.), lc_assertive=(.8, 1.3))
# Where the cars start (the user, December 11: "why do the cars spawn in so uniformly ... use a random number algo
# like the one used to calculate pi"). The old start is a lattice: places 34.8 m apart on every lane, a random subset
# taken, every car at 12 m/s. START_RANDOM draws each place anywhere along its lane (uniform, seeded by lane), keeps
# only `min_gap_m` bumper to bumper between two cars of a lane, so cars come in bunches and gaps, and lets SUMO give
# each car the fastest speed that is safe behind its leader ('max') instead of 12 m/s for all. The place depends on
# the seed and the car count only. la_sandbox.place does it; a set carries it as `start`.
START_RANDOM = dict(name='random-start-v1', min_gap_m=8., speed='max')
# START_RANDOM without the places in the last 150 m of a lane. A car placed 40 m before its lane's end at 75 mph whose
# first goal leads off another lane cannot stop: SUMO stops it dead at the end ("emergency stop ... no connection") and
# the car behind hits it (seed 3, sumo_348 into sumo_344 on w9000000007_3 at 2 s, in every arm). 150 m is the stopping
# distance from 75 mph at 4 m/s^2 with a margin. The other places are the same draws; freed cars fill later places.
START_RANDOM_V2 = dict(START_RANDOM, name='random-start-v2', draws=START_RANDOM['name'], end_clear_m=150.)
# the same drivers deciding every 0.3 to 1.0 s instead of every 0.1 s
HUMAN_V3R = dict(HUMAN_V3, name='human-drivers-v3r', action_step=(.3, 1.0))
# Human-like perception and reflexes (the user, December 11: "wait we should have perception and reflexes also be
# human-like"). Until now every SUMO car, human or AV, read its leader's gap and speed exactly and decided every 0.1 s.
#   PERCEPTION  SUMO's driver-state device (sumo.dlr.de/docs/Driver_State.html) on the human cars: the gap and the
#            speed difference to the leader are read with a slowly wandering error, and a change is only noticed past
#            a threshold. Sized after the Human Driver Model (Treiber, Kesting & Helbing 2006, Physica A 360, "Delays,
#            inaccuracies, and anticipation in microscopic traffic models"): gap error 5% of the gap, speed-difference
#            error 0.01/s times the gap, error correlation time 20 s. With SUMO's coefficients (0.75 and 0.15 times the
#            gap times an error of deviation 0.2 * (1 - awareness), time scale coefficient * awareness) that is
#            awareness 2/3 and time-scale coefficient 30.
#   REACTION  seconds between a driver's decisions (actionStepLength), lognormal, never above the car's own time gap
#            (SUMO's IDM has no anticipation, so a decision interval above the time gap gives crashes a real driver
#            avoids by looking further ahead; the 2006 paper's point). The mean delay to an event is half the
#            interval. A choice, not a fit: brake reaction to an expected event is about 0.7 s, to an unexpected
#            one about 1.25 s (Green 2000, Transportation Human Factors 2(3)). The top is 0.7 s because SUMO 1.27.1's
#            device wraps longer intervals (MSDriverState.cpp updateReactionTime keeps three bits of remquo's
#            quotient: 0.9 s becomes 0.1 s): so the delay here is on the short side of human, mean about 0.3 s.
PERCEPTION = {'has.driverstate.device': 'true', 'device.driverstate.initialAwareness': '0.667',
              'device.driverstate.errorTimeScaleCoefficient': '30'}
REACTION = (.6, .25, .3, .7)
# what turns the device's errors off on one car at run time (the uniform AV senses exactly)
PERCEPTION_OFF = {'device.driverstate.originalReactionTime': '0.1', 'device.driverstate.maximalReactionTime': '0.1',
                  'device.driverstate.awareness': '1', 'device.driverstate.headwayErrorCoefficient': '0',
                  'device.driverstate.speedDifferenceErrorCoefficient': '0', 'device.driverstate.errorState': '0'}
# for comparison only: SUMO's Krauss model with its random slow-downs (sigma), the same draws otherwise
KRAUSS = dict(HUMAN_V3, name='krauss-sigma-v1', model='Krauss', sigma=(.3, .7))
# for comparison only: SUMO's Extended IDM (Salles, Kaufmann & Reuss 2020) with its defaults for the driver's errors
EIDM = dict(HUMAN_V3, name='eidm-v1', model='EIDM')

# The one AV type of hivemind cars. A design choice, kept conservative, not a measured vehicle: a 1.5 s gap is the
# middle of what seven commercial ACC systems keep (0.54 to 2.05 s between their shortest and longest setting, Gunter
# et al. 2020); acceleration 1.5 m/s^2 is where the IDM stops amplifying disturbances, braking 2.0 m/s^2 the top of
# comfortable; it drives at the limit (its top speed is 65 mph, so the lane's limit decides), decides every step and
# has no randomness.
AV = dict(name='hive-av-v1', tau=1.5, accel=1.5, decel=2.0, minGap=2.5, speedFactor=1.0, maxSpeed=65. * .44704,
          actionStepLength=.1, imperfection=0., lcSpeedGain=.5, lcAssertive=1.0)


# the AV as a vehicle type in the demand file, for sets whose human cars use another car-following model
AV_TYPE = dict(id='hive_av', carFollowModel='IDM', tau=AV['tau'], accel=AV['accel'], decel=AV['decel'],
               minGap=AV['minGap'], speedFactor=AV['speedFactor'], maxSpeed=round(AV['maxSpeed'], 3),
               actionStepLength=AV['actionStepLength'], lcSpeedGain=AV['lcSpeedGain'], lcAssertive=AV['lcAssertive'])


# Speed limits (the user, December 11: "can we raise the speed limit for the cars to match the actual speed limit"
# ... "ok lets raise that then"). The network file carries OpenStreetMap's limits: 65 mph on the mainline (93
# lane-km), 45 mph on ramps and connectors (19 lane-km). Every scene so far cut all lanes to the merge benchmark's
# 60 mph ceiling. A set with limits='network' gives the lanes the file's limits back (la_sandbox.SandboxEnv) and
# lets a car's top speed be its speed draw times 65 mph. Ramps and connectors stay at 45 mph.
# The default of the SUMO build since December 11, 2026 (the user's "yes" to realistic drivers, a uniform AV, random
# starts and 65 mph limits as the new baseline, reaction times off): experiments/sumo_sweep.py and
# experiments/goal_legs_run.py --driver sumo use it; --drivers v2 gives the old scene back.
# Since the evening of December 11 ('yes' to perception errors plus the start fix, no slower reflexes): baseline-v4 =
# baseline-v3's drivers with PERCEPTION, from START_RANDOM_V2. baseline-v3 stays selectable (every result before it).
DEFAULT = 'baseline-v4'
LIMITS_NETWORK = 'network'
ACCEL_VARIANTS = (1.0, 1.5, 2.0)
TOP_MPH = 65.
TOP = TOP_MPH * .44704
# The proposed new baseline: the fitted human drivers, random start places, the network's own speed limits.
BASELINE_V3 = dict(HUMAN_V3, name='baseline-v3', draws=HUMAN_V3['name'], start=None, limits=LIMITS_NETWORK)


def sets():
    from traffic import la_sandbox as S
    out = {'v2': S.DRIVERS, 'human-v3': HUMAN_V3, 'human-v3r': HUMAN_V3R, 'krauss': KRAUSS, 'eidm': EIDM}
    out['v2+limits'] = dict(S.DRIVERS, name=f'{S.DRIVERS["name"]}+network-limits', draws=S.DRIVERS['name'],
                            limits=LIMITS_NETWORK)
    out['baseline-v3'] = dict(BASELINE_V3, start=START_RANDOM)
    out['baseline-v3r'] = dict(out['baseline-v3'], name='baseline-v3r', action_step=HUMAN_V3R['action_step'])
    # Sensitivity to the human acceleration (the user, December 11: "is that acceleration proven to be like human
    # average?" It is not: 1.2 m/s^2 is the IDM's parameter fitted to a few followed drivers). The baseline with the
    # median at 1.0, 1.5 and 2.0 m/s^2: the same draw for every car scaled (bounds too), every other trait, the start
    # places and the limits identical, so a result can be shown not to hinge on the number.
    # human-like perception alone (-v3p) and with human-like reaction intervals (-v3h): the baseline's draws unchanged
    out['baseline-v3p'] = dict(out['baseline-v3'], name='baseline-v3p', perception=PERCEPTION)
    out['baseline-v3h'] = dict(out['baseline-v3'], name='baseline-v3h', perception=PERCEPTION, reaction=REACTION)
    # the same two sets from start places kept clear of lane ends (the start-up collision fix): not yet a default
    for name in ('baseline-v3', 'baseline-v3h'):
        out[f'{name}+start2'] = dict(out[name], name=f'{name}+start2', start=START_RANDOM_V2)
    # Reflexes on braking and accelerating only (the user, December 11 evening: "hmm try it"): SUMO's Extended IDM
    # renews a car's acceleration at action points (`treaction` apart, sooner when the wanted acceleration moves by
    # `epsilonacc`) and carries its own estimation errors, while lane changes are still decided every step; the
    # action step (-v3r, -v3h) slows lane changes too and doubled the humans' missed splits beside AV cars. The AV
    # needs a type of its own here (AV_TYPE). Variants, not a default; no driver-state device (the model has errors).
    for tag, seconds in (('e05', .5), ('e10', 1.), ('e15', 1.5)):
        out[f'baseline-v4{tag}'] = dict(out['baseline-v3'], name=f'baseline-v4{tag}', model='EIDM',
                                         start=START_RANDOM_V2, extra=dict(treaction=seconds), av_type=AV_TYPE)
    out['baseline-v4'] = dict(out['baseline-v3'], name='baseline-v4', perception=PERCEPTION, start=START_RANDOM_V2)
    # comparison only, share 0 only (UniformAV cannot take the model's errors off a car): the baseline on SUMO's EIDM
    out['baseline-v3e'] = dict(out['baseline-v3'], name='baseline-v3e', model='EIDM')
    for median in ACCEL_VARIANTS:
        scale = median / HUMAN_V3['accel'][0]
        m, sigma, low, high = HUMAN_V3['accel']
        out[f'baseline-v3-a{int(round(10 * median)):02d}'] = dict(
            out['baseline-v3'], name=f'baseline-v3-a{int(round(10 * median)):02d}',
            accel=(median, sigma, round(low * scale, 4), round(high * scale, 4)))
    # NAME+random: the same drivers from random start places
    out.update({f'{name}+random': dict(d, name=f'{d["name"]}+{START_RANDOM["name"]}', draws=d['name'],
                                         start=START_RANDOM)
                for name, d in list(out.items()) if not d.get('start') and not d.get('limits')})
    return out


def resolve(name):
    """The `drivers` dict of a set's name (or the dict itself)."""
    if isinstance(name, dict):
        return name
    table = sets()
    if name not in table:
        raise ValueError(f'Unknown driver set {name!r}: {sorted(table)}')
    return table[name]


def _rng(d, seed, slot, trait):
    return random.Random(f'{SALT}:{d.get("draws", d["name"])}:{int(seed)}:{slot}:{trait}')


def _lognormal(rng, median, sigma, low, high):
    while True:
        x = median * math.exp(rng.gauss(0., sigma))
        if low <= x <= high:
            return x


def draw(d, profile, seed, slot):
    """One car's vType attributes under the trait set `d`. `profile` (the car's old driver type) is not used: the
    values come from the set alone, so the three types' own settings do not leak into it."""
    r = lambda trait: _rng(d, seed, slot, trait)
    rng = r('speed')
    while True:
        f = rng.gauss(1., d['speed_dev'])
        if d['speed_cut'][0] <= f <= d['speed_cut'][1]:
            break
    top = TOP if d.get('limits') == LIMITS_NETWORK else CAP
    out = dict(carFollowModel=d['model'], speedFactor=round(f, DIGITS), maxSpeed=round(top * f, DIGITS),
               tau=round(_lognormal(r('tau'), *d['tau']), DIGITS),
               accel=round(_lognormal(r('accel'), *d['accel']), DIGITS),
               decel=round(_lognormal(r('decel'), *d['decel']), DIGITS),
               minGap=round(_lognormal(r('min_gap'), *d['min_gap']), DIGITS),
               lcSpeedGain=round(r('lc_speed_gain').uniform(*d['lc_speed_gain']), DIGITS),
               lcAssertive=round(r('lc_assertive').uniform(*d['lc_assertive']), DIGITS))
    if d.get('action_step'):
        # a multiple of the 0.1 s step, as SUMO wants
        out['actionStepLength'] = round(round(r('action_step').uniform(*d['action_step']), 1), 1)
    if d.get('reaction'):
        a = min(_lognormal(r('reaction'), *d['reaction']), out['tau'])
        out['actionStepLength'] = max(.1, min(round(a, 1), math.floor(out['tau'] * 10 + 1e-9) / 10))
    if d.get('perception'):
        out['params'] = dict(d['perception'])      # child <param> elements of the car's type, not attributes
    out.update(d.get('extra') or {})
    if d.get('sigma'):
        out['sigma'] = round(r('sigma').uniform(*d['sigma']), DIGITS)
    out['draw'] = round(f, 4)
    return out


def table(d, seed, slots):
    """{slot: traits} for a seed: what `draw` gives, without building a scene (tests, the input hash)."""
    d = resolve(d)
    return {slot: draw(d, None, seed, slot) for slot in slots}


class UniformAV:
    """Every treated car becomes the one AV type `AV`, once, when the layer is built. No command afterwards."""

    name = 'UniformAV'

    def __init__(self, env, legs, seed, av=None):
        self.av = dict(AV if av is None else av)
        v = env.conn.vehicle
        self.counts = dict(av_cars=0)
        try:
            typed = AV_TYPE['id'] in env.conn.vehicletype.getIDList()
        except Exception:
            typed = False
        for car in sorted(legs.hive):
            if typed:
                v.setType(car, AV_TYPE['id'])
            apply_av(v, car, self.av)
            self.counts['av_cars'] += 1

    def tick(self):
        pass


def apply_av(vehicle, car, av=AV):
    vehicle.setTau(car, av['tau'])
    vehicle.setAccel(car, av['accel'])
    vehicle.setDecel(car, av['decel'])
    vehicle.setMinGap(car, av['minGap'])
    vehicle.setMaxSpeed(car, av['maxSpeed'])
    vehicle.setSpeedFactor(car, av['speedFactor'])
    vehicle.setImperfection(car, av['imperfection'])
    vehicle.setActionStepLength(car, av['actionStepLength'])
    vehicle.setParameter(car, 'laneChangeModel.lcSpeedGain', str(av['lcSpeedGain']))
    vehicle.setParameter(car, 'laneChangeModel.lcAssertive', str(av['lcAssertive']))
    if has_perception(vehicle, car):
        for key, value in PERCEPTION_OFF.items():
            vehicle.setParameter(car, key, value)


def has_perception(vehicle, car):
    try:
        return vehicle.getParameter(car, 'has.driverstate.device') == 'true'
    except Exception:
        return False

"""Learned close following (RL-trained CACC): a vectorised one-lane platoon simulator in JAX.

Thousands of independent lines of 8 connected cars run in parallel on one lane. In every episode one car of the line
(the "broadcaster") brakes or accelerates for a while and broadcasts what it is doing. The others must keep a short
time gap to the car directly ahead, match speeds, and keep the disturbance from growing down the line.

It is longitudinal arithmetic, not SUMO and not PhysX: point-mass cars with a first-order actuator lag, per-car
acceleration limits, and a radio with delay and packet loss. It exists so a controller can be trained on hundreds of
millions of car-steps in an hour on a CPU; anything trained here must be validated in SUMO and PhysX afterwards.

Conventions match traffic/hivemind_gaps.py where they overlap: standstill gap 2.5 m, gaps bumper to bumper, a car is
4.8 m long, the target gap is standstill + h x speed.

What is randomised per episode (per car where noted):
- time gap h in [0.3, 0.6] s, start speed in [18, 30] m/s, start gaps within +-1.5 m of the target;
- radio delay 1 or 2 steps (50 or 100 ms) and packet loss in [0, 0.6], drawn per packet;
- actuator lag tau in [0.15, 0.4] s, braking limit in [5.5, 8] m/s^2 and drive limit in [1.5, 3] m/s^2 (per car,
  standing in for mass, tyres and brake hardware);
- the broadcaster (any car but the last), when it starts (2-8 s), braking (75%, 1-6 m/s^2) or accelerating
  (0.5-2 m/s^2, head car only), for 0.5-4 s.

Messages: every car sends (planned acceleration, speed, event flag) every step. A follower holds the last packet it
received from the car directly ahead and from the broadcaster, with each packet's age.
"""
from __future__ import annotations

from functools import partial
from typing import NamedTuple

import jax
import jax.numpy as jnp

DT = .05
N_CARS = 8
EP_STEPS = 400                 # 20 s
CAR_LEN = 4.8
S0 = 2.5                       # standstill gap (hivemind_gaps.SETTINGS['standstill_m'])
D_MAX = 3                      # message history kept (steps)
U_MIN, U_MAX = -8., 3.         # the policy's command range before each car's own limits
OBS_DIM = 19
MARGIN = 1.         # the shield stops a car this far behind the one ahead
BUFFER = 1.         # the target gap is at least the nominal safe gap plus this
BACKSTOP = 1.       # m/s over the worst-case safe speed before the shield acts
RADIO_BUDGET = .2   # the radio silence the spacing allows for (4 lost packets) before the shield tightens


class Params(NamedTuple):
    h: jnp.ndarray          # (B,) target time gap, s
    delay: jnp.ndarray      # (B,) int, steps
    loss: jnp.ndarray       # (B,) packet loss probability
    tau: jnp.ndarray        # (B,N) actuator lag, s
    bmax: jnp.ndarray       # (B,N) braking limit, m/s^2 (positive)
    amax: jnp.ndarray       # (B,N) drive limit
    vref: jnp.ndarray       # (B,) the head car's cruise speed
    k: jnp.ndarray          # (B,) int, the broadcaster
    ts: jnp.ndarray         # (B,) int, shock start step
    te: jnp.ndarray         # (B,) int, shock end step
    ashock: jnp.ndarray     # (B,) commanded acceleration during the shock
    bc_on: jnp.ndarray      # (B,) 1.0 if broadcaster messages are delivered at all (0 for the no-broadcast ablation)


class State(NamedTuple):
    x: jnp.ndarray          # (B,N) front-bumper position
    v: jnp.ndarray
    a: jnp.ndarray          # actual acceleration
    u: jnp.ndarray          # last command
    hist: jnp.ndarray       # (B,D,N,3) messages sent j steps ago: (planned u, v, event flag)
    pred_mem: jnp.ndarray   # (B,N,3) last packet from the car ahead, as received by car i
    pred_age: jnp.ndarray   # (B,N) its age, s
    bc_mem: jnp.ndarray     # (B,N,3) last packet from the broadcaster
    bc_age: jnp.ndarray
    t: jnp.ndarray          # (B,) int
    p: Params


def _u(key, shape, lo, hi):
    return jax.random.uniform(key, shape, minval=lo, maxval=hi)


def sample_params(key, B, overrides=None):
    """Episode parameters. `overrides` (dict) fixes any field to a scalar, e.g. loss=0.5, h=0.3, brake_only=True."""
    o = overrides or {}
    ks = jax.random.split(key, 16)
    h = jnp.full((B,), o['h']) if 'h' in o else _u(ks[0], (B,), .3, .6)
    delay = jnp.full((B,), o['delay'], jnp.int32) if 'delay' in o else jax.random.randint(ks[1], (B,), 1, 3)
    loss = jnp.full((B,), o['loss']) if 'loss' in o else _u(ks[2], (B,), 0., .6)
    tau = _u(ks[3], (B, N_CARS), .15, .4)
    bmax = _u(ks[4], (B, N_CARS), 5.5, 8.)
    amax = _u(ks[5], (B, N_CARS), 1.5, 3.)
    vref = _u(ks[6], (B,), 18., 30.)
    k = jnp.full((B,), o['k'], jnp.int32) if 'k' in o else jax.random.randint(ks[7], (B,), 0, N_CARS - 1)
    ts = jnp.round(_u(ks[8], (B,), 2., 8.) / DT).astype(jnp.int32)
    dur = _u(ks[9], (B,), .5, 4.)
    if 'dur' in o:
        dur = jnp.full((B,), o['dur'])
    te = ts + jnp.round(dur / DT).astype(jnp.int32)
    p_brake = o.get('p_brake', .75)
    brake = _u(ks[10], (B,), 0., 1.) < p_brake
    bmag = _u(ks[11], (B,), *o.get('brake_range', (1., 6.)))
    # emergency stops: a share of the braking shocks brake at 5-8 m/s^2 for 2-5 s (always clipped by the car's limit)
    emerg = _u(ks[13], (B,), 0., 1.) < o.get('emerg_share', 0.)
    bmag = jnp.where(emerg, _u(ks[14], (B,), 5., 8.), bmag)
    te = jnp.where(emerg & brake & ('dur' not in o), ts + jnp.round(_u(ks[15], (B,), 2., 5.) / DT).astype(jnp.int32), te)
    amag = _u(ks[12], (B,), .5, 2.)
    ashock = jnp.where(brake, -bmag, amag)
    # a car inside the line that accelerated on its own would simply drive into the car ahead; accelerations are the
    # head car's only
    k = jnp.where(brake, k, 0)
    bc_on = jnp.full((B,), float(o.get('bc_on', 1.)))
    return Params(h, delay, loss, tau, bmax, amax, vref, k, ts, te, ashock, bc_on)


def reset(key, B, overrides=None):
    k1, k2 = jax.random.split(key)
    p = sample_params(k1, B, overrides)
    v0 = jnp.broadcast_to(p.vref[:, None], (B, N_CARS))
    b_lead = jnp.concatenate([p.bmax[:, :1], p.bmax[:, :-1]], 1)
    gaps = target_gap(v0, p.h[:, None], p.bmax, b_lead, p.tau) + _u(k2, (B, N_CARS), -1.5, 1.5)
    gaps = jnp.maximum(gaps, S0 * .6).at[:, 0].set(0.)
    x = -jnp.cumsum(gaps + CAR_LEN * (jnp.arange(N_CARS) > 0), axis=1)
    msg = jnp.stack([jnp.zeros_like(v0), v0, jnp.zeros_like(v0)], -1)
    hist = jnp.broadcast_to(msg[:, None], (B, D_MAX, N_CARS, 3))
    pred_mem = jnp.concatenate([msg[:, :1], msg[:, :-1]], 1)
    bc_mem = jnp.take_along_axis(msg, p.k[:, None, None].repeat(3, -1), 1).repeat(N_CARS, 1)
    z = jnp.zeros((B, N_CARS))
    return State(x, v0, z, z, hist, pred_mem, z + DT, bc_mem, z + DT, jnp.zeros((B,), jnp.int32), p)


def safe_gap(v, v_lead, b, b_lead, d):
    """The smallest gap from which a car at v, braking at b after d seconds, stops MARGIN behind a car ahead at
    v_lead that brakes at b_lead from now on."""
    return MARGIN + v * d + jnp.maximum(0., v ** 2 / (2. * b) - v_lead ** 2 / (2. * b_lead))


def target_gap(v, h, b, b_lead, tau):
    """The spacing policy: the time gap h, or more where the car's own brakes or lag make h unsafe (nominal radio
    delay RADIO_BUDGET, equal speeds). Close following where the hardware allows it, no closer."""
    return jnp.maximum(S0 + h * v, safe_gap(v, v, b, b_lead, tau + RADIO_BUDGET) + BUFFER)


def view(s: State):
    """What each car can know: its radar (gap, the car ahead's speed), its own state and the messages it holds."""
    B = s.x.shape[0]
    idx = jnp.arange(N_CARS)[None, :]
    big = jnp.full((B, 1), 200.)
    gap = jnp.concatenate([big, s.x[:, :-1] - s.x[:, 1:] - CAR_LEN], 1)
    v_pred = jnp.concatenate([s.v[:, :1], s.v[:, :-1]], 1)
    a_pred = jnp.concatenate([s.a[:, :1], s.a[:, :-1]], 1)
    k = s.p.k[:, None]
    ahead = (k < idx).astype(jnp.float32) * s.p.bc_on[:, None]
    vw = dict(gap=gap, v=s.v, a=s.a, u=s.u, v_pred=v_pred, a_pred=a_pred, h=s.p.h[:, None] + 0 * s.v,
                pred_u=s.pred_mem[..., 0], pred_v=s.pred_mem[..., 1], pred_age=s.pred_age,
                bc_u=s.bc_mem[..., 0] * ahead, bc_dv=(s.bc_mem[..., 1] - s.v) * ahead,
                bc_flag=s.bc_mem[..., 2] * ahead, bc_age=s.bc_age * ahead, bc_hops=(idx - k) * ahead, bc_ahead=ahead,
                idx=idx + 0 * s.v, tau=s.p.tau, bmax=s.p.bmax,
                b_pred=jnp.concatenate([s.p.bmax[:, :1], s.p.bmax[:, :-1]], 1),
                shock_now=((s.t >= s.p.ts) & (s.t < s.p.te))[:, None] & (k < idx))
    vw['target'] = target_gap(s.v, vw['h'], vw['bmax'], vw['b_pred'], vw['tau'])
    vw['bound'] = shield_bound(vw)
    return vw


def observe(vw):
    """The RL policy's observation per car (B,N,OBS_DIM), on fixed scales."""
    e = vw['gap'] - S0 - vw['h'] * vw['v']
    f = [vw['gap'] / 20., jnp.clip(e, -20., 20.) / 5., vw['v'] / 30., vw['a'] / 5., (vw['v_pred'] - vw['v']) / 5.,
         vw['pred_u'] / 5., jnp.minimum(vw['pred_age'], 1.) / .5, vw['bc_ahead'], vw['bc_u'] / 5., vw['bc_dv'] / 5.,
         vw['bc_flag'], vw['bc_hops'] / 8., jnp.minimum(vw['bc_age'], 1.) / .5, vw['h'] / .6, vw['u'] / 5.,
         vw['idx'] / 8., jnp.clip((vw['v'] - vw['v_pred']) / jnp.maximum(vw['gap'], .5), -2., 5.),
         jnp.clip(vw['gap'] - vw['target'], -20., 20.) / 5., jnp.clip(vw['bound'] - vw['u'], -10., 10.) / 5.]  # +inf clips to 2: shield inactive
    return jnp.stack(f, -1)


def action_to_u(act):
    a = jnp.clip(act, -1., 1.)
    return jnp.where(a < 0, -a * U_MIN, a * U_MAX)


def step(s: State, u_follow, key):
    """One 50 ms step. `u_follow` (B,N): commands for every car (column 0 and the broadcaster during its shock are
    overridden). Returns the new state (not reset), the per-car reward, collided (B,) and info."""
    p, B = s.p, s.x.shape[0]
    idx = jnp.arange(N_CARS)[None, :]
    vw = view(s)
    shocking = (s.t >= p.ts) & (s.t < p.te)
    is_k = idx == p.k[:, None]
    head_u = jnp.clip(.5 * (p.vref - s.v[:, 0]), -1., 1.)
    u = u_follow.at[:, 0].set(head_u)
    overridden = is_k & shocking[:, None]
    u = jnp.where(overridden, p.ashock[:, None], u)
    u_app = jnp.clip(u, -p.bmax, p.amax)
    a = s.a + (u_app - s.a) * DT / p.tau
    v = s.v + a * DT
    a = jnp.where(v < 0., -s.v / DT, a)
    v = jnp.maximum(v, 0.)
    x = s.x + v * DT
    # radio
    flag = (overridden).astype(jnp.float32)
    msg = jnp.stack([u_app, v, flag], -1)
    hist = jnp.concatenate([msg[:, None], s.hist[:, :-1]], 1)
    arrived = jnp.take_along_axis(hist, (s.p.delay - 1)[:, None, None, None].repeat(N_CARS, 2).repeat(3, 3), 1)[:, 0]
    k1, k2 = jax.random.split(key)
    drop_p = jax.random.uniform(k1, (B, N_CARS)) < p.loss[:, None]
    drop_b = jax.random.uniform(k2, (B, N_CARS)) < p.loss[:, None]
    from_pred = jnp.concatenate([arrived[:, :1], arrived[:, :-1]], 1)
    pred_mem = jnp.where(drop_p[..., None], s.pred_mem, from_pred)
    pred_age = jnp.where(drop_p, s.pred_age + DT, p.delay[:, None] * DT)
    from_bc = jnp.take_along_axis(arrived, p.k[:, None, None].repeat(3, -1), 1)
    bc_mem = jnp.where(drop_b[..., None], s.bc_mem, from_bc)
    bc_age = jnp.where(drop_b, s.bc_age + DT, p.delay[:, None] * DT)
    ns = State(x, v, a, u_app, hist, pred_mem, pred_age, bc_mem, bc_age, s.t + 1, p)
    # reward (per car; column 0 unused)
    gap = jnp.concatenate([jnp.full((B, 1), 200.), x[:, :-1] - x[:, 1:] - CAR_LEN], 1)
    v_pred = jnp.concatenate([v[:, :1], v[:, :-1]], 1)
    a_pred = jnp.concatenate([a[:, :1], a[:, :-1]], 1)
    e = gap - target_gap(v, p.h[:, None], p.bmax, jnp.concatenate([p.bmax[:, :1], p.bmax[:, :-1]], 1), p.tau)
    jerk = (u_app - s.u) / DT
    bc_v = jnp.take_along_axis(v, p.k[:, None], 1)
    bc_relevant = vw['bc_ahead'] * shocking[:, None]
    ttc_close = jnp.minimum(jnp.maximum(0., v - v_pred) / jnp.maximum(gap, .1), 3.)   # 1/TTC, capped
    r = (.5 * (jnp.abs(e) < 1.) - .1 * jnp.minimum(e * e, 25.) - .05 * (v - v_pred) ** 2
         - .02 * bc_relevant * (v - bc_v) ** 2 - 2e-4 * jnp.minimum(jerk ** 2, 2500.) - .1 * jnp.maximum(0., -a - 4.) ** 2
         - .05 * jnp.maximum(0., jnp.abs(a) - jnp.abs(a_pred) - .1) ** 2 - .5 * jnp.maximum(0., ttc_close - .5) ** 2)
    r = r - .2 * safe_speed_excess(view(ns)) ** 2
    car_hit = (gap <= 0.) & (idx > 0)
    collided = car_hit.any(1)
    r = r - 50. * car_hit
    info = dict(gap=gap, e=e, jerk=jerk, overridden=overridden, car_hit=car_hit)
    return ns, r, collided, info


# ---------------------------------------------------------------- classical controllers (same view as the policy)

def ploeg_cacc(vw, dt=DT, kp=.2, kd=.7, fresh_s=.3):
    """Textbook predecessor-following CACC (Ploeg et al. 2011 form): the command moves over one time gap toward the
    predecessor's broadcast acceleration plus a PD on the spacing error. Without a fresh packet the feed-forward drops
    out and it degrades to ACC."""
    e = vw['gap'] - vw.get('target', S0 + vw['h'] * vw['v'])
    ed = vw['v_pred'] - vw['v'] - vw['h'] * vw['a']
    ff = jnp.where(vw['pred_age'] <= fresh_s + 1e-4, vw['pred_u'], 0.)
    u = vw['u'] + dt / vw['h'] * (-vw['u'] + kp * e + kd * ed + ff)
    return jnp.clip(u, U_MIN, U_MAX)


def _safe_speed(v_lead, gap, b, d):
    room = jnp.maximum(0., gap - S0)
    return jnp.maximum(0., -b * d + jnp.sqrt((b * d) ** 2 + v_lead ** 2 + 2. * b * room))


def rule_follow(vw, dt=DT):
    """The project's rule following law (traffic/hivemind_gaps.py, settings as in SETTINGS with the close line on):
    `cacc` with k_gap 0.2, k_speed 2 toward the predecessor's planned acceleration, under the talking-leader
    `following_bound` (Krauss safe speed, 4.5 m/s^2, delay 0.3 + 0.1 s), and `reopen` to 1.5 s when the
    predecessor's messages are older than 0.2 s. Clipped to its own limits, -4.5 / +2.0. This is the following law of
    the rule driver that d10-wide imitates."""
    b, fresh = 4.5, .2
    talking = vw['pred_age'] <= fresh
    h = vw['h']

    def cacc(gs, planned):
        err = vw['gap'] - S0 - gs * vw['v']
        rate = vw['v_pred'] - vw['v'] - gs * vw['a']
        return vw['u'] + dt / gs * (planned + .2 * err + 2. * rate - vw['u'])

    bound_t = (_safe_speed(vw['v_pred'], vw['gap'], b, .4) - vw['v']) / .1
    bound_s = (_safe_speed(vw['v_pred'], vw['gap'], b, .5) - vw['v']) / .1
    talk = jnp.minimum(cacc(h, vw['pred_u']), bound_t)
    silent = jnp.minimum(jnp.maximum(cacc(1.5, 0.), -1.), bound_s)
    return jnp.clip(jnp.where(talking, talk, silent), -b, 2.)


def shield_bound(vw, horizon=.1):
    """Krauss-type safety bound with each car's own limits, as an acceleration. Worst case assumed: the car ahead
    starts braking now at its own limit (shared over the radio as a static capability) and this car brakes at its own
    limit after d = its actuator lag + the age of the newest packet from the car ahead, at least RADIO_BUDGET
    (so a lost packet or two does not move the bound) and at most 1 s. The command may
    not ask for more speed than lets it stop MARGIN behind. Without fresh packets d grows, so the shield falls back
    toward radar-only spacing by itself."""
    b, bp = vw['bmax'], vw['b_pred']
    d = vw['tau'] + jnp.clip(vw['pred_age'], RADIO_BUDGET, 1.)
    room = jnp.maximum(0., vw['gap'] - MARGIN + vw['v_pred'] ** 2 / (2. * bp))
    v_safe = -b * d + jnp.sqrt((b * d) ** 2 + 2. * b * room)
    over = vw['v'] - v_safe
    # A backstop, not a governor: it acts only once the car is BACKSTOP m/s over the worst-case safe speed, and then
    # brakes to it within one 0.1 s step. Versions that acted from 0 m/s over (smoothly or not) intervened in ordinary
    # transients and cut tuned CACC's string-stable share from 96% to 72-77% on validation, with no collisions to
    # prevent: the worst case assumed (the car ahead braking at its limit from now on) is far from what happens.
    return jnp.where(over > BACKSTOP, jnp.maximum(-over / horizon, -b), jnp.inf)


def safe_speed_excess(vw):
    """How far (m/s) a car is above the shield's safe speed; 0 when inside."""
    b, bp = vw['bmax'], vw['b_pred']
    d = vw['tau'] + jnp.clip(vw['pred_age'], RADIO_BUDGET, 1.)
    room = jnp.maximum(0., vw['gap'] - MARGIN + vw['v_pred'] ** 2 / (2. * bp))
    return jnp.maximum(0., vw['v'] + b * d - jnp.sqrt((b * d) ** 2 + 2. * b * room))


def shield(vw, u):
    return jnp.minimum(u, vw['bound'])


def tuned_cacc(kp, kd, fresh_s=.3):
    return lambda vw: ploeg_cacc(vw, kp=kp, kd=kd, fresh_s=fresh_s)


def oracle_brake(vw):
    """Reference only, not a controller anyone could build: every car behind the broadcaster brakes at its limit the
    instant the shock starts (no radio delay), CACC otherwise. Its collisions are close to physically unavoidable."""
    return jnp.where(vw['shock_now'], -vw['bmax'], ploeg_cacc(vw))


CONTROLLERS = dict(cacc=ploeg_cacc, rule=rule_follow)


# ---------------------------------------------------------------- evaluation rollouts

@partial(jax.jit, static_argnums=(0, 2))
def rollout(policy_fn, s0: State, steps, key):
    """Run `steps` without resets. policy_fn(view, obs) -> u (B,N). Returns per-step traces (T,B,N) and per-line
    collision step (first), -1 if none. Cars stop moving after their line collides (trace frozen)."""
    def body(carry, k):
        s, dead = carry
        vw = view(s)
        u = policy_fn(vw, observe(vw))
        ns, r, col, info = step(s, u, k)
        ns = jax.tree_util.tree_map(lambda new, old: jnp.where(
            dead.reshape((-1,) + (1,) * (new.ndim - 1)), old, new) if new.ndim and new.shape[0] == dead.shape[0]
            else new, ns, s)
        out = dict(x=ns.x, v=ns.v, a=ns.a, u=ns.u, gap=info['gap'], e=info['e'], jerk=info['jerk'], r=r,
                   col=col & ~dead, dead=dead)
        return (ns, dead | col), out
    keys = jax.random.split(key, steps)
    (_, dead), tr = jax.lax.scan(body, (s0, jnp.zeros(s0.x.shape[0], bool)), keys)
    return tr


def metrics(tr, p: Params):
    """Summary statistics of a rollout trace (numpy in, dict of floats out). Followers only (cars 1..N-1); the
    broadcaster's own commanded shock is excluded from jerk and hard-braking counts."""
    import numpy as np
    T, B, N = tr['v'].shape
    k = np.asarray(p.k); ts = np.asarray(p.ts); te = np.asarray(p.te); ash = np.asarray(p.ashock)
    alive = ~np.asarray(tr['dead'])                       # (T,B)
    col = np.asarray(tr['col']).any(0)
    gap = np.asarray(tr['gap'])[:, :, 1:]; e = np.asarray(tr['e'])[:, :, 1:]
    a = np.asarray(tr['a']); v = np.asarray(tr['v']); jerk_act = np.diff(a, axis=0) / DT
    idx = np.arange(N)[None, :]
    not_k = (idx != k[:, None])[:, 1:]                    # (B,N-1)
    m = alive[:, :, None] & not_k[None]
    out = dict(lines=B, collision_rate=float(col.mean()),
               min_gap_m=float(gap[alive].min()), p01_gap_m=float(np.percentile(gap[:, ~col].min(0), 1)) if (~col).any() else float('nan'),
               rms_gap_err_m=float(np.sqrt((e[m] ** 2).mean())),
               within_1m_share=float((np.abs(e[m]) < 1.).mean()),
               rms_jerk=float(np.sqrt((jerk_act[:, :, 1:][m[1:]] ** 2).mean())),
               hard_brake_share=float((a[:, :, 1:][m] < -4.).mean()))
    vf = v[:, :, 1:]
    mh = m & (vf > 5.)
    out['time_gap_s'] = float((gap[mh] / vf[mh]).mean())
    out['time_gap_p10_s'] = float(np.percentile(gap[mh] / vf[mh], 10))
    # string stability on braking shocks: peak speed drop of each car downstream of the broadcaster, relative to
    # the car ahead of it; gain>1 means the disturbance grew.
    gains, amp, stable = [], [], []
    for b in range(B):
        if col[b] or ash[b] >= 0 or k[b] >= N - 2:
            continue
        w0, w1 = ts[b], min(T, te[b] + int(10 / DT))
        drop = v[w0, b] - v[w0:w1, b].min(0)
        acc_pk = -a[w0:w1, b].min(0)
        d = drop[k[b]:]
        if d[0] < .5:
            continue
        g = d[1:] / np.maximum(d[:-1], 1e-3)
        gains.append(g.max()); stable.append(bool((g <= 1.02).all()))
        amp.append(acc_pk[-1] / max(acc_pk[k[b] + 1], 1e-3))
    if gains:
        out.update(string_gain_median=float(np.median(gains)), string_gain_max_p90=float(np.percentile(gains, 90)),
                   string_stable_share=float(np.mean(stable)), last_vs_first_follower_decel=float(np.median(amp)),
                   string_cases=len(gains))
    return out

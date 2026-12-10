"""Plumbing checks for the vectorised platoon simulator (traffic/platoon_jax.py). Skipped without JAX."""
import pytest

jax = pytest.importorskip('jax')
import jax.numpy as jnp  # noqa: E402

from traffic import platoon_jax as P  # noqa: E402


def test_reset_starts_at_target_gap_without_contact():
    s = P.reset(jax.random.PRNGKey(0), 64)
    vw = P.view(s)
    e = vw['gap'][:, 1:] - P.S0 - vw['h'][:, 1:] * vw['v'][:, 1:]
    assert float(jnp.abs(e).max()) <= 1.5 + 1e-4
    assert P.observe(vw).shape == (64, P.N_CARS, P.OBS_DIM)


def test_cacc_line_survives_mild_braking_with_perfect_radio():
    s0 = P.reset(jax.random.PRNGKey(1), 128, dict(p_brake=1., brake_range=(1., 3.), loss=0., h=.6))
    tr = P.rollout(lambda vw, obs: P.ploeg_cacc(vw), s0, P.EP_STEPS, jax.random.PRNGKey(2))
    m = P.metrics(jax.device_get(tr), s0.p)
    assert m['collision_rate'] == 0.
    assert m['min_gap_m'] > 1.


def test_accelerating_shock_is_head_car_only():
    p = P.sample_params(jax.random.PRNGKey(3), 2048)
    assert bool(((p.ashock < 0) | (p.k == 0)).all())


def test_lost_packets_age():
    s0 = P.reset(jax.random.PRNGKey(4), 8, dict(loss=1.))
    s1, *_ = P.step(s0, jnp.zeros((8, P.N_CARS)), jax.random.PRNGKey(5))
    assert bool((s1.pred_age > s0.pred_age).all())

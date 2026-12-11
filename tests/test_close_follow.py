"""The NumPy plug-in (traffic/close_follow.py) must give the same commands as the training simulator."""
import numpy as np
import pytest

jax = pytest.importorskip('jax')
import jax.numpy as jnp  # noqa: E402

from traffic import close_follow as C  # noqa: E402
from traffic import platoon_jax as P  # noqa: E402


def _inputs(vw):
    g = lambda k: np.asarray(vw[k])[:, 1:]
    return C.Inputs(gap_m=g('gap'), speed=g('v'), accel=g('a'), last_cmd=g('u'), lead_speed=g('v_pred'),
                    lead_packet_accel=g('pred_u'), lead_packet_age_s=g('pred_age'), time_gap_s=g('h'),
                    brake_limit=g('bmax'), lead_brake_limit=g('b_pred'), lag_s=g('tau'), bc_ahead=g('bc_ahead'),
                    bc_accel=g('bc_u'), bc_speed=g('bc_dv') + g('v'), bc_event=g('bc_flag'), bc_hops=g('bc_hops'),
                    bc_age_s=g('bc_age'), place=g('idx'))


def _state():
    s = P.reset(jax.random.PRNGKey(3), 32, dict(emerg_share=.5, loss=.3))
    for t in range(150):                      # move into a shock with a CACC line
        vw = P.view(s)
        s, *_ = P.step(s, P.shield(vw, P.ploeg_cacc(vw)), jax.random.PRNGKey(t))
    return s


def test_cacc_and_shield_match():
    vw = P.view(_state())
    want = np.asarray(jnp.maximum(P.shield(vw, P.tuned_cacc(.7, 6.)(vw)), -vw['bmax']))[:, 1:]
    got = C.CloseFollower.cacc().command(_inputs(vw), shield=True)
    assert np.allclose(got, want, atol=1e-4)


def test_policy_matches(tmp_path):
    rng = np.random.default_rng(0)
    sizes = [P.OBS_DIM, 64, 64, 1]
    d = {}
    for j, (a, b) in enumerate(zip(sizes[:-1], sizes[1:])):
        d[f'w{j}'] = rng.normal(0, .3, (a, b)).astype(np.float32); d[f'b{j}'] = np.zeros(b, np.float32)
    np.savez(tmp_path / 'p.npz', **d)
    vw = P.view(_state())
    import experiments.platoon_rl_eval as E
    fn = E.load_policy(tmp_path / 'p.npz')
    want = np.asarray(jnp.maximum(P.shield(vw, fn(vw, P.observe(vw))), -vw['bmax']))[:, 1:]
    got = C.CloseFollower.load(tmp_path / 'p.npz').command(_inputs(vw), shield=True)
    assert np.allclose(got, want, atol=1e-3)

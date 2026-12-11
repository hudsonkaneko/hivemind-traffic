"""The live integration scene's pieces that need neither SUMO nor Isaac Sim: the viewer's roles, its blend between
frames, its buffer-ahead playback, and the live scene's frame roles (traffic/live_integrated.py)."""
import json
import types

import pytest

from scripts import live_isaac_viewer as V


def frame(t, x, role=1, scene=1):
    return dict(t=t, cars=[['agent_0', x, 0., 0., 90., 10., role, 0]], health=dict(scene=scene))


def test_role_index_maps_old_and_new_flags():
    assert [V.role_index(r) for r in (0, 1, 2, 3)] == [0, 1, 2, 3]
    assert V.role_index(True) == 1 and V.role_index(False) == 0
    assert V.role_index(9) == 1                       # an unknown role is drawn as a hivemind car
    assert [k for k, _ in V.KINDS] == ['Sumo', 'Policy', 'Asking', 'Helping']


def test_blend_with_given_alpha_is_halfway():
    a, b = frame(0., 0.), frame(.1, 2.)
    a['_received'] = b['_received'] = 0.
    cars = V.blend([a, b], now=0., interval=.1, alpha=.5)
    assert cars['agent_0'][0] == pytest.approx(1.)
    assert cars['agent_0'][4] == 1


class Clockless(V.BufferedLink):
    """The buffer without its socket thread."""

    def __init__(self, preroll, speed=1.):
        import collections
        import threading
        self.preroll, self.speed, self.keep_s = preroll, speed, 1800.
        self.buffer, self.parsed = collections.deque(), {}
        self.play_t, self.playing, self.scene, self.last_wall = None, False, None, None
        self.lock, self.gap = threading.Lock(), None

    def feed(self, *frames):
        for f in frames:
            self._arrived(json.dumps(f).encode())


def test_buffer_waits_for_preroll_then_plays_at_real_time():
    link = Clockless(preroll=1.)
    link.feed(*(frame(round(.1 * k, 1), float(k)) for k in range(5)))      # 0.4 s in hand: not enough
    pair, _ = link.tick(0.)
    assert pair[0]['t'] == 0. and not link.playing
    link.feed(*(frame(round(.1 * k, 1), float(k)) for k in range(5, 21)))  # 2.0 s in hand
    link.tick(1.)
    assert link.playing
    pair, alpha = link.tick(1.25)                                           # 0.25 s of play
    assert (pair[0]['t'], pair[1]['t']) == (.2, .3)
    assert alpha == pytest.approx(.5)
    assert link.status()['ahead_s'] == pytest.approx(1.8, abs=.01)


def test_buffer_stalls_at_the_newest_frame_and_resets_on_a_new_scene():
    link = Clockless(preroll=.2)
    link.feed(*(frame(round(.1 * k, 1), float(k)) for k in range(4)))
    link.tick(0.)
    link.tick(10.)                                    # far past the newest frame: waits there
    assert link.play_t == pytest.approx(.3) and not link.playing
    link.feed(frame(50., 0., scene=2))                # another scene: the old frames go
    assert [item[0] for item in link.buffer] == [50.] and link.play_t is None


def test_live_cell_frame_carries_roles():
    from traffic.live_integrated import LiveCell
    cell = types.SimpleNamespace(
        box=types.SimpleNamespace(frame=lambda: dict(cars=[['sumo_1', 0, 0, 0, 0, 0, 0, 0],
                                                           ['agent_0', 0, 0, 0, 0, 0, 1, 0],
                                                           ['agent_1', 0, 0, 0, 0, 0, 1, 0],
                                                           ['agent_2', 0, 0, 0, 0, 0, 1, 0]])),
        layer=types.SimpleNamespace(jobs={'agent_1': {}}, helping={'agent_2': 'agent_1'}, counts={'asks': 3}),
        safety=None,
        roles=None)
    live = LiveCell.__new__(LiveCell)
    live.cell = cell
    from experiments.share_sweep import Cell
    cell.treated = ['agent_0', 'agent_1', 'agent_2']
    cell.roles = types.MethodType(Cell.roles, cell)
    out = live.frame()
    assert [c[6] for c in out['cars']] == [0, 1, 2, 3]
    assert out['coop']['asking'] == 1 and out['coop']['helping'] == 1 and out['coop']['counts'] == {'asks': 3}

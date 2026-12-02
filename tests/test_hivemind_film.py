"""Hive-mind showcase plan v01, Phase C: how the clips are drawn, the words on a film and the film's graph."""
import argparse
from pathlib import Path

import pytest

from experiments import hivemind_film as F
from experiments import hivemind_render as R

QUIET = dict(collisions=0, emergencies=0, controlled_emergencies=0, stops=0, cut_ins=0)


def _car(merged=None, changed=None, lowest=9.):
    return dict(merge_completed_t=merged, lane_change_t=changed, lowest_m_s=lowest, below_5_s=0., last_t=40.)


def _ramp(times, lowest, calls, agreed, done, events=QUIET):
    cars = ('agent_a', 'agent_b', 'agent_c', 'agent_d')
    return dict(events=dict(events), movement={c: _car(t, lowest=low) for c, t, low in zip(cars, times, lowest)},
                ramp={c: {} for c in cars}, tally=dict(calls=calls, confirmed=agreed, done=done))


def _s1():
    return dict(v05=_ramp((20.9, 23.1, 25.7, 27.8), (1.1, 3.55, 1.93, 2.9), 4, 1, 0),
                v06=_ramp((6.2, 13.6, 18.4, 23.5), (10.96, 4.3, 6.5, 6.54), 4, 3, 3))


def _s4(events=QUIET):
    return {'v06': _ramp((4.5, 10.4, 15.4, 22.7), (10., 6., 5., 4.), 5, 3, 2),
            'v06-loss30': _ramp((4.5, 17.4, 19.6, 21.8), (10., 4., 5., 6.), 4, 0, 0, events),
            'v06-silent-late': _ramp((4.5, 10.4, 15.3, 22.9), (10., 6., 5., 5.), 5, 3, 1)}


def _s5():
    def clip(white, other, low):
        return dict(events=dict(QUIET), ramp={}, tally=None,
                    movement={'agent_0': _car(white + 3., white, 7.93), 'agent_15': _car(other + 3., other, low)})
    return dict(v12=clip(27.3, 35.7, .46), v05=clip(9.6, 24.7, 7.49))


def _s2(contact=0):
    follow = lambda headway, gap: dict(short_mean_headway_s=headway, gap_ours_m=gap)
    return {'v12': dict(events=dict(QUIET), follow=None),
            'gap06-brake': dict(events=dict(QUIET, collisions=contact), follow=follow(.766, 12.601)),
            'gap06-brake-loss': dict(events=dict(QUIET), follow=follow(.828, 12.854))}


S2_NUMBERS = dict(v12_gap_m=(58.3, 81.2), v12_speed_m_s=26.8, v12_hard_braking=False, brake_from_s=45.4,
                  brake_hardest_m_s2=4.5, brake_slowest_m_s=12.4)
S5_NUMBERS = dict(clip_ends_s=30.9, v12_other_speed_m_s=1.7)
WORDS = dict(S1=lambda: F.words('S1', _s1()), S2=lambda: F.words('S2', _s2(), S2_NUMBERS),
             S4=lambda: F.words('S4', _s4()), S5=lambda: F.words('S5', _s5(), S5_NUMBERS))


def test_the_synchronized_merge_film_carries_the_saved_runs_numbers_and_says_the_row_was_picked():
    w = WORDS['S1']()
    assert w['panels'][0][1] == '4 requests, none completed. Merged at 20.9, 23.1, 25.7, 27.8 s. Slowest 1.1 m/s'
    assert w['panels'][1][1] == '4 requests, 3 completed. Merged at 6.2, 13.6, 18.4, 23.5 s. Slowest 4.3 m/s'
    assert w['footer'][0] == F.LABEL and 'Not a physics drive' in F.LABEL
    assert 'picked' in w['footer'][1] and 'not the average' in w['footer'][1]


def test_the_radio_film_says_when_no_request_is_agreed_and_how_close_the_merges_stay():
    w = WORDS['S4']()
    assert w['panels'][0][1].startswith('3 requests agreed, 2 completed. Merged at 4.5, 10.4, 15.4, 22.7 s')
    assert w['panels'][1][1].startswith('No request agreed: the cars merge without help.')
    assert 'within 0.2 s' in w['cell'][2]
    assert w['cell'][1].startswith('No collision') and w['cell'][-1] == F.LABEL
    assert any('A real car might not' in line for line in w['cell'])
    # a safety event in any clip is said, not hidden
    assert F.words('S4', _s4(dict(QUIET, emergencies=1)))['cell'][1] == 'A SAFETY EVENT.'


def test_the_lane_change_film_uses_the_lane_change_times_and_says_a_car_is_still_waiting_at_the_end():
    w = WORDS['S5']()
    assert 'changes lane at 27.3 s' in w['panels'][0][1]
    assert 'the other car in that lane is still there (1.7 m/s) when the clip ends' in w['panels'][0][1]
    assert 'changes lane at 9.6 s, the other car in that lane at 24.7 s' in w['panels'][1][1]
    assert w['panels'][1][1].endswith('Slowest 7.5 m/s')


def test_the_close_following_film_gives_the_baselines_measured_spacing_and_says_it_has_no_braking_test():
    w = WORDS['S2']()
    assert '58 to 81 m behind the car ahead (2.2 to 3.0 s). This run has no braking test' in w['panels'][0][1]
    assert w['panels'][1][1] == ('Mean headway 0.77 s. From 45 s the lead cars (orange) brake at up to 4.5 m/s², '
                                 'down to 12 m/s: smallest gap 12.6 m, no contact')
    assert w['panels'][2][1] == 'Mean headway 0.83 s, smallest gap 12.9 m, no contact'
    assert 'CONTACT' in F.words('S2', _s2(contact=1), S2_NUMBERS)['panels'][1][1]


def test_gaps_and_hard_braking_are_measured_from_the_frames_on_screen():
    car = lambda name, y, a=0.: dict(id=name, x=3., y=y, length=4.8, speed=26.8, acceleration=a)
    frames = [dict(time=44., vehicles=[car('agent_1', -100.), car('agent_6', -70.)]),
              dict(time=46.4, vehicles=[car('agent_1', -160., -4.5), car('agent_6', -140., -4.2)]),
              dict(time=48.1, vehicles=[car('agent_1', -200., -4.2), car('agent_6', -182.)])]
    low, high = F.pair_gaps(frames, (('agent_1', 'agent_6'),))
    assert (round(low, 1), round(high, 1)) == (13.2, 25.2)       # front to front, less the car ahead's 4.8 m
    assert F.hard_braking(frames) == (46.4, 48.1, 4.5)
    assert F.hard_braking(frames[:1]) is None
    with pytest.raises(ValueError):
        F.pair_gaps(frames, (('agent_9', 'agent_6'),))


@pytest.mark.parametrize('scene', sorted(F.FILMS))
def test_a_films_graph_takes_one_input_a_clip_and_carries_the_label(scene):
    w = WORDS[scene]()
    graph = F.graph(scene, w)
    clips = F.FILMS[scene]['clips']
    assert all(f'[{i}:v]' in graph for i in range(len(clips))) and f'[{len(clips)}:v]' not in graph
    assert graph.rstrip().endswith('[out]')
    assert 'Not a physics drive' in graph
    # the clock is the episode's own: the film's time plus the time of the first pose shown, which is one step
    # before the clip's first frame
    first = round(F.RENDERS[scene]['window'][0] - F.frame_lag(scene), 3)
    assert 't = %{eif\\:t+' + f'{first:g}' + '\\:d} s' in graph
    assert 'Orange\\:' in graph and "Orange: " not in graph            # a colon must be escaped for drawtext
    layout = F.FILMS[scene]['layout']
    if layout == 'stack':
        top, height = F.FILMS[scene]['band']
        assert graph.count(f'crop=1280:{height}:0:{top}') == len(clips) and f'vstack=inputs={2 * len(clips) + 1}' in graph
    else:
        assert graph.count('scale=960:540') == len(clips) and 'hstack=inputs=2' in graph
    with pytest.raises(ValueError):
        F.graph(scene, dict(w, panels=w['panels'][:-1]))


def test_an_apostrophe_cannot_reach_drawtext():
    w = WORDS['S1']()
    with pytest.raises(ValueError):
        F.graph('S1', dict(w, footer=[F.LABEL, "the helper's gap"]))


@pytest.mark.parametrize('scene', sorted(F.FILMS))
def test_every_line_of_words_fits_its_room(scene):
    pytest.importorskip('PIL')
    if not Path(F.FONT).is_file():
        pytest.skip('the film font is not on this machine')
    w = WORDS[scene]()
    assert F.too_wide(scene, w) == []
    long = dict(w, panels=[(title, sub + ' and then some more words' * 6) for title, sub in w['panels']])
    assert len(F.too_wide(scene, long)) == len(w['panels'])


def test_each_clip_is_thirty_seconds_and_the_two_kinds_of_camera_are_drawn_their_own_way():
    for scene in F.RENDERS:
        assert F.frames_of(scene) == F.SECONDS * F.FPS
    # a fixed camera over the road model: the denoiser off and the renderer's own passes, so a frame trails by a step
    for scene, clip, ramp in (('S1', 'v06', 'la-110-sb-adams-onramp'), ('S4', 'v06-loss30', 'la-110-nb-pasadena-onramp')):
        fixed = F.render_command(scene, clip, 'outputs/x', 'ffmpeg.exe')
        assert fixed[:2] == [F.ISAAC_PYTHON, 'experiments/hivemind_render.py']
        assert fixed[2:fixed.index('--')] == ['--set', '/rtx-transient/dldenoiser/enabled=false']
        assert ramp in fixed[fixed.index('--road-surface') + 1]
        assert fixed[fixed.index('--output') + 1] == f'outputs/x/renders/{scene}-{clip}'
        assert F.frame_lag(scene) == F.FRAME_LAG_S
    # a camera that follows a car: four passes for each one the renderer asks for, and no setting changed
    for scene, clip in (('S2', 'v12'), ('S5', 'v05')):
        follow = F.render_command(scene, clip, 'outputs/x', 'ffmpeg.exe')
        assert follow[1] == 'experiments/hivemind_render.py' and follow[2:follow.index('--')] == ['--updates', '4']
        assert '--road-model' not in follow and F.frame_lag(scene) == 0.
    side = F.render_command('S5', 'v05', 'outputs/x', 'ffmpeg.exe')
    assert side[side.index('--start-time') + 1] == '1' and side[side.index('--end-time') + 1] == '30.9'
    assert side[side.index('--camera-offset') + 1:side.index('--camera-offset') + 4] == ['-34', '0', '94']
    assert '--simready-main' in side and '--simready-main' not in F.render_command('S2', 'v12', 'outputs/x', 'f')


def test_a_films_name_says_what_it_is():
    name = F.film_name('S1')
    assert name == 'hivemind-s1-synchronized-merge-with-communication-kinematic-replay.mp4'


def test_the_render_wrapper_splits_its_own_arguments_from_the_renderers():
    own, rest = R.split(['--updates', '4', '--set', '/a/b=false', '--', '--output', 'outputs/x', '--fps', '10'])
    assert own == ['--updates', '4', '--set', '/a/b=false'] and rest == ['--output', 'outputs/x', '--fps', '10']
    chosen = R.options(own)
    assert chosen.updates == 4 and chosen.settings == [('/a/b', False)] and chosen.dump == []
    assert R.output_of(rest) == Path('outputs/x').resolve()
    with pytest.raises(SystemExit):
        R.split(['--updates', '4'])
    with pytest.raises(SystemExit):
        R.output_of(['--fps', '10'])
    with pytest.raises(SystemExit):
        R.options(['--updates', '0'])


def test_a_render_setting_is_read_as_json_where_it_parses():
    assert R.setting('/rtx/rtpt/spp=8') == ('/rtx/rtpt/spp', 8)
    assert R.setting('/rtx-transient/dldenoiser/enabled=false') == ('/rtx-transient/dldenoiser/enabled', False)
    assert R.setting('/rtx/rendermode=PathTracing') == ('/rtx/rendermode', 'PathTracing')
    for bad in ('no-slash=1', '/no/value'):
        with pytest.raises(argparse.ArgumentTypeError):
            R.setting(bad)

"""Hive-mind showcase, the merge into the close line on the LA model: how its film's words and marks are found."""
from pathlib import Path

import pytest

from experiments import hivemind_merge_film as M

# The radio log of the staged run M2-la-merge-2 (its report's `hivemind.events`, which is not in Git).
LOG = [
    dict(t=.1, car='agent_0', event='ask', group=['agent_3', 'agent_2', 'agent_4', 'agent_1', 'agent_5']),
    *(dict(t=.2, car=f'agent_{i}', event='offer', can='front') for i in range(1, 5)),
    dict(t=.2, car='agent_5', event='offer', can='rear'),
    dict(t=.3, car='agent_0', event='confirm', front='agent_4', rear='agent_5'),
    *(dict(t=.3, car=f'agent_{i}', event='offer', can='front') for i in range(1, 5)),
    dict(t=.3, car='agent_5', event='offer', can='rear'),
    dict(t=.4, car='agent_4', event='helping', role='front'),
    dict(t=.4, car='agent_5', event='helping', role='rear'),
    dict(t=.5, car='agent_0', event='acked', rear='agent_5'),
    dict(t=10.8, car='agent_0', event='done'),
    dict(t=10.9, car='agent_4', event='released'),
    dict(t=10.9, car='agent_5', event='released'),
]
WHEN = dict(ask=.1, confirm=.3, acked=.5, start=7.8, end=10.8, steady=14.3, front='agent_4', rear='agent_5')


def _car(x, y, heading=90., speed=20., acceleration=0.):
    return dict(x=x, y=y, heading=heading, speed=speed, acceleration=acceleration, length=4.8)


def test_a_point_of_a_car_is_found_from_its_front_end_and_its_heading():
    east = _car(10., 5.)
    assert M.on_car(east, 2., 4.8, 1.)[:2] == pytest.approx((5.2, 5.))
    assert M.on_car(east, 2., 0., 1., right_m=1.) == pytest.approx((10., 4., 3.))   # right of east is south
    north = _car(0., 0., heading=0.)
    assert M.on_car(north, 0., 4.8, 0., right_m=-2.6)[:2] == pytest.approx((-2.6, -4.8))


def test_cars_are_named_by_their_place_in_the_line():
    assert M.cars_named(['agent_5']) == 'car 5'
    assert M.cars_named(['agent_5', 'agent_4']) == 'cars 4 and 5'
    assert M.cars_named(['agent_3', 'agent_2', 'agent_4', 'agent_1', 'agent_5']) == 'cars 1 to 5'
    assert M.cars_named(['agent_1', 'agent_3', 'agent_5']) == 'cars 1, 3 and 5'


def test_the_radio_line_is_the_logs_own_messages_with_repeated_offers_left_out():
    assert M.radio_lines(LOG, 12., WHEN) == [
        (.1, 'our car asks cars 1 to 5 for a place'),
        (.2, 'car 5 offers to drop back; cars 1 to 4 to stay ahead'),
        (.3, 'our car takes the place between cars 4 and 5'),
        (.5, 'car 5 agrees'),
        (10.8, 'our car is in, and ends the call'),
        (10.9, 'cars 4 and 5 are released')]
    assert M.radio_lines(LOG, .2, WHEN)[-1] == (.2, 'car 5 offers to drop back; cars 1 to 4 to stay ahead')
    assert M.radio_lines(LOG, .05, WHEN) == []


def test_a_message_stays_over_its_sender_for_a_while_and_the_later_one_wins():
    cars = {car: _car(-10. * k, 0.) for k, car in enumerate(M.CARS)}
    assert M.marks(cars, .2, WHEN, LOG, False) == [('agent_0', 'asks for a place'), ('agent_5', 'offers to drop back')]
    assert dict(M.marks(cars, .6, WHEN, LOG, False)) == {'agent_0': 'takes the place ahead of car 5',
                                                         'agent_5': 'agrees'}
    assert M.marks(cars, 3., WHEN, LOG, True) == [('agent_5', 'opening the gap')]
    assert M.marks(cars, 3., WHEN, LOG, False) == []
    assert M.marks(cars, 9., WHEN, LOG, False) == [('agent_0', 'moving over')]
    cars['agent_1'] = _car(0., 0., acceleration=-1.)
    assert M.marks(cars, 11., WHEN, LOG, False) == [('agent_0', 'in the line'), ('agent_1', 'easing off')]


def test_the_phases_start_at_the_times_the_judge_measured():
    said = [M.phase(t, WHEN) for t in (.1, .3, .5, 2., 7.8, 10.8, 10.9, 14.3)]
    assert [s.split('.')[0] for s in said] == ['1', '1', '1', '2', '3', '3', '4', '5']
    assert 'between car 4 and car 5' in said[1] and 'Car 5 agrees' in said[2]
    assert M.phase(18., WHEN, final=True).startswith('The result')


def test_the_result_is_the_evidences_own_ten_lines_and_says_which_was_missed():
    ev = M.evidence()
    rows = M.result_rows(ev)
    assert len(rows) == 10 and sum(ok for ok, _, _ in rows) == 9
    missed = [(what, value) for ok, what, value in rows if not ok]
    assert missed == [('Once in, its gaps ahead and behind are 9 m or less', '7.22 m and 9.14 m')]
    assert M.missed_line(ev) == ['Missed line: once in, the gap behind our car was 9.14 m, over the limit of 9 m by '
                                 '0.14 m.']
    assert M.moments(ev) == WHEN


def test_a_line_of_the_evidence_that_is_not_where_the_film_expects_it_stops_the_film():
    ev = M.evidence()
    swapped = dict(ev, lines=[ev['lines'][1], ev['lines'][0]] + ev['lines'][2:])
    with pytest.raises(ValueError):
        M.result_rows(swapped)
    with pytest.raises(ValueError):
        M.result_rows(dict(ev, lines=ev['lines'][:9]))


def test_the_gap_of_the_place_and_the_gaps_once_in_are_the_judges_own_measure():
    # the line heading east 6.4 m apart (bumper to bumper), our car beside the gap of cars 4 and 5
    cars = {car: _car(-11.2 * k, 0.) for k, car in enumerate(M.LINE)}
    cars['agent_5']['x'] -= 4.
    cars[M.RAMP] = _car(-40., -3.5)
    assert M.hole_at(cars, WHEN) == pytest.approx(10.4)
    assert M.brackets(cars, 5., WHEN) == [('agent_4', 'agent_5', pytest.approx(10.4))]
    cars[M.RAMP] = _car(-40.4, -1.)
    (a, b, ahead), (c, d, behind) = M.brackets(cars, 9., WHEN)
    assert (a, b, c, d) == ('agent_4', 'agent_0', 'agent_0', 'agent_5')
    assert (ahead, behind) == (pytest.approx(-33.6 + 40.4 - 4.8), pytest.approx(-40.4 + 48.8 - 4.8))


def test_our_cars_colours_are_told_apart_from_the_road():
    assert M.colour_of((250, 235, 130)) == M.AMBER
    assert M.colour_of((95, 247, 250)) == M.CYAN
    assert M.colour_of((243, 242, 240)) is None
    assert M.colour_of((160, 165, 170)) is None


def test_labels_are_placed_clear_of_one_another():
    pytest.importorskip('PIL')
    if not Path(M.BOLD).is_file():
        pytest.skip('the film font is not on this machine')
    from PIL import Image, ImageDraw
    draw = ImageDraw.Draw(Image.new('RGB', (400, 300)))
    font = M._fonts()['mark']
    taken = []
    first, lift = M._place(draw, 200., 200., '9.2 m', font, taken, 0, (8, 38))
    second, lift2 = M._place(draw, 205., 200., 'moving over', font, taken, 0, (8, 38))
    assert (lift, lift2) == (8, 38) and M._free(second, [first])
    assert M._place(draw, 200., 200., 'one more', font, taken, 0, (8, 38)) is None
    assert M._place(draw, 200., 40., 'too high', font, [], 30, (20,)) is None


def test_both_views_are_drawn_by_the_replay_renderer_over_the_la_model_with_the_stills_settings():
    for view in M.VIEWS:
        command = M.render_command(view, Path('outputs/hivemind-mappo/line-merge-01'), 'ffmpeg.exe')
        joined = ' '.join(command)
        assert command[:2] == [M.ISAAC_PYTHON, 'experiments/hivemind_render.py']
        assert '--updates 20 --set /rtx-transient/dldenoiser/enabled=false --' in joined
        assert '--start-time 0.1 --end-time 18 --focal-agent agent_0 --highlight-agents agent_0' in joined
        assert '--camera-mode follow --camera-offset ' + ' '.join(f'{c:g}' for c in M.VIEWS[view]['offset']) in joined
        assert '--road-model highway_usd/la_10_110/la_10_110_flat.usdc' in joined
        assert joined.endswith('--road-surface outputs/hivemind-mappo/la-merge-01/road/corridor-manifest.json')
    assert len(M.times()) == 180 and M.times()[0] == .1 and M.times()[-1] == 18.

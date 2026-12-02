"""Hive-mind showcase plan v01: the first four scenes, their checks and the rule that picks scene S5's row."""
from experiments import hivemind_pool as HP
from experiments import hivemind_showcase as SC

QUIET = dict(collisions=0, emergencies=0, controlled_emergencies=0, stops=0, cut_ins=0)


def test_the_four_scenes_are_saved_runs_of_drivers_that_exist():
    assert sorted(SC.SCENES) == ['S1', 'S2', 'S4', 'S5']
    for scene in SC.SCENES.values():
        for clip in scene['clips']:
            assert clip['driver'] == SC.V12 or clip['driver'] in HP.DRIVERS
            assert clip['source'][0] in ('step', 'check')
        assert 'held-out' not in scene['row_set']        # a held-out row is never run again, for a film either
    assert [c['name'] for c in SC.SCENES['S1']['clips']] == ['v05', 'v06']
    assert SC.SCENES['S2']['clips'][1]['driver'] == 'rule:hivemind-v04-gap06-brake'
    assert SC.SCENES['S5']['row'] in SC.S5_ROWS
    text = SC.__doc__
    for line in ('nothing here is a new result', 'stops unless it gives the saved trace exactly',
                 'kinematic replays', 'Nothing is driven with physics'):
        assert line in text


def car(merged=None, lowest=9.):
    return dict(merge_completed_t=merged, lowest_m_s=lowest, last_t=40.)


def episode(events=None, movement=None, ramp=None, done=0, hardest=(-1., -.5), on_road=400., follow=None):
    return dict(driver='d', trace_sha='t', events=dict(QUIET, **(events or {})), movement=movement or {},
                ramp=ramp or {}, tally=dict(done=done), on_road_all_s=on_road, follow=follow,
                who_pays=dict(hardest_helper_m_s2=hardest[0], hardest_behind_m_s2=hardest[1]))


def ramp(entry, done):
    return dict(entry_m_s=entry, done=done, crawl_s=0.)


def s1(**changes):
    v06 = dict(movement=dict(a=car(6., 11.), b=car(13., 4.3), c=car(18., 6.5)),
               ramp=dict(a=ramp(13.9, 1), b=ramp(12.5, 1), c=ramp(8.7, 0)), hardest=(-1.4, -1.), on_road=477.)
    v06.update(changes)
    return dict(v05=episode(on_road=500.7), v06=episode(**v06))


def test_the_merge_scene_needs_every_line():
    lines = SC.check_s1(s1())
    assert [x['passed'] for x in lines] == [True] * 6
    assert [x['value'] for x in lines[:4]] == [2, 4.3, 8.7, -1.4] and lines[5]['value'] == -23.7

    def failing(**changes):
        return [i for i, x in enumerate(SC.check_s1(s1(**changes))) if not x['passed']]
    assert failing(ramp=dict(a=ramp(13.9, 1), b=ramp(12.5, 0), c=ramp(8.7, 0))) == [0]          # one car through a gap
    assert failing(movement=dict(a=car(6., 11.), b=car(13., 1.9), c=car(18., 6.5))) == [1]     # a crawl
    assert failing(ramp=dict(a=ramp(13.9, 1), b=ramp(12.5, 1), c=ramp(7.9, 0))) == [2]          # a slow entry
    assert failing(hardest=(-1.4, -2.1)) == [3]                                                # a car behind brakes hard
    assert failing(events=dict(cut_ins=1)) == [4]
    assert failing(on_road=500.7) == [5]                                                       # no less time than v05


def follow(mean=.766, seconds=193.8, gap=12.6):
    return dict(short_mean_headway_s=mean, short_seconds=seconds, gap_ours_m=gap)


def test_the_close_following_scene_needs_a_steady_line_and_no_contact_with_and_without_loss():
    found = {'v12': episode(), 'gap06-brake': episode(follow=follow()),
             'gap06-brake-loss': episode(follow=follow(.828, 169.8, 12.85))}
    assert [x['passed'] for x in SC.check_s2(found)] == [True, True, True]
    assert not SC.check_s2(dict(found, **{'gap06-brake': episode(follow=follow(mean=.81))}))[0]['passed']
    assert not SC.check_s2(dict(found, **{'gap06-brake': episode(follow=follow(seconds=99.))}))[0]['passed']
    assert not SC.check_s2(dict(found, **{'gap06-brake': episode(follow=follow(gap=10.))}))[1]['passed']
    hit = dict(found, **{'gap06-brake': episode(follow=follow(), events=dict(collisions=1))})
    assert not SC.check_s2(hit)[1]['passed']
    assert not SC.check_s2(dict(found, **{'gap06-brake-loss': episode(follow=follow(gap=9.9))}))[2]['passed']


def test_the_radio_scene_needs_no_safety_event_and_the_same_merge_times():
    plain = episode(movement=dict(a=car(8.), b=car(15.), m=car(None)))
    found = {'v06': plain, 'v06-loss30': episode(movement=dict(a=car(20.), b=car(25.))),
             'v06-silent-late': episode(movement=dict(a=car(8.2), b=car(14.9), m=car(None)))}
    lines = SC.check_s4(found)
    assert [x['passed'] for x in lines] == [True, True] and lines[1]['value'] == .2
    late = dict(found, **{'v06-silent-late': episode(movement=dict(a=car(8.6), b=car(15.)))})
    assert not SC.check_s4(late)[1]['passed']                         # one merge 0.6 s off
    gone = dict(found, **{'v06-silent-late': episode(movement=dict(a=car(8.)))})
    assert not SC.check_s4(gone)[1]['passed']                         # a car that no longer merges
    hard = dict(found, **{'v06-loss30': episode(events=dict(controlled_emergencies=1))})
    assert not SC.check_s4(hard)[0]['passed']
    stopped = dict(found, **{'v06-loss30': episode(events=dict(stops=1))})
    assert SC.check_s4(stopped)[0]['passed']                          # a stop is not what this line is about


def test_the_lane_change_scene_needs_a_completed_request_and_sooner_merges():
    found = dict(v12=episode(movement=dict(a=car(30.3), b=car(38.7))),
                 v05=episode(movement=dict(a=car(12.6, 7.5), b=car(27.7, 9.)), done=2))
    lines = SC.check_s5(found)
    assert [x['passed'] for x in lines] == [True] * 4 and lines[3]['value'] == dict(a=17.7, b=11.)
    assert not SC.check_s5(dict(found, v05=episode(movement=dict(a=car(12.6, 7.5)), done=0)))[0]['passed']
    assert not SC.check_s5(dict(found, v05=episode(movement=dict(a=car(12.6, 4.9)), done=1)))[1]['passed']
    assert not SC.check_s5(dict(found, v05=episode(movement=dict(a=car(31., 7.5)), done=1)))[3]['passed']


def saved_row(passes, done, merges):
    return dict(gates=dict(option_1=passes), hivemind=dict(tally=dict(done=done)),
                movement={c: dict(merge_completed_t=t) for c, t in merges.items()})


def test_scene_s5s_row_is_picked_by_the_plans_rule():
    v12 = saved_row(True, 0, dict(a=30.3, b=38.7))
    assert SC.s5_candidate(56, saved_row(True, 2, dict(a=12.6, b=27.7)), v12) == 28.7
    assert SC.s5_candidate(56, saved_row(False, 2, dict(a=12.6, b=27.7)), v12) is None       # v05 fails the row
    assert SC.s5_candidate(56, saved_row(True, 0, dict(a=12.6, b=27.7)), v12) is None        # no request completes
    assert SC.s5_candidate(56, saved_row(True, 1, dict(a=12.6, b=39.)), v12) is None         # one car merges later
    assert SC.s5_candidate(56, saved_row(True, 1, dict(a=12.6)), v12) is None                # not the same cars merge
    assert SC.s5_candidate(56, saved_row(True, 1, {}), saved_row(True, 0, {})) is None


def test_a_check_passes_only_when_every_line_does():
    assert SC.check('S1', s1())['passed'] is True
    result = SC.check('S1', s1(events=dict(stops=1)))
    assert result['passed'] is False and result['row'] == 31 and result['clips']['v06']['trace_sha'] == 't'

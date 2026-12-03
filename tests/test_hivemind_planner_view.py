"""The planner screen (experiments/hivemind_planner_view.py): places along a path, car boxes, what a frame says,
and the records it must not fall over on. Every episode here is made up in a temporary folder on a made-up network;
no SUMO, no saved run and no ledger."""
import json
import math

import pytest

from experiments import hivemind_planner_view as V

NET = """<?xml version="1.0" encoding="UTF-8"?>
<net version="1.16">
    <location netOffset="0.00,0.00" convBoundary="0.00,0.00,410.00,100.00" origBoundary="0,0,410,100"
              projParameter="!"/>
    <edge id=":j_0" function="internal">
        <lane id=":j_0_0" index="0" speed="20.00" length="10.00" width="3.20" shape="100.00,0.00 110.00,0.00"/>
    </edge>
    <edge id="a" from="n0" to="j" priority="1">
        <lane id="a_0" index="0" speed="20.00" length="100.00" width="3.20" shape="0.00,0.00 100.00,0.00"/>
    </edge>
    <edge id="b" from="j" to="n2" priority="1">
        <lane id="b_0" index="0" speed="20.00" length="200.00" width="3.20" shape="110.00,0.00 310.00,0.00"/>
        <lane id="b_1" index="1" speed="20.00" length="200.00" width="3.20" shape="110.00,3.20 310.00,3.20"/>
    </edge>
    <edge id="c" from="n2" to="n3" priority="1">
        <lane id="c_0" index="0" speed="20.00" length="200.00" width="3.20"
              shape="310.00,0.00 410.00,0.00 410.00,100.00"/>
    </edge>
    <edge id="d" from="n4" to="n5" priority="1">
        <lane id="d_0" index="0" speed="20.00" length="50.00" width="3.20" shape="0.00,50.00 100.00,50.00"/>
    </edge>
    <junction id="n0" type="dead_end" x="0.00" y="0.00" incLanes="" intLanes="" shape="0.00,1.60 0.00,-1.60"/>
    <junction id="j" type="priority" x="105.00" y="0.00" incLanes="a_0" intLanes=":j_0_0"
              shape="110,4.8 110,-1.6 100,-1.6 100,1.6">
        <request index="0" response="0" foes="0" cont="0"/>
    </junction>
    <junction id="n2" type="dead_end" x="310.00" y="0.00" incLanes="b_0 b_1" intLanes="" shape="310,-1.6 310,4.8"/>
    <junction id="n3" type="dead_end" x="410.00" y="100.00" incLanes="c_0" intLanes="" shape="408.4,100 411.6,100"/>
    <junction id="n4" type="dead_end" x="0.00" y="50.00" incLanes="" intLanes="" shape="0,51.6 0,48.4"/>
    <junction id="n5" type="dead_end" x="100.00" y="50.00" incLanes="d_0" intLanes="" shape="100,48.4 100,51.6"/>
    <connection from="a" to="b" fromLane="0" toLane="0" via=":j_0_0" dir="s" state="M"/>
    <connection from=":j_0" to="b" fromLane="0" toLane="0" dir="s" state="M"/>
</net>
"""
PATH = [['a_0', -40., 100.], [':j_0_0', 60., 10.], ['b_0', 70., 200.]]     # a car 40 m along a_0


def profile(speed=10., gain=1., steps=20):
    """[[t, travelled, speed]] at 0.5 s: a run that gains `gain` m/s every second."""
    out, travelled = [], 0.
    for k in range(steps + 1):
        out.append([k * .5, round(travelled, 3), speed])
        travelled, speed = travelled + (speed + gain * .25) * .5, speed + gain * .5
    return out


def yield_plan(t=1., **changes):
    """A plan record for agent_0 on the ramp `a`, entering b_0 between h1 (behind) and h2 (ahead)."""
    plan = dict(kind='plan', t=t, agent='agent_0', task='yield', target_lane='b_0', to_point_m=70. - 10. * t,
                stop_line_m=55. - 10. * t, path=[['a_0', -40. - 10. * t, 100.], [':j_0_0', 60. - 10. * t, 10.],
                                                 ['b_0', 70. - 10. * t, 200.]],
                candidates=54, feasible=7, refused=dict(rear_brake=31, headway=4),
                chosen=dict(front='h2', rear='h1', cross_s=5., cross_m_s=15., line_s=4., line_m_s=13.,
                            shape='steady', profile=profile(),
                            lane_change_s=None, cost=dict(own_s=5., others_s=.4, comfort=.1, total=5.5), checks={}),
                v05=dict(committed=False, go_s=2.5, arrive_s=6., entry_m_s=12., waited_for=['h1']))
    plan.update(changes)
    return plan


def episode(folder, plans=None, messages=(), head=None, angles=True, predict=True, seconds=3.):
    """An episode folder: agent_0 drives east along `a` at 10 m/s from 40 m; the humans h1 and h2 drive along b_0
    at 15 m/s, 40 m apart; agent_1 holds 15 m/s on b_1."""
    folder.mkdir(parents=True, exist_ok=True)
    (folder / V.NETWORK).write_text(NET, encoding='utf-8')
    lines = [dict(dict(kind='head', schema=V.SCHEMA, driver='rule:hivemind-v07-watch', every=5, horizon_s=10.,
                       step_s=.5, seen_m=120, settings=None), **(head or {}))]
    for i in range(round(seconds / .1) + 1):
        t = round(i * .1, 1)

        def car(ours, lane, pos, speed, x, y):
            return [ours, lane, round(pos, 2), speed, 4.8, round(x, 2), y] + ([90.] if angles else [])
        cars = dict(agent_0=car(1, 'a_0', 40 + 10 * t, 10., 40 + 10 * t, 0.),
                    agent_1=car(1, 'b_1', 30 + 15 * t, 15., 140 + 15 * t, 3.2),
                    h1=car(0, 'b_0', 20 + 15 * t, 15., 130 + 15 * t, 0.),
                    h2=car(0, 'b_0', 60 + 15 * t, 15., 170 + 15 * t, 0.))
        lines.append(dict(kind='frame', t=t, cars=cars))
        if predict and i % 5 == 0:
            mid = [15. * .5 * k for k in range(21)]
            band = dict(lo=[.9 * m for m in mid], mid=mid, hi=[1.1 * m for m in mid])
            lines.append(dict(kind='predict', t=t, seen=['h1', 'h2'],
                              paths=dict(h1=[['b_0', -(20 + 15 * t), 200.], ['c_0', 180 - 15 * t, 200.]],
                                         h2=[['b_0', -(60 + 15 * t), 200.], ['c_0', 140 - 15 * t, 200.]]),
                              band=dict(h1=band, h2=band)))
    lines += [yield_plan(t) for t in (0., .5, 1., 1.5, 2., 2.5, 3.)] if plans is None else plans
    lines += list(messages)
    (folder / V.RECORD).write_text('\n'.join(json.dumps(line) for line in lines) + '\n', encoding='utf-8')
    return folder


@pytest.fixture
def lanes(tmp_path):
    (tmp_path / V.NETWORK).write_text(NET, encoding='utf-8')
    return V.load_lanes(tmp_path / V.NETWORK)


# --------------------------------------------------------------------------- places

def test_travelled_metres_become_a_place_across_lanes(lanes):
    assert V.path_point(PATH, 30., lanes) == pytest.approx((70., 0., 1., 0.))       # still on a_0
    assert V.path_point(PATH, 65., lanes) == pytest.approx((105., 0., 1., 0.))      # on the junction lane
    assert V.path_point(PATH, 90., lanes) == pytest.approx((130., 0., 1., 0.))      # 20 m into b_0
    assert V.path_lane(PATH, 60.) == (':j_0_0', 0.)                                  # a boundary is the next lane's
    assert V.path_point(PATH, 270., lanes) == pytest.approx((310., 0., 1., 0.))     # the path's very end
    assert V.path_point(PATH, 271., lanes) is None and V.path_point(PATH, -41., lanes) is None
    assert V.path_point([['nowhere_0', 0., 50.]], 10., lanes) is None                # a lane the network lacks
    assert V.path_point([], 10., lanes) is None


def test_a_place_follows_the_lane_shape_round_a_bend_and_scales_with_the_lane_length(lanes):
    assert V.path_point([['c_0', 0., 200.]], 150., lanes) == pytest.approx((410., 50., 0., 1.))
    assert V.lane_point(lanes, 'd_0', 25.)[:2] == pytest.approx((50., 50.))   # 50 m of lane drawn 100 m long
    assert V.along_shape([(0., 0.), (10., 0.)], 25.) == pytest.approx((10., 0., 1., 0.))    # held at the end


def test_car_box_from_front_bumper_and_angle():
    east = V.car_corners(10., 5., 90., 4., 2.)        # front right, front left, rear left, rear right
    assert [pytest.approx(p) for p in east] == [(10., 4.), (10., 6.), (6., 6.), (6., 4.)]
    north = V.car_corners(0., 0., 0., 4., 2.)
    assert [pytest.approx(p, abs=1e-9) for p in north] == [(1., 0.), (-1., 0.), (-1., -4.), (1., -4.)]
    assert V.heading_angle(*V.heading_vector(135.)) == pytest.approx(135.)


def test_the_camera_turns_the_map_and_never_mirrors_it():
    east = V.Camera((0., 0.), 90., 2., (100., 100.))
    assert east(10., 0.) == pytest.approx((120., 100.))        # east is right
    assert east(0., 10.) == pytest.approx((100., 80.))         # north is up (the picture's y runs down)
    assert east.north() == pytest.approx((0., -1.))
    north = V.Camera((0., 0.), 0., 2., (100., 100.))
    assert north(0., 10.) == pytest.approx((120., 100.))       # the heading points right
    assert north(-10., 0.) == pytest.approx((100., 80.))       # the driver's left (west) is up
    assert north.north() == pytest.approx((1., 0.))


def test_lane_end_plan_moves_sideways_over_the_lane_change(lanes):
    plan = dict(t=0., task='lane_end', target_lane='b_1', path=[['b_0', -20., 200.], ['b_1', -20., 200.]],
                chosen=dict(lane_change_s=2., profile=profile(15., 0.)))
    assert V.plan_chains(plan) == ([['b_0', -20., 200.]], [['b_1', -20., 200.]])
    assert V.plan_point(plan, 30., 2., lanes)[:2] == pytest.approx((160., 0.))            # the change starts
    assert V.plan_point(plan, 53.25, 2. + V.LANE_CHANGE_S / 2, lanes)[:2] == pytest.approx((183.25, 1.6))
    assert V.plan_point(plan, 80., 2. + V.LANE_CHANGE_S, lanes)[:2] == pytest.approx((210., 3.2))
    line = V.planned(plan, 0., lanes)
    assert line[0][:2] == pytest.approx((130., 0.)) and line[-1][:2] == pytest.approx((280., 3.2))
    assert all(b[1] >= a[1] - 1e-9 for a, b in zip(line, line[1:]))                       # never back again
    unchanged = dict(plan, chosen=dict(lane_change_s=None, profile=profile(15., 0.)))     # no change planned
    assert V.plan_chains(unchanged) == V.plan_chains(plan) and V.plan_chains(dict(plan, chosen=None))[1]
    assert V.plan_point(unchanged, 80., 6., lanes)[:2] == pytest.approx((210., 0.))       # it stays in its lane
    assert V.plan_chains(dict(plan, task='yield')) == (plan['path'], [])


def test_profile_times_are_seconds_after_the_plan_or_clock_time():
    after = V.profile_of(dict(t=12., chosen=dict(profile=[[0., 0., 10.], [.5, 5., 10.]])))
    clock = V.profile_of(dict(t=12., chosen=dict(profile=[[12., 0., 10.], [12.5, 5., 10.]])))
    assert after[0] == clock[0] == [0., .5] and after[1] == [0., 5.]
    assert V.profile_of(dict(t=12., chosen=None)) == ([], [], [])
    assert V.profile_of(dict(t=12., chosen=dict(profile=[[0., 0.]])))[2] == [None]        # no speed written


def test_band_values_with_and_without_the_value_at_the_prediction_time(tmp_path):
    record = V.Record.read(episode(tmp_path / 'e') / V.RECORD)
    with_zero = [7.5 * k for k in range(21)]
    assert V.band_at(with_zero, 1.25, record) == pytest.approx(18.75)
    assert V.band_at(with_zero[1:], 1.25, record) == pytest.approx(18.75)
    assert V.band_at(with_zero, 10.5, record) is None and V.band_at(None, 1., record) is None


def test_dashes_cut_a_line():
    pieces = V.dashes([(0., 0.), (10., 0.)], 3., 2.)
    assert [(p[0][0], p[-1][0]) for p in pieces] == [pytest.approx((0., 3.)), pytest.approx((5., 8.))]
    assert V.dashes([(0., 0.), (2., 0.), (2., 2.)], 3., 1.)[0] == [(0., 0.), (2., 0.), (2., 1.)]


# --------------------------------------------------------------------------- the gap

def test_gap_is_measured_from_the_two_cars_now(lanes):
    def car(lane, pos):
        return dict(ours=False, lane=lane, pos=pos, speed=15., length=4.8, x=0., y=0., angle=90.)
    same = V.gap_now(dict(f=car('b_0', 60.), r=car('b_0', 20.)), 'f', 'r', None, None, lanes)
    assert same['length_m'] == pytest.approx(35.2)             # 60 - 4.8 - 20, on one lane
    cars = dict(f=car('b_0', 30.), r=car(':j_0_0', 5.))
    along = V.gap_now(cars, 'f', 'r', dict(path=PATH), None, lanes)
    assert along['length_m'] == pytest.approx(30.2)            # (70 + 30 - 4.8) - (60 + 5), along the plan's path
    recorded = V.gap_now(cars, 'f', 'r', None, dict(paths=dict(r=[[':j_0_0', -5., 10.], ['b_0', 5., 200.]])), lanes)
    assert recorded['length_m'] == pytest.approx(30.2)         # along the rear car's own recorded path
    unknown = V.gap_now(dict(f=car('b_1', 30.), r=car('a_0', 5.)), 'f', 'r', dict(path=PATH), None, lanes)
    assert unknown['length_m'] is None and unknown['path'] is None      # no number is made up
    open_end = V.gap_now(dict(r=car('b_0', 20.)), None, 'r', None, None, lanes)
    assert open_end['length_m'] is None and open_end['a'] == pytest.approx(20.) and open_end['b'] is None
    assert V.gap_now({}, 'f', 'r', None, None, lanes) is None


def test_the_frame_states_the_gap_only_when_it_is_measured(tmp_path):
    record, lanes = V.load(episode(tmp_path / 'e'))
    _, facts = V.render_frame(record, lanes, 1., car='agent_0')
    assert facts['gap_m'] == pytest.approx(35.2) and 'target gap 35.2 m' in facts['said']
    apart = [yield_plan(1., chosen=dict(yield_plan()['chosen'], front='agent_1', rear='h1'))]
    record, lanes = V.load(episode(tmp_path / 'f', plans=apart, predict=False))
    _, facts = V.render_frame(record, lanes, 1., car='agent_0')
    assert facts['gap_m'] is None and 'target gap: length not measured' in facts['said']
    assert not any(text.startswith('target gap') and text.endswith(' m') for text in facts['said'])


# --------------------------------------------------------------------------- what a frame says

def test_watch_mode_marks_the_plan_as_not_driven(tmp_path):
    record, lanes = V.load(episode(tmp_path / 'e'))
    picture, facts = V.render_frame(record, lanes, 1.2, car='agent_0')
    assert picture.size == (1280, 720) and facts['t'] == 1.2 and facts['plan_t'] == 1.
    assert V.WATCH_LABEL in facts['said'] and facts['said'].count(V.NOT_DRIVEN) >= 3     # panel, key and map
    assert V.WATCH_LABEL == ('SUMO motion replayed; plans as recorded by the planner; watch-only mode: the car '
                             'drives as v05')
    assert V.FIXTURE_LABEL not in facts['said']
    assert 'gap chosen: behind h2, ahead of h1' in facts['said']
    assert 'at the merge point in 4.8 s at 33.6 mph (15.0 m/s)' in facts['said']     # 5.0 s as of 1.0 s, now 1.2 s
    assert 'at the line in 3.8 s at 29.1 mph (13.0 m/s)' in facts['said']            # beside v05's own arrival
    assert 'not committed: waiting' in facts['said'] and 'waiting for: h1' in facts['said']
    assert 'go in 2.5 s, arrive at the line in 6.0 s' in facts['said']
    assert {'agent_0', 't = 1.2 s', '22.4 mph', '10.00 m/s', 'merge point', 'stop line'} <= set(facts['said'])
    assert facts['predicted'] == ['h1', 'h2']
    blue = V.rgba(V.C['plan'])[:3]
    box = picture.crop((0, V.TOP, 1280, V.BOTTOM))
    assert any(all(abs(a - b) < 40 for a, b in zip(pixel, blue)) for pixel in box.getdata())   # the path is drawn
    _, drive = V.render_frame(record, lanes, 1.2, car='agent_0', mode='drive')
    assert V.WATCH_LABEL not in drive['said'] and V.NOT_DRIVEN not in drive['said'] and V.DRIVE_LABEL in drive['said']
    with pytest.raises(ValueError):
        V.render_frame(record, lanes, 1.2, car='agent_0', mode='solid')


def test_no_plan_passes_is_said_with_the_most_common_refusal(tmp_path):
    record, lanes = V.load(episode(tmp_path / 'e', plans=[yield_plan(1., chosen=None, feasible=0)]))
    _, facts = V.render_frame(record, lanes, 1., car='agent_0')
    assert facts['said'].count('no plan passes') == 2                                # the panel and beside the car
    assert 'refused most by: rear_brake (31)' in facts['said'] and '0 of 54 candidates pass' in facts['said']
    assert facts['gap_m'] is None and V.NOT_DRIVEN in facts['said']
    assert V.plan_words(dict(task='yield', chosen=None))[:2] == ['no plan passes', 'refusals: not recorded']


def test_missing_optional_fields_do_not_stop_a_frame(tmp_path):
    bare = dict(kind='plan', t=1., agent='agent_0', chosen=dict(front=None, rear='h1'))   # no path, profile or v05
    messages = [dict(kind='msg', t=1., **{'from': 'agent_0'}, to=None, what='plan'),
                dict(kind='msg', t=1., **{'from': 'gone'}, to='agent_0', what='ok'),
                dict(kind='msg', t=1., **{'from': 'agent_1'}, to='agent_0')]
    folder = episode(tmp_path / 'e', plans=[bare], messages=messages, angles=False, predict=False,
                     head=dict(every=None, horizon_s=None, settings=None))
    record, lanes = V.load(folder)
    assert record.frames[0]['cars']['agent_0']['angle'] is None
    assert V.heading_of(record.frames[0]['cars']['agent_0'], lanes) == pytest.approx(90.)   # the lane's direction
    picture, facts = V.render_frame(record, lanes, 1., car='agent_0')
    said = facts['said']
    assert 'gap chosen: ahead of h1, no car ahead' in said and 'at the merge point: time not recorded' in said
    assert 'not recorded' in said and 'target gap: no car ahead' in said
    assert 'PLAN' in said and 'MESSAGE' in said and 'OK' not in said        # a sender that is in no frame is skipped
    assert V.v05_words(dict(v05=dict(committed=True))) == [
        'committed: going', 'go and arrival times: not recorded', 'entry speed: not recorded',
        'waiting for: not recorded']
    assert V.v05_words(None) == ['no plan record now'] and V.plan_words(None)[0] == 'no plan record now'
    _, later = V.render_frame(record, lanes, 2.9, car='agent_0')            # the only plan is 1.9 s old: not drawn
    assert later['plan_t'] is None and 'no plan record now' in later['said']
    _, fixed = V.render_frame(record, lanes, 1., center=(150., 0.), span_m=200.)
    assert 'fixed window, no car followed' in fixed['said']
    with pytest.raises(ValueError):
        V.render_frame(record, lanes, 1.)
    with pytest.raises(ValueError):
        V.render_frame(record, lanes, 1., car='nobody')


def test_a_message_shows_for_one_second(tmp_path):
    ask = dict(kind='msg', t=1., **{'from': 'agent_0'}, to='agent_1', what='ask')
    record, lanes = V.load(episode(tmp_path / 'e', messages=[ask]))
    said = {t: V.render_frame(record, lanes, t, car='agent_0')[1]['said'] for t in (.9, 1., 1.9, 2.)}
    assert ['ASK' in said[t] for t in (.9, 1., 1.9, 2.)] == [False, True, True, False]


def handshake(repeat_until=2., cancel=2.5):
    """A call as the driver's channel sees it: ask, offer, confirm and ack 0.1 s apart, then confirm and ack sent
    again every decision (`first` false) until `repeat_until`, then a cancel."""
    def msg(t, sender, to, what, first):
        return dict(kind='msg', t=round(t, 1), **{'from': sender}, to=to, what=what, call='agent_0#1', first=first)
    out = [msg(.1, 'agent_0', 'agent_1', 'ask', True), msg(.2, 'agent_0', 'agent_1', 'ask', False),
           msg(.2, 'agent_1', 'agent_0', 'offer', True), msg(.3, 'agent_1', 'agent_0', 'offer', False),
           msg(.3, 'agent_0', 'agent_1', 'confirm', True), msg(.4, 'agent_1', 'agent_0', 'ack', True)]
    for i in range(4, round(repeat_until * 10) + 1):
        out += [msg(i / 10, 'agent_0', 'agent_1', 'confirm', False)] + (
            [msg(i / 10, 'agent_1', 'agent_0', 'ack', False)] if i > 4 else [])
    return out + [msg(cancel, 'agent_0', 'agent_1', 'cancel', True)]


def test_repeats_draw_no_pulse_and_an_agreed_call_is_one_quiet_link(tmp_path):
    record, lanes = V.load(episode(tmp_path / 'e', messages=handshake()))
    assert len(record.msgs) == 40 and len(record.pulses(.5)) == 4 and record.pulses(1.6) == []
    said = {t: V.render_frame(record, lanes, t, car='agent_0')[1]['said'] for t in (.5, 1.2, 1.6, 2.3, 2.4, 2.6)}
    assert 'ASK, CONFIRM' in said[.5] and 'OFFER, ACK' in said[.5]      # one arc each way, one tag on each
    assert sum('CONFIRM' in text for text in said[.5]) == 1 and 'agreed' not in said[.5]
    assert 'CONFIRM' in said[1.2] and 'ACK' in said[1.2] and 'agreed' not in said[1.2]   # the first ones still fade
    for t in (1.6, 2.3):                                # repeats keep coming (the last at 2.0 s, three decisions ago)
        assert said[t].count('agreed') == 1 and not any('CONFIRM' in text or 'ACK' in text for text in said[t])
        assert record.agreed(t) == [('agent_0', 'agent_1', 'agent_0#1')]
    assert 'agreed' not in said[2.4] and record.agreed(2.4) == []       # the repeats have stopped
    assert 'CANCEL' in said[2.6] and 'agreed' not in said[2.6]
    still = V.Record(handshake(repeat_until=3., cancel=2.5))            # a cancel ends it though acks still come
    assert still.agreed(2.4) == [('agent_0', 'agent_1', 'agent_0#1')] and still.agreed(2.6) == []


def test_a_car_outside_the_picture_gets_a_short_stub_with_its_name(tmp_path):
    record, lanes = V.load(episode(tmp_path / 'e', messages=handshake()))
    view = dict(car='agent_0', span_m=100.)             # agent_1, 100 m ahead, is now outside the picture
    said = {t: V.render_frame(record, lanes, t, **view)[1]['said'] for t in (.15, .5, 1.6)}
    assert 'ASK to agent_1' in said[.15]
    assert 'ASK, OFFER, CONFIRM, ACK with agent_1' in said[.5] and 'agent_1' not in said[.5]   # one tag, no car label
    assert 'agreed with agent_1' in said[1.6] and 'agreed' not in said[1.6]
    back = V.render_frame(record, lanes, .25, center=(150., 0.), span_m=60.)[1]['said']   # only agent_1 is in view
    assert 'OFFER from agent_0' not in back and 'ASK, OFFER with agent_0' in back
    picture, _ = V.render_frame(record, lanes, .5, **view)
    white = [x for x in range(900, 1280) for y in range(V.TOP + 4, V.BOTTOM - 4, 3)
             if picture.getpixel((x, y)) == (255, 255, 255)]
    assert not white                                    # the stub and its tag end near the car: no line to the edge


def test_the_panel_words_for_a_lane_end_and_a_yield_line():
    def lane_end(**v05):
        return V.v05_words(dict(task='lane_end', v05=v05))
    assert lane_end(committed=False, go_s=None, arrive_s=None, entry_m_s=None, waited_for=None, lane_request=0,
                    mask_allows=False, safe=False) == [
        'not asking for the change yet', "environment's check: not allowed now", 'its own gap test: no',
        'it asks for: its own lane']
    assert lane_end(committed=True, lane_request=1, mask_allows=True, safe=True) == [
        'asking for the lane change now', "environment's check: allowed now", 'its own gap test: yes',
        'it asks for: the lane on its left']
    assert lane_end(committed=None) == [
        'state not recorded', "environment's check: not recorded", 'its own gap test: not recorded']
    assert not any('arriv' in line or 'entry' in line or 'waiting' in line for line in lane_end(committed=False))
    words = V.plan_words(yield_plan(1.), .5)
    assert words[:3] == ['gap chosen: behind h2, ahead of h1', 'at the line in 3.5 s at 29.1 mph (13.0 m/s)',
                         'at the merge point in 4.5 s at 33.6 mph (15.0 m/s)']
    lane = V.plan_words(dict(task='lane_end', target_lane='b_1', chosen=dict(front='h2', rear=None, cross_s=1.5)))
    assert lane == ['gap chosen: behind h2, no car behind', 'lane change starts in 1.5 s',
                    'task: leave the lane that ends, into b_1']


def test_planner_error_lines_are_counted_and_not_drawn(tmp_path):
    folder = episode(tmp_path / 'e')
    with open(folder / V.RECORD, 'a', encoding='utf-8') as handle:
        handle.write(json.dumps(dict(kind='error', t=1., agent='agent_0', error='ValueError: made up')) + '\n')
    record, lanes = V.load(folder)
    assert record.errors == 1 and V.render_frame(record, lanes, 1., car='agent_0')[0].size == (1280, 720)


def test_a_fixture_says_so_on_the_frame(tmp_path):
    record, lanes = V.load(episode(tmp_path / 'e', head=dict(fixture=True)))
    assert record.fixture and V.FIXTURE_LABEL in V.render_frame(record, lanes, 1., car='agent_0')[1]['said']
    assert V.FIXTURE_LABEL == 'FIXTURE: not a planner result'


def test_a_label_keeps_off_cars_and_other_labels():
    canvas = V.Canvas(scale=1)
    within = (0., 0., 400., 300.)
    canvas.taken.append((100., 100., 140., 115.))
    first = canvas.label((100., 100., 140., 115.), 'one', V.C['text'], within)
    second = canvas.label((100., 100., 140., 115.), 'two', V.C['text'], within)
    assert first[3] <= 100. and second[1] >= 115.              # above, then below
    assert not canvas.free(first, within) and canvas.said == ['one', 'two']
    assert canvas.label((0., 0., 1., 1.), 'x' * 80, V.C['text'], (0., 0., 50., 20.)) is None      # fits nowhere
    assert canvas.fit('a long line of words', 60, 15).endswith('...')


# --------------------------------------------------------------------------- files

def test_command_line_writes_stills_and_says_when_there_is_no_ffmpeg(tmp_path, monkeypatch, capsys):
    from PIL import Image
    folder, out = episode(tmp_path / 'e'), tmp_path / 'out'
    monkeypatch.setattr(V, 'find_ffmpeg', lambda given=None: None)
    V.main([str(folder), '--car', 'agent_0', '--stills', '1.0', '2.04', '--clip', '1', '1.3', '--out', str(out)])
    printed = capsys.readouterr().out
    assert sorted(p.name for p in out.glob('*.png')) == ['agent_0-t00001.0.png', 'agent_0-t00002.0.png']
    assert Image.open(out / 'agent_0-t00001.0.png').size == (1280, 720)
    assert len(list((out / 'agent_0-1-1.3-frames').glob('*.png'))) == 4 and not list(out.glob('*.mp4'))
    assert 'no ffmpeg found' in printed and 'no MP4 was made' in printed
    note = json.loads((out / 'agent_0-view.json').read_text(encoding='utf-8'))
    assert note['schema'] == V.VIEW_SCHEMA and note['fixture'] is False and note['clip']['file'] is None
    assert [s['t'] for s in note['stills']] == [1., 2.] and note['stills'][0]['gap_m'] == pytest.approx(35.2)
    with pytest.raises(SystemExit):                             # a clip is put together in a new folder
        V.main([str(folder), '--car', 'agent_0', '--clip', '1', '1.3', '--out', str(out)])
    with pytest.raises(SystemExit):
        V.load(tmp_path / 'missing')


def test_fixture_from_a_saved_probe_run_is_marked_fake(tmp_path):
    source = tmp_path / 'saved'
    source.mkdir()
    (source / V.NETWORK).write_text(NET, encoding='utf-8')
    rows = []
    for k in range(5):                                          # 0.1 to 2.1 s, every 0.5 s, as the probe logs
        t = round(.1 + .5 * k, 1)
        cars = dict(agent_0=[1, 'a_0', 40. + 10 * t, 10., 4.8, 40. + 10 * t, 0.],
                    agent_1=[1, 'b_1', 30. + 15 * t, 15., 4.8, 140. + 15 * t, 3.2],
                    h1=[0, 'a_0', 80. + 15 * t, 15., 4.8, 80. + 15 * t, 0.] if t < 1.5 else
                    [0, 'b_0', 15 * t - 30., 15., 4.8, 80. + 15 * t, 0.])
        rows.append(dict(kind='tick', t=t, cars=cars, points=dict(b_0=dict(agent_0=[70. - 10 * t, ':j_0_0']))))
        rows.append(dict(kind='car', t=t, agent='agent_0', ramp=dict(
            lane='b_0', to_point_m=70. - 10 * t, stop_line_m=55. - 10 * t, eta_s=5., entry_m_s=14., committed=False,
            waited_for=['agent_1'])))
    (source / 'room.jsonl').write_text('\n'.join(json.dumps(r) for r in rows) + '\n', encoding='utf-8')
    made = V.fixture_from_room(source, tmp_path / 'fixture')
    record, lanes = V.load(made.parent)
    assert record.fixture and record.head['schema'] == V.SCHEMA and 'FAKE' in record.head['fixture_note']
    assert record.times == pytest.approx([round(.1 * i, 1) for i in range(1, 22)])         # 0.1 s frames
    assert record.frames[3]['cars']['agent_0']['x'] == pytest.approx(44.) and \
        record.frames[3]['cars']['agent_0']['angle'] == pytest.approx(90.)                 # the direction of motion
    first = record.predicts[0]
    assert first['seen'] == ['h1'] and [e[0] for e in first['paths']['h1']] == ['a_0', ':j_0_0', 'b_0']
    assert first['paths']['h1'][0][1] == pytest.approx(-81.5) and first['band']['h1']['mid'][2] == pytest.approx(15.)
    plan = record.plans['agent_0'][0]
    assert plan['task'] == 'yield' and [e[0] for e in plan['path']] == ['a_0', ':j_0_0', 'b_0']
    assert plan['v05']['waited_for'] == ['agent_1'] and plan['chosen']['profile'][0] == [0., 0., 10.]
    _, facts = V.render_frame(record, lanes, 1.1, car='agent_0')
    assert V.FIXTURE_LABEL in facts['said'] and V.NOT_DRIVEN in facts['said']
    with pytest.raises(SystemExit):                             # never written into the saved run
        V.fixture_from_room(source, source / 'inside')
    assert sorted(p.name for p in source.iterdir()) == [V.NETWORK, 'room.jsonl']


def test_find_ffmpeg_takes_a_named_file_or_says_none(tmp_path):
    named = tmp_path / 'ffmpeg.exe'
    named.write_bytes(b'')
    assert V.find_ffmpeg(named) == str(named)
    assert V.find_ffmpeg(tmp_path / 'absent.exe') is None


def test_smoothed_heading_is_the_average_over_the_window(tmp_path):
    record, lanes = V.load(episode(tmp_path / 'e'))
    assert V.smooth_heading(record, 'agent_0', 1., lanes) == pytest.approx(90.)
    assert V.mean_angle([350., 10.]) == pytest.approx(0., abs=1e-9) or V.mean_angle([350., 10.]) == pytest.approx(360.)
    assert V.mean_angle([]) is None and math.isclose(V.camera_for(record, lanes, 1., car='agent_0').heading_deg, 90.)

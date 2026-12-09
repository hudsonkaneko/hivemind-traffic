"""The live viewer's free-fly camera: the pose maths (scripts/free_camera.py), the viewer's handling of its input and
of the scripted `free` and `fly` steps (scripts/live_isaac_viewer.py), and the desktop window's side
(scripts/live_window.py). Nothing here starts Isaac Sim or opens a window."""
import math
import types

import pytest

from scripts import free_camera as F


def near(a, b, tolerance=1e-6):
    return all(abs(x - y) <= tolerance for x, y in zip(a, b)) and len(a) == len(b)


# --- the pose maths ---------------------------------------------------------------------------------------------
def test_yaw_is_counter_clockwise_from_x_and_pitch_is_up():
    assert near(F.forward(0., 0.), (1., 0., 0.))
    assert near(F.forward(90., 0.), (0., 1., 0.))
    assert near(F.forward(180., 0.), (-1., 0., 0.))
    assert near(F.forward(0., 90.), (0., 0., 1.))
    assert near(F.forward(90., -30.), (0., math.cos(math.radians(30.)), -.5))


def test_a_pose_looks_where_it_was_asked_to_look():
    eye, target = (100., -200., 50.), (130., -160., 50. - 50.)
    pose = F.pose_from_look(eye, target)
    assert near(pose[:3], eye)
    assert pose[3] == pytest.approx(math.degrees(math.atan2(40., 30.)))
    assert pose[4] == pytest.approx(-45.)
    again_eye, again_target = F.eye_target(pose, distance=math.sqrt(30. ** 2 + 40. ** 2 + 50. ** 2))
    assert near(again_eye, eye) and near(again_target, target)


def _camera_matrix(translate, rotate_x):
    """A USD camera's local-to-world matrix (row vectors) with xformOp:translate and rotateXYZ = (rotate_x, 0, 0),
    as the LA model's own cameras are written."""
    c, s = math.cos(math.radians(rotate_x)), math.sin(math.radians(rotate_x))
    return [[1., 0., 0., 0.], [0., c, s, 0.], [0., -s, c, 0.], [*translate, 1.]]


def test_the_pose_of_a_model_camera_is_read_from_its_matrix():
    # Overview_FromSouth: at (0, -650, 330), turned 62 degrees up from straight down, looking north
    pose = F.pose_from_matrix(_camera_matrix((0., -650., 330.), 62.))
    assert near(pose, (0., -650., 330., 90., -28.), 1e-9)
    eye, target = F.eye_target(pose)
    assert target[1] > eye[1] and target[2] < eye[2] and target[0] == pytest.approx(0.)


def test_a_camera_looking_straight_down_keeps_the_heading_of_the_top_of_its_image():
    # TopDown_WithLoops: no rotation, so it looks along -z with +y at the top of the image
    pose = F.pose_from_matrix(_camera_matrix((0., 0., 2600.), 0.))
    assert near(pose, (0., 0., 2600., 90., -F.PITCH_LIMIT), 1e-9)


def test_moving_goes_along_the_view_and_level_to_the_side():
    level = (0., 0., 10., 0., 0.)
    assert near(F.move(level, {'forward'}, 40., 1.), (40., 0., 10., 0., 0.))
    assert near(F.move(level, {'back'}, 40., 1.), (-40., 0., 10., 0., 0.))
    assert near(F.move(level, {'left'}, 40., 1.), (0., 40., 10., 0., 0.))       # yaw 0 looks along +x: left is +y
    assert near(F.move(level, {'right'}, 40., 1.), (0., -40., 10., 0., 0.))
    assert near(F.move(level, {'up'}, 40., 1.), (0., 0., 50., 0., 0.))
    assert near(F.move(level, {'down'}, 40., .25), (0., 0., 0., 0., 0.))
    down = (0., 0., 100., 90., -30.)                                              # looking north and 30 degrees down
    x, y, z, yaw, pitch = F.move(down, {'forward'}, 10., 2.)
    assert near((x, y, z), (0., 20. * math.cos(math.radians(30.)), 90.))
    assert (yaw, pitch) == (90., -30.)
    assert near(F.move(down, {'right'}, 10., 1.), (10., 0., 100., 90., -30.))   # sideways stays level


def test_opposite_keys_cancel_shift_is_four_times_and_a_diagonal_is_no_faster():
    start = (0., 0., 10., 0., 0.)
    assert F.move(start, {'forward', 'back'}, 40., 1.) == start
    assert F.move(start, set(), 40., 1.) == start
    assert F.move(start, {'fast'}, 40., 1.) == start
    assert near(F.move(start, {'forward', 'fast'}, 40., 1.), (40. * F.FAST, 0., 10., 0., 0.))
    x, y, z, _, _ = F.move(start, {'forward', 'left', 'up'}, 40., 1.)
    assert math.sqrt(x * x + y * y + (z - 10.) ** 2) == pytest.approx(40.)


def test_the_distance_flown_does_not_depend_on_the_frame_rate():
    def fly(frames_per_second, seconds=3.):
        camera = F.FreeCamera(pose=(0., 0., 100., 30., -10.), speed=50.)
        camera.advance(0.)
        camera.handle(dict(keys=['forward', 'right']), 0.)
        for i in range(1, int(seconds * frames_per_second) + 1):
            camera.handle(dict(keys=['forward', 'right']), i / frames_per_second)   # the window's heartbeat
            camera.advance(i / frames_per_second)
        return camera.pose
    slow, fast = fly(5), fly(60)
    assert near(slow, fast, 1e-6)
    assert math.dist(slow[:3], (0., 0., 100.)) == pytest.approx(150.)


def test_dragging_right_looks_right_and_the_pitch_stops_short_of_straight_up_and_down():
    pose = (0., 0., 10., 90., 0.)
    assert near(F.turn(pose, 100., 0.), (0., 0., 10., 90. - 100. * F.LOOK_DEG_PER_PIXEL, 0.))
    assert near(F.turn(pose, 0., 100.), (0., 0., 10., 90., -100. * F.LOOK_DEG_PER_PIXEL))
    assert F.turn(pose, 0., 1e6)[4] == -F.PITCH_LIMIT
    assert F.turn(pose, 0., -1e6)[4] == F.PITCH_LIMIT
    assert F.turn(pose, 2000., 0.)[3] == pytest.approx(90. - 300. + 360.)          # the yaw wraps
    assert -180. < F.clamp_pose((0., 0., 0., 540., 0.))[3] <= 180.


def test_the_camera_stays_above_the_lowest_road_and_near_the_model_but_passes_through_decks():
    bounds = [(-1500., 1500.), (-1400., 1400.), (-6., 30.)]
    limits = F.limits_from_bounds(bounds)
    assert limits[2][0] == -6. + F.FLOOR_MARGIN
    camera = F.FreeCamera(pose=(0., 0., 40., 0., -89.), limits=limits, speed=100.)
    camera.advance(0.)
    camera.handle(dict(keys=['down'], seconds=10.), 0.)
    heights = []
    for i in range(1, 30):
        camera.advance(i * .1)
        heights.append(camera.pose[2])
    assert any(0. < z < 30. for z in heights)                     # it went down through the height of the decks
    assert heights[-1] == -6. + F.FLOOR_MARGIN                    # and stopped at the floor, not below it
    assert F.clamp_pose((9e9, -9e9, 9e9, 0., 0.), limits)[:3] == (limits[0][1], limits[1][0], limits[2][1])
    assert limits[0][0] < -2500. and limits[2][1] > 2600.         # room around, and above the model's top-down camera


def test_the_wheel_changes_the_speed_within_its_limits():
    assert F.wheel_speed(40., 1) == pytest.approx(40. * F.WHEEL_STEP)
    assert F.wheel_speed(40., -2) == pytest.approx(40. / F.WHEEL_STEP ** 2)
    assert F.wheel_speed(40., 1000) == F.SPEED_LIMITS[1]
    assert F.wheel_speed(40., -1000) == F.SPEED_LIMITS[0]
    camera = F.FreeCamera()
    camera.handle(dict(wheel=3), 0.)
    assert camera.speed == pytest.approx(F.DEFAULT_SPEED * F.WHEEL_STEP ** 3)
    camera.handle(dict(speed=1e9), 0.)
    assert camera.speed == F.SPEED_LIMITS[1]


# --- the viewer's side: FreeCamera ---------------------------------------------------------------------------------
def test_a_scripted_hold_lasts_exactly_its_seconds_whatever_the_frame_times():
    camera = F.FreeCamera(pose=(0., 0., 50., 0., 0.), speed=20.)
    camera.advance(9.93)                                         # a frame before the step
    camera.handle(dict(keys=['forward'], seconds=2.), 10.)
    for now in (10.07, 10.5, 10.9, 11.31, 11.8, 12.2, 12.6, 13.):
        camera.advance(now)
    assert near(camera.pose, (40., 0., 50., 0., 0.))             # 20 m/s for 2.0 s, not for the 2.2 s to that frame
    assert camera.keys == frozenset() and camera.hold_until is None


def test_new_keys_count_from_their_message_and_old_ones_up_to_it():
    camera = F.FreeCamera(pose=(0., 0., 50., 0., 0.), speed=10.)
    camera.advance(0.)
    camera.handle(dict(keys=['forward']), 0.)
    for now in (.3, .6, .9):
        camera.advance(now)
    camera.handle(dict(keys=['up']), 1.)                         # forward for 1 s, then up for half a second
    camera.advance(1.2)
    camera.handle(dict(keys=[]), 1.5)
    camera.advance(1.8)
    assert near(camera.pose, (10., 0., 55., 0., 0.))


def test_held_keys_are_let_go_when_the_window_goes_silent():
    camera = F.FreeCamera(pose=(0., 0., 50., 0., 0.), speed=10.)
    camera.advance(0.)
    camera.handle(dict(keys=['forward']), 0.)
    now = 0.
    while now < 5.:
        now += .1
        camera.advance(now)
    assert camera.keys == frozenset()
    assert camera.pose[0] == pytest.approx(10. * F.KEY_TIMEOUT)  # it flew for the timeout, not for 5 s
    assert camera.advance(now + .1) is False                     # and it is still


def test_a_stalled_frame_moves_the_camera_by_no_more_than_the_longest_step():
    camera = F.FreeCamera(pose=(0., 0., 50., 0., 0.), speed=10.)
    camera.advance(0.)
    camera.handle(dict(keys=['forward'], seconds=100.), 0.)
    camera.advance(30.)
    assert camera.pose[0] == pytest.approx(10. * F.MAX_STEP)


def test_a_drag_and_a_scripted_turn_change_the_view_at_the_next_frame_and_unknown_keys_are_ignored():
    camera = F.FreeCamera(pose=(0., 0., 50., 0., 0.))
    camera.advance(0.)
    camera.handle(dict(look=[40., 0.]), .01)
    camera.handle(dict(look=[60., -20.], keys=['forward', 'jump']), .02)
    assert camera.keys == frozenset({'forward'})
    assert camera.advance(.02) is True
    assert camera.pose[3] == pytest.approx(-100. * F.LOOK_DEG_PER_PIXEL)
    assert camera.pose[4] == pytest.approx(20. * F.LOOK_DEG_PER_PIXEL)
    camera.handle(dict(keys=[], turn=[90., -200.]), .03)
    assert camera.pose[3] == pytest.approx(90. - 100. * F.LOOK_DEG_PER_PIXEL)
    assert camera.pose[4] == -F.PITCH_LIMIT


# --- the window's side: FlyInput and FrameRate -----------------------------------------------------------------------
def test_the_window_reports_keys_once_per_change_and_repeats_them_while_held():
    fly = F.FlyInput(heartbeat=.25)
    assert fly.message(0.) is None
    assert fly.key('w', True) and fly.key('Shift_L', True)
    assert fly.key('x', True) is False and fly.key('F5', True) is False
    assert fly.message(.01) == dict(cmd='fly', keys=['fast', 'forward'], look=[0., 0.], wheel=0.)
    fly.key('W', True)                                           # the key's auto-repeat, in capitals under Shift
    assert fly.message(.05) is None
    assert fly.message(.27)['keys'] == ['fast', 'forward']       # the heartbeat
    fly.key('W', False)
    fly.key('shift_l', False)
    assert fly.message(.3) == dict(cmd='fly', keys=[], look=[0., 0.], wheel=0.)
    assert fly.message(5.) is None                               # nothing held: no heartbeat


def test_two_keys_of_one_move_hold_it_until_both_are_up_and_losing_the_keyboard_lets_go():
    fly = F.FlyInput()
    fly.key('q', True)
    fly.key('Control_L', True)
    fly.key('q', False)
    assert fly.message(0.)['keys'] == ['down']
    fly.key('Control_L', False)
    assert fly.message(.01)['keys'] == []
    for key, move in (('e', 'up'), ('space', 'up'), ('a', 'left'), ('d', 'right'), ('s', 'back')):
        fly.key(key, True)
        assert move in fly.keys
        fly.key(key, False)
    fly.key('w', True)
    assert fly.message(1.)['keys'] == ['forward']
    fly.release_all()
    assert fly.message(1.01)['keys'] == []


def test_a_drag_and_the_wheel_are_summed_between_messages():
    fly = F.FlyInput()
    fly.drag(500., 500.)                                         # a move without the button: nothing
    fly.drag_end()
    assert fly.message(0.) is None
    fly.drag_start(100., 100.)
    fly.drag(110., 95.)
    fly.drag(130., 90.)
    fly.wheel(240)
    fly.wheel(-120)
    assert fly.message(.01) == dict(cmd='fly', keys=[], look=[30., -10.], wheel=1.)
    assert fly.message(.02) is None
    fly.drag(131., 90.)
    assert fly.message(.03)['look'] == [1., 0.]
    fly.drag_end()
    fly.drag(900., 900.)
    fly.drag(950., 990.)                                         # the mouse moving with no button down
    assert fly.message(.04) is None


def test_what_the_window_sends_moves_the_viewers_camera():
    fly, camera = F.FlyInput(), F.FreeCamera(pose=(0., 0., 50., 0., 0.), speed=10.)
    camera.advance(0.)
    fly.key('w', True)
    fly.drag_start(0., 0.)
    fly.drag(-600., 0.)                                          # 90 degrees to the left: now looking along +y
    now = 0.
    for _ in range(200):                                         # 2 s of window ticks and viewer frames
        message = fly.message(now)
        if message is not None:
            camera.handle(message, now)
        camera.advance(now)
        now += .01
    assert camera.pose[3] == pytest.approx(90.)
    assert near(camera.pose[:3], (0., 10. * 1.99, 50.), 1e-6)


def test_the_frame_rate_is_frames_per_second_over_the_last_two_seconds_and_falls_when_they_stop():
    rate = F.FrameRate(window=2.)
    assert rate.value(0.) == 0.
    for i in range(100):
        rate.tick(i * .05)                                       # 20 frames a second for 5 s
    assert rate.value(4.95) == pytest.approx(20.)
    assert 0. < rate.value(5.95) < 20.                           # no frame for a second
    assert rate.value(8.) == 0.


# --- the viewer, without Isaac Sim ------------------------------------------------------------------------------------
class _Viewer:
    """The parts of the viewer the free camera touches, with the stage calls recorded instead of made."""

    def __init__(self, view='merge'):
        from scripts import live_isaac_viewer as V
        self.V, self.view, self.calls, self.logged = V, view, [], []
        self.free = F.FreeCamera(pose=(0., 0., 50., 0., 0.), speed=10.)
        self.link = types.SimpleNamespace(send=lambda **m: self.calls.append(('send', m)))

    def set_view(self, name):
        self.calls.append(('view', name))
        self.view = name

    def _place_free(self):
        self.calls.append(('place', self.free.pose))

    def log(self, event, **data):
        self.logged.append((event, data))

    def fly_input(self, message):
        self.V.Viewer.fly_input(self, message)

    def set_free_pose(self, pose):
        self.V.Viewer.set_free_pose(self, pose)

    def _fly(self):
        self.V.Viewer._fly(self)


def test_the_window_can_ask_for_the_free_view_and_its_input_only_moves_that_view():
    from scripts import live_isaac_viewer as V
    assert 'free' in V.VIEWS
    viewer = _Viewer(view='merge')
    panel = V.RemotePanel.__new__(V.RemotePanel)
    panel.viewer = viewer
    panel.handle(dict(cmd='fly', keys=['forward']))
    assert viewer.free.keys == frozenset()                       # another view is shown: the input is dropped
    panel.handle(dict(cmd='view', value='nowhere'))
    assert viewer.calls == []
    panel.handle(dict(cmd='view', value='free'))
    assert viewer.calls == [('view', 'free')]
    panel.handle(dict(cmd='fly', keys=['forward'], look=[10., 0.], wheel=1.))
    assert viewer.free.keys == frozenset({'forward'})
    assert viewer.free.speed == pytest.approx(10. * F.WHEEL_STEP)
    viewer._fly()
    assert viewer.calls[-1][0] == 'place'                        # the drag turned it: the camera prim is written
    count = len(viewer.calls)
    viewer.free.release()
    viewer._fly()
    assert len(viewer.calls) == count                            # nothing held, nothing written


def test_scripted_steps_put_the_free_camera_somewhere_and_fly_it():
    from scripts import live_isaac_viewer as V
    viewer = _Viewer(view='merge')
    script = V.scripted_test([[1., 'free', [100., 200., 300., 45., -20.]],
                              [2., 'fly', dict(keys=['forward'], seconds=2., speed=25.)],
                              [5., 'free', dict(eye=[0., 0., 100.], target=[0., 100., 0.])],
                              [6., 'free', None],
                              [7., 'end', None]])
    assert script(viewer, .5, None) is True and viewer.calls == []
    assert script(viewer, 1., None) is True
    assert viewer.view == 'free' and viewer.free.pose == (100., 200., 300., 45., -20.)
    assert ('free', dict(pose=[100., 200., 300., 45., -20.])) in viewer.logged
    assert script(viewer, 2., None) is True
    assert viewer.free.keys == frozenset({'forward'}) and viewer.free.speed == 25. and viewer.free.hold_until
    assert viewer.logged[-1][0] == 'fly' and viewer.logged[-1][1]['pose'] == [100., 200., 300., 45., -20.]
    start = viewer.free.heard
    for i in range(1, 31):
        viewer.free.advance(start + .1 * i)
    flown = math.dist(viewer.free.pose[:3], (100., 200., 300.))
    assert flown == pytest.approx(50.)                           # 25 m/s for the 2 s asked
    assert script(viewer, 5., None) is True
    assert near(viewer.free.pose, (0., 0., 100., 90., -45.))
    assert script(viewer, 6., None) is True                      # already the free view: only the pose is logged
    assert viewer.logged[-1] == ('free', dict(pose=[0., 0., 100., 90., -45.]))
    assert script(viewer, 7., None) is False


# --- the desktop window, without a window ------------------------------------------------------------------------------
def _window():
    pytest.importorskip('tkinter')
    pytest.importorskip('PIL.ImageTk')
    from scripts import live_window as W
    window = W.Window.__new__(W.Window)                          # no Tk root is made
    window.fly, window.rate, window.sent = F.FlyInput(), F.FrameRate(), []
    window.send = lambda **message: window.sent.append(message)
    return W, window


def test_the_windows_keys_go_out_as_fly_messages_and_other_keys_do_not():
    _, window = _window()
    window._key('w', True)
    window._key('w', True)                                       # auto-repeat
    window._key('Return', True)
    window._key('Shift_R', True)
    window._key('w', False)
    window._let_go()
    assert [m['keys'] for m in window.sent] == [['forward'], ['fast', 'forward'], ['fast'], []]
    assert all(m['cmd'] == 'fly' for m in window.sent)


def test_the_windows_drag_and_wheel_over_the_image_go_out_with_the_next_tick():
    _, window = _window()
    elsewhere = object()
    window.image = types.SimpleNamespace(focus_set=lambda: None)
    under = dict(widget=window.image)
    window.root = types.SimpleNamespace(winfo_containing=lambda x, y: under['widget'])
    window._press(types.SimpleNamespace(x=10, y=10))
    window.fly.drag(25, 4)
    window._wheel(types.SimpleNamespace(x_root=0, y_root=0, delta=120))
    under['widget'] = elsewhere                                   # the wheel over a slider is not the camera's
    window._wheel(types.SimpleNamespace(x_root=0, y_root=0, delta=120))
    window._fly_send()
    window._fly_send()
    assert window.sent == [dict(cmd='fly', keys=[], look=[15., -6.], wheel=1.)]


def test_the_window_has_a_free_camera_button_and_shows_its_frame_rate():
    W, window = _window()
    window.image = types.SimpleNamespace(focus_set=lambda: window.sent.append('focus'))
    window._free()
    assert window.sent == [dict(cmd='view', value='free'), 'focus']
    for i in range(41):
        window.rate.tick(i * .04)
    assert window.rate_text(1.6) == 'Window: 25.0 frames/s'
    source = open(W.__file__, encoding='utf-8').read()
    assert "text='Free camera'" in source and 'command=self._free' in source
    assert 'W A S D' in W.FLY_HINT and 'wheel' in W.FLY_HINT

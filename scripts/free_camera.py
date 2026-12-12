"""Free-fly camera of the live viewer: the pose maths and the input bookkeeping. No Isaac Sim and no Tk imports.

The desktop window (scripts/live_window.py) only says what the person is doing: which fly keys are held, how far the
mouse was dragged over the image, how many wheel notches (`FlyInput`, one small message per change). The viewer
(scripts/live_isaac_viewer.py) owns the pose (`FreeCamera`) and moves it once per rendered frame by the wall-clock
time since the frame before, so the speed over the ground does not depend on the frame rate.

A pose is `(x, y, z, yaw, pitch)`: metres in the model's frame (z up), degrees. Yaw 0 looks along +x and grows
counter-clockwise seen from above (yaw 90 looks along +y); pitch is positive upwards and is kept inside
+/-PITCH_LIMIT, so the camera never rolls over. There is no roll.

Messages to the viewer (through the window's link, or the value of a scripted `fly` step):
    dict(cmd='fly', keys=[...], look=[dx, dy], wheel=n)
`keys` are the moves held now (MOVES), `look` the mouse drag in pixels since the last message (right and down are
positive, as on screen), `wheel` the notches turned (up is positive: faster). A scripted step may add `seconds`
(hold these keys for exactly this long, then let go), `turn` ([yaw, pitch] in degrees, applied at once) and `speed`
(metres per second).
"""
from __future__ import annotations

import collections
import math

PITCH_LIMIT = 89.                   # degrees; straight up or down has no heading
DEFAULT_SPEED = 40.                 # metres per second
SPEED_LIMITS = (1., 2000.)
FAST = 4.                           # Shift
WHEEL_STEP = 1.25                   # speed factor per wheel notch
LOOK_DEG_PER_PIXEL = .15
KEY_TIMEOUT = 1.                    # seconds without a message from the window before held keys are let go
MAX_STEP = .5                       # the longest time one frame may move the camera by (a stall is not a jump)
FLOOR_MARGIN = .5                   # the camera stays this far above the lowest point of the road
MOVES = ('forward', 'back', 'left', 'right', 'up', 'down', 'fast')
# Tk keysyms, lower case
KEYS = dict(w='forward', s='back', a='left', d='right', q='down', e='up', space='up',
            control_l='down', control_r='down', shift_l='fast', shift_r='fast')


def forward(yaw, pitch):
    """The unit view direction of a yaw and a pitch in degrees."""
    yaw, pitch = math.radians(yaw), math.radians(pitch)
    return (math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch))


def clamp_pose(pose, limits=None):
    """The pose with its pitch inside +/-PITCH_LIMIT, its yaw in (-180, 180] and its position inside `limits`
    (three (low, high) pairs for x, y and z, or None)."""
    x, y, z, yaw, pitch = (float(v) for v in pose)
    yaw = -((-yaw + 180.) % 360. - 180.)
    pitch = max(-PITCH_LIMIT, min(PITCH_LIMIT, pitch))
    if limits is not None:
        x, y, z = (max(low, min(high, v)) for v, (low, high) in zip((x, y, z), limits))
    return (x, y, z, yaw, pitch)


def limits_from_bounds(bounds):
    """Where the camera may go, from the road's bounds ((x0, x1), (y0, y1), (z0, z1)): well outside the road to
    every side and far above it, and no lower than FLOOR_MARGIN above its lowest point. The road has elevated decks,
    so nothing here stops the camera at a road surface."""
    (x0, x1), (y0, y1), (z0, _) = bounds
    around = max(1000., x1 - x0, y1 - y0)
    return ((x0 - around, x1 + around), (y0 - around, y1 + around), (z0 + FLOOR_MARGIN, z0 + 4. * around))


def pose_from_look(eye, target):
    """The pose at `eye` looking at `target`."""
    dx, dy, dz = (float(t) - float(e) for e, t in zip(eye, target))
    flat = math.hypot(dx, dy)
    yaw = math.degrees(math.atan2(dy, dx)) if flat > 1e-9 else 0.
    return clamp_pose((eye[0], eye[1], eye[2], yaw, math.degrees(math.atan2(dz, flat))))


def pose_from_matrix(rows):
    """The pose of a USD camera from its local-to-world matrix (4 rows of 4, row vectors as Gf.Matrix4d holds them:
    row 3 is the position, the camera looks along its own -z and its own +y is up in the image). A camera looking
    straight down or up keeps the heading of the image's top edge."""
    eye = tuple(float(v) for v in rows[3][:3])
    length = math.sqrt(sum(float(v) ** 2 for v in rows[2][:3])) or 1.
    fx, fy, fz = (-float(v) / length for v in rows[2][:3])
    if math.hypot(fx, fy) > 1e-6:
        yaw = math.degrees(math.atan2(fy, fx))
    else:
        sign = -1. if fz > 0. else 1.
        yaw = math.degrees(math.atan2(sign * float(rows[1][1]), sign * float(rows[1][0])))
    return clamp_pose((*eye, yaw, math.degrees(math.asin(max(-1., min(1., fz))))))


def eye_target(pose, distance=100.):
    """(eye, target) of a pose, for a look-at."""
    x, y, z, yaw, pitch = pose
    fx, fy, fz = forward(yaw, pitch)
    return (x, y, z), (x + distance * fx, y + distance * fy, z + distance * fz)


def turn(pose, dx, dy, degrees_per_pixel=LOOK_DEG_PER_PIXEL):
    """The pose after a mouse drag of (dx, dy) pixels: dragging right looks right, dragging down looks down."""
    x, y, z, yaw, pitch = pose
    return clamp_pose((x, y, z, yaw - dx * degrees_per_pixel, pitch - dy * degrees_per_pixel))


def move(pose, keys, speed, dt):
    """The pose after `dt` seconds with `keys` held: forward and back along the view direction, left and right
    level and square to it, up and down along the world's z. `fast` multiplies the speed by FAST. Opposite keys
    cancel; a diagonal is no faster than a straight line."""
    x, y, z, yaw, pitch = pose
    fx, fy, fz = forward(yaw, pitch)
    rx, ry = math.sin(math.radians(yaw)), -math.cos(math.radians(yaw))
    ahead = ('forward' in keys) - ('back' in keys)
    side = ('right' in keys) - ('left' in keys)
    rise = ('up' in keys) - ('down' in keys)
    vx, vy, vz = ahead * fx + side * rx, ahead * fy + side * ry, ahead * fz + rise
    length = math.sqrt(vx * vx + vy * vy + vz * vz)
    if length < 1e-9 or dt <= 0.:
        return pose
    step = speed * (FAST if 'fast' in keys else 1.) * dt / length
    return (x + vx * step, y + vy * step, z + vz * step, yaw, pitch)


def wheel_speed(speed, notches):
    """The speed after `notches` of the mouse wheel (up is faster), inside SPEED_LIMITS."""
    return max(SPEED_LIMITS[0], min(SPEED_LIMITS[1], speed * WHEEL_STEP ** notches))


class FreeCamera:
    """The viewer's side: the pose, the speed and what is held. `handle` takes a message, `advance` moves the pose
    to the given time (seconds on any steady clock)."""

    def __init__(self, pose=(0., 0., 100., 90., -30.), limits=None, speed=DEFAULT_SPEED):
        self.limits, self.speed = limits, float(speed)
        self.pose = clamp_pose(pose, limits)
        self.keys, self.look = frozenset(), [0., 0.]
        self.last = self.heard = self.hold_until = None

    def set_pose(self, pose):
        self.pose = clamp_pose(pose, self.limits)

    def release(self):
        self.keys, self.hold_until = frozenset(), None

    def handle(self, message, now):
        """Take a `fly` message. What was held before counts up to `now`, the new keys from `now` on."""
        self.advance(now)
        if message.get('speed') is not None:
            self.speed = max(SPEED_LIMITS[0], min(SPEED_LIMITS[1], float(message['speed'])))
        if message.get('wheel'):
            self.speed = wheel_speed(self.speed, float(message['wheel']))
        if message.get('keys') is not None:
            self.keys = frozenset(k for k in message['keys'] if k in MOVES)
            self.hold_until = None
        if message.get('seconds') is not None:
            self.hold_until = now + max(0., float(message['seconds']))
        look = message.get('look') or (0., 0.)
        self.look[0] += float(look[0])
        self.look[1] += float(look[1])
        if message.get('turn'):
            x, y, z, yaw, pitch = self.pose
            self.pose = clamp_pose((x, y, z, yaw + float(message['turn'][0]), pitch + float(message['turn'][1])),
                                   self.limits)
        self.heard = now

    def advance(self, now):
        """Move to `now`; True if the pose changed. Keys from the window are let go when it has been silent for
        KEY_TIMEOUT (a closed or frozen window must not leave the camera flying); keys of a scripted step are held
        for exactly its `seconds`."""
        before = self.pose
        if self.look[0] or self.look[1]:
            self.pose = turn(self.pose, self.look[0], self.look[1])
            self.look = [0., 0.]
        if self.keys:
            until = now
            if self.hold_until is not None:
                until = min(now, self.hold_until)
            elif self.heard is not None and now - self.heard > KEY_TIMEOUT:
                until = self.heard + KEY_TIMEOUT
            dt = 0. if self.last is None else max(0., min(until - self.last, MAX_STEP))
            self.pose = move(self.pose, self.keys, self.speed, dt)
            if until < now or (self.hold_until is not None and now >= self.hold_until):
                self.release()
        self.pose = clamp_pose(self.pose, self.limits)
        self.last = now
        return self.pose != before


class FlyInput:
    """The window's side: the fly keys held and the mouse drag and wheel since the last message. `message(now)` is
    what to send now, or None: at once after a change, and every `heartbeat` seconds while a key is held (the
    viewer lets keys go after KEY_TIMEOUT of silence)."""

    def __init__(self, heartbeat=.25):
        self.heartbeat = heartbeat
        self.keys, self.down, self.sent_keys, self.sent_at = set(), set(), frozenset(), None
        self.look, self.notches, self.at = [0., 0.], 0., None

    def key(self, keysym, down):
        """A key went down or up (a Tk keysym in any case); True if it is a fly key. Two keys of one move (Q and
        Ctrl, both Shifts) hold it until both are up."""
        name = str(keysym).lower()
        if name not in KEYS:
            return False
        (self.down.add if down else self.down.discard)(name)
        self.keys = {KEYS[k] for k in self.down}
        return True

    def drag_start(self, x, y):
        self.at = (x, y)

    def drag(self, x, y):
        if self.at is None:                     # no button down: not a drag
            return
        self.look[0] += x - self.at[0]
        self.look[1] += y - self.at[1]
        self.at = (x, y)

    def drag_end(self):
        self.at = None

    def wheel(self, delta, per_notch=120.):
        """A wheel event (Windows reports 120 per notch, away from the person positive)."""
        self.notches += delta / per_notch

    def release_all(self):
        self.keys, self.down, self.at = set(), set(), None

    def message(self, now):
        keys = frozenset(self.keys)
        beat = bool(keys) and (self.sent_at is None or now - self.sent_at >= self.heartbeat)
        if keys == self.sent_keys and not self.look[0] and not self.look[1] and not self.notches and not beat:
            return None
        out = dict(cmd='fly', keys=sorted(keys), look=[self.look[0], self.look[1]], wheel=self.notches)
        self.sent_keys, self.sent_at, self.look, self.notches = keys, now, [0., 0.], 0.
        return out


class FrameRate:
    """Frames per second over the last `window` seconds of `tick`s; 0 when they stop."""

    def __init__(self, window=2.):
        self.window, self.times = window, collections.deque()

    def tick(self, now):
        self.times.append(now)

    def value(self, now):
        while self.times and now - self.times[0] > self.window:
            self.times.popleft()
        if len(self.times) < 2:
            return 0.
        gaps, span = len(self.times) - 1, self.times[-1] - self.times[0]
        if now - self.times[-1] > 2. * span / gaps:         # the frames have stopped: the rate falls, not holds
            span = now - self.times[0]
        return gaps / max(span, 1e-9)

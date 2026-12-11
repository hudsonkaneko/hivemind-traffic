"""Isaac Sim fleet physics server for the whole-loop scene (traffic/la_sandbox.py, 'la-sandbox'): the stock fleet
server (scripts/live_physics_server.py, not edited) with a road-height lookup that keeps to the car's own level.

Why a second server file: the stock server reads the road's height under a car as a blend of the two lane
centrelines nearest IN PLAN among all the lanes it is given. On one cut ramp corridor (10 to 26 lanes, one level)
that is right. On the whole LA model (341 lanes) roads pass over and under each other, so the same lookup can
return the other road's height or a mix of both: at spawn (the car's height and pitch) and at every physics tick
(the slope fed forward to the wheels by controller C3). It also walks all 341 lanes at every tick.

What is different here, and nothing else:
- after the stock build the surface is wrapped in traffic/loop_surface.LevelSurface: with a height hint it looks
  only at lanes near the point and on the hinted level; without a hint it gives the stock answer;
- spawn: the hint is the pose's `z`, the road height on the car's own way that the runner sends with the pose (the
  height in the lane graph this server loads, not SUMO's). A spawn without a numeric `z` is an error that names
  the car: there is no fallback to SUMO's height or to the stock lookup. A car that would be placed more than
  SPAWN_LEVEL_M from that height is an error too, raised BEFORE the car is placed or a slot is taken (the two
  axle heights are looked up here first, then once more by the stock spawn);
- every tick: the slope under each car is looked up with the hint "chassis height less the rest height", for the
  point under each axle (the stock arithmetic otherwise);
- stills: a background car (a box for one of SUMO's cars) is drawn on its own level, at the height looked up with
  the car's `z` as the hint. A background car sent without a numeric `z`, or with no model lane on that level
  within reach, is not drawn. The stock lookup has no level and walks all 341 lanes twice for every car (22 s for
  one picture with 2,000 cars, measured offline). At most POOL boxes (160) are drawn; how many were sent, drawn
  and left out is kept with each still (`background`) and returned to the runner (`still_background`), so a
  picture's caption can say it.

Everything else is the stock server's: the scene, the cars, the controller, the message loop, the arguments and
the limit of 1 to 24 physics cars (main() is the stock main(), which makes whatever class is named `Server` in its
module when it runs).

How it is run: only by the loop physics runner's fleet driver, under Isaac Sim's python, with the stock server's
arguments (the road model, the whole-loop surface manifest, the loop network):

    C:\\isaacsim\\python.bat scripts/live_physics_loop_server.py --output outputs/<fresh folder> --vehicle-package ...
        --road-model ... --surface-manifest ... --network ... --slots 24 --link-port ... --controller c3

`python scripts/live_physics_loop_server.py --help` answers under any Python, from any folder: nothing of Isaac
Sim is imported before the arguments are read.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]      # run as a file, Python puts scripts/ on the path, not the project
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import scripts.live_physics_server as S  # noqa: E402
from traffic.loop_surface import LevelSurface  # noqa: E402

SURFACE_LOOKUP = 'own level, lanes near the car (traffic/loop_surface.LevelSurface)'
SPAWN_LEVEL_M = 1.      # a car placed farther than this from its own way's height is on another road
NO_HINT_CHECK = ('shows only that a lookup without a hint is handed to the stock surface unchanged: it compares the '
                 'stock lookup with itself, so 0 is the only answer it can give')
CHECK_LEVEL_M = .5      # build: on a lane's own centre, with its own height as the hint, the answer is this near it
OFF_LEVEL_M = 1.        # a tick whose road height is farther than this from the chassis's is counted (not an error)


def numeric(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class LoopServer(S.Server):
    """The stock fleet server on the whole model: road heights on the car's own level."""

    def build(self):
        super().build()
        self.scene.update(self.use_level_surface())

    def use_level_surface(self):
        """Wrap the stock surface (self.surface, a BatchSurface) and check the wrapped lookup on every lane before
        any car is placed. Returns what goes into the scene record. Needs no Isaac: only self.surface."""
        stock = self.surface
        self.surface = LevelSurface(stock)
        self.off_level = dict(limit_m=OFF_LEVEL_M, car_ticks=0, worst_m=0.)     # filled by road_grades; in the report
        np = stock.np
        middle = np.asarray([a[len(a) // 2] for a, _ in stock.lanes], float)     # one vertex of each lane
        xs, ys, own = middle[:, 0], middle[:, 1], middle[:, 2]
        worst = float(np.abs(np.asarray(self.surface.heights(xs, ys, hints=own), float) - own).max())
        if worst > CHECK_LEVEL_M:
            raise RuntimeError(f'Level-aware road height is {worst:.2f} m from a lane\'s own height on its centre')
        # without a hint the call must be handed to the stock surface as it is (the stock build check relies on
        # it). This compares the stock lookup with itself through the wrapper: it shows the wiring, nothing more
        probe = slice(0, len(xs), max(1, len(xs) // 40))
        same = float(np.abs(np.asarray(self.surface.heights(xs[probe] + .7, ys[probe] - .4, limit=None), float)
                            - stock.heights(xs[probe] + .7, ys[probe] - .4, limit=None)).max())
        if same > 1e-9:
            raise RuntimeError('Without a height hint the level-aware surface differs from the stock surface')
        return dict(surface_lookup=SURFACE_LOOKUP, surface_lanes=len(stock.lanes),
                    surface_lookup_check=dict(lanes=len(own), worst_own_height_error_m=worst, limit_m=CHECK_LEVEL_M,
                                              no_hint_differs_from_stock_m=same, no_hint_check=NO_HINT_CHECK),
                    surface_off_level=self.off_level, surface_lookups=self.surface.counts,
                    rest_height_m=float(self.rest))      # for the runner's check of each chassis height

    def spawn(self, agent, pose, first_command=None):
        """The stock spawn, on the level of the car's own way: pose['z'] is the road height there."""
        hint = pose.get('z')
        if not numeric(hint):
            raise RuntimeError(f'{agent}: the spawn pose has no numeric road height z (got {hint!r}); on the whole '
                               'model a car is placed on the level of its own way, never by the nearest lanes in plan')
        hint = float(hint)
        # the stock spawn's own arithmetic for the two axle points, looked up here BEFORE anything is placed: a car
        # whose road is on another level is refused with every slot still free
        yaw = math.radians(90. - float(pose['angle']))
        c, s = math.cos(yaw), math.sin(yaw)
        cx, cy = pose['x'] - self.spec.front_bumper_m * c, pose['y'] - self.spec.front_bumper_m * s
        half = self.spec.wheelbase_m / 2
        try:
            zf, zr = self.surface.heights([cx + half * c, cx - half * c], [cy + half * s, cy - half * s],
                                          hints=[hint, hint])
        except ValueError as error:
            raise ValueError(f'spawn of {agent}: {error}') from None
        road = float(zf + zr) / 2.
        if abs(road - hint) > SPAWN_LEVEL_M:
            raise RuntimeError(f'{agent}: would be placed on a road {road:.2f} m high where its own way is '
                               f'{hint:.2f} m high: the lanes within reach are on another level')
        with self.surface.hinted(hint, f'spawn of {agent}'):     # the stock spawn's one lookup (both axles)
            super().spawn(agent, pose, first_command)
        event = self.events[-1]
        placed = float(event['chassis'][2] - self.rest * math.cos(event['pitch_rad']))
        event.update(height_hint=hint, road_height=placed)
        if abs(placed - road) > 1e-6:                    # the stock spawn's lookup gave another answer than this one
            raise RuntimeError(f'{agent}: placed on a road {placed:.3f} m high, checked at {road:.3f} m')

    def road_grades(self, states):
        """The stock road_grades (sine of the model road's slope between the axles, grade_preview_s ahead), with each
        car's two points looked up on the level its chassis is on."""
        xs, ys, runs, hints = [], [], [], []
        for s in states:
            ahead = max(float(s['speed']), 0.) * self.gains.grade_preview_s
            c, sn = math.cos(s['yaw']), math.sin(s['yaw'])
            front, rear = self.axles['front_x_m'] + ahead, self.axles['rear_x_m'] + ahead
            xs += [s['x'] + front * c, s['x'] + rear * c]
            ys += [s['y'] + front * sn, s['y'] + rear * sn]
            runs.append(front - rear)
            hints += [s['chassis'][2] - self.rest] * 2
        if not states:
            return []
        z = self.surface.heights(xs, ys, hints=hints)
        for k in range(len(states)):           # a lookup that left the car's level shows here, not only as a slope
            off = max(abs(float(z[2 * k]) - hints[2 * k]), abs(float(z[2 * k + 1]) - hints[2 * k]))
            if off > OFF_LEVEL_M:
                self.off_level['car_ticks'] += 1
            self.off_level['worst_m'] = max(self.off_level['worst_m'], float(off))
        return [float(z[2 * k] - z[2 * k + 1]) / math.hypot(runs[k], z[2 * k] - z[2 * k + 1])
                for k in range(len(states))]

    # --- stills ------------------------------------------------------------------------------------------------
    def background_heights(self, background):
        """For each background car that can be drawn: (the car, heading, length, height under its front, height
        under its rear), both heights on the car's own level (its `z` is the hint), and what was left out. One
        lookup for all the cars; where a car has no lane on its level within reach the cars are asked one by one
        and that car is left out. Needs no Isaac: only self.surface."""
        ready, left_out = [], dict(without_height=0, off_the_model_road=0)
        for b in background:
            if not numeric(b.get('z')):
                left_out['without_height'] += 1
                continue
            heading = math.radians(90. - float(b['angle']))
            length = float(b.get('length', 4.6))
            ready.append((b, heading, length, float(b['x']) - length * math.cos(heading),
                          float(b['y']) - length * math.sin(heading)))

        def ask(rows):
            xs = [float(r[0]['x']) for r in rows] + [r[3] for r in rows]
            ys = [float(r[0]['y']) for r in rows] + [r[4] for r in rows]
            return self.surface.heights(xs, ys, hints=[float(r[0]['z']) for r in rows] * 2)
        present = {}
        try:
            z = ask(ready) if ready else []
            for k, (b, heading, length, _, _) in enumerate(ready):
                present[b['id']] = (b, heading, length, float(z[k]), float(z[len(ready) + k]))
        except ValueError:                           # one car is off its level's road: find which
            for row in ready:
                try:
                    zf, zr = ask([row])
                except ValueError:
                    left_out['off_the_model_road'] += 1
                    continue
                present[row[0]['id']] = (row[0], row[1], row[2], float(zf), float(zr))
        return present, left_out

    def place_background(self, background):
        """The stock place_background with each car's two heights taken on the car's own level. The part that
        shows and hides the pool's boxes is the stock code's (scripts/live_physics_server.py, place_background)."""
        from pxr import Gf
        present, left_out = self.background_heights(background)
        for vid in [v for v in self.bg_slots if v not in present]:
            slot = self.bg_slots.pop(vid)
            self.pool[slot]['root'].GetVisibilityAttr().Set('invisible')
            self.bg_free.append(slot)
        no_box = 0
        for vid, (b, heading, length, zf, zr) in sorted(present.items()):
            if vid not in self.bg_slots:
                if not self.bg_free:
                    no_box += 1
                    continue
                self.bg_slots[vid] = self.bg_free.pop(0)
            item = self.pool[self.bg_slots[vid]]
            translate, rotate_z, rotate_y = item['ops']
            translate.Set(Gf.Vec3d(b['x'], b['y'], zf))
            rotate_z.Set(math.degrees(heading))
            rotate_y.Set(-math.degrees(math.atan2(zf - zr, length)))
            item['scale'].Set(Gf.Vec3f(length / 4.6, float(b.get('width', 1.8)) / 1.8, 1.))
            item['root'].GetVisibilityAttr().Set('inherited')
        self.last_background = dict(sent=len(background), drawn=len(present) - no_box, boxes=len(self.pool),
                                    no_box_left=no_box, **left_out)

    def capture(self, still, states_by_agent, now):
        target_file = super().capture(still, states_by_agent, now)
        self.stills[-1]['background'] = dict(getattr(self, 'last_background', None) or {})
        return target_file

    def advance(self, message):
        reply = super().advance(message)
        if message.get('still'):                     # what the picture shows, for the runner's caption
            reply['still_background'] = dict(getattr(self, 'last_background', None) or {})
        return reply


def main():
    # the stock main() looks both names up in its own module when it runs: its arguments, its 1-to-24 check and its
    # start of Isaac Sim are used as they are, and it builds this class
    S.Server, S.__doc__ = LoopServer, __doc__
    S.main()


if __name__ == '__main__':
    main()

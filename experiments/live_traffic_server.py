"""Live loop test, traffic side: SUMO and the hive-mind policy, paced to the clock, streamed to the Isaac Sim viewer.

Runs with the traffic venv's Python (`.venv-traffic`): SUMO, traci/libsumo and torch stay out of Isaac's Python
(AGENTS.md). The viewer (scripts/live_isaac_viewer.py, Isaac's Python) connects to 127.0.0.1 and receives one frame
per 0.1 s of simulated time; it sends the sliders' settings back. Both directions are length-prefixed JSON (4-byte
big-endian length), the same framing as traffic/physics_link.py.

Messages from the viewer:
    dict(cmd='total', value=N)            cars in the scene; SUMO cars are added or taken off at once
    dict(cmd='ours', value=K)             cars the policy drives (0-24); a new scene starts with the same total
    dict(cmd='share', value=P)            the policy's percent of the cars on the section it drives; a new scene
    dict(cmd='restart')                   a new scene with the current settings and the next seed
    dict(cmd='pause', value=True/False)
    dict(cmd='rate', value=x)             simulated seconds per wall-clock second (0.25 to 4)

Every second of simulated time a line goes to `<out>/health.jsonl`: present and on-road counts, our cars on the
road, collisions, teleports, hard braking by our cars, recycled cars, cars per km per lane on each section, and
the step time. This is the record of whether the policy "runs properly" in the live scene.

Usage:
    .venv-traffic\\Scripts\\python.exe experiments/live_traffic_server.py --total 80 --ours 8 --out outputs/live-loop/run-01
"""
from __future__ import annotations

import argparse
import json
import queue
import socket
import struct
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

PORT = 47110
# (cars in the scene, cars the policy drives) when not given. The LA model: 1,500, not the 2,000 the merge was
# measured at until December 7, 2026 (the user: "Yes, 1,500 cars"): with driver v15-ramp on 16 unused seeds the
# lane the Adams ramp joins is under 30 mph on 2 seeds, not 9 (documentation/live-traffic-level-v01.md).
# The sandbox: 2,000 since December 9, 2026 (the user: "keep workign until we have around 2000 cars total running on
# the sandbox simulation"); 600 before. At 2,000 the scene runs at under half of real time
# (documentation/la-sandbox-v01.md).
# la-integrated: the sweep's scale (600 cars), half of them hivemind (traffic/live_integrated.py)
# la-sumo-hive: the same scale on SUMO's own driver (traffic/live_sumo_hive.py)
DEFAULTS = {'la': (1500, 24), 'i110': (80, 8), 'la-sandbox': (2000, 80), 'la-integrated': (600, 300),
            'la-sumo-hive': (600, 300)}
SHARE_SCENES = ('la-integrated', 'la-sumo-hive')     # --share: a percent of all cars, 50 unless given
RATE_LIMITS = (.25, 4.)
OVERFLOW = 10                   # cars without room after a raise before the scene starts again packed


def send(sock, message):
    data = json.dumps(message, separators=(',', ':')).encode()
    sock.sendall(struct.pack('>I', len(data)) + data)


def receive(sock):
    head = _exact(sock, 4)
    if head is None:
        return None
    body = _exact(sock, struct.unpack('>I', head)[0])
    return None if body is None else json.loads(body)


def _exact(sock, size):
    out = b''
    while len(out) < size:
        chunk = sock.recv(size - len(out))
        if not chunk:
            return None
        out += chunk
    return out


def defaults(scene, total=None, ours=None):
    """(total, ours) for `scene`, each as given or the scene's default."""
    level = DEFAULTS[scene if scene in DEFAULTS else 'la' if scene.startswith('la') else 'i110']
    return (level[0] if total is None else total, level[1] if ours is None else ours)


class Server:
    def __init__(self, args):
        from traffic.live_loop import LiveLoop
        self.out = Path(args.out).resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        self.commands = queue.Queue()
        self.client = None
        self.lock = threading.Lock()
        self.rate, self.paused = float(args.rate), False
        if args.scene == 'la' and getattr(args, 'physics', 0):
            # the first `physics` cars of ours drive as PhysX cars (traffic/live_physics.py), the rest as SUMO's
            from traffic.live_physics import la_physics_loop_class
            self.loop = la_physics_loop_class()(self.out, total=args.total, ours=args.ours, seed=args.seed,
                                                physics=args.physics)
        elif args.scene == 'la':
            from traffic.la_live import LaPolicyLoop
            self.loop = LaPolicyLoop(self.out, total=args.total, ours=args.ours, seed=args.seed)
        elif args.scene == 'la-sandbox':
            # one SUMO run on the whole model, the policy's cars all over it, no car taken off or put back
            from traffic.la_sandbox import Sandbox
            self.loop = Sandbox(self.out, total=args.total, ours=args.ours, seed=args.seed)
        elif args.scene == 'la-integrated':
            # the integration stack (route layer + cooperation) as one share-sweep cell with no end
            from traffic.live_integrated import LiveCell
            self.loop = LiveCell(self.out, total=args.total, ours=args.ours, seed=args.seed, share=args.share,
                                 arm=args.arm, workers=args.workers)
        elif args.scene == 'la-sumo-hive':
            # the hivemind stack on SUMO's own driver: every car SUMO's, the layers command a share of them
            from traffic.live_sumo_hive import LiveSumoHive
            self.loop = LiveSumoHive(self.out, total=args.total, ours=args.ours, seed=args.seed, share=args.share,
                                     behaviour=args.behaviour, drivers=args.drivers,
                                     uniform_av=not args.human_hive, links=not args.no_links)
        elif args.scene == 'la-sumo':
            from traffic.la_live import LaLoop
            self.loop = LaLoop(self.out, total=args.total, ours=args.ours, seed=args.seed)
        else:
            self.loop = LiveLoop(self.out, total=args.total, ours=args.ours, seed=args.seed)
        self.health_file = (self.out / 'health.jsonl').open('a', encoding='utf-8')
        self.step_ms = []
        self.stop = threading.Event()
        self.args = args

    # network --------------------------------------------------------------------------------------------------
    def listen(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(('127.0.0.1', self.args.port))
        server.listen(1)
        server.settimeout(.5)
        print(f'live traffic server on 127.0.0.1:{self.args.port}', flush=True)
        while not self.stop.is_set():
            try:
                conn, _ = server.accept()
            except socket.timeout:
                continue
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.lock:
                if self.client is not None:
                    self.client.close()
                self.client = conn
            print('viewer connected', flush=True)
            threading.Thread(target=self._read, args=(conn,), daemon=True).start()
        server.close()

    def _read(self, conn):
        try:
            while True:
                message = receive(conn)
                if message is None:
                    break
                self.commands.put(message)
        except OSError:
            pass
        with self.lock:
            if self.client is conn:
                self.client = None
        print('viewer disconnected', flush=True)
        if self.args.exit_with_viewer:
            self.stop.set()

    def _publish(self, frame):
        with self.lock:
            conn = self.client
        if conn is None:
            return
        try:
            send(conn, frame)
        except OSError:
            with self.lock:
                if self.client is conn:
                    self.client = None

    # commands -------------------------------------------------------------------------------------------------
    def _apply(self, message):
        cmd, value = message.get('cmd'), message.get('value')
        loop = self.loop
        if hasattr(loop, 'command'):                # a scene with its own meaning of total, ours and share
            event = loop.command(cmd, value, self.args.max_total)
            if event is not None:
                return event
        if cmd == 'total':
            total = max(1, min(int(value), self.args.max_total))
            if total < len(loop.env.agents):
                total = len(loop.env.agents)
            loop.env.set_total(total)
            loop.health['total'] = total
            # SUMO places a car only where its follower keeps a safe gap; at highway speed the road holds about
            # 100 cars. If more than OVERFLOW asked-for cars have no room now, the scene starts again packed at
            # the new total (a new scene's cars start slower and closer), with the same cars of ours.
            if loop.env._loop.get('deficit', 0) > OVERFLOW:
                waiting = loop.env._loop['deficit']
                loop.restart(total, loop.health['ours'])
                return dict(event='new scene', cmd=cmd, value=value,
                            note=f'{waiting} cars had no room at speed; the scene started again with {total} cars')
        elif cmd == 'ours':
            ours = max(0, min(int(value), 24))
            total = max(loop.health['total'], ours)
            try:
                loop.restart(total, ours)
            except Exception:
                loop.health.update(total=total, ours=ours)
                raise                           # reported; the clock loop starts a scene with _recover
        elif cmd == 'share':
            # the policy's share of the cars on the section it drives (the Adams corridor; the whole road for
            # --scene i110), in percent; that section keeps its car count, the policy takes over part of it
            total = loop.health['total']
            section = loop.corridor_cars(total) if hasattr(loop, 'corridor_cars') else total
            wanted = max(0., min(float(value), 100.))
            ours = min(24, section, round(wanted / 100. * section))
            loop.restart(max(total, ours), ours)
            loop.health['share_wanted'] = wanted
            if ours < round(wanted / 100. * section):
                return dict(event='applied', cmd=cmd, value=value,
                            note=f'{wanted:.0f}% of {section} cars needs {round(wanted / 100. * section)} policy cars; '
                                 f'the policy has 24 slots, so {ours} ({100. * ours / section:.0f}%)')
        elif cmd == 'restart':
            loop.restart(loop.health['total'], loop.health['ours'])
        elif cmd == 'pause':
            self.paused = bool(value)
        elif cmd == 'rate':
            self.rate = max(RATE_LIMITS[0], min(float(value), RATE_LIMITS[1]))
        else:
            return dict(event='unknown command', message=message)
        return dict(event='applied', cmd=cmd, value=value)

    def _recover(self, events):
        """A new scene after a failure: the same settings, then fewer cars, then the starting settings."""
        health = self.loop.health
        events[:] = events[-1:]
        tries = [(health['total'], health['ours']), (min(health['total'], 80), health['ours']),
                 (self.args.total, self.args.ours)]
        for total, ours in tries:
            try:
                self.loop.restart(max(total, ours), ours)
                events.append(dict(event='new scene', total=total, ours=ours))
                return
            except Exception as error:
                events.append(dict(event='new scene refused', total=total, ours=ours, error=repr(error)))
                print('restart refused:', repr(error), flush=True)
        raise RuntimeError('No scene could be started')

    # the clock ------------------------------------------------------------------------------------------------
    def run(self):
        threading.Thread(target=self.listen, daemon=True).start()
        started, simulated, last_health = time.perf_counter(), 0., -1
        events = []
        deadline = None if self.args.seconds is None else time.perf_counter() + self.args.seconds
        while not self.stop.is_set():
            if deadline is not None and time.perf_counter() > deadline:
                break
            while not self.commands.empty():
                message = self.commands.get()
                scene = self.loop.scene
                try:
                    event = self._apply(message)
                except Exception as error:          # a refused setting is reported, never fatal to the scene
                    event = dict(event='refused', message=message, error=repr(error))
                if self.loop.scene != scene:
                    events.clear()                  # the window shows only what happened in the scene it shows
                events.append(event)
                if message.get('cmd') in ('ours', 'share', 'restart') or events[-1].get('event') == 'new scene':
                    started, simulated = time.perf_counter(), 0.
            if self.paused:
                self._publish(dict(self.loop.frame(), paused=True, rate=self.rate, events=events[-5:]))
                time.sleep(.1)
                continue
            tick = time.perf_counter()
            try:
                self.loop.step()
            except Exception as error:
                events.append(dict(event='step failed, new scene', error=repr(error)))
                print('step failed:', repr(error), flush=True)
                self._recover(events)
                started, simulated = time.perf_counter(), 0.
                continue
            ms = (time.perf_counter() - tick) * 1000.
            self.step_ms.append(ms)
            if len(self.step_ms) > 1000:      # a scene without end: only the last ten are read
                del self.step_ms[:-100]
            simulated += .1
            wall = time.perf_counter() - started
            frame = self.loop.frame()
            frame.update(step_ms=round(ms, 1), rate=self.rate, realtime_factor=round(simulated / max(wall, 1e-6), 3),
                         paused=False, events=events[-5:])
            self._publish(frame)
            second = int(self.loop.env.time)
            if second != last_health:
                last_health = second
                record = dict(wall=round(time.time(), 2), t=frame['t'], scene=frame['health']['scene'],
                              present=frame['present'], on_road=len(frame['cars']), ours_on_road=frame['ours_on_road'],
                              health=frame['health'], loop=frame['loop'],
                              density={k: v['per_km_lane'] for k, v in frame['density'].items()},
                              step_ms_mean=round(sum(self.step_ms[-10:]) / max(1, len(self.step_ms[-10:])), 1),
                              realtime_factor=frame['realtime_factor'])
                self.health_file.write(json.dumps(record) + '\n')
                self.health_file.flush()
            # pace: one step per 0.1 s / rate of wall time, or as fast as the step allows
            lag = simulated / self.rate - (time.perf_counter() - started)
            if lag > 0 and not self.args.ahead:     # --ahead: never wait; the viewer plays from its buffer
                time.sleep(lag)
        self.stop.set()
        self.health_file.close()
        self.loop.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--scene', choices=('la', 'la-sandbox', 'la-integrated', 'la-sumo-hive', 'la-sumo', 'i110'),
                        default='la',
                        help='la: the LA I-10/I-110 model (the primary road model), the policy on its Adams on-ramp '
                             'corridor inside SUMO traffic on the whole model and its loops; la-sandbox: one SUMO run '
                             'on the whole model, the policy driving cars all over it, no car taken off or put back '
                             '(traffic/la_sandbox.py); la-sumo: the same model with SUMO driving every car; i110: the '
                             'older I-110 MLK corridor with the policy driving; la-integrated: one share-sweep cell '
                             '(route layer + cooperation) with no end (traffic/live_integrated.py); la-sumo-hive: the hivemind '
                             "stack on SUMO's own driver (traffic/live_sumo_hive.py), the share changed in the "
                             'running scene')
    parser.add_argument('--drivers', default=None,
                        help="la-sumo-hive: trait set of SUMO's drivers (traffic/driver_traits.py; default baseline-v4)")
    parser.add_argument('--human-hive', action='store_true',
                        help='la-sumo-hive: hivemind cars keep their human traits (default: the uniform AV type)')
    parser.add_argument('--no-links', action='store_true',
                        help='la-sumo-hive: do not read the links between hivemind cars for the view (traffic/hive_links.py)')
    parser.add_argument('--behaviour', default='traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo+traffic.sumo_chain:ChainFormEase+traffic.sumo_link:LinkBrakeEase+traffic.sumo_room:MergeRoom',
                        help="la-sumo-hive: the layers on the hivemind cars, module:Class built as Class(env, legs, "
                             "seed) as experiments/goal_legs_run.py's, joined by +, or none (default: release v7's, "
                             "as av-v7 in experiments/sumo_sweep.py)")
    parser.add_argument('--share', type=float, help='la-integrated, la-sumo-hive: hivemind share of all cars, percent (default 50)')
    parser.add_argument('--arm', default='hive', choices=('hive', 'hive-quiet', 'rule'),
                        help='la-integrated: the share-sweep arm')
    parser.add_argument('--workers', type=int, default=0,
                        help="la-integrated: the sandbox's helper processes for policy cars (0, as the sweep)")
    parser.add_argument('--ahead', action='store_true',
                        help='step as fast as the scene allows, never paced to the clock (for the viewer\'s --buffer)')
    parser.add_argument('--total', type=int, help='cars in the scene (default: DEFAULTS, by scene)')
    parser.add_argument('--ours', type=int, help='cars the policy drives (default: DEFAULTS, by scene)')
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--physics', type=int, default=0,
                        help='la only: this many cars of ours drive as PhysX cars (controller C3), 0: none')
    parser.add_argument('--rate', type=float, default=1.)
    parser.add_argument('--port', type=int, default=PORT)
    parser.add_argument('--max-total', type=int, default=250)
    parser.add_argument('--seconds', type=float, help='stop after this many wall-clock seconds (tests)')
    parser.add_argument('--exit-with-viewer', action='store_true', help='stop when the viewer disconnects')
    parser.add_argument('--out', required=True)
    args = parser.parse_args(argv)
    if args.scene in SHARE_SCENES and args.share is None and args.ours is None:
        args.share = 50.                     # the share is kept when --total alone is given
    args.total, args.ours = defaults(args.scene, args.total, args.ours)
    try:
        import os
        import psutil
        psutil.Process(os.getpid()).nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    except Exception:
        pass
    Server(args).run()


if __name__ == '__main__':
    main()

"""Merge drive: drive staged merges at the Adams on-ramp from a browser, with accelerate and brake.

The user, December 6, 2026: "what if you make basically a simulator of merges that vary in type ... then give me
only accelerate and brake control to get a baseline of behavior that should be the target for training", and "ok
let's work on that" (short scenes on a grid, a few fitted numbers, and taking over from the driver).

Runs with the traffic venv's Python (`.venv-traffic`): SUMO and torch stay out of Isaac's Python (AGENTS.md).
The page is served on 127.0.0.1 only and drives the clock: every 0.1 s it sends the pedals and gets the next frame,
so one simulated step is one tenth of a second on the wall. Everything is the scene's SUMO simulation (kinematic,
not physics), staged, on development traffic. Nothing is trained and no benchmark row is run.

    .venv-traffic\\Scripts\\python.exe experiments/merge_drive.py --out outputs/merge-drive/session-01
    then open http://127.0.0.1:47130/

Without a browser, `--auto` runs every scene of a list with the driver alone (the comparison for a person's drives):

    .venv-traffic\\Scripts\\python.exe experiments/merge_drive.py --out outputs/merge-drive/policy-01 --auto starter

Each finished drive is a file under `<out>/drives/` and a line in `<out>/drives.jsonl`
(traffic/merge_drive.summarize says what the numbers are). experiments/merge_drive_fit.py reads them.
"""
from __future__ import annotations

import argparse
import json
import sys
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

PORT = 47130
PAGE = Path(__file__).with_name('merge_drive_page.html')


def finished(out):
    """The session's finished drives (the lines of drives.jsonl)."""
    path = Path(out) / 'drives.jsonl'
    if not path.is_file():
        return []
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]


def key_of(scene_id, mode, guard):
    return f"{scene_id}|{mode}|{'guard' if guard else 'free'}"


def next_scene(scene_list, done, mode, guard):
    """(index, scene) of the first scene of the list not yet driven in this mode, or (None, None)."""
    from traffic import merge_drive as M
    seen = {key_of(d['scene_id'], d['mode'], d['guard']) for d in done if d['end'] != 'aborted'}
    for index, s in enumerate(scene_list):
        if key_of(M.scene_id(s), mode, guard) not in seen:
            return index, s
    return None, None


class App:
    """The session and the page's requests. One scene runs at a time; requests are handled one after another."""

    def __init__(self, args):
        from traffic import merge_drive as M
        self.M, self.out = M, Path(args.out).resolve()
        self.session = M.DriveSession(self.out, backend=args.backend, driver=args.driver)
        self.current = None

    def options(self):
        M = self.M
        return dict(modes=list(M.MODES), roles=list(M.ROLES), backgrounds=sorted(M.BACKGROUNDS),
                    lists=['starter', 'grid'], driver=self.session.driver_choice or "the live scene's", pedal=M.PEDAL,
                    drives=len(finished(self.out)))

    def start(self, body):
        M = self.M
        mode, guard = body.get('mode', 'drive'), bool(body.get('guard', True))
        role, background = body.get('role', 'ramp'), body.get('background', 'live')
        name = body.get('list', 'starter')
        gaps = body.get('gaps')
        scene_list = M.scenes(name, role, background, gaps=gaps)
        index, s = next_scene(scene_list, finished(self.out), mode, guard)
        if body.get('index') is not None:
            index = int(body['index']) % len(scene_list)
            s = scene_list[index]
        if s is None:
            return dict(finished_list=True, total=len(scene_list))
        first = self.session.start(s, mode=mode, guard=guard)
        self.current = dict(index=index, total=len(scene_list), list=name)
        first.update(self.current, limits=dict(lead_s=M.LEAD_S, limit_s=M.LIMIT_S))
        return first

    def step(self, body):
        if self.session.env is None:
            return dict(error='No scene is running')
        frame = self.session.step(body.get('keys') or {})
        if frame.get('done'):
            frame['progress'] = dict(self.current or {}, drives=len(finished(self.out)))
        return frame


class Handler(BaseHTTPRequestHandler):
    app = None

    def log_message(self, *args):       # ten requests a second: no access log
        return

    def _send(self, code, body, kind='application/json'):
        data = body if isinstance(body, bytes) else json.dumps(body, separators=(',', ':')).encode()
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            self._send(200, PAGE.read_bytes(), 'text/html; charset=utf-8')
        elif self.path == '/api/options':
            self._send(200, self.app.options())
        else:
            self._send(404, dict(error='not found'))

    def do_POST(self):
        length = int(self.headers.get('Content-Length') or 0)
        try:
            body = json.loads(self.rfile.read(length) or b'{}')
            if self.path == '/api/start':
                self._send(200, self.app.start(body))
            elif self.path == '/api/step':
                self._send(200, self.app.step(body))
            else:
                self._send(404, dict(error='not found'))
        except Exception as error:                       # shown on the page; the server keeps running
            import traceback
            traceback.print_exc()
            self._send(500, dict(error=repr(error)))


def auto(args):
    """Every scene of the list with the driver alone, no browser. Prints one line per drive."""
    from traffic import merge_drive as M
    session = M.DriveSession(Path(args.out).resolve(), backend=args.backend, driver=args.driver,
                             ramp_entries=not args.no_ramp_entries)
    scene_list = M.scenes(args.auto, args.role, args.background)
    done = finished(args.out)
    try:
        while True:
            index, s = next_scene(scene_list, done, 'policy', not args.no_guard)
            if s is None:
                break
            session.start(s, mode='policy', guard=not args.no_guard, floor=args.floor)
            while session.done is None:
                session.step()
            done.append(session.done)
            summary = session.done['summary']
            print(f"{index + 1:3d}/{len(scene_list)} {session.done['scene_id']:44s} {session.done['end']:10s} "
                  f"lowest {summary.get('lowest_speed_m_s')} m/s, lost {summary.get('time_lost_s')} s, "
                  f"hard brakes {summary.get('hard_brake_steps')}", flush=True)
    finally:
        session.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--out', required=True, help='the session folder, inside the project\'s outputs/')
    parser.add_argument('--port', type=int, default=PORT)
    parser.add_argument('--backend', choices=('libsumo', 'traci'), default='libsumo')
    parser.add_argument('--driver', default=None, help='the driver for takeover and comparison (default: the live '
                                                       'scene\'s, traffic/merge_drive.live_driver)')
    parser.add_argument('--auto', choices=('starter', 'grid'), help='run this list with the driver alone and exit')
    parser.add_argument('--role', choices=('ramp', 'main'), default='ramp', help='--auto: the driven car')
    parser.add_argument('--background', choices=('live', 'benchmark'), default='live', help='--auto: the traffic')
    parser.add_argument('--floor', type=float, help='--auto, a what-if: the car of the driver may not go under this '
                                                   'share of the lane speed (0.6 = 60%%)')
    parser.add_argument('--no-ramp-entries', action='store_true', help='--auto: the zipper scene without its ramp '
                        'entry, as the live scene ran before the fix (the merge plan never starts)')
    parser.add_argument('--no-guard', action='store_true', help='--auto: lift the following and lane-end bounds')
    args = parser.parse_args(argv)
    import os
    out = Path(args.out).resolve()
    os.chdir(ROOT)                      # the environment's paths are the project's
    args.out = str(out)
    from traffic import merge_drive as M
    if not out.is_relative_to(ROOT / 'outputs'):
        raise SystemExit('The session folder must be inside the project\'s outputs/')
    if args.auto:
        return auto(args)
    Handler.app = App(args)
    server = HTTPServer(('127.0.0.1', args.port), Handler)
    print(f'merge drive on http://127.0.0.1:{args.port}/  (Ctrl+C to stop)', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        Handler.app.session.close()
        server.server_close()


if __name__ == '__main__':
    main()

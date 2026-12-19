"""Hivemind sweep launcher: a small desktop window for experiments/sumo_sweep.py.

Pick the traffic, name the run, press Start. Serves index.html on this computer only (127.0.0.1) and opens it as a
stand-alone window (Microsoft Edge or Chrome in app mode: no address bar, no tabs). Python standard library only.

    python tools/sweep_launcher/launcher.py                       # open the window
    python tools/sweep_launcher/launcher.py --no-window --port 8765   # serve only (tests, screenshots)

How a sweep runs. Start writes the choices to outputs/sumo-sweep/<name>/launcher-job.json and starts a separate
"driver" process (this file with --drive): it runs `sumo_sweep.py run`, then `collect` (cells.csv), and records how it
ended in launcher-state.json. The window only watches files, so it can be closed and opened again while a sweep
runs. One sweep at a time: outputs/sumo-sweep/launcher-active.json names the running one.

The page holds no logic of its own: every choice goes to `plan()` here, which checks it and answers with the arms,
the run count, the time estimate and the exact command. `plan()` is what tests/test_sweep_launcher.py tests.
"""
import argparse
import functools
import http.server
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import webbrowser
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RUNNER = ROOT / 'experiments' / 'sumo_sweep.py'
OUT = ROOT / 'outputs' / 'sumo-sweep'
ACTIVE = OUT / 'launcher-active.json'
WINDOW = (760, 900)     # the page is 680 px wide plus its margins
IDLE_EXIT_S = 150.      # a hidden window's timers slow to one a minute, so wait longer than that

CARS = (600, 1000, 1400, 2000)
SHARES = (10, 25, 50, 75, 80, 100)
DRIVERS = ('baseline-v4', 'baseline-v3', 'baseline-v3h')
OUTAGES = (10, 30)
BASE_ARM = 'none'           # the runner's name for share 0, every car human
# The layers, as experiments/sumo_sweep.py spells them (tests/test_sweep_launcher.py holds the two files together).
AV = 'traffic.driver_traits:UniformAV'
FOLLOW = 'traffic.sumo_follow:CloseFollow'
REROUTE = 'traffic.sumo_reroute:RerouteSolo'
CHAIN = 'traffic.sumo_chain:ChainForm'
TIGHT_ARM = 'av-tight-chain'     # release v4: the runner's own arm (tight following + rerouting + lines forming)
V5_ARM = 'av-tight-brake-room'   # release v5: v4 + the link as earlier braking only + room for human mergers
V6_ARM = 'av-v6'                 # release v6: v5 + a slow close-up on the hivemind leader
V7_ARM = 'av-v7'                 # release v7: v6 + the link's braking wound down instead of let off in one step
V8_ARM = 'av-v8'                 # release v8: v7 + merging while moving (lane changes and zipper merges)
# Wall minutes per simulated minute of one run on the 16-core PC, from the ms per 0.1 s step of finished 40-minute
# sweeps there, run about 12 at a time (run.json `ms_per_step`, December 12, 2026): 1,000 cars 68 ms (reroute-ctrl,
# v4-80), 1,400 cars 121 ms and 2,000 cars 186 ms (scale-check). 600 cars is scaled from 1,000 (no long run yet).
# 600 steps a simulated minute. While a sweep runs, the time left comes from that sweep's own finished runs instead.
WALL = {600: .38, 1000: .68, 1400: 1.21, 2000: 1.86}
SETUP_MIN = 1.
NAME = re.compile(r'^[A-Za-z0-9][A-Za-z0-9._-]{0,59}$')
RESERVED = {'con', 'prn', 'aux', 'nul', *(f'com{i}' for i in range(1, 10)), *(f'lpt{i}' for i in range(1, 10))}


def chain_available():
    """The old chain forming (catching up over the limit: measured worse than without) and release v4's tight
    following both need traffic/sumo_chain.py; neither is offered where this copy of the code has no such file."""
    return (ROOT / 'traffic' / 'sumo_chain.py').exists()


def v5_available():
    """Release v5 needs the link-braking and merge-room layers in this copy of the code."""
    return chain_available() and all((ROOT / 'traffic' / f).exists() for f in ('sumo_link.py', 'sumo_room.py'))


def v6_available():
    """Release v6 needs v5 plus the slow close-up layer in this copy of the code."""
    return v5_available() and 'class LinkBrakeSmooth' in (ROOT / 'traffic' / 'sumo_link.py').read_text(encoding='utf-8')


def v7_available():
    """Release v7 needs v6 plus the eased let-off layer in this copy of the code."""
    return v6_available() and 'class LinkBrakeEase' in (ROOT / 'traffic' / 'sumo_link.py').read_text(encoding='utf-8')


def v8_available():
    """Release v8 needs v7 plus the moving-merge layers and the link that sends their wishes in this copy of the code."""
    return (v7_available() and (ROOT / 'traffic' / 'sumo_merge.py').exists()
            and 'class LinkBrakeWish' in (ROOT / 'traffic' / 'sumo_link.py').read_text(encoding='utf-8'))


# ------------------------------------------------------------------------------------------------ the plan

def _int(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return int(f) if f == int(f) else None


def _num(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def plan(c):
    """The page's choices -> what would run. Returns errors by field (empty when Start may be pressed), the arms,
    the run counts, the time estimate, the runner's arguments and the lines the page shows."""
    E = {}
    name = str(c.get('name') or '').strip()
    if not name:
        E['nm'] = 'Give the run a name.'
    elif not NAME.match(name) or name.endswith('.') or name.split('.')[0].lower() in RESERVED:
        E['nm'] = 'Use letters, digits, dot, dash and underscore only (no spaces), at most 60.'
    cars = sorted({int(x) for x in c.get('cars') or () if _int(x) in CARS})
    shares = sorted({int(x) for x in c.get('shares') or () if _int(x) in SHARES})
    if not cars:
        E['cars'] = 'Pick at least one car count.'
    if not shares:
        E['sh'] = 'Pick at least one AV share.'
    seeds, jobs = _int(c.get('seeds')), _int(c.get('jobs'))
    minutes, warm = _num(c.get('minutes')), _num(c.get('warmup'))
    if seeds is None or not 1 <= seeds <= 200:
        E['sd'] = 'Whole number from 1 to 200.'
    if minutes is None or not 5 <= minutes <= 240:
        E['mn'] = 'From 5 to 240 minutes.'
    if warm is None or warm < 0:
        E['wu'] = 'Zero or more seconds.'
    elif 'mn' not in E and warm > minutes * 60 * .75:
        E['wu'] = (f'Too long for a {minutes:g} minute run: at most {int(minutes * 60 * .75 // 60) * 60} s, '
                   'so something is left to measure.')
    if jobs is None or not 1 <= jobs <= 64:
        E['jb'] = 'Whole number from 1 to 64.'
    drivers = c.get('drivers') if c.get('drivers') in DRIVERS else DRIVERS[0]

    on = bool(c.get('hivemind', True))
    follow, reroute = bool(c.get('follow')), bool(c.get('reroute'))
    chain = bool(c.get('chain')) and chain_available()
    tight = on and bool(c.get('tight')) and chain_available()
    v5 = on and bool(c.get('v5')) and v5_available()
    v6 = on and bool(c.get('v6')) and v6_available()
    v7 = on and bool(c.get('v7')) and v7_available()
    v8 = on and bool(c.get('v8')) and v8_available()
    outage = _int(c.get('outage_pct')) if c.get('outage') and follow else None
    outage = outage if outage in OUTAGES else None
    layers = [x for x, ticked in ((FOLLOW, follow), (REROUTE, reroute), (CHAIN, chain)) if ticked]
    words = [w for w, ticked in (('close following', follow), ('rerouting', reroute), ('chains', chain)) if ticked]
    if on and not layers and not tight and not v5 and not v6 and not v7 and not v8:
        E['feat'] = 'Tick at least one of the features, or switch the comparison off.'

    arms, specs = ['av-off'], []            # specs: NAME=module:Class+... for arms the runner has no name for
    if on and layers:
        arms.append('av-hive')
        if layers != [FOLLOW, REROUTE]:     # the runner's own av-hive is exactly close following + rerouting
            specs.append('av-hive=' + '+'.join([AV, *layers]))
        if outage:
            arms.append(f'av-hive-out{outage}')
            specs.append(f'av-hive-out{outage}=' + '+'.join([AV, f'traffic.sumo_follow:CloseFollowLink{outage}', *layers[1:]]))
        if c.get('alone') and len(layers) > 1:
            for layer, arm in ((FOLLOW, 'av-follow'), (REROUTE, 'av-reroute'), (CHAIN, 'av-chain')):
                if layer in layers:
                    arms.append(arm)
                    if layer == CHAIN:
                        specs.append('av-chain=' + '+'.join([AV, CHAIN]))
    if tight:                               # v4 runs beside v3's av-hive on identical traffic, never instead of it
        arms.append(TIGHT_ARM)
    if v5:
        arms.append(V5_ARM)
    if v6:
        arms.append(V6_ARM)
    if v7:
        arms.append(V7_ARM)
    if v8:
        arms.append(V8_ARM)

    human = len(cars) * (seeds or 0)
    av = len(cars) * len(shares) * len(arms) * (seeds or 0)
    out = dict(errors=E, ok=not E, name=name, arms=['human', *arms], runs=dict(human=human, av=av, total=human + av),
               chain_available=chain_available(), v5_available=v5_available(), v6_available=v6_available(), v7_available=v7_available(),
               v8_available=v8_available(), outage_possible=follow)
    out['more'] = 'Now: ' + ', '.join(
        ([' + '.join(words) or 'no feature'] if on else ['hivemind off']) + (['tight following (v4)'] if tight else []) + (['link braking (v5)'] if v5 else []) + (['slow close-up (v6)'] if v6 else []) + (['eased let-off (v7)'] if v7 else [])
        + (['moving merges (v8)'] if v8 else [])
        + ([f'outages {outage}%'] if on and outage else []) + (['each feature alone'] if on and c.get('alone') else [])
        + [drivers] + ([f'{minutes:g} min'] if minutes else []) + ([f'{jobs} jobs'] if jobs else [])) + '.'
    out['summary'] = '\n'.join([
        'arms: ' + ', '.join(out['arms']),
        'hivemind features: ' + ((' + '.join(words + ([f'outages {outage}%'] if outage else [])) or 'none') if on
                                 else 'none (comparison off)'),
        *(['tight following (v4): arm av-tight-chain, 0.4 s setting + rerouting + lines forming'] if tight else []),
        *(['link braking (v5): arm av-tight-brake-room, v4 + earlier braking on the link + room for mergers'] if v5 else []),
        *(['slow close-up (v6): arm av-v6, v5 + linked cars close in on their leader slowly'] if v6 else []),
        *(['eased let-off (v7): arm av-v7, v6 + the link lets go of its braking gradually'] if v7 else []),
        *(['moving merges (v8): arm av-v8, v7 + hivemind cars make room at speed for a car that needs their lane'] if v8 else []),
        f"cars: {', '.join(f'{x:,}' for x in cars) or '-'}   AV share: {', '.join(f'{x}%' for x in shares) or '-'}"
        f'   drivers: {drivers}',
        f"-> outputs/sumo-sweep/{name or '?'}/cells.csv"])
    if E:
        return out
    cell_min = {n: minutes * WALL[n] + SETUP_MIN for n in cars}
    hours = max(sum((1 + len(shares) * len(arms)) * seeds * cell_min[n] for n in cars) / jobs, max(cell_min.values())) / 60.
    out['hours'] = hours
    out['estimate'] = f"{human + av:,} runs, about {_hours(hours)}"
    out['detail'] = (f"{human} all-human + {av:,} AV ({_n(len(cars), 'car count')} x {_n(len(shares), 'share')} x "
                     f"{_n(len(arms), 'arm')} x {_n(seeds, 'seed')}). Estimate from earlier sweeps on the 16-core PC; slower on a smaller machine.")
    args = ['--tag', name, '--totals', *map(str, cars), '--shares', '0', *map(str, shares), '--seeds', str(seeds),
            '--arms', *arms, '--minutes', f'{minutes:g}', '--measure-from', f'{warm:g}', '--jobs', str(jobs),
            '--drivers', drivers]
    for s in specs:
        args += ['--arm-spec', s]
    out['args'] = args
    out['cells'] = [(n, seed, share, arm) for n in cars for seed in range(1, seeds + 1)
                    for share in (0, *shares) for arm in ((BASE_ARM,) if share == 0 else arms)]
    done = sum((cell_dir(name, *x) / 'run.json').exists() for x in out['cells'])
    if done:
        out['detail'] += (f' {done:,} of these are already finished under this name and are kept'
                          + ('; nothing is left to run.' if done == len(out['cells']) else '.'))
    out['already_done'] = done
    return out


def _n(k, word):
    return f'{k} {word}' + ('' if k == 1 else 's')


def _hours(h):
    if h < 1:
        return f'{max(5, round(h * 60 / 5) * 5)} min'
    return f'{h:.1f} h' if h < 10 else f'{round(h)} h'


def cell_dir(tag, total, seed, share, arm):
    """Where the runner puts one run (experiments/sumo_sweep.py cell_dir)."""
    return OUT / tag / f'n{total:04d}' / f'seed-{seed:02d}' / f'p{share:03d}' / arm


# ------------------------------------------------------------------------------------------------ processes

def python_exe():
    """The console python beside the one running this (the .bat starts pythonw, which has no output to log)."""
    exe = Path(sys.executable)
    if exe.name.lower() == 'pythonw.exe' and (exe.with_name('python.exe')).exists():
        return str(exe.with_name('python.exe'))
    return str(exe)


def _spawn_flags():
    if os.name == 'nt':     # own group, and one hidden console that the runs inherit (else every run opens a window)
        return dict(creationflags=subprocess.CREATE_NEW_PROCESS_GROUP | subprocess.CREATE_NO_WINDOW)
    return dict(start_new_session=True)


def alive(pid):
    if not pid:
        return False
    if os.name == 'nt':     # os.kill(pid, 0) would END the process on Windows
        import ctypes
        k = ctypes.windll.kernel32
        k.OpenProcess.restype = ctypes.c_void_p
        h = k.OpenProcess(0x1000, False, int(pid))      # PROCESS_QUERY_LIMITED_INFORMATION
        if not h:
            return False
        code = ctypes.c_ulong()
        ok = k.GetExitCodeProcess(ctypes.c_void_p(h), ctypes.byref(code))
        k.CloseHandle(ctypes.c_void_p(h))
        return bool(ok) and code.value == 259           # STILL_ACTIVE
    try:
        os.kill(int(pid), 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def kill_tree(pid):
    """End the driver and every run under it."""
    if os.name == 'nt':
        subprocess.run(['taskkill', '/PID', str(pid), '/T', '/F'], capture_output=True,
                       creationflags=subprocess.CREATE_NO_WINDOW)
    else:
        try:
            os.killpg(int(pid), signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass


def _read(path):
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None


def _write(path, data):
    path = Path(path)
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_text(json.dumps(data, indent=1) + '\n', encoding='utf-8')
    os.replace(tmp, path)


def start(c):
    """Start the sweep the page asked for. Returns (ok, message or plan)."""
    p = plan(c)
    if not p['ok']:
        return False, 'Some fields need fixing.'
    a = _read(ACTIVE)
    if a and alive(a.get('pid')):
        return False, f"The sweep {a.get('name')!r} is still running. Stop it first, or wait for it."
    if not RUNNER.exists():
        return False, f'{RUNNER} is missing: the launcher must sit inside the hivemind-traffic folder.'
    if p['already_done'] == len(p['cells']):
        return False, 'Every run of this sweep is already finished under this name. Pick a new name to run it again.'
    root = OUT / p['name']
    root.mkdir(parents=True, exist_ok=True)
    job = dict(name=p['name'], args=p['args'], cells=p['cells'], hours=p['hours'], choices=c,
               already_done=p['already_done'], started=time.time())
    _write(root / 'launcher-job.json', job)
    (root / 'launcher-state.json').unlink(missing_ok=True)
    proc = subprocess.Popen([python_exe(), str(Path(__file__).resolve()), '--drive', str(root / 'launcher-job.json')],
                            cwd=ROOT, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            **_spawn_flags())
    _write(ACTIVE, dict(name=p['name'], pid=proc.pid, started=job['started']))
    return True, p


def drive(job_path):
    """The driver process: run the sweep, then collect cells.csv, and record how it ended."""
    job = _read(job_path)
    root = Path(job_path).parent
    _write(ACTIVE, dict(name=job['name'], pid=os.getpid(), started=job['started']))
    state = dict(name=job['name'], started=job['started'])
    env = dict(os.environ, PYTHONUNBUFFERED='1')
    with open(root / 'launcher-sweep.log', 'a', encoding='utf-8') as log:
        def step(cmd):
            log.write(f"\n[{time.strftime('%Y-%m-%d %H:%M:%S')}] {' '.join(cmd[1:])}\n")
            log.flush()
            return subprocess.call([python_exe(), str(RUNNER), *cmd[1:]], cwd=ROOT, stdout=log,
                                   stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, env=env)
        try:
            state['run_code'] = step(['sumo_sweep.py', 'run', *job['args']])
            state['phase'] = 'collect'
            _write(root / 'launcher-state.json', state)
            state['collect_code'] = step(['sumo_sweep.py', 'collect', '--tag', job['name']])
        except Exception as e:      # the launcher shows it
            state['error'] = repr(e)
    state.update(phase='done', ended=time.time())
    _write(root / 'launcher-state.json', state)
    a = _read(ACTIVE)
    if a and a.get('pid') == os.getpid():
        ACTIVE.unlink(missing_ok=True)
    return 0


def stop():
    a = _read(ACTIVE)
    if not a:
        return False, 'No sweep is running.'
    kill_tree(a.get('pid'))
    root = OUT / a['name']
    state = _read(root / 'launcher-state.json') or dict(name=a['name'], started=a.get('started'))
    if state.get('phase') != 'done':
        state.update(phase='done', stopped=True, ended=time.time())
        _write(root / 'launcher-state.json', state)
    ACTIVE.unlink(missing_ok=True)
    return True, 'Stopped.'


def status(name=None):
    """What the progress bar shows: counted from the runs' own files, so it is right after a restart too."""
    a = _read(ACTIVE)
    running = bool(a and alive(a.get('pid')))
    if a and not running:               # the driver died without tidying up (power cut, killed by hand)
        ACTIVE.unlink(missing_ok=True)
    name = a['name'] if running else name
    if not name or not NAME.match(name):
        return dict(state='idle')
    root = OUT / name
    job, state = _read(root / 'launcher-job.json'), _read(root / 'launcher-state.json') or {}
    if not job:
        return dict(state='idle')
    done = failed = begun = 0
    done_times = []
    for cell in job['cells']:
        d = cell_dir(name, *cell)
        if (d / 'run.json').exists():
            done += 1
            t = (d / 'run.json').stat().st_mtime
            if t >= job['started']:
                done_times.append(t)
        elif (d / 'failed.json').exists():
            failed += 1
        elif (d / 'cell.log').exists() and (d / 'cell.log').stat().st_mtime >= job['started']:
            begun += 1
    total = len(job['cells'])
    out = dict(name=name, total=total, done=done, failed=failed, running=begun if running else 0,
               elapsed_s=(state.get('ended') or time.time()) - job['started'], choices=job.get('choices'),
               folder=str(root), csv=(root / 'cells.csv').exists())
    if running:
        out['state'] = 'collecting' if state.get('phase') == 'collect' else 'running'
        left = total - done - failed
        if len(done_times) >= 2 and left:      # this sweep's own pace
            pace = (time.time() - job['started']) / len(done_times)
            out['left_s'] = left * pace
        elif left:
            out['left_s'] = max(0., job['hours'] * 3600. * left / max(1, total - job.get('already_done', 0)))
    elif state.get('stopped'):
        out['state'] = 'stopped'
    elif state.get('phase') == 'done':
        ok = done == total and state.get('collect_code') == 0
        out['state'] = 'done' if ok else 'problems'
        if not ok:
            out['problem'] = (state.get('error') or (f'{_n(failed, "run")} failed' if failed else None)
                              or (f'{total - done} runs did not finish' if done < total else None)
                              or 'cells.csv could not be written') + '. See launcher-sweep.log in the results folder.'
    else:                                       # a job file but no driver and no end: it was cut off
        out['state'] = 'stopped'
    return out


def open_folder(name):
    if not name or not NAME.match(name) or not (OUT / name).is_dir():
        return False, 'That results folder does not exist yet.'
    path = str(OUT / name)
    if os.name == 'nt':
        os.startfile(path)      # noqa: S606 (a folder of our own, in Explorer)
    else:
        opener = shutil.which('xdg-open') or shutil.which('open')
        if not opener:
            return False, path
        subprocess.Popen([opener, path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return True, path


# ------------------------------------------------------------------------------------------------ the window

def browser_exe():
    """Edge or Chrome, whichever is installed: both open a page as a plain window with --app."""
    roots = [os.environ.get(k) for k in ('PROGRAMFILES(X86)', 'PROGRAMFILES', 'LOCALAPPDATA')]
    for root in filter(None, roots):
        for tail in (r'Microsoft\Edge\Application\msedge.exe', r'Google\Chrome\Application\chrome.exe'):
            if (Path(root) / tail).exists():
                return str(Path(root) / tail)
    for name in ('msedge', 'google-chrome', 'chromium', 'chromium-browser'):
        if shutil.which(name):
            return shutil.which(name)
    return None


def open_window(url):
    """The launcher window; returns its process, or None when only an ordinary browser tab could be opened."""
    exe = browser_exe()
    if exe is None:
        webbrowser.open(url)
        return None
    profile = Path(tempfile.gettempdir()) / 'hivemind-sweep-launcher'    # own profile: the window is its own process
    return subprocess.Popen([exe, f'--app={url}', f'--window-size={WINDOW[0]},{WINDOW[1]}',
                             f'--user-data-dir={profile}', '--no-first-run', '--no-default-browser-check'])


class Handler(http.server.SimpleHTTPRequestHandler):
    last_seen = time.time()

    def log_message(self, *a):
        pass

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def _json(self, data, code=200):
        body = json.dumps(data).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _local(self):
        """Only this launcher's own page may give orders: no other site open in a browser on this computer."""
        host = f'127.0.0.1:{self.server.server_address[1]}'
        origin = self.headers.get('Origin')
        return self.headers.get('Host') == host and origin in (None, f'http://{host}')

    def do_GET(self):
        Handler.last_seen = time.time()
        if self.path.startswith('/api/status'):
            if not self._local():
                return self._json(dict(error='forbidden'), 403)
            name = self.path.partition('?name=')[2] or None
            return self._json(status(name))
        if self.path.split('?')[0] not in ('/', '/index.html'):
            return self.send_error(404)
        self.path = '/index.html'
        return super().do_GET()

    def do_POST(self):
        if not self._local() or 'json' not in (self.headers.get('Content-Type') or ''):
            return self._json(dict(error='forbidden'), 403)
        try:
            body = json.loads(self.rfile.read(min(int(self.headers.get('Content-Length') or 0), 100_000)) or b'{}')
        except ValueError:
            return self._json(dict(error='bad request'), 400)
        try:
            if self.path == '/api/plan':
                p = plan(body)
                p.pop('cells', None)
                return self._json(p)
            if self.path == '/api/start':
                ok, what = start(body)
                return self._json(dict(ok=ok, message=None if ok else what))
            if self.path == '/api/stop':
                ok, msg = stop()
                return self._json(dict(ok=ok, message=msg))
            if self.path == '/api/open':
                ok, msg = open_folder(body.get('name'))
                return self._json(dict(ok=ok, message=msg))
        except Exception as e:      # shown on the page instead of a dead button
            return self._json(dict(ok=False, message=f'{type(e).__name__}: {e}'), 500)
        return self._json(dict(error='not found'), 404)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--port', type=int, default=0, help='0 = any free port')
    p.add_argument('--no-window', action='store_true', help='serve the page only')
    p.add_argument('--drive', metavar='JOB', help='(internal) run the sweep of a launcher-job.json')
    a = p.parse_args(argv)
    if a.drive:
        return drive(a.drive)
    server = http.server.ThreadingHTTPServer(('127.0.0.1', a.port), functools.partial(Handler, directory=str(HERE)))
    url = f'http://127.0.0.1:{server.server_address[1]}/'
    if sys.stdout:
        print(f'Hivemind sweep launcher: {url}', flush=True)
    open_window(url) if not a.no_window else None
    try:
        if a.no_window:
            server.serve_forever()
        else:   # The open page asks for the status every few seconds. When it has been silent for a while the
            #     window is closed, and the launcher ends; a running sweep carries on in its own process.
            threading.Thread(target=server.serve_forever, daemon=True).start()
            while time.time() - Handler.last_seen < IDLE_EXIT_S:
                time.sleep(2)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())

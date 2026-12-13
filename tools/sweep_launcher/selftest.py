"""Self-test of the sweep launcher on this computer: a tiny REAL sweep through the launcher's own server.

    python tools/sweep_launcher/selftest.py            # about 5 minutes, 3 processes
    python tools/sweep_launcher/selftest.py --window   # also open the window for a look (close it by hand)

Starts the server, starts a sweep (600 cars, 5 simulated minutes, 1 seed: human, av-off, av-hive), stops it and
checks that nothing is left running, starts it again under the same name and waits for cells.csv. Prints PASS or
FAIL. Its results folder, outputs/sumo-sweep/launcher-selftest, is removed first and left behind for a look."""
import json
import os
import shutil
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import launcher as L    # noqa: E402

TAG = 'launcher-selftest'
CHOICES = dict(name=TAG, cars=[600], shares=[80], seeds=1, minutes=5, warmup=120, jobs=3, drivers='baseline-v4',
               hivemind=True, follow=True, reroute=True, chain=False, outage=False, outage_pct=10, alone=False)


def left_running():
    """Processes of this sweep still alive (their command lines name the tag)."""
    if os.name == 'nt':
        ps = ("Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*%s*' -and "
              "$_.Name -ne 'powershell.exe' } | ForEach-Object { $_.ProcessId }" % TAG)
        out = subprocess.run(['powershell', '-NoProfile', '-Command', ps], capture_output=True, text=True).stdout
    else:
        out = subprocess.run(['pgrep', '-f', f'sumo_sweep.py.*{TAG}|--drive.*{TAG}'], capture_output=True, text=True).stdout
    return [int(x) for x in out.split() if x.isdigit() and int(x) != os.getpid()]


def main():
    if L._read(L.ACTIVE) and L.alive(L._read(L.ACTIVE).get('pid')):
        print('FAIL: another launcher sweep is running; not touching it.')
        return 1
    shutil.rmtree(L.OUT / TAG, ignore_errors=True)
    server = subprocess.Popen([sys.executable, str(HERE / 'launcher.py'), '--port', '0']
                              + ([] if '--window' in sys.argv else ['--no-window']), stdout=subprocess.PIPE, text=True)
    url = server.stdout.readline().split()[-1].rstrip('/')
    problems = []

    def api(path, body=None):
        r = urllib.request.Request(url + path, data=None if body is None else json.dumps(body).encode(),
                                   headers={'Content-Type': 'application/json'})
        return json.load(urllib.request.urlopen(r, timeout=30))

    def check(ok, what):
        print(('ok   ' if ok else 'FAIL ') + what, flush=True)
        if not ok:
            problems.append(what)

    try:
        p = api('/api/plan', CHOICES)
        check(p['ok'] and p['arms'] == ['human', 'av-off', 'av-hive'], f"plan: {p.get('estimate')}, arms {p['arms']}")
        check(api('/api/start', CHOICES)['ok'], 'start')
        time.sleep(25)
        s = api('/api/status')
        check(s['state'] == 'running' and s['running'] >= 1, f"running after 25 s: {s['running']} runs begun")
        check(not api('/api/start', dict(CHOICES, name='other'))['ok'], 'a second sweep is refused while one runs')
        check(api('/api/stop', {})['ok'], 'stop')
        time.sleep(5)
        left = left_running()
        check(not left, f'nothing left running after stop (found {left})')
        check(api('/api/status?name=' + TAG)['state'] == 'stopped', 'state is stopped')
        check(api('/api/start', CHOICES)['ok'], 'start again under the same name')
        t = time.time()
        while time.time() - t < 1200:
            time.sleep(5)
            s = api('/api/status?name=' + TAG)
            if s['state'] not in ('running', 'collecting'):
                break
        check(s['state'] == 'done' and s['done'] == s['total'] == 3, f"finished: {s['state']}, {s['done']} of "
              f"{s['total']} runs, {s['failed']} failed, {time.time() - t:.0f} s {s.get('problem') or ''}")
        check((L.OUT / TAG / 'cells.csv').exists(), 'cells.csv written')
        check(not left_running(), 'nothing left running at the end')
    finally:
        if '--window' in sys.argv:
            print('The window stays open: have a look, then close it.')
        else:
            server.terminate()
    print('PASS' if not problems else f'FAIL: {len(problems)} problem(s)')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())

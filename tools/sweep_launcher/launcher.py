"""Hivemind sweep launcher: a small desktop window for experiments/sumo_sweep.py.

Serves index.html on this computer only (127.0.0.1) and opens it as a stand-alone window (Microsoft Edge or
Chrome in app mode, so there is no address bar or tabs). Python standard library only.

PREVIEW: the window is the approved look (mockup v4). Start sweep does not run anything yet.

    python tools/sweep_launcher/launcher.py            # open the window
    python tools/sweep_launcher/launcher.py --no-window --port 8765   # serve only (tests, screenshots)
"""
import argparse
import functools
import http.server
import os
import shutil
import subprocess
import sys
import tempfile
import webbrowser
from pathlib import Path

HERE = Path(__file__).resolve().parent
WINDOW = (760, 980)     # the page is 680 px wide plus its margins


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


class Quiet(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--port', type=int, default=0, help='0 = any free port')
    p.add_argument('--no-window', action='store_true', help='serve the page only')
    a = p.parse_args(argv)
    server = http.server.ThreadingHTTPServer(('127.0.0.1', a.port), functools.partial(Quiet, directory=str(HERE)))
    url = f'http://127.0.0.1:{server.server_address[1]}/index.html'
    print(f'Hivemind sweep launcher: {url}', flush=True)
    window = None if a.no_window else open_window(url)
    try:
        if window is None:
            server.serve_forever()
        else:                       # closing the window ends the launcher
            import threading
            threading.Thread(target=server.serve_forever, daemon=True).start()
            window.wait()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())

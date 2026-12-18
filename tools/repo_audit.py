"""Repository audit: the tree holds what the current release needs, and every reference in it resolves.

    python tools/repo_audit.py              # every check; exit code 1 on any problem
    python tools/repo_audit.py --why PATH   # the chain of references that keeps PATH in the tree
    python tools/repo_audit.py --orphans    # only the files nothing references

What it checks, over the files Git tracks:

1. **Nothing unreferenced.** Every file is reached from an entry point (ENTRY below: the sweep, the launcher, the
   live 3D view, the tests, the release guides and the project's standing files) through Python imports, paths
   named in code, links and paths in Markdown, paths in .cmd/.bat/.ps1/.html/.usda files and `-r` lines in
   requirements files. A file nothing reaches fails the check: delete it, or reference it from what uses it.
2. **No dangling imports.** Every import of a module of this repository, in every Python file, resolves to a file,
   and every name taken with `from module import name` exists in that module. `module:Class` strings (how
   experiments/sumo_sweep.py names an arm's layers) resolve too. Every Python file compiles.
3. **No dangling paths.** A path into the repository named in release code (RELEASE_CODE) or in a .cmd, .bat,
   .ps1 or .html file exists; a relative link in a kept Markdown file resolves; a path or `module:Class` written
   in a how-to (HOWTO_DOCS) exists. Paths under generated folders (outputs/, logs/, ...) are not checked.
4. **Removed paths stay removed.** No tracked file sits at or under a path listed in tools/removed-paths.txt (the
   cleanup of December 15, 2026; the tree before it is commit PRE_CLEANUP, branch archive/pre-cleanup-main).

Code that the release imports but does not otherwise run (LEGACY: the older environment and rule-driver modules
the LA sandbox is still built on) is checked for imports only; its own data paths belong to experiments that are
not part of the release and are not checked.
"""
from __future__ import annotations

import argparse
import ast
import fnmatch
import re
import subprocess
import sys
from collections import deque
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[1]
PRE_CLEANUP = '17ea4e4'        # main before the cleanup (release v7); branch archive/pre-cleanup-main

# Entry points: what a person runs or reads. Globs over tracked paths.
ENTRY = [
    # the sweep and its launcher
    'experiments/sumo_sweep.py', 'sweep-launcher.cmd', 'tools/sweep_launcher/*',
    # the live 3D view (Isaac Sim side and traffic side) and its helpers
    'scripts/live_isaac_viewer.py', 'experiments/live_traffic_server.py', 'scripts/live_window.py',
    'scripts/prepare_traffic_models.py', 'scripts/record_live_frames.py',
    # the 3D view launcher (a separate window; starts scripts/live_isaac_viewer.py)
    'view-launcher.cmd', 'tools/view_launcher/*',
    # side tools the release guides document
    'experiments/shared_brake_test.py', 'experiments/early_lanes_run.py', 'experiments/goal_legs_report.py',
    # tests and checks
    'tests/*.py', 'tools/repo_audit.py', 'tools/removed-paths.txt', 'pytest.ini', '.github/workflows/*.yml',
    '.github/pull_request_template.md',
    # documentation a person starts from
    'README.md', 'documentation/CHANGELOG.md', 'documentation/release-v*.md', 'documentation/handoff.md',
    # standing project files (agent rules and what they name, install, Git settings, local config template)
    'AGENTS.md', 'CLAUDE.md', 'TRAINING_COORDINATION.md', 'documentation/workflow.md',
    'documentation/engineering-guide.md',
    'documentation/engineering-guide.sync.json', 'documentation/learning-guide-sync.md',
    'documentation/shared-training-plan.md', 'scripts/sync_engineering_guide.py', 'usd/SCENE_STRUCTURE.md',
    'requirements*.txt', '.gitignore', '.gitattributes', 'hivemind.example.json',
    # the LA road model is one package (geometry, lane graph, textures, licence and provenance)
    'highway_usd/la_10_110/*',
    # its textured city copy for the live 3D view (--road-model city): same roads and lanes, more scenery
    'highway_usd/la_10_110_city/*',
]
# The release's own code: its paths are checked, and the documents its comments cite are kept.
RELEASE_CODE = [
    'experiments/sumo_sweep.py', 'experiments/share_sweep.py', 'experiments/goal_legs_run.py',
    'experiments/goal_legs_report.py', 'experiments/early_lanes_run.py', 'experiments/live_traffic_server.py',
    'experiments/shared_brake_test.py', 'experiments/__init__.py',
    'traffic/__init__.py', 'traffic/sumo_chain.py', 'traffic/sumo_follow.py', 'traffic/sumo_hive.py',
    'traffic/sumo_link.py', 'traffic/sumo_queue.py', 'traffic/sumo_reroute.py', 'traffic/sumo_room.py',
    'traffic/sumo_zipper.py', 'traffic/sumo_lanes.py', 'traffic/lane_plan.py', 'traffic/la_sandbox.py',
    'traffic/la_live.py', 'traffic/la_loop_network.py', 'traffic/goal_legs.py', 'traffic/car_ledger.py',
    'traffic/driver_traits.py', 'traffic/bottleneck_flow.py', 'traffic/window_burden.py', 'traffic/hive_links.py',
    'traffic/live_sumo_hive.py', 'traffic/fast_crossing.py', 'traffic/sweep_safety.py', 'traffic/quiet_mode.py',
    'traffic/intent_coop.py',
    'scripts/live_isaac_viewer.py', 'scripts/live_window.py', 'scripts/free_camera.py',
    'scripts/prepare_traffic_models.py', 'scripts/record_live_frames.py', 'scripts/sync_engineering_guide.py',
    'scripts/build_share_replay.py', 'experiments/record_share_runs.py', 'experiments/view_fidelity_probe.py',
    'experiments/view_fidelity_lanes.py',
    'tools/*', 'tests/*',
]
# How-tos: every path and module:Class they name must exist.
HOWTO_DOCS = ['README.md', 'documentation/handoff.md', 'documentation/release-v*.md',
              # the notes the release guides send a person to for running something
              'documentation/live-sumo-hive-v01.md', 'documentation/sumo-sweep-v01.md',
              'documentation/shared-brake-test-v01.md', 'documentation/tight-following-v4.md',
              'documentation/early-lane-planning-sumo-v01.md', 'documentation/posted-limits-v01.md']
# Copies written from another source, never edited by hand: their links are not checked. The engineering guide is
# mirrored from Google Docs (documentation/learning-guide-sync.md); the shared plan is published from the
# coordination master outside the repository (TRAINING_COORDINATION.md).
GENERATED = ['documentation/engineering-guide.md', 'documentation/shared-training-plan.md']
# Folders a run writes, or local files never committed: paths into them are not checked.
UNTRACKED = ('outputs/', 'logs/', 'vehicles/', 'runtimes/', 'results/', '.venv', 'hivemind.local.json',
             '.pytest_cache/')
REMOVED_LIST = 'tools/removed-paths.txt'
# The audit and its test name missing paths on purpose: only their imports are followed and checked.
SELF = ('tools/repo_audit.py', 'tests/test_repo_audit.py')
# Known stale references left in place on purpose, as (file, missing path): reported as notes, not failures.
KNOWN_STALE = set()

EXT = r'(?:py|md|json|jsonl|usda|usdc|usd|xml|cmd|bat|ps1|html|txt|png|jpg|kit|sumocfg|csv|yml|yaml|toml|ini|mp4|npz|pt)'
SPEC = re.compile(r'^[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)+(?::[A-Za-z_]\w*)?$')
SPEC_IN_TEXT = re.compile(r'(?<![\w./-])((?:traffic|experiments|scripts|tools)(?:\.[A-Za-z_]\w*)+):([A-Za-z_]\w*)')
MDLINK = re.compile(r'!?\[[^\]]*\]\(([^)\s]+)(?:\s+"[^"]*")?\)')
BINARY = ('.png', '.jpg', '.jpeg', '.usdc', '.mp4', '.npz', '.pt', '.gif', '.ico', '.gz', '.zip')


class Repo:
    def __init__(self, root=ROOT):
        self.root = root
        out = subprocess.run(['git', 'ls-files', '-z'], cwd=root, capture_output=True, check=True).stdout
        self.files = sorted(f for f in out.decode('utf-8').split('\0') if f and (root / f).exists())
        self.fileset = set(self.files)
        self.dirs = set()
        for f in self.files:
            p = PurePosixPath(f).parent
            while str(p) != '.':
                self.dirs.add(str(p))
                p = p.parent
        self.tops = sorted({f.split('/')[0] for f in self.files if '/' in f}, key=len, reverse=True)
        self.packages = {d for d in self.tops if f'{d}/__init__.py' in self.fileset} | \
            {d for d in ('scripts', 'experiments', 'tools', 'tests') if d in self.tops}
        top = '|'.join(re.escape(t) for t in self.tops)
        # a path into a tracked top folder: ends in a known extension, or in / for a folder
        self.token = re.compile(r'(?<![\w./-])(?:\.{1,2}/)*(?:' + top + r')/(?:[A-Za-z0-9_.\-]+/)*'
                                r'(?:[A-Za-z0-9_\-.]*[A-Za-z0-9_\-]\.' + EXT + r'(?![\w-])|)')
        self.removed_names = set()
        self._text = {}

    # ---------------------------------------------------------------------------------------------- helpers
    def text(self, f):
        if f not in self._text:
            try:
                self._text[f] = (self.root / f).read_text(encoding='utf-8', errors='replace')
            except OSError:
                self._text[f] = ''
        return self._text[f]

    def norm(self, p, here=''):
        p = p.replace('\\', '/').strip()
        p = re.sub(r'^(?:%~dp0|\$PSScriptRoot/?)', '', p)
        parts = [] if not here else here.split('/')
        if not p.startswith(('./', '../')):
            parts = []
        for s in p.split('/'):
            if s in ('', '.'):
                continue
            if s == '..':
                if parts:
                    parts.pop()
                continue
            parts.append(s)
        return '/'.join(parts)

    def resolve(self, p, here=''):
        """A tracked file or folder `p` names: from the folder of the file naming it, then from the root."""
        for cand in (self.norm(p, here) if here else None, self.norm(p)):
            if cand and (cand in self.fileset or cand in self.dirs):
                return cand
        cand = self.norm(here + '/' + p) if here else None
        if cand and (cand in self.fileset or cand in self.dirs):
            return cand
        return None

    def checked_path(self, p):
        """Whether a path is one this audit holds to existing: into a tracked top folder, not a generated one."""
        n = self.norm(p)
        return bool(n) and not re.search(r'\s', p.strip()) and n.split('/')[0] in self.tops and '/' in n and not n.startswith(UNTRACKED) \
            and not any(c in n for c in '*?<>{}$%')

    def module_files(self, name, bases):
        out = []
        parts = name.split('.')
        for b in bases:
            stem = '/'.join(([b] if b else []) + parts)
            for c in (stem + '.py', stem + '/__init__.py'):
                if c in self.fileset:
                    out.append(c)
                    for i in range(1, len(parts)):
                        init = '/'.join(([b] if b else []) + parts[:i]) + '/__init__.py'
                        if init in self.fileset:
                            out.append(init)
                    return out
        return out

    def bindings(self, f):
        """Top-level names a module defines, or None when it can't be told (star import, __getattr__)."""
        try:
            tree = ast.parse(self.text(f))
        except SyntaxError:
            return None
        names = set()
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                names.add(node.name)
                if node.name == '__getattr__':
                    return None
            elif isinstance(node, ast.Import):
                names.update(a.asname or a.name.split('.')[0] for a in node.names)
            elif isinstance(node, ast.ImportFrom):
                if any(a.name == '*' for a in node.names):
                    return None
                names.update(a.asname or a.name for a in node.names)
            elif isinstance(node, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
                for t in node.targets if isinstance(node, ast.Assign) else [node.target]:
                    for n in ast.walk(t):
                        if isinstance(n, ast.Name):
                            names.add(n.id)
            elif isinstance(node, (ast.For, ast.With)):
                for n in ast.walk(node.target if isinstance(node, ast.For) else node):
                    if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store):
                        names.add(n.id)
            elif isinstance(node, ast.NamedExpr):
                names.add(node.target.id)
            elif isinstance(node, ast.ExceptHandler) and node.name:
                names.add(node.name)
        return names

    # ---------------------------------------------------------------------------------------------- references
    def python_refs(self, f):
        """(imports, code paths, cited paths, problems) of a Python file."""
        src = self.text(f)
        problems = []
        try:
            tree = ast.parse(src)
            compile(src, f, 'exec', dont_inherit=True)
        except SyntaxError as e:
            return set(), set(), set(), [f'{f}:{e.lineno}: does not compile: {e.msg}'], []
        here = str(PurePosixPath(f).parent)
        here = '' if here == '.' else here
        bases = ['', here]
        imports, paths, cited = set(), set(), set()
        unresolved_paths = []

        def want_module(name, line, level_bases, required):
            found = self.module_files(name, level_bases)
            if found:
                imports.update(found)
            elif any('/'.join(([b] if b else []) + name.split('.')) in self.dirs for b in level_bases):
                pass                                    # a folder without __init__.py (scripts/, tools/): namespace
            elif required:
                problems.append(f'{f}:{line}: imports {name}, which is not in the repository')
            return found

        in_fstring = {id(c) for j in ast.walk(tree) if isinstance(j, ast.JoinedStr) for c in ast.walk(j)}
        for node in ast.walk(tree):
            if id(node) in in_fstring:
                continue
            if isinstance(node, ast.Import):
                for a in node.names:
                    top = a.name.split('.')[0]
                    want_module(a.name, node.lineno, bases,
                                top in self.packages or top in self.removed_names)
            elif isinstance(node, ast.ImportFrom):
                if node.level:
                    pkg = PurePosixPath(f).parent
                    for _ in range(node.level - 1):
                        pkg = pkg.parent
                    base = '.'.join([p for p in pkg.parts if p != '.'] + ([node.module] if node.module else []))
                    lb, required = [''], True
                else:
                    base, lb = node.module or '', bases
                    top = base.split('.')[0]
                    required = top in self.packages or top in self.removed_names
                found = want_module(base, node.lineno, lb, required) if base else []
                for a in node.names:
                    sub = self.module_files(f'{base}.{a.name}' if base else a.name, lb)
                    if sub:
                        imports.update(sub)
                    elif found and a.name != '*':
                        names = self.bindings(found[0])
                        if names is not None and a.name not in names:
                            problems.append(f'{f}:{node.lineno}: imports {a.name} from {base}, which does not '
                                            f'define it')
            elif isinstance(node, ast.Constant) and isinstance(node.value, str):
                s = node.value
                if len(s) < 400:
                    for piece in s.split('+'):
                        piece = piece.strip()
                        if SPEC.match(piece) and piece.split('.')[0] in self.packages:
                            mod, _, cls = piece.partition(':')
                            found = self.module_files(mod, [''])
                            if found:
                                imports.update(found)
                                names = self.bindings(found[0]) if cls else None
                                if cls and names is not None and cls not in names:
                                    problems.append(f'{f}:{node.lineno}: names {piece}, but {mod} has no {cls}')
                            elif ':' in piece:
                                problems.append(f'{f}:{node.lineno}: names {piece}, which is not in the repository')
                    if '\n' not in s:
                        r = self.resolve(s, here)
                        if r:
                            paths.add(r)
                        elif self.checked_path(s):
                            unresolved_paths.append((node.lineno, s))
                for m in self.token.finditer(s):
                    r = self.resolve(m.group(0).rstrip('/'), here)
                    if r:
                        cited.add(r)
                    elif not m.group(0).endswith('/') and self.checked_path(m.group(0)):
                        unresolved_paths.append((node.lineno, m.group(0)))
            elif isinstance(node, (ast.BinOp, ast.Call)):
                parts = []
                if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div):
                    def flat(n):
                        if isinstance(n, ast.BinOp) and isinstance(n.op, ast.Div):
                            flat(n.left)
                            flat(n.right)
                        else:
                            parts.append(n.value if isinstance(n, ast.Constant) and isinstance(n.value, str) else None)
                    flat(node)
                elif isinstance(node, ast.Call):
                    parts = [a.value if isinstance(a, ast.Constant) and isinstance(a.value, str) else None
                             for a in node.args]
                run = []
                for c in parts + [None]:
                    if c is None:
                        if len(run) > 1:
                            joined = '/'.join(run)
                            r = self.resolve(joined, here)
                            if r:
                                paths.add(r)
                            elif self.checked_path(joined):
                                unresolved_paths.append((node.lineno, joined))
                        run = []
                    else:
                        run.append(c)
        for m in self.token.finditer(src):          # comments cite documents
            r = self.resolve(m.group(0).rstrip('/'), here)
            if r:
                cited.add(r)
        return imports, paths, cited, problems, unresolved_paths

    def text_refs(self, f):
        """(paths, problems) a non-Python text file names."""
        src = self.text(f)
        here = str(PurePosixPath(f).parent)
        here = '' if here == '.' else here
        refs, problems = set(), []
        howto = any(fnmatch.fnmatch(f, p) for p in HOWTO_DOCS)
        generated = any(fnmatch.fnmatch(f, p) for p in GENERATED)
        script = f.endswith(('.cmd', '.bat', '.ps1', '.html'))
        if f.endswith('.md'):
            for m in MDLINK.finditer(src):
                target = m.group(1).split('#')[0].split('?')[0]
                if not target or re.match(r'^[a-z]+:', target):
                    continue
                r = self.resolve(target.replace('%20', ' '), here)
                if r:
                    refs.add(r)
                elif not generated and not self.norm(target, here).startswith(UNTRACKED):
                    problems.append(f'{f}: links to {target}, which is not in the repository')
        if f.endswith('.usda'):
            for m in re.finditer(r'@([^@\s]+)@', src):
                r = self.resolve(m.group(1), here)
                if r:
                    refs.add(r)
        if f.endswith('.html'):
            for m in re.finditer(r'''(?:src|href)=["']([^"'#?]+)["']''', src):
                r = self.resolve(m.group(1).lstrip('/'), here)
                if r:
                    refs.add(r)
        if f.startswith('requirements') or f.endswith('.txt'):
            for m in re.finditer(r'^-r\s+(\S+)', src, re.M):
                r = self.resolve(m.group(1), here)
                refs.add(r) if r else problems.append(f'{f}: -r {m.group(1)}, which is not in the repository')
        if f == '.gitattributes':
            for line in src.splitlines():
                pat = line.split('#')[0].split()
                if not pat:
                    continue
                if not any(fnmatch.fnmatch(x, pat[0].replace('**', '*')) for x in self.files):
                    problems.append(f'.gitattributes: rule {pat[0]} matches no file')
            return refs, problems
        for m in self.token.finditer(src):
            tok = m.group(0).rstrip('/')
            r = self.resolve(tok, here)
            if r:
                refs.add(r)
            elif (howto or script) and not generated and not m.group(0).endswith('/') and self.checked_path(tok):
                problems.append(f'{f}: names {tok}, which is not in the repository')
        if script:        # %~dp0tools\... and the like: a token with a backslash
            for m in re.finditer(r'[%~\w.\\/ -]+\\[\w. \\-]+\.(?:bat|cmd|py|ps1|html)', src):
                tok = m.group(0).strip().strip('"')
                tok = re.sub(r'^.*%~dp0', '', tok)
                r = self.resolve(tok, here)
                if r:
                    refs.add(r)
                else:
                    problems.append(f'{f}: names {tok}, which is not in the repository')
        if howto:
            for m in SPEC_IN_TEXT.finditer(src):
                mod, cls = m.group(1), m.group(2)
                found = self.module_files(mod, [''])
                if not found:
                    problems.append(f'{f}: names {mod}:{cls}, which is not in the repository')
                else:
                    refs.update(found)
                    names = self.bindings(found[0])
                    if names is not None and cls not in names:
                        problems.append(f'{f}: names {mod}:{cls}, but {mod} has no {cls}')
        return refs, problems

    # ---------------------------------------------------------------------------------------------- the audit
    def run(self):
        removed = [line.strip() for line in self.text(REMOVED_LIST).splitlines()
                   if line.strip() and not line.startswith('#')]
        for r in removed:
            if r.endswith('.py'):
                self.removed_names.add(PurePosixPath(r).stem)
            top = r.split('/')[0]
            if '/' in r and top not in self.tops and top.isidentifier():
                self.removed_names.add(top)             # a removed package, e.g. hivemind/
        problems = []
        for r in removed:
            back = [f for f in self.files if f == r.rstrip('/') or f.startswith(r if r.endswith('/') else r + '/')]
            problems += [f'{f}: was removed in the cleanup ({REMOVED_LIST}) and is back' for f in back]
        why = {}
        queue = deque()
        for pat in ENTRY:
            hits = [f for f in self.files if fnmatch.fnmatch(f, pat)]
            for f in hits:
                if f not in why:
                    why[f] = None
                    queue.append(f)
        while queue:
            f = queue.popleft()
            if f.endswith('.py'):
                imports, paths, cited, probs, unresolved = self.python_refs(f)
                release = any(fnmatch.fnmatch(f, p) for p in RELEASE_CODE) and f not in SELF
                problems += probs
                targets = set(imports) | (set() if f in SELF else set(paths))
                if release:
                    targets |= cited
                    problems += [f'{f}:{line}: names {p}, which is not in the repository' for line, p in unresolved]
            elif f.endswith(BINARY) or any(fnmatch.fnmatch(f, p) for p in GENERATED):
                targets = set()
            else:
                targets, probs = self.text_refs(f)
                problems += probs
            for t in sorted(targets):
                for x in ([t] if t in self.fileset else [y for y in self.files if y.startswith(t + '/')]
                          if t.count('/') >= 2 else []):
                    if x not in why:
                        why[x] = f
                        queue.append(x)
        orphans = [f for f in self.files if f not in why]
        problems += [f'{f}: nothing in the release references it' for f in orphans]
        return why, orphans, problems


def audit(repo=None):
    """(repo, why, orphans, problems, notes): run every check; known stale references become notes."""
    repo = repo or Repo()
    why, orphans, problems = repo.run()
    known = [p for p in problems if any(p.startswith(f + ':') and path in p for f, path in KNOWN_STALE)]
    problems = [p for p in problems if p not in known]
    notes = [f'note: KNOWN_STALE entry ({f}, {path}) is no longer needed and can be deleted'
             for f, path in sorted(KNOWN_STALE) if not any(p.startswith(f + ':') and path in p for p in known)]
    notes += [f'note (known, allowed): {p}' for p in known]
    return repo, why, orphans, problems, notes


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--why', metavar='PATH', help='print the chain of references that keeps PATH')
    ap.add_argument('--orphans', action='store_true', help='print only the files nothing references')
    a = ap.parse_args(argv)
    repo, why, orphans, problems, notes = audit()
    if a.why:
        f = a.why.replace('\\', '/')
        if f not in why:
            print(f'{f}: not kept (nothing references it, or it is not tracked)')
            return 1
        chain = []
        while f:
            chain.append(f)
            f = why[f]
        print('\n  <- '.join(chain) + '   (entry point)')
        return 0
    if a.orphans:
        print('\n'.join(orphans))
        return 0
    for p in notes + problems:
        print(p)
    print(f'{len(repo.files)} files, {len(why)} reached from the entry points, {len(problems)} problems')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())

@echo off
rem Double-click to open the Hivemind 3D view launcher window (starts the live Isaac Sim view).
setlocal
set "PY=%~dp0..\..\.venv-traffic\Scripts\pythonw.exe"
rem in a git worktree under outputs\worktrees\<name>, the environment is in the main folder
if not exist "%PY%" set "PY=%~dp0..\..\..\..\..\.venv-traffic\Scripts\pythonw.exe"
if not exist "%PY%" set "PY="
if not defined PY for %%P in (pythonw.exe) do set "PY=%%~$PATH:P"
if not defined PY (
  echo Python was not found. Install Python 3 or create the .venv-traffic environment in the project folder, then try again.
  pause
  exit /b 1
)
start "" "%PY%" "%~dp0launcher.py"

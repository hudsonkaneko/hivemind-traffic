@echo off
rem Double-click to open the Hivemind sweep launcher window.
cd /d "%~dp0"
set "PY=%~dp0..\..\.venv-traffic\Scripts\pythonw.exe"
if exist "%PY%" (start "" "%PY%" launcher.py) else (start "" pythonw launcher.py)

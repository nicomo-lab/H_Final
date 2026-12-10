@echo off
setlocal
rem Usage: "Fetch Lane Run.cmd" [lane_run|lane_diag] [PID [PID [PID]]|all|every] [--images | --frames A-B]
rem Default: trace.csv + state.json only. --images: every frame image. --frames 180-220: only those frames.
rem tools\python_deps holds paramiko built for Python 3.12. Set LANE_PYTHON to override.
if not defined LANE_PYTHON if exist "%LOCALAPPDATA%\Python\pythoncore-3.12-64\python.exe" set "LANE_PYTHON=%LOCALAPPDATA%\Python\pythoncore-3.12-64\python.exe"
if not defined LANE_PYTHON (
    py -3.12 "%~dp0tools\fetch_run.py" %*
) else (
    "%LANE_PYTHON%" "%~dp0tools\fetch_run.py" %*
)
pause

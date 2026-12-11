@echo off
setlocal
rem Usage: "Find Pi.cmd" [IP]   finds the Raspberry Pi on this PC's networks (e.g. phone hotspot)
rem tools\python_deps holds paramiko built for Python 3.12. Set LANE_PYTHON to override.
if not defined LANE_PYTHON if exist "%LOCALAPPDATA%\Python\pythoncore-3.12-64\python.exe" set "LANE_PYTHON=%LOCALAPPDATA%\Python\pythoncore-3.12-64\python.exe"
if not defined LANE_PYTHON (
    py -3.12 "%~dp0tools\find_pi.py" %*
) else (
    "%LANE_PYTHON%" "%~dp0tools\find_pi.py" %*
)
pause

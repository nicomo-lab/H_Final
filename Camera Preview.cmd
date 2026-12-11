@echo off
setlocal
rem tools\python_deps holds paramiko/Pillow built for Python 3.12. Set LANE_PYTHON to override.
rem Python 3.12 brings its own Tcl/Tk 8.6.15; tools\tcl (8.6.12) belonged to the old runtime.
if not defined LANE_PYTHON if exist "%LOCALAPPDATA%\Python\pythoncore-3.12-64\python.exe" set "LANE_PYTHON=%LOCALAPPDATA%\Python\pythoncore-3.12-64\python.exe"
if not defined LANE_PYTHON (
    py -3.12 "%~dp0tools\camera_viewer.py"
) else (
    "%LANE_PYTHON%" "%~dp0tools\camera_viewer.py"
)
pause

@echo off
setlocal
rem Usage: "Pi Wi-Fi Setup.cmd" [DRIVE]   writes wpa_supplicant.conf (hotspot name/password) to the Pi SD card
rem tools\python_deps holds paramiko built for Python 3.12. Set LANE_PYTHON to override.
if not defined LANE_PYTHON if exist "%LOCALAPPDATA%\Python\pythoncore-3.12-64\python.exe" set "LANE_PYTHON=%LOCALAPPDATA%\Python\pythoncore-3.12-64\python.exe"
if not defined LANE_PYTHON (
    py -3.12 "%~dp0tools\make_wifi_conf.py" %*
) else (
    "%LANE_PYTHON%" "%~dp0tools\make_wifi_conf.py" %*
)
pause

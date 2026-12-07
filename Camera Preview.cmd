@echo off
setlocal
set "TCL_LIBRARY=%~dp0tools\tcl\tcl8.6"
set "TK_LIBRARY=%~dp0tools\tcl\tk8.6"
"C:/Program Files/WindowsApps/OpenAI.CodexPrimaryRuntime.v26-1123-915-0_26.1123.915.0_x64__3k8sg7r9htsxt/dependencies/python/python.exe" "%~dp0tools\camera_viewer.py"
pause
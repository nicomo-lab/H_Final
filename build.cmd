@echo off
setlocal
call C:\Users\user\qnx800_2\qnxsdp-env.bat
if errorlevel 1 exit /b %errorlevel%
cd /d "%~dp0"
"%QNX_HOST%\usr\bin\make.exe" %*
exit /b %errorlevel%

@echo off
rem THE DIAL ORCADE installer launcher for Windows.
rem Tries the py launcher first, then python on PATH.
setlocal
cd /d "%~dp0"
where py >nul 2>nul
if %errorlevel%==0 (
  py -3 install.py %*
) else (
  python install.py %*
)
set RC=%errorlevel%
if not "%RC%"=="0" (
  echo.
  echo Installer exited with code %RC%.
  echo If Python is missing, install it from https://www.python.org/downloads/
  echo and tick "Add python.exe to PATH", then run this again.
)
pause
exit /b %RC%

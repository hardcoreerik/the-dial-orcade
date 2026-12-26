@echo off
chcp 65001 >nul
set PYTHONUTF8=1
cd /d F:\Ai\signal-hunter-knob\proj
call C:\Espressif\v6.1\esp-idf\export.bat > F:\Ai\signal-hunter-knob\build.log 2>&1
idf.py --preview build >> F:\Ai\signal-hunter-knob\build.log 2>&1
echo BUILD_EXIT=%ERRORLEVEL% >> F:\Ai\signal-hunter-knob\build.log

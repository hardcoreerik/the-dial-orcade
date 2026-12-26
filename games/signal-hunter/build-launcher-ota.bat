@echo off
chcp 65001 >nul
set PYTHONUTF8=1
cd /d F:\Ai\signal-hunter-knob\proj
echo === SIGNAL HUNTER launcher-hooks clean build %DATE% %TIME% === > F:\Ai\signal-hunter-knob\build-launcher-ota.log
call C:\Espressif\v6.1\esp-idf\export.bat >> F:\Ai\signal-hunter-knob\build-launcher-ota.log 2>&1
idf.py --preview build >> F:\Ai\signal-hunter-knob\build-launcher-ota.log 2>&1
set RC=%ERRORLEVEL%
echo BUILD_EXIT=%RC% >> F:\Ai\signal-hunter-knob\build-launcher-ota.log
for %%F in (build\signal_hunter_knob.bin) do echo BIN_SIZE=%%~zF >> F:\Ai\signal-hunter-knob\build-launcher-ota.log
echo BUILD_DONE %DATE% %TIME% >> F:\Ai\signal-hunter-knob\build-launcher-ota.log
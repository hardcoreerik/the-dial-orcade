@echo off
chcp 65001 >nul
set PYTHONUTF8=1
echo build start %DATE% %TIME% > F:\Ai\vaultbreaker-knob\build-fpsfix.log
call C:\Espressif\v6.1\esp-idf\export.bat >> F:\Ai\vaultbreaker-knob\build-fpsfix.log 2>&1
cd /d F:\Ai\vaultbreaker-knob\proj
idf.py --preview build >> F:\Ai\vaultbreaker-knob\build-fpsfix.log 2>&1
echo BUILD_EXIT=%ERRORLEVEL% >> F:\Ai\vaultbreaker-knob\build-fpsfix.log
echo build end %DATE% %TIME% >> F:\Ai\vaultbreaker-knob\build-fpsfix.log

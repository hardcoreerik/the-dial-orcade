@echo off
echo build start %DATE% %TIME% > F:\Ai\knob-launcher\build_6slot.log
call C:\Espressif\v6.1\esp-idf\export.bat >> F:\Ai\knob-launcher\build_6slot.log 2>&1
cd /d F:\Ai\knob-launcher\proj
idf.py --preview build >> F:\Ai\knob-launcher\build_6slot.log 2>&1
echo BUILD_EXIT=%ERRORLEVEL% >> F:\Ai\knob-launcher\build_6slot.log
echo build end %DATE% %TIME% >> F:\Ai\knob-launcher\build_6slot.log

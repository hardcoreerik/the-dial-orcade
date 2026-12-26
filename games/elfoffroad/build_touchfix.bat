@echo off
call C:\Espressif\v6.1\esp-idf\export.bat
cd /d F:\Ai\elfoffroad-knob-m0\proj
idf.py build > F:\Ai\elfoffroad-knob-m0\build_touchfix.log 2>&1
echo EXITCODE %ERRORLEVEL% >> F:\Ai\elfoffroad-knob-m0\build_touchfix.log
@echo off
call C:\Espressif\v6.1\esp-idf\export.bat > F:\Ai\elfoffroad-knob-m0\build_audiotest.log 2>&1
cd /d F:\Ai\elfoffroad-knob-m0\proj
idf.py build >> F:\Ai\elfoffroad-knob-m0\build_audiotest.log 2>&1
echo BUILD_EXIT=%ERRORLEVEL% >> F:\Ai\elfoffroad-knob-m0\build_audiotest.log

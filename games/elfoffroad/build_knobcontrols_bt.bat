@echo off
echo build start %DATE% %TIME% > F:\Ai\elfoffroad-knob-m0\build_knobcontrols_bt.log
call C:\Espressif\v6.1\esp-idf\export.bat >> F:\Ai\elfoffroad-knob-m0\build_knobcontrols_bt.log 2>&1
cd /d F:\Ai\elfoffroad-knob-m0\proj
idf.py --preview build >> F:\Ai\elfoffroad-knob-m0\build_knobcontrols_bt.log 2>&1
echo BUILD_EXIT=%ERRORLEVEL% >> F:\Ai\elfoffroad-knob-m0\build_knobcontrols_bt.log

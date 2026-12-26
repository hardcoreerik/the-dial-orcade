$ErrorActionPreference="Continue"
Set-Location F:\Ai\signal-hunter-knob\proj
call C:\Espressif\v6.1\esp-idf\export.bat > F:\Ai\signal-hunter-knob\build.log 2>&1
idf.py set-target esp32s31 --preview >> F:\Ai\signal-hunter-knob\build.log 2>&1
idf.py build >> F:\Ai\signal-hunter-knob\build.log 2>&1
"BUILD_EXIT=$LASTEXITCODE" >> F:\Ai\signal-hunter-knob\build.log

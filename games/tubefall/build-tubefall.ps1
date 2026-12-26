$log = 'F:\Ai\tubefall-knob\build.log'
"build start $(Get-Date -Format o)" | Out-File $log -Encoding ascii
cmd /c "call C:\Espressif\v6.1\esp-idf\export.bat >> $log 2>&1 && cd /d F:\Ai\tubefall-knob\proj && idf.py --preview build >> $log 2>&1"
"BUILD_EXIT=$LASTEXITCODE" | Out-File $log -Append -Encoding ascii
Get-Item F:\Ai\tubefall-knob\proj\build\tubefall_knob.bin -ErrorAction SilentlyContinue | ForEach-Object { "BIN_SIZE=$($_.Length)" | Out-File $log -Append -Encoding ascii }
(Get-FileHash F:\Ai\tubefall-knob\proj\main\main.c -Algorithm SHA256).Hash | ForEach-Object { "MAIN_SHA256=$_ " | Out-File $log -Append -Encoding ascii }
(Get-FileHash F:\Ai\tubefall-knob\proj\build\tubefall_knob.bin -Algorithm SHA256 -ErrorAction SilentlyContinue).Hash | ForEach-Object { "BIN_SHA256=$_ " | Out-File $log -Append -Encoding ascii }
"build end $(Get-Date -Format o)" | Out-File $log -Append -Encoding ascii

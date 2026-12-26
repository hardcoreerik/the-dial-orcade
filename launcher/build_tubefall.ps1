$log = 'F:\Ai\knob-launcher\build_tubefall.log'
"build start $(Get-Date -Format o)" | Out-File $log -Encoding ascii
cmd /c "call C:\Espressif\v6.1\esp-idf\export.bat >> $log 2>&1 && cd /d F:\Ai\knob-launcher\proj && idf.py --preview build >> $log 2>&1"
"BUILD_EXIT=$LASTEXITCODE" | Out-File $log -Append -Encoding ascii
Get-Item F:\Ai\knob-launcher\proj\build\knob_launcher.bin -ErrorAction SilentlyContinue | ForEach-Object { "BIN_SIZE=$($_.Length)" | Out-File $log -Append -Encoding ascii }
(Get-FileHash F:\Ai\knob-launcher\proj\main\main.c -Algorithm SHA256).Hash | ForEach-Object { "MAIN_SHA256=$_ " | Out-File $log -Append -Encoding ascii }
(Get-FileHash F:\Ai\knob-launcher\proj\build\knob_launcher.bin -Algorithm SHA256 -ErrorAction SilentlyContinue).Hash | ForEach-Object { "BIN_SHA256=$_ " | Out-File $log -Append -Encoding ascii }
"build end $(Get-Date -Format o)" | Out-File $log -Append -Encoding ascii

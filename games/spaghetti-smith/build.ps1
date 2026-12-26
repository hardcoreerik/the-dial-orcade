$log='F:\Ai\spaghetti-knob\build.log'
"build start $(Get-Date -Format o)" | Out-File $log -Encoding ascii
cmd /c "call C:\Espressif\v6.1\esp-idf\export.bat >> $log 2>&1 && cd /d F:\Ai\spaghetti-knob\proj && idf.py --preview set-target esp32s31 >> $log 2>&1 && idf.py --preview build >> $log 2>&1"
"BUILD_EXIT=$LASTEXITCODE" | Out-File $log -Append -Encoding ascii
Get-Item F:\Ai\spaghetti-knob\proj\build\spaghetti_knob.bin -ErrorAction SilentlyContinue | ForEach-Object { "BIN_SIZE=$($_.Length)" | Out-File $log -Append -Encoding ascii }
"build end $(Get-Date -Format o)" | Out-File $log -Append -Encoding ascii

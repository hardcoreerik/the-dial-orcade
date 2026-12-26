$log = 'F:\Ai\vaultbreaker-knob\build-kcport.log'
"build start $(Get-Date -Format o)" | Out-File $log -Encoding ascii
cmd /c "call C:\Espressif\v6.1\esp-idf\export.bat >> $log 2>&1 && cd /d F:\Ai\vaultbreaker-knob\proj && idf.py --preview set-target esp32s31 >> $log 2>&1 && idf.py --preview build >> $log 2>&1"
"BUILD_EXIT=$LASTEXITCODE" | Out-File $log -Append -Encoding ascii
Get-Item F:\Ai\vaultbreaker-knob\proj\build\vaultbreaker_knob.bin -ErrorAction SilentlyContinue | ForEach-Object { "BIN_SIZE=$($_.Length) BIN_TIME=$($_.LastWriteTime.ToString('o'))" | Out-File $log -Append -Encoding ascii }
(Get-FileHash F:\Ai\vaultbreaker-knob\proj\main\main.c -Algorithm SHA256).Hash | ForEach-Object { "MAIN_SHA256=$_" | Out-File $log -Append -Encoding ascii }
"build done $(Get-Date -Format o)" | Out-File $log -Append -Encoding ascii

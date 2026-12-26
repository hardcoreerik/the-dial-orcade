$log='F:\Ai\knob-launcher\build8.log'
"build start $(Get-Date -Format o)" | Out-File $log -Encoding ascii
cmd /c "call C:\Espressif\v6.1\esp-idf\export.bat >> $log 2>&1 && cd /d F:\Ai\knob-launcher\proj && idf.py --preview -B build_8slot_20261225 set-target esp32s31 >> $log 2>&1 && idf.py --preview -B build_8slot_20261225 build >> $log 2>&1"
"BUILD_EXIT=$LASTEXITCODE" | Out-File $log -Append -Encoding ascii
Get-Item F:\Ai\knob-launcher\proj\build_8slot_20261225\knob_launcher.bin -ErrorAction SilentlyContinue | ForEach-Object { "BIN_SIZE=$($_.Length)" | Out-File $log -Append -Encoding ascii }
Get-Item F:\Ai\knob-launcher\proj\build_8slot_20261225\partition_table\partition-table.bin -ErrorAction SilentlyContinue | ForEach-Object { "PT_SIZE=$($_.Length)" | Out-File $log -Append -Encoding ascii }
"build end $(Get-Date -Format o)" | Out-File $log -Append -Encoding ascii

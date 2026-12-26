$log='F:\Ai\grand-theft-dial-knob\build.log'
"build start $(Get-Date -Format o)" | Out-File $log -Encoding ascii
cmd /c "call C:\Espressif\v6.1\esp-idf\export.bat >> $log 2>&1 && cd /d F:\Ai\grand-theft-dial-knob\proj && idf.py --preview build >> $log 2>&1"
"BUILD_EXIT=$LASTEXITCODE" | Out-File $log -Append -Encoding ascii
Get-Item F:\Ai\grand-theft-dial-knob\proj\build\Grand Theft Dial_knob.bin -ErrorAction SilentlyContinue | ForEach-Object { "BIN_SIZE=$($_.Length)" | Out-File $log -Append -Encoding ascii; "BIN_SHA256=$((Get-FileHash $_.FullName -Algorithm SHA256).Hash)" | Out-File $log -Append -Encoding ascii }
"build end $(Get-Date -Format o)" | Out-File $log -Append -Encoding ascii
"BUILD_DONE" | Out-File F:\Ai\grand-theft-dial-knob\build.done -Encoding ascii

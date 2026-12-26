$log = 'F:\Ai\ringwarden-knob\build.log'
"build start $(Get-Date -Format o)" | Out-File $log -Encoding ascii
cmd /c "call C:\Espressif\v6.1\esp-idf\export.bat >> $log 2>&1 && cd /d F:\Ai\ringwarden-knob\proj && idf.py --preview build >> $log 2>&1"
"BUILD_EXIT=$LASTEXITCODE" | Out-File $log -Append -Encoding ascii
Get-Item F:\Ai\ringwarden-knob\proj\build\ringwarden_knob.bin -ErrorAction SilentlyContinue | ForEach-Object { "BIN_SIZE=$($_.Length)" | Out-File $log -Append -Encoding ascii }
(Get-FileHash F:\Ai\ringwarden-knob\proj\main\main.c -Algorithm SHA256).Hash | ForEach-Object { "MAIN_SHA256=$_" | Out-File $log -Append -Encoding ascii }

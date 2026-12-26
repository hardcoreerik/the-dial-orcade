$log='F:\Ai\grand-theft-dial-knob\flash.log'
"flash start $(Get-Date -Format o)" | Out-File $log -Encoding ascii
cmd /c "python F:\Ai\grand-theft-dial-knob\flash_Grand Theft Dial.py flash_Grand Theft Dial >> $log 2>&1"
"FLASH_EXIT=$LASTEXITCODE" | Out-File $log -Append -Encoding ascii
"flash end $(Get-Date -Format o)" | Out-File $log -Append -Encoding ascii
"FLASH_DONE" | Out-File F:\Ai\grand-theft-dial-knob\flash.done -Encoding ascii

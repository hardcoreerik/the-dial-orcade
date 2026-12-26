$log='F:\Ai\spaghetti-knob\flash_fix_slow.log'
"start $(Get-Date -Format o)" | Out-File $log -Encoding ascii
cmd /c "C:\Users\hardc\AppData\Local\Programs\Python\Python314\Scripts\esptool.exe --chip esp32s31 -p COM19 -b 115200 chip-id >> $log 2>&1"
cmd /c "C:\Users\hardc\AppData\Local\Programs\Python\Python314\Scripts\esptool.exe --chip esp32s31 -p COM19 -b 230400 --before default-reset --after hard-reset --no-stub write-flash --flash-mode dio --flash-size 16MB --flash-freq 80m 0xA20000 F:\Ai\spaghetti-knob\proj\build\spaghetti_knob.bin >> $log 2>&1"
"FLASH_RC=$LASTEXITCODE" | Out-File $log -Append -Encoding ascii
cmd /c "python F:\Ai\spaghetti-knob\flash8.py boot_slot 6 40 >> $log 2>&1"
"done $(Get-Date -Format o)" | Out-File $log -Append -Encoding ascii
"FLASH_FIX_DONE" | Out-File F:\Ai\spaghetti-knob\flash_fix.done -Encoding ascii

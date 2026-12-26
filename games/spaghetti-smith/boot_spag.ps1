cmd /c "python F:\Ai\spaghetti-knob\flash8.py boot_slot 6 45 > F:\Ai\spaghetti-knob\boot_spaghetti3.log 2>&1"
cmd /c "python F:\Ai\spaghetti-knob\flash8.py boot_factory > F:\Ai\spaghetti-knob\boot_factory2.log 2>&1"
"BOOT_SPAG_DONE" | Out-File F:\Ai\spaghetti-knob\boot_spag.done -Encoding ascii

foreach($s in 0,1,2,3,4,5,6){
  $secs=12; if($s -eq 6){$secs=18}; if($s -eq 0){$secs=14}
  cmd /c "python F:\Ai\spaghetti-knob\flash8.py boot_slot $s $secs > F:\Ai\spaghetti-knob\boot_slot$s.log 2>&1"
}
cmd /c "python F:\Ai\spaghetti-knob\flash8.py boot_factory > F:\Ai\spaghetti-knob\boot_factory.log 2>&1"
"BOOT_ALL_DONE" | Out-File F:\Ai\spaghetti-knob\boot_all.done -Encoding ascii

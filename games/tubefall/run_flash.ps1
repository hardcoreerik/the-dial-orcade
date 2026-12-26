param([string]$Op,[string]$Log)
python F:\Ai\tubefall-knob\flash_ops.py $Op > $Log 2>&1
"OPS_EXIT=$LASTEXITCODE" | Out-File $Log -Append -Encoding ascii

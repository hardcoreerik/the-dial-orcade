import serial,time,sys
s=serial.Serial('COM19',115200,timeout=0.2)
print('dtr',s.dtr,'rts',s.rts,flush=True)
# drain 1s
t=time.time()+1
while time.time()<t:
    d=s.read(4096)
    if d: sys.stdout.write(d.decode('utf-8','replace'))
print('\n--- pulse RTS True 200ms ---',flush=True)
s.rts=False; time.sleep(0.2); s.rts=True
t=time.time()+6
while time.time()<t:
    d=s.read(4096)
    if d: sys.stdout.write(d.decode('utf-8','replace')); sys.stdout.flush()

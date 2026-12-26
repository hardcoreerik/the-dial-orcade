import serial, time, sys
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 8
s = serial.Serial('COM19', 115200, timeout=0.2)
s.dtr = False; s.rts = True; time.sleep(0.15); s.rts = False
end = time.time() + secs
out = []
while time.time() < end:
    data = s.read(4096)
    if data:
        txt = data.decode('utf-8', 'replace')
        out.append(txt)
        sys.stdout.write(txt); sys.stdout.flush()
s.close()
open(r'F:\Ai\elfoffroad-knob-m0\steerfix-boot.log','w',encoding='utf-8').write(''.join(out))

import serial, time, sys
ser = serial.Serial('COM19', 115200, timeout=0.2)
# reset via RTS (USB Serial/JTAG: RTS=reset, DTR=boot strap; keep DTR high=not download)
ser.dtr = True
ser.rts = True
time.sleep(0.15)
ser.rts = False
out = open(r'F:\Ai\elfoffroad-knob-m0\bench.log','w',encoding='utf-8',errors='replace')
end = time.time() + 32
buf = b''
while time.time() < end:
    data = ser.read(4096)
    if data:
        buf += data
        while b'\n' in buf:
            line, buf = buf.split(b'\n',1)
            s = line.decode('utf-8','replace').rstrip('\r')
            print(s, flush=True)
            out.write(s+'\n'); out.flush()
out.close(); ser.close()
print('CAPTURE_DONE')

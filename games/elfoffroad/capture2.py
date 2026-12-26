import serial, time
ser = serial.Serial('COM19', 115200, timeout=0.2)
# esptool-style hard reset for USB Serial/JTAG
ser.dtr = False; ser.rts = True; time.sleep(0.12)
ser.dtr = True; ser.rts = False; time.sleep(0.05)
ser.dtr = False
out = open(r'F:\Ai\elfoffroad-knob-m0\bench-boot.log','w',encoding='utf-8',errors='replace')
keys = ('BENCH','I2C','IMU','DRV','CST','Chip','PSRAM','Heap','LCD','Encoder','Flash','CPU','Framebuffers','bench done','rst:','boot:','Haptics','TOUCH','SCENE frame=120')
end = time.time() + 26
buf=b''; n=0
while time.time() < end:
    data = ser.read(4096)
    if data:
        buf += data
        while b'\n' in buf:
            line, buf = buf.split(b'\n',1)
            s = line.decode('utf-8','replace').rstrip('\r')
            out.write(s+'\n'); out.flush(); n+=1
            if n<=25 or any(k in s for k in keys):
                print(s, flush=True)
out.close(); ser.close()
print('CAPTURE2_DONE lines=',n)

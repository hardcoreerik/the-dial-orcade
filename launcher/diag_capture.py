import subprocess,sys,time,re
import serial
ESP=r'C:\Users\hardc\AppData\Local\Programs\Python\Python314\Scripts\esptool.exe'
MAC='1c:29:04:d0:6a:b6'
# args: capture_secs [addr file]...
secs=float(sys.argv[1]); pairs=sys.argv[2:]
assert len(pairs)%2==0
def run(cmd):
    print('+',' '.join(cmd),flush=True)
    r=subprocess.run(cmd,capture_output=True,text=True,timeout=180)
    print(r.stdout); print(r.stderr,file=sys.stderr)
    return r
r=run([ESP,'--chip','esp32s31','-p','COM19','-b','460800','chip-id'])
m=re.search(r'MAC:\s*([0-9a-f:]+)',r.stdout,re.I)
print('MAC_FOUND',m.group(1) if m else None)
if not m or m.group(1).lower()!=MAC:
    print('MAC MISMATCH ABORT'); sys.exit(2)
if pairs:
    cmd=[ESP,'--chip','esp32s31','-p','COM19','-b','460800','--before','default-reset','--after','hard-reset','--no-stub','write-flash','--flash-mode','dio','--flash-size','16MB','--flash-freq','80m']+pairs
    r=run(cmd)
    if r.returncode!=0:
        print('FLASH FAILED'); sys.exit(3)
    print('FLASH_OK')
# capture; port may re-enumerate
deadline=time.time()+secs; buf=b''; ser=None
while time.time()<deadline:
    try:
        if ser is None:
            ser=serial.Serial('COM19',115200,timeout=0.2)
            print('SERIAL_OPEN',flush=True)
        chunk=ser.read(4096)
        if chunk:
            buf+=chunk
            sys.stdout.write(chunk.decode('utf-8','replace')); sys.stdout.flush()
    except Exception as e:
        print('SERIAL_ERR',e,flush=True)
        try:
            if ser: ser.close()
        except: pass
        ser=None; time.sleep(0.3)
print('\nCAPTURE_BYTES',len(buf))

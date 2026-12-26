import subprocess,sys,time,re,struct,binascii,os
import serial
ESP=r'C:\Users\hardc\AppData\Local\Programs\Python\Python314\Scripts\esptool.exe'
MAC='1c:29:04:d0:6a:b6'
def run(cmd,timeout=240):
    print('+',' '.join(cmd),flush=True)
    r=subprocess.run(cmd,capture_output=True,text=True,timeout=timeout)
    print(r.stdout,flush=True)
    if r.stderr: print('STDERR:',r.stderr,flush=True)
    print('RC',r.returncode,flush=True)
    return r
def mac_check():
    r=run([ESP,'--chip','esp32s31','-p','COM19','-b','460800','chip-id'])
    m=re.search(r'MAC:\s*([0-9a-f:]+)',r.stdout,re.I)
    print('MAC_FOUND',m.group(1) if m else None,flush=True)
    if not m or m.group(1).lower()!=MAC:
        print('MAC MISMATCH ABORT',flush=True); sys.exit(2)
def flash(pairs):
    mac_check()
    cmd=[ESP,'--chip','esp32s31','-p','COM19','-b','460800','--before','default-reset','--after','hard-reset','--no-stub','write-flash','--flash-mode','dio','--flash-size','16MB','--flash-freq','80m']+pairs
    r=run(cmd)
    if r.returncode!=0 or 'Hash of data verified' not in r.stdout:
        print('FLASH FAILED',flush=True); sys.exit(3)
    print('FLASH_OK',flush=True)
def verify(addr,fn):
    r=run([ESP,'--chip','esp32s31','-p','COM19','-b','460800','--before','default-reset','--after','hard-reset','--no-stub','verify-flash','--flash-mode','dio','--flash-size','16MB','--flash-freq','80m',addr,fn])
    print('VERIFY_OK' if r.returncode==0 else 'VERIFY_FAIL',flush=True)
    return r.returncode
def capture(secs):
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
            except Exception: pass
            ser=None; time.sleep(0.3)
    print('\nCAPTURE_BYTES',len(buf),flush=True)
    return buf
def read_otadata(fn):
    mac_check()
    r=run([ESP,'--chip','esp32s31','-p','COM19','-b','460800','--before','default-reset','--after','hard-reset','--no-stub','read-flash','0x10000','0x2000',fn])
    data=open(fn,'rb').read()
    seqs=[]
    for sec in range(2):
        seq,label,state,crc=struct.unpack('<I20sII',data[sec*0x1000:sec*0x1000+32])
        exp=binascii.crc32(struct.pack('<I',seq),0xFFFFFFFF)&0xFFFFFFFF
        ok=(exp==crc)
        print(f'OTADATA sec{sec} seq={seq} state={state} crc={crc:#010x} crc_ok={ok} slot={(seq-1)%6 if seq not in (0,0xFFFFFFFF) else None}',flush=True)
        if ok and seq not in (0,0xFFFFFFFF): seqs.append(seq)
    return max(seqs) if seqs else 0
cmd=sys.argv[1]
if cmd=='flash_tube':
    cur=read_otadata(r'F:\Ai\tubefall-knob\otadata_before.bin')
    print('CURRENT_MAX_SEQ',cur,flush=True)
    flash(['0xB20000',r'F:\Ai\tubefall-knob\proj\build\tubefall_knob.bin'])
    verify('0xB20000',r'F:\Ai\tubefall-knob\proj\build\tubefall_knob.bin')
    capture(8)
elif cmd=='flash_launcher':
    flash(['0x20000',r'F:\Ai\knob-launcher\proj\build\knob_launcher.bin'])
    verify('0x20000',r'F:\Ai\knob-launcher\proj\build\knob_launcher.bin')
    capture(10)
elif cmd=='boot_tube':
    cur=read_otadata(r'F:\Ai\tubefall-knob\otadata_before_boot.bin')
    seq=cur+1
    while (seq-1)%6!=5: seq+=1
    crc=binascii.crc32(struct.pack('<I',seq),0xFFFFFFFF)&0xFFFFFFFF
    print(f'CRAFT otadata seq={seq} slot=5 state=0(NEW) crc={crc:#010x}',flush=True)
    data=bytearray(b'\xff'*0x2000)
    struct.pack_into('<I20sII',data,0,seq,b'\xff'*20,0,crc)
    fn=r'F:\Ai\tubefall-knob\otadata_tubefall.bin'
    open(fn,'wb').write(data)
    flash(['0x10000',fn])
    capture(14)
elif cmd=='boot_launcher':
    fn=r'F:\Ai\tubefall-knob\otadata_erased.bin'
    open(fn,'wb').write(b'\xff'*0x2000)
    flash(['0x10000',fn])
    capture(12)
elif cmd=='flash_tube_slow':
    mac_check()
    r=run([ESP,'--chip','esp32s31','-p','COM19','-b','115200','--before','default-reset','--after','hard-reset','write-flash','--flash-mode','dio','--flash-size','16MB','--flash-freq','80m','0xB20000',r'F:\Ai\tubefall-knob\proj\build\tubefall_knob.bin'])
    print('FLASH_OK' if r.returncode==0 and 'Hash of data verified' in r.stdout else 'FLASH_FAILED',flush=True)
    if r.returncode==0:
        verify('0xB20000',r'F:\Ai\tubefall-knob\proj\build\tubefall_knob.bin')
        capture(16)
elif cmd=='capture':
    capture(float(sys.argv[2]))
print('DONE',cmd,flush=True)

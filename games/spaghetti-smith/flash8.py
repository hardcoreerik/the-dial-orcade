import subprocess,sys,time,re,struct,binascii
import serial
ESP=r'C:\Users\hardc\AppData\Local\Programs\Python\Python314\Scripts\esptool.exe'
MAC='1c:29:04:d0:6a:b6'
def run(cmd,timeout=300):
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
def capture(secs,label):
    deadline=time.time()+secs; buf=b''; ser=None
    while time.time()<deadline:
        try:
            if ser is None:
                ser=serial.Serial('COM19',115200,timeout=0.2); print('SERIAL_OPEN',flush=True)
            chunk=ser.read(4096)
            if chunk:
                buf+=chunk; sys.stdout.write(chunk.decode('utf-8','replace')); sys.stdout.flush()
        except Exception as e:
            print('SERIAL_ERR',e,flush=True)
            try:
                if ser: ser.close()
            except Exception: pass
            ser=None; time.sleep(0.3)
    print(f'\nCAPTURE_BYTES {len(buf)} DONE {label}',flush=True)
    return buf
def otadata_for_slot(slot,fn):
    # seq = slot+1 in first cycle; bootloader: slot=(seq-1)%ota_count(8)
    seq=slot+1
    crc=binascii.crc32(struct.pack('<I',seq),0xFFFFFFFF)&0xFFFFFFFF
    data=bytearray(b'\xff'*0x2000)
    struct.pack_into('<I20sII',data,0,seq,b'\xff'*20,0,crc)
    open(fn,'wb').write(data)
    print(f'CRAFT otadata seq={seq} slot={slot} state=0 crc={crc:#010x}',flush=True)
cmd=sys.argv[1]
if cmd=='repartition':
    # partition table + erased otadata + launcher + all 7 games, one write
    pairs=[
      ('0x8000', r'F:\Ai\knob-launcher\proj\build_8slot_20261225\partition_table\partition-table.bin'),
      ('0x10000',r'F:\Ai\knob-launcher\rollback-6slot-20261225\ota_data_initial.bin'),
      ('0x20000',r'F:\Ai\knob-launcher\proj\build_8slot_20261225\knob_launcher.bin'),
      ('0x120000',r'F:\Ai\elfoffroad-knob-m0\proj\build\elfoffroad_knob_m0.bin'),
      ('0x2A0000',r'F:\Ai\ringwarden-knob\proj\build\ringwarden_knob.bin'),
      ('0x420000',r'F:\Ai\signal-hunter-knob\proj\build\signal_hunter_knob.bin'),
      ('0x5A0000',r'F:\Ai\vaultbreaker-knob\proj\build\vaultbreaker_knob.bin'),
      ('0x720000',r'F:\Ai\ringbreak-knob\proj\build\ringbreak_knob.bin'),
      ('0x8A0000',r'F:\Ai\tubefall-knob\proj\build\tubefall_knob.bin'),
      ('0xA20000',r'F:\Ai\spaghetti-knob\proj\build\spaghetti_knob.bin'),
    ]
    for addr,fn in pairs:  # one esptool call per image (multi-write serial fault)
        for attempt in range(3):
            try:
                flash([addr,fn]); break
            except SystemExit:
                print(f'RETRY {addr} attempt {attempt+1}',flush=True); time.sleep(3)
                if attempt==2: raise
    capture(14,'launcher8')
elif cmd=='boot_slot':
    slot=int(sys.argv[2]); secs=int(sys.argv[3]) if len(sys.argv)>3 else 12
    fn=rf'F:\Ai\spaghetti-knob\otadata_slot{slot}.bin'
    otadata_for_slot(slot,fn)
    flash(['0x10000',fn])
    capture(secs,f'boot_slot{slot}')
elif cmd=='boot_factory':
    flash(['0x10000',r'F:\Ai\knob-launcher\rollback-6slot-20261225\ota_data_initial.bin'])
    capture(14,'launcher_final')
elif cmd=='flash_spaghetti':
    flash(['0xA20000',r'F:\Ai\spaghetti-knob\proj\build\spaghetti_knob.bin'])
    fn=r'F:\Ai\spaghetti-knob\otadata_slot6.bin'
    otadata_for_slot(6,fn)
    flash(['0x10000',fn])
    capture(75,'spaghetti_boot')
elif cmd=='capture':
    capture(int(sys.argv[2]),'capture')

import subprocess,sys,re
ESP=r'C:\Users\hardc\AppData\Local\Programs\Python\Python314\Scripts\esptool.exe'
def run(cmd):
    print('+',' '.join(cmd),flush=True)
    r=subprocess.run(cmd,capture_output=True,text=True,timeout=240)
    print(r.stdout,flush=True); print(r.stderr,flush=True); print('RC',r.returncode,flush=True)
    return r
r=run([ESP,'--chip','esp32s31','-p','COM19','-b','460800','chip-id'])
m=re.search(r'MAC:\s*([0-9a-f:]+)',r.stdout,re.I)
print('MAC_FOUND',m.group(1) if m else None)
if not m or m.group(1).lower()!='1c:29:04:d0:6a:b6': sys.exit(2)
base=[ESP,'--chip','esp32s31','-p','COM19','-b','460800','--before','default-reset','--after','hard-reset','--no-stub','read-flash']
run(base+['0x8000','0x1000',r'F:\Ai\knob-launcher\rollback-6slot-20261225\device-partition-table-6slot.bin'])
run(base+['0x10000','0x2000',r'F:\Ai\knob-launcher\rollback-6slot-20261225\device-otadata-6slot.bin'])
print('READ_DONE')

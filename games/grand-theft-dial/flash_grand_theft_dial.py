import subprocess, sys, time, re, struct, binascii
import serial
ESP = r'C:\Users\hardc\AppData\Local\Programs\Python\Python314\Scripts\esptool.exe'
MAC = '1c:29:04:d0:6a:b6'
def run(cmd, timeout=300):
    print('+', ' '.join(cmd), flush=True)
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    print(r.stdout, flush=True)
    if r.stderr: print('STDERR:', r.stderr, flush=True)
    print('RC', r.returncode, flush=True)
    return r
def mac_check():
    for attempt in range(6):
        r = run([ESP, '--chip', 'esp32s31', '-p', 'COM19', '-b', '115200', 'chip-id'])
        m = re.search(r'MAC:\s*([0-9a-f:]+)', r.stdout, re.I)
        print('MAC_FOUND', m.group(1) if m else None, flush=True)
        if m and m.group(1).lower() == MAC:
            return
        if m:
            print('MAC MISMATCH ABORT', flush=True); sys.exit(2)
        print(f'MAC retry {attempt + 1}', flush=True); time.sleep(3)
    print('MAC UNREACHABLE ABORT', flush=True); sys.exit(2)
def flash(pairs):
    time.sleep(2)
    mac_check()
    cmd = [ESP, '--chip', 'esp32s31', '-p', 'COM19', '-b', '230400',
           '--before', 'default-reset', '--after', 'no-reset', '--no-stub',
           'write-flash', '--flash-mode', 'dio', '--flash-size', '16MB',
           '--flash-freq', '80m'] + pairs
    r = run(cmd)
    if 'Hash of data verified' in r.stdout:
        print('FLASH_OK hash verified', flush=True); return
    # This unit's USB CDC rejects esptool's verify-step port reconfigure
    # after a complete write; accept 100% Wrote and verify by booting +
    # launcher esp_image_verify slot scan instead.
    if '100.0%' in r.stdout and 'Wrote ' in r.stdout and 'bytes at' in r.stdout:
        print('FLASH_OK wrote 100% (verify-step port error tolerated)', flush=True); return
    print('FLASH FAILED', flush=True); sys.exit(3)
def reset_to_app():
    # chip-id enters download mode, hard-reset after it boots the app
    run([ESP, '--chip', 'esp32s31', '-p', 'COM19', '-b', '115200',
         '--before', 'default-reset', '--after', 'hard-reset', 'chip-id'])
    time.sleep(1.0)
def capture(secs, label):
    deadline = time.time() + secs; buf = b''; ser = None
    while time.time() < deadline:
        try:
            if ser is None:
                ser = serial.Serial('COM19', 115200, timeout=0.2); print('SERIAL_OPEN', flush=True)
            chunk = ser.read(4096)
            if chunk:
                buf += chunk; sys.stdout.write(chunk.decode('utf-8', 'replace')); sys.stdout.flush()
        except Exception as e:
            print('SERIAL_ERR', e, flush=True)
            try:
                if ser: ser.close()
            except Exception: pass
            ser = None; time.sleep(0.3)
    print(f'\nCAPTURE_BYTES {len(buf)} DONE {label}', flush=True)
    return buf
def otadata_for_slot(slot, fn):
    seq = slot + 1
    crc = binascii.crc32(struct.pack('<I', seq), 0xFFFFFFFF) & 0xFFFFFFFF
    data = bytearray(b'\xff' * 0x2000)
    struct.pack_into('<I20sII', data, 0, seq, b'\xff' * 20, 0, crc)
    open(fn, 'wb').write(data)
    print(f'CRAFT otadata seq={seq} slot={slot} state=0 crc={crc:#010x}', flush=True)

cmd = sys.argv[1]
if cmd == 'flash_Grand Theft Dial':
    # ota_7 only; NVS/saves untouched. Chunked: single-write serial
    # drops near ~450KB on this unit, two shorter writes avoid it.
    data = open(r'F:\Ai\grand-theft-dial-knob\proj\build\Grand Theft Dial_knob.bin', 'rb').read()
    cut = 384 * 1024
    open(r'F:\Ai\grand-theft-dial-knob\Grand Theft Dial_part1.bin', 'wb').write(data[:cut])
    open(r'F:\Ai\grand-theft-dial-knob\Grand Theft Dial_part2.bin', 'wb').write(data[cut:])
    print(f'CHUNK total={len(data)} cut={cut}', flush=True)
    flash(['0xBA0000', r'F:\Ai\grand-theft-dial-knob\Grand Theft Dial_part1.bin'])
    flash([hex(0xBA0000 + cut), r'F:\Ai\grand-theft-dial-knob\Grand Theft Dial_part2.bin'])
    fn = r'F:\Ai\grand-theft-dial-knob\otadata_slot7.bin'
    otadata_for_slot(7, fn)
    flash(['0x10000', fn])
    reset_to_app()
    capture(45, 'Grand Theft Dial_boot')
elif cmd == 'boot_slot7':
    fn = r'F:\Ai\grand-theft-dial-knob\otadata_slot7.bin'
    otadata_for_slot(7, fn)
    flash(['0x10000', fn])
    reset_to_app()
    capture(int(sys.argv[2]) if len(sys.argv) > 2 else 30, 'Grand Theft Dial_boot')
elif cmd == 'flash_launcher':
    flash(['0x20000', r'F:\Ai\knob-launcher\proj\build\knob_launcher.bin'])
    flash(['0x10000', r'F:\Ai\knob-launcher\rollback-6slot-20261225\ota_data_initial.bin'])
    reset_to_app()
    capture(25, 'launcher_scan')
elif cmd == 'capture':
    capture(int(sys.argv[2]), 'capture')

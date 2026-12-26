# ElfOffRoad Knob M0 bench — Guition JC3636F118C (ESP32-S31, COM19)

Flashed 2026-12-24 per Erik: no factory backup, just flash. Project: F:\Ai\elfoffroad-knob-m0\proj
ESP-IDF v6.1 (C:\Espressif\v6.1\esp-idf), target esp32s31 (--preview), app 282,496 B,
factory partition 1MB @0x10000, flash 16MB QIO 80MHz, PSRAM octal 200MHz, CPU 320MHz config.
Own firmware code; pinout + ST77916 init data from Guition board def (read as data only).

## Measured (bench-boot.log)
- Chip ESP32-S31 rev v0.0, 2 cores, MAC 1c:29:04:d0:6a:b6, flash 16MB, PSRAM 16MB found
- Heap at app start: internal free 431,399 B; PSRAM free 16,774,668 B
- I2C touch bus (SCL10/SDA11): 0x15 CST816S (chipid 0xB6 fw 0x40), 0x5A DRV2605L (status 0xE4, boot buzz fired)
- I2C IMU bus (SCL43/SDA42): NO devices. Swapped SCL42/SDA43: also none.
  QMI8658C in board def is NOT responding on this unit (not stuffed or power/reset gated — unknown).
  Tilt-as-speed NOT available until this is resolved.
- QSPI ST77916 frame push (DMA, wait-for-done, 60 frames avg):
  40MHz: 360x360 = 14.00ms (71fps), 254x254 = 7.00ms (143fps)
  80MHz: 360x360 = 8.00ms (125fps, 32.4MB/s), 254x254 = 4.00ms (250fps)
  M0 gate (>=30fps @254) passed with 8x margin; full-frame 60fps transfer-feasible.
- Interactive scene push 254x254: ~3.95-4.42ms
- Encoder GPIO7(A)/6(B): both pins produce bouncy LOW pulse bursts; counts climb on
  both pins with net near zero during capture (rocking or both-fire-per-detent — needs
  Erik one-direction turn test to characterize). 20ms per-pin debounce in v2.
- Touch: CST816 reports coordinates; v2 gates reads on INT (GPIO8) low.
- Haptics: DRV2605L on touch bus, tick buzz per counted detent.

## On screen now
Color-bar ring + 254x254 animated road scene (sky/ground/road/dashes, red cart marker).
Turn knob: marker/road shifts + haptic tick. Touch: white dot. Tilt: no effect (no IMU).
Serial 115200 on COM19 prints ENC/TOUCH/STATE(1Hz)/SCENE lines.
Monitor: python F:\Ai\elfoffroad-knob-m0\capture2.py (resets + captures boot bench)
or any serial terminal on COM19 @115200 (opening may reset via DTR/RTS).

## Rebuild / reflash
call C:\Espressif\v6.1\esp-idf\export.bat
cd /d F:\Ai\elfoffroad-knob-m0\proj
idf.py build
python -m esptool --chip esp32s31 -p COM19 -b 460800 --before default-reset --after hard-reset write-flash --flash-mode dio --flash-size 16MB --flash-freq 80m 0x10000 build\elfoffroad_knob_m0.bin
Note: NEWCOREPC build was very slow under load (100% CPU); EXCLUDE_COMPONENTS in
CMakeLists trims wifi/bt/lwIP etc. — remove exclusions when M5 needs Wi-Fi.

## Next (M1)
Software rasterizer bench at 320x320 and 360x360 (transfer no longer forces 254),
encoder one-direction characterization, IMU population question (check silkscreen/
variant, probe other pins only with schematic), TE GPIO19 pacing.

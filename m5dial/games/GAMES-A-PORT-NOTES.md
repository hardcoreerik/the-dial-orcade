# M5Dial games A port notes (ElfOffRoad, Ringwarden, Signal Hunter, Vaultbreaker)

Built 2026-12-26 with ESP-IDF v5.5.4 (C:\Espressif\frameworks\esp-idf-v5.5.4),
target esp32s3, build dir build_m5dial in each proj. NOT FLASHED.

| game | bin | size | slot 0xC0000 |
|---|---|---|---|
| elfoffroad | m5dial_elfoffroad.bin | 337232 | fits |
| ringwarden | m5dial_ringwarden.bin | 370816 | fits |
| signal-hunter | m5dial_signal_hunter.bin | 324304 | fits |
| vaultbreaker | m5dial_vaultbreaker.bin | 324864 | fits |

Common: 360-virtual rendering, px/add_px/blend_px/span scale 2/3 into single
240x240 internal-DMA fb (fb[1] aliases fb[0], m5_lcd_push synchronous),
GC9A01/touch/encoder/buzzer via components/m5dial_hal (EXTRA_COMPONENT_DIRS
../../../components from games/<name>/proj), haptics no-op, NVS m5_ prefix
(m5_elfknob/m5_ringfall/m5_signalhunter/m5_vaultbreaker + m5_knob shared),
button-or-touch held ~600ms at boot escapes to factory, settings LAUNCHER
preserved, OTA mark-valid preserved, encoder sign flipped to HAL CW-positive.
Partitions: identical 8MB map in all projects (factory 0x20000/0x80000,
ota_0..7 0xC0000 from 0xA0000, assets remainder).
sdkconfig.defaults: esp32s3, 240MHz, QIO 80M 8MB, no PSRAM, USB-serial-JTAG.

Memory (internal, no PSRAM): Elf fb 115KB + track ~109KB (MAX_SEG 3400 kept);
Ring fb+bg 230KB; Signal fb 115KB (bg unused dropped, IQ ring removed);
Vault fb+bg 230KB + 92x92 dial sprite 17KB (bg_clean dropped, sprite blitted
every frame, dial no longer baked into bg).

Elf: Bluetooth A2DP stripped entirely (settings pill now NO BT ON M5),
jack music -> buzzer PWM via m5_audio_write, TONE TEST, screen button cycles
audio mode. Host harness added (-DELF_HOST).
Signal: esp-rtl-sdr/USB host stripped (component preserved as
components-knob-orig, not built), SIM ONLY labeled on title/HUD/settings,
IQ ring removed on device (host FFT/demod tests kept).
Originals preserved: sdkconfig.knob-s31-orig, knob_controls.*.knob-orig,
Signal build dirs quarantined in copied-build-dirs-quarantine. No deletions.
Fallback HAL written first was superseded by the parallel HAL (same API);
games call m5_lcd_init_pct(bright_pct).

Risks: heap headroom/fragmentation on real hardware (Ring/Vault 230-247KB
heap + static DRAM 38-62KB), encoder CW direction vs HAL KC_ENC_DIR_SIGN,
touch XY orientation, buzzer PWM audio quality/level, frame rate with
synchronous 240 push + scaled rendering, m5_knob shared-settings namespace
must match launcher.

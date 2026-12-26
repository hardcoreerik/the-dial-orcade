# SIGNAL HUNTER — knob SDR game (Guition JC3636F118C, ESP32-S31)

Game #3 for the knob launcher lineup. Hunt hidden transmitters with a live
spectrum + waterfall (turbo colormap), knob tuning, demod modes, decode
intel cards. **Real RF** when an RTL-SDR dongle is attached via USB host;
**SIM mode** (fully playable) when it isn't. RX only — no TX, no IQ
recording/upload.

## Controls
- **Knob** — tune frequency (detent = mode step; fast spin = coarse sweep)
- **Tap spectrum/waterfall peak** — jump tune there
- **Mode pills** — WFM / NFM / AM / SSB / CW demod
- **Bottom left/right** — bandwidth down/up
- **Hold center** — scan assist toward nearest target (limited energy)
- **Gear (top-right)** — settings/pause: volume (knob too), audio mode,
  buzzer, gain auto/manual, gain dB, ppm, sample rate, LAUNCHER return,
  dongle info line
- Title: touch = hunt, lower-left = how-to, lower-right = intel log

## Game
6 bands (FM broadcast, Airband, 2m, 70cm, HF shortwave, 900 ISM), each with
hidden transmitters (FM, voice, AM, SSB, CW, FT8, POCSAG, ADS-B, drifting
pirate, QSB fading) + decoy/QRM carriers. Match mode + center tuning +
bandwidth; quality/SNR fills decode; collect SignalDex-style intel cards
(callsign/type/freq/message/points). Combo multiplier, timer per band,
NVS hi-score + card log. Buzzer geiger proximity ticks, haptic detents/lock.
Demod-feel audio: off-center sounds off-center (SSB pitch shift, CW pitch,
FM muffle, static by SNR, wrong mode garbles).

## Real RF (esp-rtl-sdr)
Driver: Erik's **esp-rtl-sdr v0.99.0** (AGPL-3.0-only) copied unmodified
from `F:\Ai\esp-rtl-sdr-v0.99-pin` into `proj/components/esp_rtl_sdr`
(attribution/LICENSE intact). Supported dongles per driver profiles:
RTL-SDR Blog V4/V4L/V3c, Nooelec NESDR SMArt V5, Nooelec XTR/E4000.
Pipeline: USB host (driver task core1) → IQ callback → PSRAM ring →
channelizer (NCO mix tune−center, decimate to 24k) → demod WFM/NFM/AM/
SSB/CW → jack; 1024-pt Hann FFT ~31Hz → spectrum/waterfall. Render core0.
Sample rates 0.96/1.024/1.8/2.048/2.4 MS/s (default 0.96, driver-proven);
STATS line reports fps, eff_sps, iq_drops, overruns, audio underruns, heap.
Hot-plug: dongle in → REAL RF; unplug → SIM, no crash. In REAL mode the
decode game still runs against the live band plan targets; logging a real
station = decode card with tuned freq/mode/SNR.

### Power / adapter reality (verify at flash time)
- The puck's USB-C is its only port and it flips personalities with plug
  orientation (programming/serial vs file-transfer). USB **host** mode with
  a dongle needs: OTG adapter/cable, and VBUS power for the dongle
  (~250–350mA for Blog V4 class). Whether the puck sources VBUS from
  battery/USB input is **unverified** — plan on a powered OTG hub or
  Y-cable feeding 5V if the dongle doesn't enumerate, and expect the
  USB-Serial/JTAG console to disappear in host mode (diagnostics are on
  the settings screen + in-RAM log; STATS prints when console exists).
- Antenna on the dongle, obviously. Keep dongle away from the puck's
  display QSPI noise if the floor looks dirty.

## Build (no flash in this task)
```
call C:\Espressif\v6.1\esp-idf\export.bat
cd F:\Ai\signal-hunter-knob\proj
idf.py set-target esp32s31 --preview   (first time only)
idf.py build
```
Custom partitions.csv = shared knob-launcher map (16MB): nvs 0x9000/0x6000
(preserved), phy_init 0xf000, otadata 0x10000, factory launcher
0x20000/1MB, ota_0..ota_5 2MB each @0x120000+N*0x200000, assets
spiffs 0xD20000/0x2E0000. Rollback ON. App must fit a 2MB OTA slot.
Launcher hooks: mark-valid at title, touch-held-at-boot escape to
factory, settings LAUNCHER row (boot factory + restart), shared `knob`
NVS vol/mode/buzz/bright read at boot + written back on save; hi-score/
intel/gain/ppm stay in `signalhunter` NVS.

## Flash (parent, when COM19 free)
1. Chip-id MAC verify `1c:29:04:d0:6a:b6`.
2. LAUNCHER INSTALL: write ONLY the app bin into its assigned OTA slot
   (ota_N @0x120000+N*0x200000); do NOT use `idf.py flash`/flash_args -
   they target factory @0x20000 and would overwrite the launcher. Or
   esptool write-flash with the offsets from build/flasher_args.json.
   Launcher install: write app bin into its OTA slot instead.
3. Serial ~15s: banner, LCD/BUZZER/AUDIO lines, SDR install line,
   TITLE, STATS fps≥58 sim. Plug dongle (powered hub) → OSD REAL RF,
   eff_sps ≈ sample rate, iq_drops/overruns near 0.
4. Erik playtest gates: knob tune direction/step feel, mode pill targets,
   geiger rate, decode difficulty, real FM station audio quality,
   dongle power/enumeration, fps in REAL mode at each sample rate.

## Host preview
`gcc -O2 -DSIGNAL_HOST -o sh-host main.c -lm && ./sh-host` renders
title/gameplay/card PPMs from the same draw code + FFT/demod self-tests.

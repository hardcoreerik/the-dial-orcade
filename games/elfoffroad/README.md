# ElfOffRoad Knob — driving slice (Guition JC3636F118C, ESP32-S31, COM19)

Flashed 2026-12-24. Project F:\Ai\elfoffroad-knob-m0\proj, ESP-IDF v6.1,
target esp32s31 (--preview), app 353,584 B in 1MB factory partition @0x10000.
M0 bench source preserved as proj\main\main_m0_backup.c; this README replaced
the M0 one (kept as README_m0.md). Own code; pinout/ST77916 init data only
from Guition board def.

## The game
Segment pseudo-3D pine-forest trail: seeded curves+hills, ~2,400 segments,
60-80s run to checkered finish arch, results + NVS best time/cones, touch or
knob for new trail. Title attract mode, 3-2-1-GO countdown w/ lights.
Cart: rear 3/4, elf driver (ears, floppy hat+bell, scarf), roll cage, ELF
plate, lean/bounce, dust offroad/boost, boost flames.
- Knob = steering (detent integration, auto-center decay, haptic tick)
- Auto-throttle to cruise ~89 kmh; touch bottom-left BRK, bottom-right BST
  (boost meter top arc, refills +0.09/pinecone)
- Pinecone lines/arcs: collect = counter, blip, haptic, boost refill
- Offroad: slow to ~32 kmh, rumble haptics, dust. Tree/rock/sign hit:
  speed x0.32, shake, thud.
- HUD ring: left progress arc, right speed arc + kmh, top boost arc,
  timer top-center, cone count top-left.
- Audio: I2S synth (PCM5100A, PA GPIO50) engine pitch w/ speed, collect
  blip, countdown beeps, collision thud. Confirmed running (audio=1).

## Measured 2026-12-24 (slice-boot.log)
- Boot clean, LCD QSPI 80MHz, touch+haptics I2C OK, audio task running
- Title 64-68 fps; countdown 61-62; racing 57-61 fps, frame avg 16.1-17.8ms,
  max ~20ms. Full 360x360 RGB565 double-buffer PSRAM, DMA overlapped.
- Encoder: BOTH pins fire per detent (A falling, B falling ~10-20ms later);
  pair-order decode works both directions (detents +13/-2 swings in log).
  Occasional spurious opposite "single" from B bounce after pair — debounce
  tuning candidate. Raw edges logged ENC_RAW, decoded ENC_DETENT.
- Erik first run: started via knob, collected 6 cones in first line,
  cruise 88-89 kmh, steering responsive both ways.

## Known rough edges
- No IMU on this unit (M0) — no tilt. Boost meter can read 1.04 for a frame.
- Steering direction/sensitivity + centrifugal strength need Erik feel pass.
- Cart/HUD look unverified by camera — Erik's eyes are the confirm.
- TE GPIO19 not used for pacing yet (fps already ~60).

## Rebuild / reflash
call C:\Espressif\v6.1\esp-idf\export.bat
cd /d F:\Ai\elfoffroad-knob-m0\proj
idf.py build
python -m esptool --chip esp32s31 -p COM19 -b 460800 --before default-reset --after hard-reset write-flash --flash-mode dio --flash-size 16MB --flash-freq 80m 0x10000 build\elfoffroad_knob_m0.bin
Serial: python F:\Ai\elfoffroad-knob-m0\capture_slice.py 16  (RESETS device)
Wi-Fi/BT/lwIP still excluded in CMakeLists — remove for M5 leaderboard.

## Next
Erik feel verdict -> tuning pass (steer gain/decay, centrifugal, cruise
speed, encoder bounce) or M3 trail loop (races/Heat/mods/camp arc-menu).

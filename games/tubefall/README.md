# TUBEFALL — knob tube flyer

Game #5 for the Guition JC3636F118C ESP32-S31 knob (launcher slot ota_5 @0xB20000).

Pseudo-3D flight through a metal tube: ship rides the inner wall, knob
rotates it around the circumference to thread laser gates, barrier arcs,
rotating spokes, mines, iris rings, electric arcs and moving blockers.
Tap = boost + phase through one obstacle (cooldown meter), hold = brake
slow-mo (meter). Gear = settings/launcher; touch held at boot = launcher.

6 sectors (Neon Dock, Reactor Run, Void Garden, Cryo Shaft, Magma Core,
Event Horizon) with palettes/speed/density ramps, then endless. Orbs,
score rings, near-miss bonuses; powerups shield/slow-mo/ghost/magnet/
repair/2x. Points bank on death/clear into NVS namespace `tubefall` (v1):
hi, best dist/level, unlocked sectors, bank, owned unlocks, skin.
Unlocks: 3 ship skins (300/600/1200), Aegis start shield (500),
Boost Cap+ (450), Magnet Core (700), Score Amp +50% (1000), Hull +50 (800).
Shared settings in `knob` namespace (vol/mode/buzz/bright).

## Graphics / realism
Baked once per sector into 16 PSRAM scroll-phase frames: metal panels
with seams/bevels, rivets, vents, hazard chevrons, longitudinal light
strips, scratches/wear/grime, nebula vanishing point + stars, depth fog,
rim glow, filmic grade, Bayer dither (no banding). Per frame = memcpy +
sprites: volumetric laser beams (white core, bloom halo, flicker, light
spill on wall), shaded glass-canopy ship with specular streak + engine
flame, speed-line particles, sparks, shockwaves, near-miss streaks.
No sqrt/atan2 in the hot loop. STATS serial line reports fps/render_ms.

Audio: synth engine/wind pitch by speed, laser zap, near-miss whoosh,
crash, pickup, boost, sector-clear fanfare to PCM5100A jack
(I2S1 48k APLL slot32, XSMT GPIO50). Buzzer parked. DRV2605L haptics.

## Build / flash
- Build: `build-tubefall.ps1` (ESP-IDF v6.1, esp32s31 preview), log `build.log`.
- Flash app only to ota_5: esptool write-flash 0xB20000 proj\build\tubefall_knob.bin
  (verify MAC 1c:29:04:d0:6a:b6 on COM19 first; never write nvs).
- Host preview: `gcc -DTUBE_HOST -O2 proj/main/main.c -lm` renders
  title/gameplay/lasergate PPMs + logic tests + render bench.

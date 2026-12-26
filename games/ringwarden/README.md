# RINGWARDEN — knob arena shooter (Guition JC3636F118C, ESP32-S31)

Tempest-meets-Geometry-Wars built for the round display. The arena IS the
screen: your ship rides the outer ring, enemies spiral out from the core.
Barf's pick for Erik's second knob game, 2026-12-25. NOT flashed yet —
parent sequences flashing after ElfOffRoad audio/BT work on COM19.

## Controls
- **Knob turn** = move ship around ring via shared `knob_controls`
  module (direction-switch encoder, A=GPIO7/B=GPIO6, 1.5ms debounce;
  CW knob = clockwise ship; 1:1 slow, velocity gain capped 1.8x)
- **Touch left half** (outside center disc) = FIRE (hold, first contact)
- **Touch right half** (outside center disc) = DASH/PHASE (invulnerable
  burst in last knob direction, 1.15s cooldown)
- **Hold touch center disc** (r=70) 0.25s = NOVA bomb (when charge arc
  full; kills everything on screen, 18 dmg to boss)
- **Gear top-right** = settings/pause (volume, audio mode, buzzer,
  brightness; knob = volume while open; NVS persisted)

## Game
- 5 enemy types: chaser (cyan), weaver (magenta, sine spiral), dart
  (orange, fast), tank (red hex, HP), splitter (green, splits into darts)
- Enemies reaching the ring breach your hull (-7); ramming your ship -15/-22
- Powerups drift outward, collect at the ring: S spread, R rapid,
  O shield, N nova charge, + repair
- Combo multiplier up to x8 (3s refresh), floating score text
- Boss every 5 waves: rotating core, 4 weak-point nodes (only node hits
  damage it; core body absorbs shots), radial orb volleys, add spawns
- Title attract mode (AI demo), 3-2-1-GO, game over, slow-mo death,
  NVS high score with 3-letter initials entry (knob cycles, touch confirms)

## Graphics / 60fps budget
"HD" within hardware truth: 360x360 RGB565 full redraw, pre-rendered
fbm nebula + vignette + baked core glow background (memcpy per frame),
analytic-AA glow rings/lines (radial falloff, saturating additive),
shaded polygon sprites with highlights, 512-particle additive system
(explosions, engine trail, muzzle, nova shockwave), parallax twinkle
stars, screen shake, hit-flash vignette, HUD arcs (hull left, nova right).
Entity caps: enemies 64, bullets 128, enemy orbs 64, particles 512.
Budget: render target <=8ms + QSPI 80MHz DMA push 8ms overlapped
(double buffer, measured on ElfOffRoad) = 60fps with headroom. Frame
pacing caps at ~64fps. Verify on device via STATS line (below) — host
render bench (x86) measured 1.87ms/frame at 30 enemies/407 particles,
which does NOT prove device timing.

## Audio
No speaker on F118. Code synth (24kHz, upsampled) -> PCM5100A 3.5mm jack,
I2S1 48kHz APLL slot32/ws32, XSMT GPIO50 unmute after start (factory
config): driving A-minor bass arp + hats/kick/snare/pad, intensity by
state (title/play/boss), zap/boom/powerup/nova/hit/dash SFX, ducking.
Buzzer GPIO44 LEDC note queue mirrors SFX so the puck itself makes noise
unplugged. BT A2DP not implemented here (ElfOffRoad first; future port).

## Build (no flash in this task)
```
call C:\Espressif\v6.1\esp-idf\export.bat
cd /d F:\Ai\ringwarden-knob\proj
idf.py set-target esp32s31 --preview   (first time only)
idf.py build
```
App fits 1MB factory partition @0x10000 (see build log for exact size).

## Flash + verify (parent runs when COM19 is free)
1. Chip-id verify MAC 1c:29:04:d0:6a:b6 on the knob's port (was COM19).
2. `python -m esptool --chip esp32s31 -p COM19 -b 460800 --before
   default-reset --after hard-reset write-flash --flash-mode dio
   --flash-size 16MB --flash-freq 80m 0x10000 build\ringwarden_knob.bin`
   Hash verified. NOTE: this replaces ElfOffRoad on the puck; reflash
   ElfOffRoad bin to switch back (both 1MB app slot, NVS namespaces
   separate: "ringfall" vs ElfOffRoad's, bests/settings survive).
3. Serial capture ~15s (resets device): expect boot banner, LCD/I2C/
   BUZZER/AUDIO lines, TITLE attract, STATS fps>=58 frame_ms avg<=16.6.
4. Erik playtest: knob direction (CW = clockwise?), fire/dash/nova feel,
   buzzer volume, jack music, boss node readability, difficulty curve.

## STATS format (1Hz)
STATS fps= frame_ms avg= max= render_ms avg= max= pushwait_ms=
pushdma_ms= q= state= wave= score= health= enemies= bullets= parts=
combo= nova= det_s= enc_total= enc_rate= gain= touch_int= audio=
aud_under= aud_peak= aud_wr_fail= heap_int= heap_psram=

## Host preview
`gcc -O2 -DRINGWARDEN_HOST -o ringwarden-host proj/main/main.c -lm &&
./ringwarden-host` renders ringwarden-{title,gameplay,boss}.ppm from the
exact device draw code + render/audio bench.

# VAULTBREAKER — knob safe-cracking game

Game #4 for the Guition JC3636F118C ESP32-S31 knob (launcher slot ota_3).
Crack combination safes by feel: the knob is the dial, haptics are the
stethoscope.

## Controls
- **Knob**: turn the dial. Slow = 1 number/detent (precise), fast spin
  multiplies gain (velocity-aware) for sweeping the dial.
- HUD says TURN RIGHT / LEFT for the current tumbler (classic alternating
  combination). Clicks sharpen and pitch up as you approach the gate;
  haptic tick gets stronger. Stop inside the tolerance zone, then
  **reverse 2 detents to set the tumbler** (clunk + light).
- Overshoot = scrape. Wrong-way travel and fast spinning raise the
  GUARD meter; full guard or timer out = busted.
- **Touch tools** (limited uses): STETHOSCOPE (waveform + stronger
  clicks 6s), X-RAY (reveals gate zone 2.2s), DRILL (skip tumbler,
  +guard, loud), LISTEN (direction + distance hint). Tap dial center
  for a free weak proximity beep.
- **Gear** (top-right): settings/pause — volume (knob too), audio mode,
  buzzer, brightness, LAUNCHER return. Touch held at boot also returns
  to the launcher.

## Vaults
Piggy Bank -> Office Safe -> Jewelry Vault -> Bank Vault ->
Federal Reserve -> ORC Black Vault. 3-5 tumblers, tolerance tightens
3.0 -> 1.0 numbers, decoy gates click falsely from vault 2 up, guard
rate and loot scale. Hi-score, unlocked vaults and cracked count in
NVS namespace `vaultbreaker`; shared settings in `knob` namespace.

## Encoder (fast-spin fix)
ISR edge capture on GPIO7/6 with microsecond timestamps into a 256-entry
ring; alternating-pin state-machine decode, 1.5ms debounce, 3ms
completing-pin guard, NO 50ms suppression. Counts detents to
60-90/sec; detent rate reported in STATS and drives dial gain.
Same pattern should be ported to RINGWARDEN/ElfOffRoad/Signal Hunter.

## Build / flash (parent sequences flashing)
- Build: `build-vaultbreaker.ps1` (ESP-IDF v6.1, esp32s31), log at
  `F:\Ai\vaultbreaker-knob\build.log`.
- Launcher install: write `proj\build\vaultbreaker_knob.bin` to ota_3
  @0x720000 (6-slot table in proj\partitions.csv). Standalone test:
  bootloader @0x2000, partition-table @0x8000, ota_data_initial
  @0x10000, app @0x20000 (factory) per build flash_args.
- Verify serial: banner, TITLE attract, STATS fps>=58, det_rate rises
  on fast spin, gate arm/set on reverse.
- Host preview: `gcc -DVAULT_HOST -O2 main.c -lm` renders PPMs +
  logic tests (gate arm/set, wrong-way guard, drill) + render bench.

## Audio
Synth clicks (pitch = proximity), tumbler clunk, scrape, alarm,
loot fanfare to PCM5100A jack (I2S1 48k APLL slot32, XSMT GPIO50);
buzzer GPIO44 mirrors clicks/clunks. No speaker on F118.

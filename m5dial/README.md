# THE DIAL ORCADE — M5Dial port

Eight games. One dial. One button.

This is the M5Stack **M5Dial** port of THE DIAL ORCADE, living on the
`m5dial` branch under `m5dial/`. The Guition knob build on `main`
(ESP32-S31, 360×360) is untouched and its installer/bins do **not**
work here: different chip, different flash size, different partition
map, bootloader at a different offset.

| Launcher | ElfOffRoad | RINGWARDEN | SIGNAL HUNTER |
|---|---|---|---|
| ![Launcher](screenshots/m5dial-launcher.png) | ![ElfOffRoad](screenshots/m5dial-elfoffroad.png) | ![RINGWARDEN](screenshots/m5dial-ringwarden.png) | ![SIGNAL HUNTER](screenshots/m5dial-signal-hunter.png) |
| **VAULTBREAKER** | **RINGBREAK** | **TUBEFALL** | **SPAGHETTI SMITH** |
| ![VAULTBREAKER](screenshots/m5dial-vaultbreaker.png) | ![RINGBREAK](screenshots/m5dial-ringbreak.png) | ![TUBEFALL](screenshots/m5dial-tubefall.png) | ![SPAGHETTI SMITH](screenshots/m5dial-spaghetti.png) |
| **GRAND THEFT DIAL** | | | |
| ![GRAND THEFT DIAL](screenshots/m5dial-gta7.png) | | | |

Screenshots are 240×240 host renders of the actual game code.

## Status

- Launcher + all 8 games build with ESP-IDF 5.5.4 and fit their
  partitions (sizes below).
- Launcher menu measured at **17 fps** on hardware. That is the
  honest number today, not 60 — see Compromises.
- Per-game frame rates on hardware: **TBD**, not yet measured.
  Do not quote the knob build's fps for this port.
- The bench unit enumerated as **COM33** on the dev PC. That is an
  example only: your port and MAC will differ. The installer prints
  the MAC it finds and asks you to confirm it before flashing; no
  specific unit's MAC is recorded in this repo.

## Hardware specs

| Part | Detail |
|---|---|
| MCU | ESP32-S3FN8, dual-core Xtensa LX7 @ 240 MHz |
| Flash | 8 MB (QIO, 80 MHz) |
| PSRAM | **none** — everything lives in internal SRAM |
| LCD | GC9A01 240×240 round, SPI (DC4 MOSI5 SCK6 CS7 RST8 BL9) |
| Touch | FT3267 @ I2C 0x38 (SDA11 SCL12 INT14) |
| Encoder | Quadrature A41 B40, 16 detents / 64 pulses per rev |
| Button | GPIO42, active-low (encoder press) |
| Buzzer | GPIO3 piezo (LEDC) — the only audio output |
| Power | HOLD GPIO46, driven high to latch battery power |
| RTC | BM8563 @ I2C 0x51 (driver in HAL, unused by launcher) |
| RFID | WS1850S @ I2C 0x28, IRQ10, RST8 shared with LCD RST (unused) |
| USB | USB-C, USB-Serial-JTAG console |

## Architecture

- **Shared HAL** — `components/m5dial_hal/` (`m5dial_hal.c/.h` +
  `knob_controls.c/.h`). Power latch, GC9A01 LCD, I2C, FT3267 touch,
  quadrature encoder, button, piezo buzzer + PCM audio, RTC. The
  `kc_*` controls API matches the knob build, so game logic ports
  with minimal changes. Haptics are a no-op (no motor on M5Dial).
- **360-virtual rendering** — scene layout, icons, text and touch
  hit-testing stay in the knob build's 360×360 coordinate space;
  drawing primitives scale 2/3 into the real 240×240 framebuffer.
  Touch returns 360-virtual coordinates (panel × 1.5). Launcher and
  game logic are essentially the knob logic; the rasteriser changed.
- **Memory (no PSRAM)** — one 240×240×2 framebuffer is 115,200 B of
  internal SRAM. The launcher tries a second buffer for DMA overlap
  and falls back to single-buffer synchronous pushes if the heap
  refuses (boot log / STATS shows `nfb=`). Games run single-buffer.
- **LCD push** — full frame over 80 MHz SPI, ~11.5 ms on the wire.
  That plus scaled software rendering is the frame-rate ceiling.
- **Audio** — one piezo, two modes sharing an LEDC channel: buzzer
  notes, and PCM music (40 kHz carrier, duty = sample, 48 kHz stereo
  input downmixed/downsampled into a ring). SFX wins over music.
- **Settings/saves** — NVS, `m5`-prefixed namespaces (launcher:
  `m5knob`), separate from the knob build's namespaces.
- **Slots** — launcher in the factory partition; each game is its
  own OTA app partition. The launcher validates a slot before
  booting it and refuses empty/invalid slots. Games mark themselves
  valid and re-arm the factory launcher as the next boot partition,
  so any reset or power-cycle returns to the launcher.

Layout:

```
m5dial/
  README.md                  this file
  PORTING.md                 original porting notes + first-flash checklist
  install_m5dial.py          cross-platform installer (see Flashing)
  screenshots/               240x240 host renders
  components/m5dial_hal/     shared HAL + knob_controls
  launcher/proj/             launcher ESP-IDF project
  games/
    GAMES-A-PORT-NOTES.md    notes for Elf/Ringwarden/Signal/Vault
    elfoffroad/proj/         slot 1 (ota_0)
    ringwarden/proj/         slot 2 (ota_1)
    signal-hunter/proj/      slot 3 (ota_2)
    vaultbreaker/proj/       slot 4 (ota_3)
    ringbreak/proj/          slot 5 (ota_4)
    tubefall/proj/           slot 6 (ota_5)
    spaghetti/proj/          slot 7 (ota_6)
    gta7/proj/               slot 8 (ota_7, GRAND THEFT DIAL)
```

Each `proj/` is a self-contained ESP-IDF project:
`CMakeLists.txt` (points `EXTRA_COMPONENT_DIRS` at
`../../components` from the launcher, `../../../components` from a
game), `partitions.csv`, `sdkconfig.defaults`, and `main/main.c`.

## Partition map (8 MB)

Identical `partitions.csv` in every project.

| Partition | Offset | Size | Contents |
|---|---|---|---|
| nvs | 0x9000 | 0x6000 | settings + saves |
| phy_init | 0xF000 | 0x1000 | RF calibration |
| otadata | 0x10000 | 0x2000 | OTA boot selection |
| factory | 0x20000 | 0x100000 (1 MB) | launcher |
| ota_0 | 0x120000 | 0xC0000 (768 KB) | ElfOffRoad |
| ota_1 | 0x1E0000 | 0xC0000 (768 KB) | RINGWARDEN |
| ota_2 | 0x2A0000 | 0xC0000 (768 KB) | SIGNAL HUNTER |
| ota_3 | 0x360000 | 0xC0000 (768 KB) | VAULTBREAKER |
| ota_4 | 0x420000 | 0xC0000 (768 KB) | RINGBREAK |
| ota_5 | 0x4E0000 | 0xC0000 (768 KB) | TUBEFALL |
| ota_6 | 0x5A0000 | 0xC0000 (768 KB) | SPAGHETTI SMITH |
| ota_7 | 0x660000 | 0xC0000 (768 KB) | GRAND THEFT DIAL |
| assets | 0x720000 | 0xE0000 | remainder (unused) |

768 KB per game (vs 1.5 MB on the knob) and no PSRAM are the two
big porting constraints. Current build sizes, all fitting:

| App | Bin | Bytes |
|---|---|---|
| Launcher | `m5dial_launcher.bin` | 884,624 / 1,048,576 |
| ElfOffRoad | `m5dial_elfoffroad.bin` | 368,512 / 786,432 |
| RINGWARDEN | `m5dial_ringwarden.bin` | 401,456 / 786,432 |
| SIGNAL HUNTER | `m5dial_signal_hunter.bin` | 356,672 / 786,432 |
| VAULTBREAKER | `m5dial_vaultbreaker.bin` | 356,096 / 786,432 |
| RINGBREAK | `m5dial_ringbreak.bin` | 409,312 / 786,432 |
| TUBEFALL | `m5dial_tubefall.bin` | 393,024 / 786,432 |
| SPAGHETTI SMITH | `m5dial_spaghetti.bin` | 437,312 / 786,432 |
| GRAND THEFT DIAL | `m5dial_gta7.bin` | 437,312 / 786,432 |

## Controls

- **Twist** the dial: move selection / steer / aim, per game.
  16 detents per revolution is coarse; a fast spin streams
  multiple cards by design.
- **Press** the dial (GPIO42 button): launch the selected game;
  in settings it acts as CLOSE; in games it is the primary action
  where a tap-centre equivalent is needed.
- **Touch**: tap side cards to select, tap the gear (top-right)
  for settings, tap settings rows. Touch coordinates are mapped
  into the same 360-virtual space the UI is drawn in.
- **Escape to launcher**: hold button or touch ~600 ms at power-on
  while a game is booting, or use the game's LAUNCHER setting.
- No other buttons. That is the whole input surface, same as the
  knob build, plus the press the knob never had.

## Build (ESP-IDF 5.5.4)

Requires ESP-IDF **v5.5.4** with the ESP32-S3 toolchain installed.
The code uses only stable 5.5 APIs; other 5.5.x releases will
probably work but 5.5.4 is what these bins were built with.

Windows (ESP-IDF PowerShell / cmd with the environment exported):

```powershell
cd m5dial\launcher\proj
idf.py -B build_m5dial set-target esp32s3
idf.py -B build_m5dial build
```

macOS / Linux:

```sh
. $HOME/esp/esp-idf-v5.5.4/export.sh
cd m5dial/launcher/proj
idf.py -B build_m5dial set-target esp32s3
idf.py -B build_m5dial build
```

Repeat in each `games/<name>/proj`. Notes:

- `set-target esp32s3` generates `sdkconfig` from
  `sdkconfig.defaults` (240 MHz, QIO 80 MHz, 8 MB flash, no
  PSRAM, USB-Serial-JTAG console, custom partition table).
  `sdkconfig` itself is a build artifact and is not in the repo.
  If you change `sdkconfig.defaults`, remove the stale `sdkconfig`
  and re-run `set-target`.
- Outputs land in `proj/build_m5dial/`: the app bin
  (`m5dial_<name>.bin`), plus `bootloader/bootloader.bin`,
  `partition_table/partition-table.bin` and
  `ota_data_initial.bin` (from the launcher build).
- Host screenshots: the launcher and some games compile on a PC
  with their host defines (e.g. `-DLAUNCHER_HOST`, `-DELF_HOST`)
  and render 240×240 PPMs. That is where `screenshots/` came from.

## Flashing

Easiest: the installer. Python 3.8+, Windows/macOS/Linux, only
dependency is esptool (it offers to pip-install it).

```sh
python install_m5dial.py --dry-run     # print the plan, touch nothing
python install_m5dial.py               # auto-detect port, confirm, flash
python install_m5dial.py --port COM33  # explicit port (example only)
python install_m5dial.py --skip-games  # launcher + tables only
python install_m5dial.py --dir ./bins  # local .bin folder
```

What it does, in order:

1. Finds the serial port (or takes `--port`).
2. Resolves bins: local files first — release names
   (`m5dial-slot1-elfoffroad-ota0-0xA0000.bin`, …) or raw build
   outputs (`m5dial_elfoffroad.bin`, `bootloader.bin`, …) in
   `--dir` (default: next to the script) — then downloads anything
   missing from the `m5dial-v1.0` GitHub release when published.
3. Verifies SHA-256 hashes if a `SHA256SUMS.txt` is available
   locally or on the release. Optional, but a mismatch refuses
   to flash.
4. Probes the chip with esptool as **esp32s3** and requires
   **8 MB** detected flash. Pointing it at the Guition knob or
   any other board fails here, before anything is written.
   It prints the MAC — confirm it is your M5Dial.
5. Requires you to type `FLASH` exactly.
6. Writes everything in one `write_flash` (QIO, 80 MHz, 8 MB).
   NVS (settings/saves) is not erased.

Flash offsets (also the manual esptool layout):

| Offset | File (release name) | Local build output |
|---|---|---|
| 0x0 | `m5dial-bootloader-0x0.bin` | `bootloader/bootloader.bin` |
| 0x8000 | `m5dial-partition-table-0x8000.bin` | `partition_table/partition-table.bin` |
| 0x10000 | `m5dial-ota-data-initial-0x10000.bin` | `ota_data_initial.bin` |
| 0x20000 | `m5dial-launcher-factory-0x20000.bin` | `m5dial_launcher.bin` |
| 0x120000 | `m5dial-slot1-elfoffroad-ota0-0x120000.bin` | `m5dial_elfoffroad.bin` |
| 0x1E0000 | `m5dial-slot2-ringwarden-ota1-0x1E0000.bin` | `m5dial_ringwarden.bin` |
| 0x2A0000 | `m5dial-slot3-signal-hunter-ota2-0x2A0000.bin` | `m5dial_signal_hunter.bin` |
| 0x360000 | `m5dial-slot4-vaultbreaker-ota3-0x360000.bin` | `m5dial_vaultbreaker.bin` |
| 0x420000 | `m5dial-slot5-ringbreak-ota4-0x420000.bin` | `m5dial_ringbreak.bin` |
| 0x4E0000 | `m5dial-slot6-tubefall-ota5-0x4E0000.bin` | `m5dial_tubefall.bin` |
| 0x5A0000 | `m5dial-slot7-spaghetti-smith-ota6-0x5A0000.bin` | `m5dial_spaghetti.bin` |
| 0x660000 | `m5dial-slot8-grand-theft-dial-ota7-0x660000.bin` | `m5dial_gta7.bin` |

Note the bootloader offset: **0x0** on ESP32-S3. The knob build's
0x2000 bootloader offset does not apply here.

> **Warning:** flashing overwrites the factory M5Dial firmware
> (demo/RFID/RTC apps). Back it up first if you want a way back,
> e.g. `esptool --chip esp32s3 --port <port> read_flash 0 0x800000
> m5dial-factory-backup.bin`.

## Compromises vs the knob build

Read this before flashing. The M5Dial is a smaller, slower target
and the port is honest about it:

- **Frame rate**: launcher menu measured **17 fps** on hardware.
  240×240 full-frame pushes over SPI plus 2/3-scaled software
  rendering in internal SRAM is the bottleneck. Per-game fps is
  **TBD** (not yet measured) — expect playable, not the knob's
  ~60 fps.
- **No Bluetooth in ElfOffRoad**: the knob build's A2DP audio is
  stripped entirely on M5Dial. The settings pill says
  `NO BT ON M5`. There is no headphone jack either.
- **Signal Hunter is SIM only**: no USB host / RTL-SDR path on
  this build. It is labelled SIM ONLY on title, HUD and settings.
  The knob build's esp-rtl-sdr component is not included here.
- **Buzzer audio only**: all music and SFX come out of the GPIO3
  piezo. PCM music is downmixed to a PWM duty cycle on a buzzer;
  fidelity is what it is. Quiet arp in the launcher, SFX wins
  over music in games.
- **No haptics**: no vibration motor on M5Dial; calls are no-ops.
- **Smaller everything**: 240×240 panel (UI drawn in 360-virtual,
  scaled down), 768 KB game slots (vs 1.5 MB), no PSRAM
  (framebuffer + background alone are ~230 KB of internal SRAM
  in some games; heap headroom is tight).
- **Coarser encoder**: 16 detents/rev. Fast spins stream cards.
- **RFID/RTC unused**: HAL has the RTC reader; neither peripheral
  is used by the launcher or games yet. RFID reset shares GPIO8
  with LCD reset — see `PORTING.md` before adding RFID code.

## Further reading

- `PORTING.md` — hardware pinmap, architecture detail, risks and
  the first-flash checklist (panel inversion, touch XY swap, SPI
  speed, encoder direction, HOLD pin).
- `games/GAMES-A-PORT-NOTES.md` — per-game port notes for
  ElfOffRoad, RINGWARDEN, SIGNAL HUNTER and VAULTBREAKER.

## License

AGPL-3.0, same as the rest of THE DIAL ORCADE. See `../LICENSE`.

## Display + encoder fixes (2026-12-26)

- GC9A01 init now matches M5GFX (OrcDial-proven): gamma table
  lengths, TEON parameter, DISPON -> INVON -> COLMOD -> MADCTL
  order, backlight PWM 44.1 kHz, SPI 80 MHz. Solid colors and
  quadrants verified clean on hardware; slight diagonal banding
  remains visible on solid fills and is accepted for now.
- Encoder ISR velocity EMA is integer-only. The previous float
  math in the GPIO ISR caused a coprocessor-exception panic
  (blackout reboot to launcher) when spinning the dial.
- Launcher + all 8 games rebuilt, flashed and digest-verified
  on the bench M5Dial; all 8 slots valid, launcher menu 17 fps.


## Exit/gear/boot + playtest pass (2026-12-26)

- **Boot**: launcher is home. A game marks valid and re-arms factory
  as next boot; reset/power-cycle always lands in the launcher.
  Launcher auto-launch is session-only, never restored from NVS.
- **Exit**: 5 s button hold in any game (rim progress ring +
  countdown, beeps, release cancels), gear-tap settings LAUNCHER row,
  or 1.2 s button hold opens settings (touch fallback). Centre-touch
  hold is deliberately not an exit: it is brake/handbrake/nova.
- **Gear/settings**: HAL composites a native-240 gear into every
  game frame and owns the settings overlay (volume, brightness,
  touch sensitivity, wheel gain/direction live; WiFi/calibrate reboot
  into the launcher screens that own those stacks).
- **Feel**: encoder base step 2.0x/detent slow, velocity curve to
  ~11x fast spin (cap ~12x), menus 1 detent = 1 step.
- **Graphics**: same procedural art as the knob build, scaled
  360->240, now with a native-240 grade (+25% saturation, +6%
  contrast in `C()`), minimum HUD text scale, and background dither
  against 565 banding. Not regenerated art.
- **Audio**: piezo single-voice budget in the HAL: silence is duty 0
  (not a 40 kHz square), DC/low-drone high-pass, deadband gate,
  soft-limited duty swing, buzzer notes rate-limited (~7/s) with
  decay envelope and a 700 ms watchdog. ElfOffRoad engine is a
  gated putter under the melody, not a continuous drone.
- **SIM console**: serial playtest injection in every app
  (`sim enc|touch|btn|gear|shot|state|exit`), used for the
  scripted per-game playtest (fps, input response, gear/settings,
  exit paths, screenshots).

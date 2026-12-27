# The Dial Orcade â€” M5Dial Port

> **Update:** this file is the original porting record. The port has since
> been flashed and measured (launcher menu 17 fps on hardware; per-game
> fps TBD). Current status, build and flashing instructions live in
> [README.md](README.md). The layout below now lives under `m5dial/` in
> this repo on the `m5dial` branch.


Status: HAL + launcher built (m5dial_launcher.bin 326,880 B, fits
512KB factory with 197,408 B / ~38% free), NOT flashed. Dev unit enumerated as COM33 on the bench PC (example only; port and MAC will differ on yours)
(ESP32-S3, 8MB, MAC recorded on the bench unit only (not published)) untouched by this work.
Branch plan: `m5dial` later; `main` (Guition knob) untouched.
Source tree: originally a sibling working tree of `the-dial-orcade`;
whose launcher source this was adapted from; build dirs and dated
backup files were not copied, nothing was deleted anywhere).

## Hardware (M5Stack official M5Dial pinmap)

| Part | Detail |
|---|---|
| MCU | ESP32-S3FN8, 8MB flash, **no PSRAM**, 240MHz |
| LCD | GC9A01 240x240 round, SPI DC4 MOSI5 SCK6 CS7 RST8 BL9 |
| Touch | FT3267 @ I2C 0x38, SDA11 SCL12 INT14 |
| Encoder | quadrature A41 B40, 16 detents / 64 pulses per rev |
| Button | GPIO42 active-low (encoder press) |
| Power | HOLD GPIO46, drive high to latch battery power |
| Buzzer | GPIO3 piezo (LEDC) |
| RTC | BM8563 @ 0x51 |
| RFID | WS1850S @ 0x28, IRQ10, RST8 (**shared with LCD RST**) |
| USB | USB-C serial/JTAG console |

## Layout

```
dial-orcade-m5dial/
  PORTING.md                  this file
  components/m5dial_hal/
    m5dial_hal.h/.c           power, LCD, I2C, button, buzzer, PCM audio, RTC
    knob_controls.h/.c        same kc_* API as knob build, M5Dial impl
    CMakeLists.txt
  launcher/
    build_m5dial.ps1/.log     build script + log
    proj/                     adapted copy of the-dial-orcade/launcher/proj
      CMakeLists.txt          EXTRA_COMPONENT_DIRS -> ../../components
      partitions.csv          8MB table (below)
      sdkconfig.defaults      esp32s3, 8MB, no PSRAM, 240MHz
      main/main.c             launcher (360-virtual scene, 240 fb)
      main/CMakeLists.txt     REQUIRES m5dial_hal ...
      build_m5dial/           build output (m5dial_launcher.bin)
  probe/                      pre-existing COM33 probe dumps (untouched)
```

Games reuse the same HAL: add `components/` to a game's
`EXTRA_COMPONENT_DIRS`, link `m5dial_hal`, keep 360-virtual layout.

## Architecture

- **Virtual coordinates.** Scene layout, icons, text positions and
  touch hit-testing stay in the knob build's 360x360 space. Drawing
  primitives (`add_px`/`blend_px`/`span`/`add_span`, plus the direct
  row loops in `ring_glow`/`panel`) scale coordinates 2/3 into the
  240x240 framebuffer. Background is pre-rendered directly at 240
  (noise maths in virtual coords). Touch returns 360-virtual coords
  (panel x1.5). Net effect: launcher logic is byte-for-byte the knob
  logic; only the rasteriser changed.
- **Memory (no PSRAM).** fb + bg are 240x240x2 = 115,200 B each in
  internal SRAM. The launcher allocates fb[0] + bg first, then tries
  fb[1] for double-buffer DMA overlap; if heap refuses, it runs
  single-buffer with `m5_lcd_wait()` before each render. Mode prints
  at boot and in STATS (`nfb=`). 3 buffers = 345,600 B is borderline
  for S3 internal heap, so expect `nfb=1` is possible â€” that is a
  supported mode, not an error.
- **LCD push.** `m5_lcd_push()` is synchronous (shared HAL contract):
  CASET/RASET + full 115,200 B frame at 80MHz SPI (~11.5 ms wire),
  returns after DMA completes. `m5_lcd_push_async()` is the
  double-buffer variant (waits previous DMA, queues, returns in
  flight; render into the other fb, `m5_lcd_wait()` before reuse).
  Launcher uses async when nfb=2, sync when nfb=1.
  `m5_lcd_init(bright_pct)` and `m5_lcd_init()` (=100%) both compile. Fallback if 80MHz sparkles on a unit: lower
  `M5_LCD_SPI_HZ` (40MHz = ~23 ms/frame) or split into two 240x120
  strips â€” noted in `m5dial_hal.c`.
- **Encoder.** GPIO ISR on both pins, x4 quadrature table, detent
  every 4 pulses, CW positive, EMA velocity. Bounce nets to zero by
  construction. Sign flip: `KC_ENC_DIR_SIGN` in `knob_controls.c`.
- **Touch.** FT3267 regs 0x02..0x06, first-contact immediate, 100 ms
  release latch (same feel as knob CST816 path). **XY swap is ON by
  default** (`KC_TOUCH_SWAP_XY 1`) per hardware report; invert flags
  beside it. One-line fix if a unit tracks rotated/mirrored.
- **Audio.** One piezo, two modes sharing LEDC timer1/ch1: buzzer
  notes (freq = note) and PCM music (40 kHz carrier, duty = sample,
  24 kHz esp_timer tick; input is 48 kHz stereo per shared contract,
  downmixed + downsampled x2 into a 4096-sample ring). NOTE: ports
  sending 24 kHz frames (seen in gta7/ringbreak drafts) will play
  double-speed/gappy until they upsample x2 like the launcher.
  `m5_audio_write()` paces the caller when the ring is full and drops
  music while a buzzer note sounds (SFX wins). The launcher arp runs
  at half the jack build's amplitude; piezo fidelity is what it is.
- **Button.** Press = tap centre (launch selected / CLOSE in
  settings). Touch still works for gear/settings rows/side cards.
- **Haptics:** none on M5Dial; `haptic()` is a no-op, call sites kept.
- **Settings:** NVS namespace `m5knob` (vol/mode/buzz/bright/last/auto),
  separate from the knob's `knob` namespace.
- **RTC:** `m5_rtc_read()` (BM8563) provided, unused by launcher.

## Partitions (8MB)

```
nvs      0x9000   0x6000
phy_init 0xf000   0x1000
otadata  0x10000  0x2000
factory  0x20000  0x80000   512KB launcher
ota_0..7 0xA0000+ 0xC0000  768KB each (8 game slots)
assets   0x6A0000 0x160000  1408KB remainder
```

Games must fit 768KB (vs 1.5MB on the knob) â€” the big porting
constraint after RAM. Launcher bin must fit factory 512KB.

## Build

ESP-IDF 5.5.4 installed framework
(installed ESP-IDF v5.5.4 framework; a bare v5.5.2 source tree is a
bare source tree without matching installed tools, and the knob's
v6.1 preview env targets ESP32-S31 â€” 5.5.4 is the closest working
env; code uses only stable 5.5 APIs).

```
cd m5dial\launcher\proj; idf.py -B build_m5dial set-target esp32s3; idf.py -B build_m5dial build
# = export.bat + idf.py -B build_m5dial set-target esp32s3 + build

> **Update:** this file is the original porting record. The port has since
> been flashed and measured (launcher menu 17 fps on hardware; per-game
> fps TBD). Current status, build and flashing instructions live in
> [README.md](README.md). The layout below now lives under `m5dial/` in
> this repo on the `m5dial` branch.

```

Host screenshot: `gcc -O2 -DLAUNCHER_HOST main.c -lm` renders
240x240 PPMs with fake slot data.

## Risks / first-flash checklist (in order)

1. **INVON**: GC9A01 init sends 0x21 (inversion on), standard for
   these round panels. If colours look inverted, change to 0x20 in
   `m5_lcd_init()`. If red/blue swap, MADCTL 0x36: 0x08 -> 0x00.
2. **Touch swap**: `KC_TOUCH_SWAP_XY 1` assumed. Tap gear (top-right)
   and side cards; if rotated/mirrored flip swap/invert flags.
3. **SPI 80MHz**: watch for sparkle/tearing; drop `M5_LCD_SPI_HZ`
   to 60/40MHz if seen. Frame rate ceiling is wire-bound anyway
   (~11.5 ms push + render; 60 fps only with nfb=2 overlap).
4. **Heap / nfb**: check boot log `nfb=` and `heap_int_free`.
   nfb=1 still works (serial render+push, lower fps).
5. **Encoder direction**: CW must move selection right/next;
   flip `KC_ENC_DIR_SIGN` if reversed. 16 detents/rev is coarse â€”
   fast spin streams multiple cards by design.
6. **Audio tick cost**: 24 kHz esp_timer callback on the timer task;
   watch STATS fps/aud_under. If it starves, drop to 12 kHz tick
   consuming 2 samples averaged.
7. **RFID RST shared with LCD RST (GPIO8)**: LCD init resets the
   WS1850S. Any future RFID init must run after `m5_lcd_init()`.
8. **HOLD GPIO46**: asserted first in `app_main`; on battery the
   unit dies at boot if this regresses. Test unplugged early.
9. **768KB slots**: verify each game fits before flashing slots;
   launcher refuses empty/invalid slots (never boots them).

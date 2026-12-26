# KNOB LAUNCHER — OTA-slot game launcher

Guition JC3636F118C (ESP32-S31, 360x360 round, knob + touch, no buttons).
Erik asked "can we make a game launcher?" — yes: the launcher lives in the
**factory** partition, each game gets an **OTA slot**, launching is
`esp_ota_set_boot_partition(slot) + esp_restart()`. No SD card, no file
loading, games stay full native apps with their own saves.

```
factory  KNOB LAUNCHER   (this project, 385,712B in 1MB)
ota_0    ElfOffRoad      (TSO music + BT A2DP, 2MB slot)
ota_1    RINGWARDEN        (arena shooter, 2MB slot)
ota_2    SIGNAL HUNTER   (RF spectrum/waterfall, 2MB slot)
ota_3    (empty)         future game, 2MB slot
ota_4    (empty)         future game, 2MB slot
ota_5    (empty)         future game, 2MB slot
assets   2.875MB         reserved SPIFFS/LittleFS space (unused v1)
```

## Partition map (16MB flash, `proj/partitions.csv`)

| Name     | Type | SubType | Offset   | Size     | Notes |
|----------|------|---------|----------|----------|-------|
| nvs      | data | nvs     | 0x9000   | 0x6000   | **unchanged** — bests/hi-score/settings survive |
| phy_init | data | phy     | 0xf000   | 0x1000   | unchanged |
| otadata  | data | ota     | 0x10000  | 0x2000   | boot-slot selector (2 sectors) |
| factory  | app  | factory | 0x20000  | 0x100000 | launcher, 1MB (moved from 0x10000 for otadata) |
| ota_0    | app  | ota_0   | 0x120000 | 0x200000 | ElfOffRoad, 2MB |
| ota_1    | app  | ota_1   | 0x320000 | 0x200000 | RINGWARDEN, 2MB |
| ota_2    | app  | ota_2   | 0x520000 | 0x200000 | SIGNAL HUNTER, 2MB |
| ota_3    | app  | ota_3   | 0x720000 | 0x200000 | empty, 2MB |
| ota_4    | app  | ota_4   | 0x920000 | 0x200000 | empty, 2MB |
| ota_5    | app  | ota_5   | 0xB20000 | 0x200000 | empty, 2MB |
| assets   | data | spiffs  | 0xD20000 | 0x2E0000 | 2.875MB reserved, ends exactly 0x1000000 |

Gap 0x12000–0x20000 (56KB) is alignment padding before factory.
6 slots x 2MB + 2.875MB assets. ElfOffRoad with BT A2DP is ~1.1MB
worst case, so 2MB still leaves ~0.9MB headroom per game; six named/
empty cards beat three oversized slots. NOTE: this map moved RINGWARDEN
0x520000 -> 0x320000 vs the old 3x4MB map — reflash games at the new
offsets on install, old slot images do not carry over.
App partitions are 64KB-aligned per ESP-IDF rules; otadata is 0x2000
(two flash sectors, required for atomic boot-slot updates).

Rollback is ON (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`): a game that
crashes before calling `esp_ota_mark_app_valid_cancel_rollback()` (see
hook below) gets rolled back by the bootloader instead of boot-looping.
**The hook is therefore mandatory in every game before first install** —
without mark-valid, every power cycle returns to the launcher.

## Launcher UX

- **KNOB rotate** = carousel select over 6 cards (spring animation,
  haptic tick + buzzer chirp per card, wraps 5->0 / 0->5 without
  sweeping back through the deck). Last-played game highlighted
  and pre-selected at boot.
- **TOUCH tap selected card / center** = launch (zoom + flash + chirp,
  ~0.45s, then restart into game). Tap a side card = select it.
- Cards show drawn icon (elf cart / ring ship / spectrum+waterfall /
  dashed ?), name, subtitle, `ota_N V<version> <image KB>` from the
  slot's app descriptor + image metadata, or `EMPTY / FLASH VIA USB`
  (slots 3/4/5; a flashed empty slot shows its project name).
- **Empty/invalid slots never boot**: slot scan at startup requires
  partition present + `esp_ota_get_partition_description` OK +
  `esp_image_verify` OK. Tapping an empty card shakes + OSD
  "EMPTY SLOT - FLASH VIA USB" + error buzz.
- **Gear top-right** = shared settings: volume (knob = volume too),
  audio mode (music+sfx / sfx / mute), buzzer on/off, brightness,
  **auto-launch toggle (default OFF)**. When ON, 5s idle auto-launches
  the last game with a countdown ring; any knob/touch cancels for
  that boot. Default OFF = launcher always shows.
- Audio: buzzer ticks/chirps + quiet A-minor arp loop to the 3.5mm
  jack (I2S1 48k APLL slot32, XSMT GPIO50), respects shared mute.
- 60fps: pre-rendered nebula bg memcpy, PSRAM double buffer, QSPI
  80MHz DMA overlapped — same pipeline as both games. STATS line
  every second (fps, frame avg/max, sel, audio, heap).

## Shared settings (NVS namespace `knob`)

`vol`, `mode`, `buzz`, `bright`, `last` (last game slot), `auto`.
Launcher owns/writes them; games should read them at boot (hook below)
and write back when changed in their own settings panels. Game saves
stay in their own namespaces (`elfoffroad` bests, `RINGWARDEN` hi-score)
and are untouched by launcher/settings changes. NVS partition offset
and size are unchanged from the current single-app layout, so all
existing saves survive migration.

## Game hook (apply to ElfOffRoad + RINGWARDEN + SIGNAL HUNTER before install)

Do NOT skip: mark-valid (rollback), LAUNCHER settings button,
touch-held escape hatch, shared-settings read. Snippet:

```c
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "nvs.h"

// 1) EARLY in app_main, after touch I2C is up (escape hatch):
//    finger held on screen during power-on -> back to launcher.
if (touch_is_down()) {           // CST816 INT low + valid point
    const esp_partition_t *f = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (f) { esp_ota_set_boot_partition(f); esp_restart(); }
}
// 2) Once the game is up and healthy (title screen reached):
esp_ota_mark_app_valid_cancel_rollback();

// 3) Settings panel "LAUNCHER" button handler:
static void goto_launcher(void) {
    const esp_partition_t *f = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (f && esp_ota_set_boot_partition(f) == ESP_OK) esp_restart();
}

// 4) Shared settings read at boot (fallback: keep own defaults):
nvs_handle_t h;
if (nvs_open("knob", NVS_READONLY, &h) == ESP_OK) {
    int32_t v;
    if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
    if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
    if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
    if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
    nvs_close(h);
}
//    ...and write the same keys back when the game's settings change.
```

Also add to each game's `sdkconfig.defaults` (same partition table so
future `idf.py flash` targets the right slot offsets):
`CONFIG_PARTITION_TABLE_CUSTOM=y`,
`CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"` (copy this
project's partitions.csv), `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`.
Existing game binaries run from OTA slots without rebuild (partition
table lives outside the app image), but the hook needs a rebuild anyway.

## First install (parent executes after BT lands + hooks applied)

One esptool session, MAC verify first (`1c:29:04:d0:6a:b6`, COM19 —
never flash the other S31). Build launcher first so bootloader +
partition table come from this project:

```
cd F:\Ai\knob-launcher\proj
idf.py --preview set-target esp32s31   (first time only; --preview goes right after idf.py)
idf.py --preview build

esptool --chip esp32s31 -p COM19 -b 460800 chip-id        # MAC check
esptool --chip esp32s31 -p COM19 -b 460800 --before default-reset --after hard-reset --no-stub ^
  write-flash --flash-mode dio --flash-size 16MB --flash-freq 80m ^
  0x2000   F:\Ai\knob-launcher\proj\build\bootloader\bootloader.bin ^
  0x8000   F:\Ai\knob-launcher\proj\build\partition_table\partition-table.bin ^
  0x10000  F:\Ai\knob-launcher\proj\build\ota_data_initial.bin ^
  0x20000  F:\Ai\knob-launcher\proj\build\knob_launcher.bin ^
  0x120000 F:\Ai\elfoffroad-knob-m0\proj\build\elfoffroad_knob_m0.bin ^
  0x320000 F:\Ai\ringwarden-knob\proj\build\ringwarden_knob.bin
rem SIGNAL HUNTER when built: add  0x520000 <signal_hunter.bin>  above
```

Notes:
- `ota_data_initial.bin` (generated by the build) initializes otadata
  to boot **factory** first. Do not skip it on first install; on later
  single-slot updates, do NOT rewrite otadata (it would reset the
  boot choice to factory — harmless but surprising).
- NVS at 0x9000 is not written: bests/hi-score/settings survive.
- ota_3/ota_4/ota_5 left erased = EMPTY cards in menu, by design.
  SIGNAL HUNTER (ota_2) likewise shows EMPTY meta until flashed.
- Verify: serial boot log shows `SLOT 0 ota_0 ... valid=1`,
  `SLOT 1 ota_1 ... valid=1`, `SLOT 2 ota_2 ... valid=0/1`,
  `SLOT 3 ota_3 ... valid=0`, `SLOT 4 ota_4 ... valid=0`,
  `SLOT 5 ota_5 ... valid=0`,
  `RUNNING factory`, menu at 60fps. Launch each game, return via
  settings LAUNCHER, power-cycle in a game (must stay in game =
  mark-valid working), power-cycle holding touch (must land in
  launcher = escape hatch working).

## Updating one game later

Flash only its slot, e.g. RINGWARDEN:
`esptool ... write-flash 0x320000 ringwarden_knob.bin` — launcher,
other game, NVS, otadata untouched. Next launch from menu picks it
up; version/KB on the card update from the new image descriptor.

## Rollback to single-app (undo everything)

Flash one game the old way and it boots directly, launcher gone:
partition table + app at old offsets, e.g.
`write-flash 0x8000 <old partition-table.bin> 0x10000 elfoffroad_knob_m0.bin`
with the pre-launcher table (nvs/phy_init/factory 3MB). NVS still
untouched. Nothing is deleted by installing or rolling back; slot
images just sit in flash until overwritten.

## Adding game #4

Build it with the hook + shared partitions.csv, flash to ota_3
(0x720000), rename card 4 in `slots[]` in launcher main.c (label,
subtitle, accent, icon function), rebuild + reflash factory only
(0x20000). Menu, settings, auto-launch all pick it up automatically.

## Host preview

`gcc -O2 -DLAUNCHER_HOST -o launcher-host proj/main/main.c -lm &&
./launcher-host` renders menu/settings PPMs from the exact device
draw code with fake slot data (Elf 1080KB, RINGWARDEN 377KB, Signal
Hunter 512KB, slots 4-6 empty), incl. signal + empty card scenes.
PNGs: `~/workspace/your_files/knob-launcher*.png`.

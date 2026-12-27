<div align="center">

# 🕹️ THE DIAL ORCADE 🎡

### Eight games. One knob. Zero buttons.

*Twist it. Tap it. Try not to get busted in Dialami City.*

<img src="screenshots/knob-launcher.png" width="360" alt="The Dial Orcade launcher">

**A full arcade that lives in a round ESP32-S31 puck.**

Built by **Oregon Radio Company LLC** in Oregon, where the radios are real and the spaghetti is deeply uncanny.

</div>

---

## 🎰 Pick your poison

Turn the knob to spin the carousel. Tap the screen to launch. Hold touch at power on to escape back to the launcher from any game. That is the whole manual. The rest is glory.

| | Game | The pitch | Measured fps |
|---|---|---|---|
| <img src="screenshots/elfoffroad-title-v2.png" width="170"> | **🌲 ElfOffRoad** | Pine trail driving with a cart, an elf, and questionable braking. Four biomes, ghost pace cart, drift boost, Bluetooth audio. | 60 to 66 |
| <img src="screenshots/ringwarden-title.png" width="170"> | **🛡️ RINGWARDEN** | You ride the ring. Things spiral out of the core. Auto fire is on, tap drops a bomb, ten levels of escalating bad decisions. | 60 to 62 |
| <img src="screenshots/signal-hunter-title.png" width="170"> | **📡 SIGNAL HUNTER** | Hunt hidden transmitters on a live spectrum and waterfall. Plug in a real RTL-SDR dongle and hunt actual RF. | 54 to 55 title |
| <img src="screenshots/vaultbreaker-title.png" width="170"> | **🔐 VAULTBREAKER** | Crack safes by feel. Clicks sharpen, haptics thump, the guard is doing patrols, and the Orc Mint is waiting. | 55 to 56 title |
| <img src="screenshots/ringbreak-title.png" width="170"> | **💎 RINGBREAK** | Breakout, but the bricks form jeweled rings around a boss core and your paddle orbits the rim. | 59 to 62 |
| <img src="screenshots/tubefall-title.png" width="170"> | **🌀 TUBEFALL** | Fall through a neon tube full of laser gates, hunter drones, and gaps that are exactly ship sized. | 57 to 66 |
| <img src="screenshots/spaghetti-title.png" width="170"> | **🍝 SPAGHETTI SMITH** | Twirl the knob to wind the fork. Tap to bite. The face gets more uncanny the better you play. We are sorry. We are not sorry. | 60 gameplay |
| <img src="screenshots/grand-theft-dial-title.png" width="170"> | **🚗 Grand Theft Dial** | True 3D open world driving in Dialami City. Missions, traffic, pedestrians, cops, roadblocks, radio. | 58 to 62 |

fps numbers are device STATS measured on the real puck on 2026-12-26, title attract unless noted. Signal Hunter and Vaultbreaker titles are the current perf laggards. We know. They know.

---

## 🏆 The house rules

Most games run the same loop, because it works:

**Levels → points bank (even when you die) → unlocks → stronger runs → deeper levels.**

Your bank, unlocks, bests, and settings live in NVS and survive reflashing a game slot. Settings are shared across the Orcade, so volume and brightness follow you from safe cracking to spaghetti.

## ✨ Eighty improvements later

Every game got a 10 improvement pass. Highlights from the pile:

- 🌲 **ElfOffRoad:** 4 trails and biomes, checkpoint splits against your best pace, ghost cart, drift boost, weather, XP and cart colors, accessibility steering presets.
- 🛡️ **RINGWARDEN:** sniper and carrier enemies, elite gold variants, Nova Burst gun, graze bonus, boss enrage phase, SURGE / GRAVITY / BOUNTY wave modifiers.
- 📡 **SIGNAL HUNTER:** peak hold trace, lock hints, DMR and LoRa signals, NOAA WX and GMRS bands, S/A/B/C decode card grades, hunter ranks.
- 🔐 **VAULTBREAKER:** 8 vaults with traits like laser grids and blackout dials, guard patrol AI, mastery stars, tool synergy, graduated haptics.
- 💎 **RINGBREAK:** levels 11 to 13, core boss shield phases, NOVA and STAR x2 powerups, perfect clear bonuses.
- 🌀 **TUBEFALL:** hunter drone, combo multiplier to x2, ORB RAIN and OVERDRIVE sector events, NOVA BOMB, near miss tiers up to HAIRBREADTH.
- 🍝 **SPAGHETTI SMITH:** twirl rhythm meter, fever combo, noodle spring physics, golden meatballs, Parmesan Snow unlock. Yes, really.
- 🚗 **Grand Theft Dial:** speed camera, traffic brake lights and turn signals, pedestrian dodge animation, cop roadblocks at 3 stars, near miss combo to x4.

<div align="center">
<img src="screenshots/ringwarden-gameplay.png" width="220" alt="Ringwarden gameplay">
<img src="screenshots/grand-theft-dial-city.png" width="220" alt="Dialami City">
<img src="screenshots/spaghetti-uncanny.png" width="220" alt="It gets uncanny">
</div>

---

## 🎛️ Controls, and the knob plot twist

- **Knob:** steer, aim, tune, twirl, crack, orbit. It depends on the game, it always makes sense in your hand.
- **Touch:** tap to launch, bomb, bite, boost, or brake. Zones are rim expanded because fingers are not precision instruments.
- **Haptics:** detent ticks, gate thumps, near miss buzzes. The puck talks back.

**The knob is not quadrature.** This cost us an evening and Erik's patience. Raw edge capture proved it is a direction switch encoder: one pin pulses repeatedly per direction, and pulse order encodes direction. A quadrature decoder invents steps, so the ship jumped ahead and occasionally spun backwards. The shared `knob_controls` module samples at 1kHz, debounces 1.5ms stable, emits only on clean pulses, and derives velocity from detent intervals. Host replay of captured spins: monotonic, zero spurious reversals. Science.

Touch is interrupt timestamped with a first contact tap and a 100ms release latch. The CST816S has no sensitivity register, so responsiveness comes from polling, interrupt handling, latch, and zone design.

---

## 🔩 The hardware (hard won facts)

- **Guition JC3636F118C-I-YR1** puck: ESP32-S31NRV16, 16MB flash and PSRAM, 1.8 inch round 360x360 IPS display (ST77916, QSPI), CST816 touch, CNC rotary knob, DRV2605L haptics, Wi-Fi 6, Bluetooth 5.4, microSD.
- **No buttons.** Just a power switch. Everything is knob and touch, which is the entire point.
- **No built in speaker.** The PCM5100A is a line level DAC feeding the 3.5mm jack only. GPIO50 is its soft mute, not an amp enable, no matter what vendor board definitions claim. Audio paths are the jack and Bluetooth A2DP. The only onboard sounder is a GPIO44 buzzer.
- **The IMU is depopulated by design** on this variant. The schematic literally says the chip ships without installation. The F318 variant is the one with speaker, IMU, and LED ring.
- QSPI at 80MHz pushes a full 360x360 frame in about 8ms. Games hit their frame rates with baked PSRAM layers, sprites, and a strict no expensive math in the hot loop rule.

---

## 🗂️ Partition map

The launcher lives in the factory slot. Each game gets its own 1.5MB OTA slot. Saves sit in NVS at an offset that never moved, even when we went from 6 slots to 8.

| Partition | Offset | Size | Resident |
|---|---|---|---|
| nvs | 0x9000 | 24KB | saves and settings |
| phy_init | 0xf000 | 4KB | radio calibration |
| otadata | 0x10000 | 8KB | boot selection |
| factory | 0x20000 | 1MB | THE DIAL ORCADE launcher |
| ota_0 | 0x120000 | 1.5MB | ElfOffRoad |
| ota_1 | 0x2A0000 | 1.5MB | RINGWARDEN |
| ota_2 | 0x420000 | 1.5MB | SIGNAL HUNTER |
| ota_3 | 0x5A0000 | 1.5MB | VAULTBREAKER |
| ota_4 | 0x720000 | 1.5MB | RINGBREAK |
| ota_5 | 0x8A0000 | 1.5MB | TUBEFALL |
| ota_6 | 0xA20000 | 1.5MB | SPAGHETTI SMITH |
| ota_7 | 0xBA0000 | 1.5MB | Grand Theft Dial |
| assets | 0xD20000 | about 2.875MB | spare room |

---

## 🚀 Easy install (any computer)

Grab `install.py` from the [v1.0 release](https://github.com/hardcoreerik/the-dial-orcade/releases/tag/v1.0), plug in the puck, and run it. Windows, macOS, and Linux all work. Python 3 is the only requirement, and the script offers to pip install esptool if it is missing.

```
python install.py              # find the puck, confirm, flash everything
python install.py --dry-run    # print the plan, touch nothing
python install.py --port COM19 # explicit port (Windows example)
```

Double click friendly wrappers are included too: `install.bat` on Windows, `./install.sh` on macOS and Linux. The installer verifies the chip and shows its MAC, checks SHA256 hashes, and makes you type FLASH before writing a single byte. Missing .bin files download from the release automatically.

## 🛠️ Build and flash (from source)

You need ESP-IDF (v6.1 used here) and a JC3636F118C puck.

```
idf.py set-target esp32s31
idf.py build
esptool.py --chip esp32s31 -p COMx -b 230400 write_flash <slot_offset> build/<game>.bin
```

Field notes that will save you an evening:

- **230400 baud works.** 460800 was unreliable on this unit and disconnected mid write.
- **Verify the chip MAC before writing.** Other ESP32-S31 boards on the bench are not the dial. Ask us how we know.
- **Flashing overwrites the factory firmware.** There is no public factory image for this puck. Back yours up first if you want a way back.
- Games mark their OTA image valid at title. Touch held at power on returns to the launcher.
- SIGNAL HUNTER real RF mode wants a powered USB OTG hub or Y cable for the dongle. Puck VBUS current for a 250 to 350mA dongle is unproven, and the powered hub bench test is still pending.

---

## 📻 Credits and license

**Oregon Radio Company LLC** builds radio firmware, SDR software, and edge AI RF tools in Oregon. The Dial Orcade is what happens when the radio people get a knob with a screen on it.

SIGNAL HUNTER includes [esp-rtl-sdr](games/signal-hunter/proj/components/esp_rtl_sdr) for RTL-SDR dongle support, which is AGPL-3.0. This repo is **AGPL-3.0**. See [LICENSE](LICENSE).

<div align="center">

**Insert coin. Twist knob. Become legend.** 🕹️

</div>

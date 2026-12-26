# The Dial Orcade

An 8-slot arcade for the Guition JC3636F118C — an ESP32-S31 puck with a 1.8" round 360x360 IPS display, capacitive touch, DRV2605L haptics, and one big CNC rotary knob. No buttons. Just a dial.

Built by Oregon Radio Company LLC. Every game is native ESP-IDF firmware, flashed into its own OTA slot, launched from a carousel menu. Twist to select, tap to launch.

![Launcher](screenshots/knob-launcher.png)

## The Games

| Slot | Game | What it is |
|---|---|---|
| 1 | ElfOffRoad | Pine-trail driving. Knob steers, touch brake/boost, Bluetooth audio. |
| 2 | RINGWARDEN | Circular arena shooter. Auto-fire, tap = bomb, 10 levels, unlocks. |
| 3 | SIGNAL HUNTER | Spectrum/waterfall hidden-transmitter hunt. Real RTL-SDR dongle support via esp-rtl-sdr. |
| 4 | VAULTBREAKER | Safe-cracking by knob feel. 6 vaults, tumblers, guard meter. |
| 5 | RINGBREAK | 360-degree Breakout. Jeweled brick rings, realism-baked materials. |
| 6 | TUBEFALL | Tube flight dodging lasers and obstacles. Boost/phase, brake slow-mo. |
| 7 | SPAGHETTI SMITH | Twirl the knob, tap to bite. Photoreal uncanny-valley face. 60fps. |
| 8 | Grand Theft Dial | Open-world driving sim for the dial. |

### ElfOffRoad
![ElfOffRoad](screenshots/knob-launcher-elf.png)

### RINGWARDEN
![RINGWARDEN](screenshots/ringwarden-gameplay.png)
![RINGWARDEN boss](screenshots/ringwarden-boss.png)

### SIGNAL HUNTER
![Signal Hunter](screenshots/signal-hunter-gameplay.png)
![Signal Hunter card](screenshots/signal-hunter-card.png)

### VAULTBREAKER
![Vaultbreaker](screenshots/vaultbreaker-dial.png)

### RINGBREAK
![Ringbreak](screenshots/ringbreak-gameplay.png)
![Ringbreak explosion](screenshots/ringbreak-explosion.png)

### TUBEFALL
![Tubefall](screenshots/tubefall-lasergate.png)

### SPAGHETTI SMITH
![Spaghetti Smith](screenshots/spaghetti-gameplay.png)
![Spaghetti uncanny](screenshots/spaghetti-uncanny.png)

### Grand Theft Dial
![Grand Theft Dial city](screenshots/grand-theft-dial-city.png)
![Grand Theft Dial chase](screenshots/grand-theft-dial-chase.png)

## Hardware notes (the hard-won kind)

- Guition JC3636F118C-I-YR1, ESP32-S31NRV16, 16MB flash/PSRAM, ST77916 QSPI display, CST816 touch.
- **The knob is not quadrature.** Raw edge capture proved it is a direction-switch encoder: one pin pulses repeatedly per direction, order encodes direction. Quadrature decoding invents steps — jumps ahead and occasional backwards spins. The shared `knob_controls` module samples at 1kHz, debounces 1.5ms stable, emits only on clean debounced pulses, and derives velocity from detent intervals. Host replay of captured spins: monotonic, zero spurious reversals.
- **Touch** is interrupt-timestamped, first-contact tap, 100ms release latch, rim-expanded zones. The CST816S has no sensitivity register; responsiveness comes from polling/INT/latch/zones.
- **No built-in speaker.** The PCM5100A is a line-level DAC feeding the 3.5mm jack only; GPIO50 is its soft-mute, not an amp enable. Audio paths are jack and Bluetooth A2DP. The only onboard sounder is a GPIO44 buzzer.
- **The QMI8658C IMU is depopulated by design** on this variant ("chip shipment without installation" in the schematic). The F318 variant is the one with speaker/IMU/LED ring.
- QSPI at 80MHz pushes a full 360x360 frame in ~8ms. Games target 60fps with baked PSRAM layers/sprites and no expensive math in the hot loop.

## Partition map

8 game slots x 1.5MB, launcher in factory, saves in NVS (offset preserved across repartitioning):

| Partition | Offset | Size |
|---|---|---|
| nvs | 0x9000 | 24KB |
| phy_init | 0xf000 | 4KB |
| otadata | 0x10000 | 8KB |
| factory (launcher) | 0x20000 | 1MB |
| ota_0 ElfOffRoad | 0x120000 | 1.5MB |
| ota_1 RINGWARDEN | 0x2A0000 | 1.5MB |
| ota_2 SIGNAL HUNTER | 0x420000 | 1.5MB |
| ota_3 VAULTBREAKER | 0x5A0000 | 1.5MB |
| ota_4 RINGBREAK | 0x720000 | 1.5MB |
| ota_5 TUBEFALL | 0x8A0000 | 1.5MB |
| ota_6 SPAGHETTI SMITH | 0xA20000 | 1.5MB |
| ota_7 Grand Theft Dial | 0xBA0000 | 1.5MB |
| assets | 0xD20000 | ~2.875MB |

Touch held at power-on returns to the launcher from any game. Games mark their OTA image valid at title and share knob settings via NVS.

## Build / flash

ESP-IDF (v6.1 used here), target `esp32s31`:

```
idf.py set-target esp32s31
idf.py build
esptool.py --chip esp32s31 -p COMx -b 230400 write_flash <slot_offset> build/<game>.bin
```

Note: 460800 baud flashing was unreliable on this unit; 230400 works. Verify the chip MAC before writing — other ESP32-S31 boards on the bench are not the dial.

## Progression

Most games share one loop: levels -> points bank (even on death) -> unlocks -> stronger runs -> deeper levels.

## License

AGPL-3.0. SIGNAL HUNTER includes esp-rtl-sdr (AGPL-3.0) for RTL-SDR dongle support.

## Credits

Oregon Radio Company LLC — radio firmware, SDR software, and now a dial arcade.

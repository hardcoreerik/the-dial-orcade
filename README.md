# The Dial Orcade

An 8-slot arcade for the Guition JC3636F118C — an ESP32-S31 puck with a 1.8" round 360x360 IPS display, capacitive touch, DRV2605L haptics, and one big CNC rotary knob. No buttons. Just a dial.

Built by Oregon Radio Company LLC. Every game is native ESP-IDF firmware, flashed into its own OTA slot, launched from a carousel menu. Twist to select, tap to launch.

![Launcher](screenshots/knob-launcher.png)

## The Games

| Slot | Game | What it is | Device fps (measured 2026-12-26) |
|---|---|---|---|
| 1 | ElfOffRoad | Pine-trail driving, 4 biomes. Knob steers, touch brake/boost/drift, Bluetooth audio. | 60–66 title |
| 2 | RINGWARDEN | Circular arena shooter. Auto-fire, tap = bomb, 10 levels, unlocks. | 60–62 |
| 3 | SIGNAL HUNTER | Spectrum/waterfall hidden-transmitter hunt. Real RTL-SDR dongle support via esp-rtl-sdr. | 54–55 title |
| 4 | VAULTBREAKER | Safe-cracking by knob feel. 8 vaults, tumblers, guard patrol. | 55–56 title |
| 5 | RINGBREAK | 360-degree Breakout. Jeweled brick rings, realism-baked materials, 13 levels. | 59–62 title |
| 6 | TUBEFALL | Tube flight dodging lasers and obstacles. Boost/phase, brake slow-mo. | 57–66 title |
| 7 | SPAGHETTI SMITH | Twirl the knob, tap to bite. Photoreal uncanny-valley face. | 60 gameplay |
| 8 | Grand Theft Dial | True 3D open-world driving in Dialami City. | 58–62 title |

fps are device STATS from title attract unless noted; in-play feel is the real test. SIGNAL HUNTER and VAULTBREAKER titles are the current perf laggards.

### ElfOffRoad
![ElfOffRoad title](screenshots/elfoffroad-title-v2.png)
![ElfOffRoad race](screenshots/elfoffroad-race-v2.png)

10-improvement pass: 4 trails/biomes (Pine Ridge, Sunset Canyon, Snowcap Pass, Moonlit Mud) with per-trail bests; checkpoint splits vs best pace; combo scoring; Golden Cone / Shield Leaf / Magnet powerups; ghost pace cart; drift boost (hold DRF, release); weather and lighting per biome (dust, snow, rain, headlights); persistent XP/levels and cart color unlocks; accessibility steering presets; adaptive quality + clearer HUD.

### RINGWARDEN
![RINGWARDEN](screenshots/ringwarden-gameplay.png)
![RINGWARDEN boss](screenshots/ringwarden-boss.png)

10-improvement pass: sniper enemy (aim telegraph, L6+); carrier enemy spawning darts (L7+); elite gold variants (3x HP, 4x score); Nova Burst gun; graze bonus; combo milestones alternating +bomb/+repair; boss enrage under 35% HP; wave modifiers SURGE/GRAVITY/BOUNTY; threat HUD (rim arrows, wave arc, CORE %); dynamic audio pitch ladder.

### SIGNAL HUNTER
![Signal Hunter](screenshots/signal-hunter-gameplay.png)
![Signal Hunter card](screenshots/signal-hunter-card.png)

10-improvement pass: perf 30→54–55fps title (annular glow, solid panels, 30Hz spectrum); peak-hold trace; span edge labels; lock hints HUD; DMR + LoRa signal types; NOAA WX + GMRS bands (8 total); title band select; S/A/B/C decode card grades with scrollable intel log; hunter rank + combo + decode time bonus; squelch ducking + dongle MSPS/drop diagnostics. Real-dongle RF path is built on esp-rtl-sdr; powered-hub dongle bench test still pending.

### VAULTBREAKER
![Vaultbreaker](screenshots/vaultbreaker-dial.png)
![Vault open](screenshots/vaultbreaker-open.png)

10-improvement pass: 2 new vaults (Diamond Exchange, The Orc Mint — 8 total); per-vault traits (decoy clicks, laser grid, blackout dial, patrols...); guard patrol AI with calm/alert/sweep/hunting states; persistent bank + mastery stars; 1–3 star loot rating + gem bonuses; consolation banking on failure; tool upgrades/synergy (stethoscope meter, X-ray marks decoys); graduated 5-level haptics; per-vault accents/laser grid/HUD; guard heartbeat + coin-cascade jack audio.

### RINGBREAK
![Ringbreak](screenshots/ringbreak-gameplay.png)
![Ringbreak explosion](screenshots/ringbreak-explosion.png)

10-improvement pass: perf to 59–62fps (trig/grade LUTs, quality shedding); levels 11–13 (Prism Revenge, Void Cathedral, Infinite Orc); core boss shield phases at 66%/33% HP; NOVA powerup; STAR x2 score powerup; weighted drops with pity ramp; anti-stall ball physics; perfect-clear bonus; effect timer HUD + core HP bar; combo pitch audio + rotating title tips.

### TUBEFALL
![Tubefall](screenshots/tubefall-lasergate.png)
![Tubefall gameplay](screenshots/tubefall-gameplay.png)

10-improvement pass: hunter drone obstacle that seeks your angle; combo streak multiplier to x2; sector events ORB RAIN / OVERDRIVE; engine trail + FOV speed streaks; NOVA BOMB powerup; near-miss tiers (NEAR MISS/THREADED/HAIRBREADTH); next-gap guide arrow + combo/speed HUD; title unlock progress and sector dots; combo audio ladder + low-hull heartbeat; spawn-director fairness cap.

### SPAGHETTI SMITH
![Spaghetti Smith](screenshots/spaghetti-gameplay.png)
![Spaghetti uncanny](screenshots/spaghetti-uncanny.png)

10-improvement pass: twirl rhythm meter (+25% points); fever combo at 6+; EARLY!/LATE! bite judging; noodle spring physics; golden/spicy/garlic-bread meatball varieties; endless plate modifiers (SLIPPERY/HEAVY/SPICY); 3 new unlocks (Parmesan Snow, Fancy Napkin, Metronome); gaze glints follow the fork + sweat drops; combo-reactive mandolin/slurp audio; MESS/HEAT labels, rhythm bar, chef rank on title.

### Grand Theft Dial
![Grand Theft Dial city](screenshots/grand-theft-dial-city.png)
![Grand Theft Dial chase](screenshots/grand-theft-dial-chase.png)

10-improvement pass: perf 44–56→58–62fps (frustum culling, adaptive draw distance, half-res minimap); speed camera pullback; traffic brake lights + turn signals; pedestrian dodge animation + rain umbrellas; cop intercept courses + 3-star roadblocks; mission time/streak bonuses; near-miss combo to x4; city detail (awnings, roof AC, crosswalks); mission edge arrow + speed-zoom minimap + garage stat bars; radio idents, engine load pitch, steering smoothing.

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

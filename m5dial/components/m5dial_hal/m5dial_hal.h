#pragma once
// M5Dial (M5Stack Dial) HAL for The Dial Orcade.
// ESP32-S3FN8, 8MB flash, NO PSRAM. GC9A01 240x240 round SPI LCD,
// FT3267 touch + BM8563 RTC + WS1850S RFID on I2C, quadrature encoder,
// push button, piezo buzzer. Pin map: M5Stack official M5Dial pinmap.
// All framebuffers are 240x240 RGB565 byte-swapped (big-endian on wire,
// matching the Orcade renderer's C() storage).
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "driver/i2c_master.h"

#define M5_LCD_W 240
#define M5_LCD_H 240
// SPI clock for GC9A01: 80MHz, matching M5GFX autodetect for M5Dial
// (freq_write=80MHz, proven by OrcDial on M5GFX 0.2.31). Full frame =
// 115200 bytes = ~11.5ms @80MHz.
#ifndef M5_LCD_SPI_HZ
#define M5_LCD_SPI_HZ (80 * 1000 * 1000)
#endif

// GPIO46 HOLD high: keeps battery power latched on. Call FIRST in app_main.
void m5_power_hold(void);

// LCD: SPI2 MOSI5 SCK6 CS7 DC4 RST8 BL9 (LEDC PWM). bright_pct 0..100.
// NOTE: RST GPIO8 is shared with the WS1850S RFID reset on the official
// pinmap, so LCD reset also resets the RFID reader. Init RFID after LCD.
// m5_lcd_init(bright_pct) or m5_lcd_init() (=100%): both call forms
// exist across Orcade ports, so the header accepts either.
void m5_lcd_init_pct(int bright_pct);
#define m5_lcd_init(...) m5_lcd_init_pct((__VA_ARGS__ + 0) ? (__VA_ARGS__ + 0) : 100)
void m5_set_brightness(int pct);
// Push a 240x240 fb via DMA, SYNCHRONOUS: returns only after the
// frame has fully transferred, so single-buffer callers may render
// into the same buffer immediately. (Shared HAL contract.)
void m5_lcd_push(const uint16_t *fb240);
// Async variant for double-buffer callers: waits for the previous
// frame's DMA, queues this one, returns with DMA in flight. Render
// into the OTHER buffer; do not rewrite the pushed buffer until
// m5_lcd_wait() returns (or the next push).
void m5_lcd_push_async(const uint16_t *fb240);
void m5_lcd_wait(void);            // block until last push DMA completes
uint32_t m5_lcd_last_push_us(void); // DMA duration of last completed push

// I2C bus SDA11 SCL12 @400kHz (touch 0x38, RTC 0x51, RFID 0x28).
// Returns shared bus handle; create once, pass to kc_touch_init().
i2c_master_bus_handle_t m5_i2c_init(void);

// Push button GPIO42, active-low (encoder press). Also lazily inits GPIO.
bool m5_button_down(void);

// Buzzer GPIO3 (LEDC). m5_buzzer_set(0) = silence. Square wave, ~37% duty.
void m5_buzzer_init(void);
void m5_buzzer_set(int freq_hz);

// PCM audio out the same piezo: 48kHz stereo int16 frames (shared
// HAL contract rate) are downmixed to mono and downsampled x2 into a
// ring buffer, played by a 24kHz esp_timer tick
// modulating LEDC duty on GPIO3 at a 40kHz carrier (10-bit duty).
// Non-blocking-ish: enqueues what fits; if the ring is full it waits
// briefly (bounded by the audio duration) rather than dropping, so a
// render task pacing itself on this call stays in real time.
// Returns frames accepted. While a buzzer note is sounding
// (m5_buzzer_set(freq>0) not yet silenced) audio is dropped (returns
// frames) so SFX win over music on the single piezo.
int m5_audio_write(const int16_t *stereo, int frames);
uint32_t m5_audio_underruns(void);
void m5_audio_stats(uint32_t *ticks, uint32_t *gated, uint32_t *under,
                    int *peak_dev, uint32_t *buzz_on, uint32_t *buzz_drop);

// ---- calibration (NVS "m5_cal", shared launcher+games) ----
typedef struct {
    int enc_dir;       // +1 CW positive, -1 flipped
    int enc_gain_pct;  // game sensitivity 50..200 (menus bypass: 1 detent=1 step)
    int detents_rev;   // measured physical detents/rev (16 default)
    int touch_swap, touch_inv_x, touch_inv_y;
    int touch_x0, touch_x1, touch_y0, touch_y1; // raw panel range -> 0..239
    int rotation;      // 0..3 MADCTL rotation
    int color_bgr;     // 1 BGR (default), 0 RGB
    int bright_pct;    // brightness trim 20..100
    int buzzer_vol_pct;// 0..100
    int enc_base_pct;  // game base step/click 100..300 (175 default)
    int touch_sens;    // 0 low 1 med 2 high (poll/latch)
} m5_cal_t;
const m5_cal_t *m5_cal_get(void);      // loads NVS once (defaults if absent)
void m5_cal_apply(const m5_cal_t *cal);// live-apply (display/buzzer/encoder/touch)
void m5_cal_save(void);                // persist current to NVS m5_cal
void m5_cal_reset_defaults(void);      // defaults + save + apply
void m5_lcd_apply_cal(void);           // re-send MADCTL/brightness from cal

// Hold physical button 5s -> reboot to launcher (all games, via kc polls).
// Progress 0..1 for ring/countdown UI; beeps each second, cancel on release.
float m5_exit_hold_progress(void);
void m5_exit_to_launcher(void); // set boot factory + restart
// Boot policy: factory launcher is home. Games mark valid + re-arm
// factory as next boot (called from kc_encoder_init, all apps), so a
// reset/power-cycle always lands in the launcher.
void m5_boot_arm_launcher(void);
bool m5_running_is_game(void); // running partition != factory
bool m5_button_raw_down(void); // unsuppressed GPIO42 (exit/settings)
// In-game gear/settings overlay, composited by HAL into every pushed
// frame (games only; launcher draws its own gear/settings).
bool m5_settings_is_open(void);
void m5_settings_open_overlay(void);
void m5_settings_encoder(int detents);
bool m5_settings_touch(int px, int py); // physical 240 coords
void m5_settings_button_poll(void);
// SIM console helpers (serial playtest injection, see m5dial_hal.c)
void m5_sim_button(int ms);
bool m5_sim_button_down(void);

// BM8563 RTC @0x51 (optional). Returns false if no ACK / bad BCD.
typedef struct {
    int year, month, day, weekday, hour, minute, second;
    bool voltage_low; // VL flag: clock integrity not guaranteed
} m5_rtc_time_t;
bool m5_rtc_read(m5_rtc_time_t *out); // needs m5_i2c_init() first

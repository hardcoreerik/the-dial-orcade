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
// SPI clock for GC9A01. 80MHz is the Orcade knob rate and usually works
// on M5Dial's short internal wiring; if the panel shows sparkle/tearing
// artifacts on real hardware, drop to 40000000 (40MHz, ~23ms/full frame)
// or 60000000. Full frame = 115200 bytes = ~11.5ms @80MHz, ~23ms @40MHz.
#ifndef M5_LCD_SPI_HZ
#define M5_LCD_SPI_HZ (40 * 1000 * 1000)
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

// BM8563 RTC @0x51 (optional). Returns false if no ACK / bad BCD.
typedef struct {
    int year, month, day, weekday, hour, minute, second;
    bool voltage_low; // VL flag: clock integrity not guaranteed
} m5_rtc_time_t;
bool m5_rtc_read(m5_rtc_time_t *out); // needs m5_i2c_init() first

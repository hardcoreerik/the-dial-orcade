#include "m5dial_hal.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "esp_lcd_panel_io.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "m5dial";

// Official M5Dial pinmap
#define PIN_LCD_DC   4
#define PIN_LCD_MOSI 5
#define PIN_LCD_SCK  6
#define PIN_LCD_CS   7
#define PIN_LCD_RST  8   // shared with WS1850S RFID RST
#define PIN_LCD_BL   9
#define PIN_I2C_SDA  11
#define PIN_I2C_SCL  12
#define PIN_BUTTON   42  // active-low
#define PIN_HOLD     46  // high = battery power latched
#define PIN_BUZZER   3

void m5_power_hold(void) {
    gpio_config_t c = {.pin_bit_mask = 1ULL << PIN_HOLD,
                       .mode = GPIO_MODE_OUTPUT};
    gpio_config(&c);
    gpio_set_level(PIN_HOLD, 1);
}

// ---- LCD GC9A01 ------------------------------------------------------------
static esp_lcd_panel_io_handle_t s_io;
static SemaphoreHandle_t s_trans_done;
static volatile int64_t s_push_start_us, s_push_done_us;
static bool s_push_inflight;

static bool on_trans_done(esp_lcd_panel_io_handle_t io,
                          esp_lcd_panel_io_event_data_t *e, void *ctx) {
    (void)io; (void)e; (void)ctx;
    s_push_done_us = esp_timer_get_time();
    BaseType_t hp = pdFALSE;
    xSemaphoreGiveFromISR(s_trans_done, &hp);
    return hp == pdTRUE;
}
static void lcd_cmd(uint8_t cmd, const uint8_t *data, size_t len) {
    esp_lcd_panel_io_tx_param(s_io, cmd, data, len);
}
#define CMD(c)      lcd_cmd(c, NULL, 0)
#define CMD1(c, v)  do { uint8_t _v = (v); lcd_cmd(c, &_v, 1); } while (0)
#define CMDN(c, ...) do { const uint8_t _d[] = {__VA_ARGS__}; \
                          lcd_cmd(c, _d, sizeof(_d)); } while (0)

void m5_set_brightness(int pct) {
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0,
                  (uint32_t)(1023 * pct / 100));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

void m5_lcd_init_pct(int bright_pct) {
    s_trans_done = xSemaphoreCreateBinary();
    xSemaphoreGive(s_trans_done);

    spi_bus_config_t bus = {
        .sclk_io_num = PIN_LCD_SCK,
        .mosi_io_num = PIN_LCD_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = M5_LCD_W * M5_LCD_H * 2,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = PIN_LCD_CS,
        .dc_gpio_num = PIN_LCD_DC,
        .spi_mode = 0,
        .pclk_hz = M5_LCD_SPI_HZ,
        .trans_queue_depth = 4,
        .on_color_trans_done = on_trans_done,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(
        (esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_cfg, &s_io));

    gpio_config_t rst = {.pin_bit_mask = 1ULL << PIN_LCD_RST,
                         .mode = GPIO_MODE_OUTPUT};
    gpio_config(&rst);
    gpio_set_level(PIN_LCD_RST, 0); vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(PIN_LCD_RST, 1); vTaskDelay(pdMS_TO_TICKS(120));

    // GC9A01 init sequence (esp_lcd_gc9a01 / M5GFX-family values).
    CMD(0xEF);
    CMDN(0xEB, 0x14);
    CMD(0xFE); CMD(0xEF);
    CMDN(0xEB, 0x14);
    CMD1(0x84, 0x40); CMD1(0x85, 0xFF); CMD1(0x86, 0xFF);
    CMD1(0x87, 0xFF); CMD1(0x88, 0x0A); CMD1(0x89, 0x21);
    CMD1(0x8A, 0x00); CMD1(0x8B, 0x80); CMD1(0x8C, 0x01);
    CMD1(0x8D, 0x01); CMD1(0x8E, 0xFF); CMD1(0x8F, 0xFF);
    CMDN(0xB6, 0x00, 0x20);
    CMD1(0x36, 0x08);            // MADCTL: RGB order (flip 0x00 if R/B swap)
    CMD1(0x3A, 0x05);            // COLMOD: RGB565
    CMDN(0x90, 0x08, 0x08, 0x08, 0x08);
    CMD1(0xBD, 0x06); CMD1(0xBC, 0x00);
    CMDN(0xFF, 0x60, 0x01, 0x04);
    CMD1(0xC3, 0x13); CMD1(0xC4, 0x13); CMD1(0xC9, 0x22);
    CMD1(0xBE, 0x11);
    CMDN(0xE1, 0x10, 0x0E);
    CMDN(0xDF, 0x21, 0x0C, 0x02);
    CMDN(0xF0, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A);
    CMDN(0xF1, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F);
    CMDN(0xF2, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A);
    CMDN(0xF3, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F);
    CMDN(0xED, 0x1B, 0x0B);
    CMD1(0xAE, 0x77); CMD1(0xCD, 0x63);
    CMDN(0x70, 0x07, 0x07, 0x04, 0x0E, 0x0F, 0x09, 0x07, 0x08, 0x03);
    CMD1(0xE8, 0x34);
    CMDN(0x62, 0x18, 0x0D, 0x71, 0xED, 0x70, 0x70, 0x18, 0x0F,
               0x71, 0xF3, 0x70, 0x70, 0x18, 0x0D, 0x71, 0xED,
               0x70, 0x70, 0x18, 0x0F, 0x71, 0xF3, 0x70, 0x70);
    CMDN(0x63, 0x18, 0x11, 0x71, 0xF1, 0x70, 0x70, 0x18, 0x13,
               0x71, 0xF3, 0x70, 0x70, 0x18, 0x0D, 0x71, 0xED,
               0x70, 0x70, 0x18, 0x0F, 0x71, 0xF3, 0x70, 0x70);
    CMDN(0x64, 0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07);
    CMDN(0x66, 0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00,
               0x00, 0x00);
    CMDN(0x67, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10,
               0x32, 0x98);
    CMDN(0x74, 0x10, 0x85, 0x80, 0x00, 0x00, 0x4E, 0x00);
    CMDN(0x98, 0x3E, 0x07);
    CMD(0x35);                   // TEON
    CMD(0x21);                   // INVON: GC9A01 round panels need inversion;
                                 // if colours look inverted on hardware,
                                 // change to 0x20 (INVOFF) -- one byte.
    CMD(0x11);                   // SLPOUT
    vTaskDelay(pdMS_TO_TICKS(120));
    CMD(0x29);                   // DISPON
    vTaskDelay(pdMS_TO_TICKS(20));

    // Backlight LEDC timer0/ch0
    ledc_timer_config_t blt = {.speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000, .clk_cfg = LEDC_AUTO_CLK};
    ledc_timer_config(&blt);
    ledc_channel_config_t blc = {.gpio_num = PIN_LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0};
    ledc_channel_config(&blc);
    m5_set_brightness(bright_pct);
    ESP_LOGI(TAG, "GC9A01 240x240 SPI %dHz init OK bright=%d",
             M5_LCD_SPI_HZ, bright_pct);
}

void m5_lcd_wait(void) {
    if (!s_io || !s_push_inflight) return;
    xSemaphoreTake(s_trans_done, portMAX_DELAY);
    xSemaphoreGive(s_trans_done);
    s_push_inflight = false;
}
uint32_t m5_lcd_last_push_us(void) {
    if (s_push_done_us > s_push_start_us && s_push_start_us > 0)
        return (uint32_t)(s_push_done_us - s_push_start_us);
    return 0;
}
void m5_lcd_push_async(const uint16_t *fb240) {
    if (!s_io || !fb240) return;
    m5_lcd_wait();               // previous DMA must be done (queue depth 1
                                 // frame in flight = simple, safe)
    xSemaphoreTake(s_trans_done, portMAX_DELAY); // consume the give
    const uint8_t col[4] = {0, 0, 0, M5_LCD_W - 1};
    const uint8_t row[4] = {0, 0, 0, M5_LCD_H - 1};
    lcd_cmd(0x2A, col, 4);       // CASET
    lcd_cmd(0x2B, row, 4);       // RASET
    s_push_start_us = esp_timer_get_time();
    s_push_inflight = true;
    esp_lcd_panel_io_tx_color(s_io, 0x2C, fb240,
                              (size_t)M5_LCD_W * M5_LCD_H * 2);
    // Returns with DMA in flight; see header for buffer ownership rules.
}
void m5_lcd_push(const uint16_t *fb240) {
    m5_lcd_push_async(fb240);
    m5_lcd_wait();               // synchronous contract: frame fully out
    // Fallback if 80MHz/full-frame misbehaves on a unit: lower
    // M5_LCD_SPI_HZ, or split into two 240x120 strips (CASET/RASET per
    // strip, wait between) -- same API, half the DMA burst.
}

// ---- I2C -------------------------------------------------------------------
static i2c_master_bus_handle_t s_bus;
i2c_master_bus_handle_t m5_i2c_init(void) {
    if (s_bus) return s_bus;
    i2c_master_bus_config_t cfg = {
        .i2c_port = 0,
        .scl_io_num = PIN_I2C_SCL,
        .sda_io_num = PIN_I2C_SDA,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags = {.enable_internal_pullup = true},
    };
    if (i2c_new_master_bus(&cfg, &s_bus) != ESP_OK) {
        ESP_LOGW(TAG, "I2C bus init FAILED");
        s_bus = NULL;
    }
    return s_bus;
}

// ---- button ----------------------------------------------------------------
static bool s_btn_init;
bool m5_button_down(void) {
    if (!s_btn_init) {
        gpio_config_t c = {.pin_bit_mask = 1ULL << PIN_BUTTON,
                           .mode = GPIO_MODE_INPUT,
                           .pull_up_en = GPIO_PULLUP_ENABLE};
        gpio_config(&c);
        s_btn_init = true;
    }
    return gpio_get_level(PIN_BUTTON) == 0;
}

// ---- buzzer + PCM audio on GPIO3 (LEDC timer1/ch1) -------------------------
// Two modes share the piezo: BUZZ (freq = note, duty ~37%) and AUDIO
// (40kHz carrier, duty = sample). Buzzer wins: audio drops while a
// note sounds, and the mode switches back on the next audio write.
#define AUDIO_SR 24000        // tick rate; input is 48kHz stereo
#define AUDIO_RING 4096            // mono samples, ~170ms
static int16_t s_ring[AUDIO_RING];
static volatile uint32_t s_ring_head, s_ring_tail; // head=write tail=read
static volatile uint32_t s_underruns;
static volatile int s_buzzer_freq;
static bool s_audio_mode;          // timer1 currently at audio carrier
static bool s_buzz_init;
static esp_timer_handle_t s_audio_timer;
static bool s_audio_timer_running;

static void buzz_timer_to(int freq_hz) {
    ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_1, (uint32_t)freq_hz);
}
void m5_buzzer_init(void) {
    if (s_buzz_init) return;
    ledc_timer_config_t bt = {.speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = LEDC_TIMER_1,
        .freq_hz = 2000, .clk_cfg = LEDC_AUTO_CLK};
    ledc_timer_config(&bt);
    ledc_channel_config_t bc = {.gpio_num = PIN_BUZZER,
        .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_1,
        .timer_sel = LEDC_TIMER_1, .duty = 0, .hpoint = 0};
    ledc_channel_config(&bc);
    s_buzz_init = true;
    ESP_LOGI(TAG, "buzzer GPIO3 LEDC init OK");
}
void m5_buzzer_set(int freq_hz) {
    if (!s_buzz_init) m5_buzzer_init();
    s_buzzer_freq = freq_hz;
    if (freq_hz <= 0) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        return;
    }
    s_audio_mode = false;
    buzz_timer_to(freq_hz);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 380);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}
static void audio_tick(void *arg) {
    (void)arg;
    if (s_buzzer_freq > 0) return;      // SFX owns the piezo right now
    uint32_t tail = s_ring_tail;
    if (tail == s_ring_head) {          // empty: centre duty = silence
        s_underruns++;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 512);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        return;
    }
    int16_t smp = s_ring[tail & (AUDIO_RING - 1)];
    s_ring_tail = tail + 1;
    // int16 -> 10-bit duty centred at 512, scaled down: piezo is loud
    // and harsh at full swing; ~1/4 amplitude keeps the arp "quiet".
    int duty = 512 + (smp >> 7);        // +-256 max
    if (duty < 0) duty = 0;
    if (duty > 1023) duty = 1023;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, (uint32_t)duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}
int m5_audio_write(const int16_t *stereo, int frames) {
    if (!stereo || frames <= 0) return 0;
    if (!s_buzz_init) m5_buzzer_init();
    if (s_buzzer_freq > 0) return frames; // dropped, SFX playing
    if (!s_audio_mode) {
        s_audio_mode = true;
        buzz_timer_to(40000);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 512);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    }
    if (!s_audio_timer) {
        esp_timer_create_args_t a = {.callback = audio_tick,
                                     .name = "m5_audio"};
        esp_timer_create(&a, &s_audio_timer);
    }
    if (!s_audio_timer_running) {
        // 41us tick ~= 24.4kHz (esp_timer granularity); pitch error
        // ~1.6%, inaudible on a piezo arp.
        esp_timer_start_periodic(s_audio_timer, 1000000 / AUDIO_SR);
        s_audio_timer_running = true;
    }
    int written = 0;             // input frames consumed (48kHz)
    int64_t deadline = esp_timer_get_time()
                     + (int64_t)frames * 1000000 / 48000 + 20000;
    while (written + 1 < frames) {
        uint32_t head = s_ring_head, tail = s_ring_tail;
        uint32_t used = head - tail;
        if (used >= AUDIO_RING - 1) {
            if (esp_timer_get_time() > deadline) break; // give up, drop rest
            vTaskDelay(1);              // ring drains at 24kHz; pace caller
            continue;
        }
        // downmix + downsample x2: average two 48k stereo frames
        int32_t mono = ((int32_t)stereo[written * 2]
                      + (int32_t)stereo[written * 2 + 1]
                      + (int32_t)stereo[written * 2 + 2]
                      + (int32_t)stereo[written * 2 + 3]) / 4;
        s_ring[head & (AUDIO_RING - 1)] = (int16_t)mono;
        s_ring_head = head + 1;
        written += 2;
    }
    return frames; // odd trailing frame, if any, is dropped
}
uint32_t m5_audio_underruns(void) { return s_underruns; }

// ---- RTC BM8563 @0x51 -------------------------------------------------------
static i2c_master_dev_handle_t s_rtc;
static int bcd(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
bool m5_rtc_read(m5_rtc_time_t *out) {
    if (!out || !s_bus) return false;
    if (!s_rtc) {
        i2c_device_config_t d = {.dev_addr_length = I2C_ADDR_BIT_LEN_7,
                                 .device_address = 0x51,
                                 .scl_speed_hz = 400000};
        if (i2c_master_bus_add_device(s_bus, &d, &s_rtc) != ESP_OK)
            return false;
    }
    uint8_t reg = 0x02, buf[7] = {0};   // sec,min,hour,day,weekday,month,year
    if (i2c_master_transmit_receive(s_rtc, &reg, 1, buf, sizeof(buf), 50)
        != ESP_OK)
        return false;
    out->voltage_low = (buf[0] & 0x80) != 0;
    out->second  = bcd(buf[0] & 0x7F);
    out->minute  = bcd(buf[1] & 0x7F);
    out->hour    = bcd(buf[2] & 0x3F);
    out->day     = bcd(buf[3] & 0x3F);
    out->weekday = buf[4] & 0x07;
    out->month   = bcd(buf[5] & 0x1F);
    out->year    = 2000 + bcd(buf[6]);
    return out->month >= 1 && out->month <= 12 && out->day >= 1
        && out->day <= 31 && out->hour < 24 && out->minute < 60
        && out->second < 60;
}

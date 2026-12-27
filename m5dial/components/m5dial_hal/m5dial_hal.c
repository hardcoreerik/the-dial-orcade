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
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include "nvs.h"
#include "esp_ota_ops.h"
#include "esp_system.h"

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


// ---- calibration (NVS "m5_cal") -------------------------------------------
// defaults: base step 2.0x/detent slow, gain 100 (fast spin ~11x)
static m5_cal_t s_cal = {1,100,16, 1,0,0, 0,239,0,239, 0,1,100,100,200,1};
static bool s_cal_loaded;
static int clampi(int v,int a,int b){return v<a?a:v>b?b:v;}
static void cal_sanitize(void){
    s_cal.enc_dir = s_cal.enc_dir<0?-1:1;
    s_cal.enc_gain_pct = clampi(s_cal.enc_gain_pct,50,200);
    s_cal.detents_rev = clampi(s_cal.detents_rev,4,64);
    s_cal.touch_swap=!!s_cal.touch_swap; s_cal.touch_inv_x=!!s_cal.touch_inv_x;
    s_cal.touch_inv_y=!!s_cal.touch_inv_y;
    if(s_cal.touch_x1-s_cal.touch_x0<80){s_cal.touch_x0=0;s_cal.touch_x1=239;}
    if(s_cal.touch_y1-s_cal.touch_y0<80){s_cal.touch_y0=0;s_cal.touch_y1=239;}
    s_cal.rotation &= 3; s_cal.color_bgr=!!s_cal.color_bgr;
    s_cal.bright_pct=clampi(s_cal.bright_pct,20,100);
    s_cal.buzzer_vol_pct=clampi(s_cal.buzzer_vol_pct,0,100);
    if(!s_cal.enc_base_pct) s_cal.enc_base_pct=200;
    // migrate old shipped defaults (175/125) to tuned feel (200/100)
    if(s_cal.enc_base_pct==175 && s_cal.enc_gain_pct==125){s_cal.enc_base_pct=200;s_cal.enc_gain_pct=100;}
    s_cal.enc_base_pct=clampi(s_cal.enc_base_pct,100,300);
    s_cal.touch_sens=clampi(s_cal.touch_sens,0,2);
}
const m5_cal_t *m5_cal_get(void){
    if(!s_cal_loaded){
        s_cal_loaded=true;
        nvs_handle_t h;
        if(nvs_open("m5_cal",NVS_READONLY,&h)==ESP_OK){
            int32_t v;
            #define LD(k,f) if(nvs_get_i32(h,k,&v)==ESP_OK) s_cal.f=v
            LD("enc_dir",enc_dir); LD("enc_gain",enc_gain_pct);
            LD("det_rev",detents_rev); LD("t_swap",touch_swap);
            LD("t_invx",touch_inv_x); LD("t_invy",touch_inv_y);
            LD("t_x0",touch_x0); LD("t_x1",touch_x1);
            LD("t_y0",touch_y0); LD("t_y1",touch_y1);
            LD("rot",rotation); LD("bgr",color_bgr);
            LD("bright",bright_pct); LD("buzzvol",buzzer_vol_pct); LD("enc_base",enc_base_pct); LD("t_sens",touch_sens);
            #undef LD
            nvs_close(h);
        }
        cal_sanitize();
        ESP_LOGI(TAG,"CAL dir=%d base=%d gain=%d det_rev=%d tswap=%d tinv=%d,%d trange=%d..%d,%d..%d rot=%d bgr=%d bright=%d buzzvol=%d",
            s_cal.enc_dir,s_cal.enc_base_pct,s_cal.enc_gain_pct,s_cal.detents_rev,s_cal.touch_swap,
            s_cal.touch_inv_x,s_cal.touch_inv_y,s_cal.touch_x0,s_cal.touch_x1,
            s_cal.touch_y0,s_cal.touch_y1,s_cal.rotation,s_cal.color_bgr,
            s_cal.bright_pct,s_cal.buzzer_vol_pct);
    }
    return &s_cal;
}
void m5_cal_save(void){
    m5_cal_get(); cal_sanitize();
    nvs_handle_t h;
    if(nvs_open("m5_cal",NVS_READWRITE,&h)!=ESP_OK) return;
    nvs_set_i32(h,"enc_dir",s_cal.enc_dir);
    nvs_set_i32(h,"enc_gain",s_cal.enc_gain_pct);
    nvs_set_i32(h,"det_rev",s_cal.detents_rev);
    nvs_set_i32(h,"t_swap",s_cal.touch_swap);
    nvs_set_i32(h,"t_invx",s_cal.touch_inv_x);
    nvs_set_i32(h,"t_invy",s_cal.touch_inv_y);
    nvs_set_i32(h,"t_x0",s_cal.touch_x0); nvs_set_i32(h,"t_x1",s_cal.touch_x1);
    nvs_set_i32(h,"t_y0",s_cal.touch_y0); nvs_set_i32(h,"t_y1",s_cal.touch_y1);
    nvs_set_i32(h,"rot",s_cal.rotation); nvs_set_i32(h,"bgr",s_cal.color_bgr);
    nvs_set_i32(h,"bright",s_cal.bright_pct);
    nvs_set_i32(h,"buzzvol",s_cal.buzzer_vol_pct);
    nvs_set_i32(h,"enc_base",s_cal.enc_base_pct);
    nvs_set_i32(h,"t_sens",s_cal.touch_sens);
    nvs_commit(h); nvs_close(h);
    ESP_LOGI(TAG,"CAL saved");
}
void m5_lcd_apply_cal(void); // fwd (defined with LCD below)
void m5_cal_apply(const m5_cal_t *cal){
    if(cal) s_cal=*cal;
    s_cal_loaded=true; cal_sanitize();
    m5_lcd_apply_cal();
}
void m5_cal_reset_defaults(void){
    m5_cal_t d={1,100,16, 1,0,0, 0,239,0,239, 0,1,100,100,200,1};
    m5_cal_apply(&d); m5_cal_save();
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

static int s_bright_req = 100;
void m5_set_brightness(int pct) {
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    s_bright_req = pct;
    pct = pct * m5_cal_get()->bright_pct / 100; // calibration trim
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0,
                  (uint32_t)(1023 * pct / 100));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

void m5_lcd_apply_cal(void){
    if(!s_io) return;
    const m5_cal_t *c=m5_cal_get();
    static const uint8_t rot_bits[4]={0x00,0x60,0xC0,0xA0}; // -,MV|MX,MX|MY,MV|MY
    uint8_t mad = rot_bits[c->rotation & 3] | (c->color_bgr?0x08:0x00);
    CMD1(0x36, mad);
    m5_set_brightness(s_bright_req);
    ESP_LOGI(TAG,"CAL lcd rot=%d bgr=%d madctl=0x%02x bright_trim=%d",
             c->rotation,c->color_bgr,mad,c->bright_pct);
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

    // GC9A01 init: M5GFX Panel_GC9A01 list0 exact (OrcDial-proven
    // M5GFX 0.2.31 autodetect for M5Dial), then INVON/COLMOD/MADCTL
    // after DISPON in M5GFX order.
    CMD(0xEF);
    CMDN(0xEB, 0x14);
    CMD(0xFE); CMD(0xEF);
    CMDN(0xEB, 0x14);
    CMD1(0x84, 0x40); CMD1(0x85, 0xFF); CMD1(0x86, 0xFF);
    CMD1(0x87, 0xFF); CMD1(0x88, 0x0A); CMD1(0x89, 0x21);
    CMD1(0x8A, 0x00); CMD1(0x8B, 0x80); CMD1(0x8C, 0x01);
    CMD1(0x8D, 0x01); CMD1(0x8E, 0xFF); CMD1(0x8F, 0xFF);
    CMDN(0xB6, 0x00, 0x20);
    // MADCTL/COLMOD/INVON sent after DISPON below (M5GFX order).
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
               0x71, 0xEF, 0x70, 0x70);
    CMDN(0x63, 0x18, 0x11, 0x71, 0xF1, 0x70, 0x70, 0x18, 0x13,
               0x71, 0xF3, 0x70, 0x70);
    CMDN(0x64, 0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07);
    CMDN(0x66, 0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00,
               0x00, 0x00);
    CMDN(0x67, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10,
               0x32, 0x98);
    CMDN(0x74, 0x10, 0x68, 0x80, 0x00, 0x00, 0x4E, 0x00);
    CMDN(0x98, 0x3E, 0x07);
    CMD1(0x35, 0x00);            // TEON with param 0x00 (M5GFX)
    CMD(0x11);                   // SLPOUT
    vTaskDelay(pdMS_TO_TICKS(120));
    CMD(0x29);                   // DISPON
    CMD(0x21);                   // INVON (M5GFX panel invert=true)
    CMD1(0x3A, 0x05);            // COLMOD: RGB565
    CMD1(0x36, 0x08);            // MADCTL default; cal applied below
    vTaskDelay(pdMS_TO_TICKS(20));

    // Backlight LEDC timer0/ch0, PWM 44100Hz (M5GFX autodetect)
    ledc_timer_config_t blt = {.speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = LEDC_TIMER_0,
        .freq_hz = 44100, .clk_cfg = LEDC_AUTO_CLK};
    ledc_timer_config(&blt);
    ledc_channel_config_t blc = {.gpio_num = PIN_LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0};
    ledc_channel_config(&blc);
    m5_set_brightness(bright_pct);
    m5_lcd_apply_cal();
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
static void overlay_draw(uint16_t *fb); // gear/settings/hold, below
void m5_lcd_push_async(const uint16_t *fb240) {
    if (!s_io || !fb240) return;
    overlay_draw((uint16_t *)fb240); // gear every game frame, on top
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
bool m5_button_raw_down(void) {
    if (!s_btn_init) {
        gpio_config_t c = {.pin_bit_mask = 1ULL << PIN_BUTTON,
                           .mode = GPIO_MODE_INPUT,
                           .pull_up_en = GPIO_PULLUP_ENABLE};
        gpio_config(&c);
        s_btn_init = true;
    }
    return gpio_get_level(PIN_BUTTON) == 0 || m5_sim_button_down();
}
bool m5_button_down(void) {
    // While the HAL settings overlay is open the button belongs to it,
    // not to gameplay (exit-hold uses the raw read).
    if (m5_settings_is_open()) return false;
    return m5_button_raw_down();
}

// ---- buzzer + PCM audio on GPIO3 (LEDC timer1/ch1) -------------------------
// Two modes share the piezo: BUZZ (freq = note, duty ~37%) and AUDIO
// (40kHz carrier, duty = sample). Buzzer wins: audio drops while a
// note sounds, and the mode switches back on the next audio write.
#define AUDIO_SR 12000        // tick rate (2 ring samples/tick); input 48kHz stereo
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
// Buzzer single-voice budget: max ~7 note starts/sec, short decay
// envelope, 700ms watchdog. Kills beep spam (auto-fire/kill ticks)
// while keeping priority stingers audible. Volume=cal buzzer_vol.
static int64_t s_buzz_start_us, s_buzz_last_start_us;
static int s_buzz_duty;
static uint32_t s_buzz_started, s_buzz_dropped;
void m5_buzzer_set(int freq_hz) {
    if (!s_buzz_init) m5_buzzer_init();
    if (freq_hz <= 0) {
        s_buzzer_freq = 0; s_buzz_duty = 0;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        return;
    }
    int64_t now = esp_timer_get_time();
    if (freq_hz == s_buzzer_freq && now - s_buzz_start_us < 60000)
        return; // same note retrigger: coalesce
    if (now - s_buzz_last_start_us < 140000) { s_buzz_dropped++; return; }
    s_buzz_last_start_us = now; s_buzz_start_us = now; s_buzz_started++;
    s_buzzer_freq = freq_hz;
    s_audio_mode = false;
    buzz_timer_to(freq_hz);
    s_buzz_duty = 300 * m5_cal_get()->buzzer_vol_pct / 100; // ~29% max
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, (uint32_t)s_buzz_duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}
static int32_t s_hp_lp;                 // DC/low-drone removal state
static uint32_t s_aud_ticks, s_aud_gated;
static int s_aud_peak_dev;
static void audio_tick(void *arg) {
    (void)arg;
    s_aud_ticks++;
    if (s_buzzer_freq > 0) {
        // envelope decay + watchdog: no continuous tone, ever
        int64_t age = esp_timer_get_time() - s_buzz_start_us;
        if (age > 700000) { m5_buzzer_set(0); return; }
        if (age > 40000 && s_buzz_duty > 0) {
            s_buzz_duty = s_buzz_duty * 31 / 32; // ~exp decay per tick
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1,
                          (uint32_t)s_buzz_duty);
            ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        }
        return;                         // SFX owns the piezo right now
    }
    uint32_t tail = s_ring_tail;
    if (tail == s_ring_head) {          // empty: duty 0 = true silence
        s_underruns++;                  // (512 = 40kHz square = buzz)
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        return;
    }
    if (s_ring_head - tail < 2) { s_underruns++; return; }
    int32_t smp = ((int32_t)s_ring[tail & (AUDIO_RING - 1)] +
                   s_ring[(tail + 1) & (AUDIO_RING - 1)]) / 2;
    s_ring_tail = tail + 2;
    // high-pass: strip DC + engine rumble below ~150Hz at 12kHz tick
    s_hp_lp += (smp - s_hp_lp) >> 4;
    int32_t hp = smp - s_hp_lp;
    int dev = (int)((hp >> 7) * s_cal.buzzer_vol_pct / 100);
    if (dev > 200) dev = 200;           // soft limit duty swing
    if (dev < -200) dev = -200;
    if (dev > -6 && dev < 6) {          // deadband gate: silence, not buzz
        s_aud_gated++;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        return;
    }
    int adev = dev < 0 ? -dev : dev;
    if (adev > s_aud_peak_dev) s_aud_peak_dev = adev;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1,
                  (uint32_t)(512 + dev));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}
void m5_audio_stats(uint32_t *ticks, uint32_t *gated, uint32_t *under,
                    int *peak_dev, uint32_t *buzz_on, uint32_t *buzz_drop) {
    *ticks = s_aud_ticks; *gated = s_aud_gated; *under = s_underruns;
    *peak_dev = s_aud_peak_dev; *buzz_on = s_buzz_started;
    *buzz_drop = s_buzz_dropped;
}
int m5_audio_write(const int16_t *stereo, int frames) {
    if (!stereo || frames <= 0) return 0;
    if (!s_buzz_init) m5_buzzer_init();
    if (s_buzzer_freq > 0) return frames; // dropped, SFX playing
    if (!s_audio_mode) {
        s_audio_mode = true;
        buzz_timer_to(40000);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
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


// ---- boot policy + exit hold + gear/settings overlay + SIM console -------
// Boot policy: the factory launcher is home. A game, once up, marks
// itself valid and re-arms factory as the NEXT boot partition, so any
// reset / power-cycle lands in the launcher, never back in the game.
// (Launcher sets boot=ota_N only for the one launch restart.)
static bool s_boot_armed;
static bool s_is_game;
bool m5_running_is_game(void) {
    if (!s_boot_armed) {
        const esp_partition_t *run = esp_ota_get_running_partition();
        s_is_game = run && run->subtype != ESP_PARTITION_SUBTYPE_APP_FACTORY;
    }
    return s_is_game;
}
void m5_exit_to_launcher(void) {
    const esp_partition_t *f = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    printf("EXIT -> launcher factory=%p\n", (const void *)f);
    fflush(stdout);
    if (f) esp_ota_set_boot_partition(f);
    vTaskDelay(pdMS_TO_TICKS(30));
    esp_restart();
}
static void sim_console_start(void); // below
void m5_boot_arm_launcher(void) {
    if (s_boot_armed) return;
    s_boot_armed = true;
    const esp_partition_t *run = esp_ota_get_running_partition();
    s_is_game = run && run->subtype != ESP_PARTITION_SUBTYPE_APP_FACTORY;
    const esp_partition_t *f = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    esp_err_t mv = ESP_OK;
    if (s_is_game) mv = esp_ota_mark_app_valid_cancel_rollback();
    esp_err_t e = f ? esp_ota_set_boot_partition(f) : ESP_ERR_NOT_FOUND;
    printf("BOOT_ARM running=%s subtype=0x%x mark_valid=%s next_boot=factory err=%s\n",
           run ? run->label : "?", run ? (int)run->subtype : -1,
           esp_err_to_name(mv), esp_err_to_name(e));
    fflush(stdout);
    sim_console_start();
}

// ---- settings overlay state ------------------------------------------------
#define SET_ROWS 9
static bool s_set_open;
static int s_set_sel;
static int64_t s_beep_until_us;
static void hal_beep(int freq, int ms) {
    m5_buzzer_set(freq);
    s_beep_until_us = esp_timer_get_time() + (int64_t)ms * 1000;
}
bool m5_settings_is_open(void) { return s_set_open; }
void m5_settings_open_overlay(void) {
    if (!m5_running_is_game() || s_set_open) return;
    s_set_open = true; s_set_sel = 0;
    printf("SETTINGS open (gear) rows=VOL BRIGHT TOUCH WHEELGAIN WHEELDIR WIFI CAL LAUNCHER CLOSE\n");
    hal_beep(1319, 45);
}
static void shared_write(const char *key, int val) {
    const char *ns[2] = {"m5knob", "m5_knob"};
    for (int i = 0; i < 2; i++) {
        nvs_handle_t h;
        if (nvs_open(ns[i], NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_i32(h, key, val); nvs_commit(h); nvs_close(h);
        }
    }
}
static void boot_ui_write(int v) {
    nvs_handle_t h;
    if (nvs_open("m5knob", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "boot_ui", v); nvs_commit(h); nvs_close(h);
    }
}
static void settings_activate(int dir) { // dir -1/0/+1 (0=press/cycle)
    m5_cal_t c = *m5_cal_get();
    switch (s_set_sel) {
    case 0: // VOLUME (cal buzzer_vol scales PCM+buzzer live)
        c.buzzer_vol_pct += dir ? dir * 10 : 10;
        if (dir == 0 && c.buzzer_vol_pct > 100) c.buzzer_vol_pct = 0;
        if (c.buzzer_vol_pct < 0) c.buzzer_vol_pct = 0;
        if (c.buzzer_vol_pct > 100) c.buzzer_vol_pct = 100;
        m5_cal_apply(&c); m5_cal_save(); shared_write("vol", c.buzzer_vol_pct);
        hal_beep(1200, 40); break;
    case 1: // BRIGHTNESS (cal trim, live)
        c.bright_pct += dir ? dir * 10 : 10;
        if (dir == 0 && c.bright_pct > 100) c.bright_pct = 20;
        if (c.bright_pct < 20) c.bright_pct = 20;
        if (c.bright_pct > 100) c.bright_pct = 100;
        m5_cal_apply(&c); m5_cal_save(); shared_write("bright", c.bright_pct);
        hal_beep(1100, 40); break;
    case 2: // TOUCH SENS
        c.touch_sens = (c.touch_sens + (dir < 0 ? 2 : 1)) % 3;
        m5_cal_apply(&c); m5_cal_save(); hal_beep(1100, 40); break;
    case 3: // WHEEL GAIN
        c.enc_gain_pct += dir ? dir * 10 : 10;
        if (dir == 0 && c.enc_gain_pct > 200) c.enc_gain_pct = 50;
        if (c.enc_gain_pct < 50) c.enc_gain_pct = 50;
        if (c.enc_gain_pct > 200) c.enc_gain_pct = 200;
        m5_cal_apply(&c); m5_cal_save(); hal_beep(1400, 40); break;
    case 4: // WHEEL DIR
        c.enc_dir = -c.enc_dir;
        m5_cal_apply(&c); m5_cal_save(); hal_beep(990, 40); break;
    case 5: // WIFI: launcher owns the WiFi stack; reboot into its WiFi UI
        printf("SETTINGS wifi -> launcher wifi UI\n"); boot_ui_write(1);
        m5_exit_to_launcher(); break;
    case 6: // CALIBRATE: launcher owns calibration UI
        printf("SETTINGS calibrate -> launcher cal UI\n"); boot_ui_write(2);
        m5_exit_to_launcher(); break;
    case 7: // LAUNCHER
        printf("SETTINGS exit to launcher\n"); m5_exit_to_launcher(); break;
    default: // CLOSE
        s_set_open = false; printf("SETTINGS close\n"); hal_beep(740, 45); break;
    }
    const m5_cal_t *a = m5_cal_get();
    printf("SETTINGS row=%d vol=%d bright=%d sens=%d gain=%d dir=%d open=%d\n",
           s_set_sel, a->buzzer_vol_pct, a->bright_pct, a->touch_sens,
           a->enc_gain_pct, a->enc_dir, (int)s_set_open);
    fflush(stdout);
}
void m5_settings_encoder(int detents) {
    if (!s_set_open || !detents) return;
    s_set_sel = ((s_set_sel + detents) % SET_ROWS + SET_ROWS) % SET_ROWS;
    printf("SETTINGS sel=%d\n", s_set_sel);
    hal_beep(1568, 25);
}
// physical 240 coords; row geometry must match overlay_draw()
bool m5_settings_touch(int px, int py) {
    if (!s_set_open) return false;
    int dx = px - 192, dy = py - 48;
    if (dx * dx + dy * dy <= 34 * 34) { // gear again = close
        s_set_sel = SET_ROWS - 1; settings_activate(0); return true;
    }
    if (py >= 58 && py < 58 + SET_ROWS * 16) {
        s_set_sel = (py - 58) / 16;
        int dir = px < 70 ? -1 : px > 170 ? 1 : 0;
        settings_activate(dir);
    }
    return true;
}
void m5_settings_button_poll(void) {
    static bool prev;
    bool now = m5_button_raw_down();
    if (s_set_open && now && !prev) settings_activate(0);
    prev = now;
}

// ---- 5s button-hold exit (cancel on release, ring+countdown overlay) -----
static int64_t s_hold_start_us;
static int s_hold_beep_sec;
static int s_hold_set_opened;
float m5_exit_hold_progress(void) {
    if (!s_hold_start_us) return 0;
    float p = (esp_timer_get_time() - s_hold_start_us) / 5000000.0f;
    return p > 1 ? 1 : p;
}
void m5_exit_hold_update(int touch_center) {
    int64_t now = esp_timer_get_time();
    if (s_beep_until_us && now > s_beep_until_us) {
        s_beep_until_us = 0; m5_buzzer_set(0);
    }
    if (!m5_running_is_game()) { s_hold_start_us = 0; return; } // launcher is home
    int down = m5_button_raw_down() || touch_center;
    if (!down) {
        if (s_hold_start_us && now - s_hold_start_us > 400000)
            printf("EXIT_HOLD cancelled at %lldms (released)\n",
                   (long long)((now - s_hold_start_us) / 1000));
        s_hold_start_us = 0; s_hold_beep_sec = 0; s_hold_set_opened = 0; return;
    }
    if (!s_hold_start_us) {
        s_hold_start_us = now; s_hold_beep_sec = 0;
        s_hold_beep_sec = 0; // start log deferred to 1s (short presses stay quiet)
        return;
    }
    if (now - s_hold_start_us >= 1200000 && !s_hold_set_opened &&
        !s_set_open) {
        s_hold_set_opened = 1;
        printf("SETTINGS open (button hold 1.2s; keep holding to 5s = launcher)\n");
        m5_settings_open_overlay();
    }
    int sec = (int)((now - s_hold_start_us) / 1000000);
    if (sec >= 1 && sec > s_hold_beep_sec && sec < 5) {
        s_hold_beep_sec = sec;
        printf("EXIT_HOLD %ds/5s release to cancel\n", sec);
        hal_beep(880 + sec * 220, 120);
    }
    if (now - s_hold_start_us >= 5000000) {
        printf("EXIT_HOLD 5s reached -> launcher\n");
        m5_exit_to_launcher();
    }
}

// ---- overlay drawing (composited into fb in m5_lcd_push_async) ------------
// fb is byte-swapped RGB565 (same C() storage as the games).
static uint16_t ov_c(int r, int g, int b) {
    uint16_t v = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    return (uint16_t)((v >> 8) | (v << 8));
}
static void ov_px(uint16_t *fb, int x, int y, uint16_t c) {
    if ((unsigned)x < 240 && (unsigned)y < 240) fb[y * 240 + x] = c;
}
static void ov_disc(uint16_t *fb, int cx, int cy, int r, uint16_t c) {
    for (int y = cy - r; y <= cy + r; y++)
        for (int x = cx - r; x <= cx + r; x++) {
            int dx = x - cx, dy = y - cy;
            if (dx * dx + dy * dy <= r * r) ov_px(fb, x, y, c);
        }
}
static void ov_ring(uint16_t *fb, int cx, int cy, int r0, int r1, uint16_t c) {
    for (int y = cy - r1; y <= cy + r1; y++)
        for (int x = cx - r1; x <= cx + r1; x++) {
            int dx = x - cx, dy = y - cy, d = dx * dx + dy * dy;
            if (d >= r0 * r0 && d <= r1 * r1) ov_px(fb, x, y, c);
        }
}
typedef struct { char ch; const char *rows[7]; } ov_glyph_t;
static const ov_glyph_t ov_font[] = {
 {'A',{" ### ","#   #","#   #","#####","#   #","#   #","#   #"}},
 {'B',{"#### ","#   #","#   #","#### ","#   #","#   #","#### "}},
 {'C',{" ####","#    ","#    ","#    ","#    ","#    "," ####"}},
 {'D',{"#### ","#   #","#   #","#   #","#   #","#   #","#### "}},
 {'E',{"#####","#    ","#    ","#### ","#    ","#    ","#####"}},
 {'F',{"#####","#    ","#    ","#### ","#    ","#    ","#    "}},
 {'G',{" ####","#    ","#    ","#  ##","#   #","#   #"," ####"}},
 {'H',{"#   #","#   #","#   #","#####","#   #","#   #","#   #"}},
 {'I',{" ### ","  #  ","  #  ","  #  ","  #  ","  #  "," ### "}},
 {'J',{"#####","    #","    #","    #","    #","#   #"," ### "}},
 {'K',{"#   #","#  # ","# #  ","##   ","# #  ","#  # ","#   #"}},
 {'L',{"#    ","#    ","#    ","#    ","#    ","#    ","#####"}},
 {'M',{"#   #","## ##","# # #","# # #","#   #","#   #","#   #"}},
 {'N',{"#   #","##  #","# # #","#  ##","#   #","#   #","#   #"}},
 {'O',{" ### ","#   #","#   #","#   #","#   #","#   #"," ### "}},
 {'P',{"#### ","#   #","#   #","#### ","#    ","#    ","#    "}},
 {'Q',{" ### ","#   #","#   #","#   #","# # #","#  # "," ## #"}},
 {'R',{"#### ","#   #","#   #","#### ","# #  ","#  # ","#   #"}},
 {'S',{" ####","#    ","#    "," ### ","    #","    #","#### "}},
 {'T',{"#####","  #  ","  #  ","  #  ","  #  ","  #  ","  #  "}},
 {'U',{"#   #","#   #","#   #","#   #","#   #","#   #"," ### "}},
 {'V',{"#   #","#   #","#   #","#   #","#   #"," # # ","  #  "}},
 {'W',{"#   #","#   #","#   #","# # #","# # #","## ##","#   #"}},
 {'X',{"#   #"," # # ","  #  ","  #  ","  #  "," # # ","#   #"}},
 {'Y',{"#   #","#   #"," # # ","  #  ","  #  ","  #  ","  #  "}},
 {'Z',{"#####","    #","   # ","  #  "," #   ","#    ","#####"}},
 {'0',{" ### ","#  ##","# # #","##  #","#   #","#   #"," ### "}},
 {'1',{"  #  "," ##  ","# #  ","  #  ","  #  ","  #  ","#####"}},
 {'2',{" ### ","#   #","    #","   # ","  #  "," #   ","#####"}},
 {'3',{"#####","   # ","  #  ","   # ","    #","#   #"," ### "}},
 {'4',{"   # ","  ## "," # # ","#  # ","#####","   # ","   # "}},
 {'5',{"#####","#    ","#### ","    #","    #","#   #"," ### "}},
 {'6',{" ### ","#    ","#    ","#### ","#   #","#   #"," ### "}},
 {'7',{"#####","    #","   # ","  #  "," #   "," #   "," #   "}},
 {'8',{" ### ","#   #","#   #"," ### ","#   #","#   #"," ### "}},
 {'9',{" ### ","#   #","#   #"," ####","    #","    #"," ### "}},
 {':',{"     ","  #  ","  #  ","     ","  #  ","  #  ","     "}},
 {'.',{"     ","     ","     ","     ","     "," ##  "," ##  "}},
 {'/',{"    #","    #","   # ","  #  "," #   ","#    ","#    "}},
 {'-',{"     ","     ","     ","#####","     ","     ","     "}},
 {'+',{"     ","  #  ","  #  ","#####","  #  ","  #  ","     "}},
 {'%',{"##  #","## # ","    #","   # ","  #  "," # ##","#  ##"}},
 {'>',{"#    "," #   ","  #  ","   # ","  #  "," #   ","#    "}},
 {' ',{"     ","     ","     ","     ","     ","     ","     "}},
};
static void ov_text(uint16_t *fb, int x, int y, const char *s, int scale, uint16_t c) {
    for (; *s; s++) {
        char ch = *s;
        if (ch >= 'a' && ch <= 'z') ch -= 32;
        const ov_glyph_t *gl = &ov_font[sizeof(ov_font) / sizeof(ov_font[0]) - 1];
        for (size_t i = 0; i < sizeof(ov_font) / sizeof(ov_font[0]); i++)
            if (ov_font[i].ch == ch) { gl = &ov_font[i]; break; }
        for (int row = 0; row < 7; row++)
            for (int col = 0; col < 5; col++)
                if (gl->rows[row][col] == '#')
                    for (int dy = 0; dy < scale; dy++)
                        for (int dx = 0; dx < scale; dx++)
                            ov_px(fb, x + col * scale + dx, y + row * scale + dy, c);
        x += 6 * scale;
    }
}
static int ov_text_w(const char *s, int scale) {
    return (int)strlen(s) * 6 * scale - scale;
}
static void ov_text_c(uint16_t *fb, int cx, int y, const char *s, int scale, uint16_t c) {
    ov_text(fb, cx - ov_text_w(s, scale) / 2, y, s, scale, c);
}
static void draw_gear_overlay(uint16_t *fb) {
    const int cx = 192, cy = 48; // inside rim, reachable tap target
    ov_disc(fb, cx, cy, 17, ov_c(14, 20, 30));
    ov_ring(fb, cx, cy, 16, 17, ov_c(90, 200, 240));
    static const int tx[8] = {12, 9, 0, -9, -12, -9, 0, 9};
    static const int ty[8] = {0, 9, 12, 9, 0, -9, -12, -9};
    for (int k = 0; k < 8; k++)
        ov_disc(fb, cx + tx[k], cy + ty[k], 4, ov_c(235, 245, 255));
    ov_ring(fb, cx, cy, 7, 11, ov_c(235, 245, 255));
    ov_disc(fb, cx, cy, 6, ov_c(14, 20, 30));
    ov_disc(fb, cx, cy, 3, ov_c(255, 210, 80));
}
static void draw_settings_overlay(uint16_t *fb) {
    const m5_cal_t *c = m5_cal_get();
    ov_disc(fb, 120, 120, 112, ov_c(10, 16, 26));
    ov_ring(fb, 120, 120, 109, 112, ov_c(90, 200, 240));
    ov_text_c(fb, 120, 30, "SETTINGS", 2, ov_c(255, 224, 90));
    static const char *labels[SET_ROWS] = {
        "VOLUME", "BRIGHT", "TOUCH", "WHEEL GAIN", "WHEEL DIR",
        "WIFI", "CALIBRATE", "LAUNCHER", "CLOSE"};
    char vals[SET_ROWS][16];
    snprintf(vals[0], 16, "%d%%", c->buzzer_vol_pct);
    snprintf(vals[1], 16, "%d%%", c->bright_pct);
    snprintf(vals[2], 16, "%s", c->touch_sens == 2 ? "HIGH" : c->touch_sens == 0 ? "LOW" : "MED");
    snprintf(vals[3], 16, "%d%%", c->enc_gain_pct);
    snprintf(vals[4], 16, "%s", c->enc_dir > 0 ? "CW+" : "CW-");
    snprintf(vals[5], 16, "JOIN>");
    snprintf(vals[6], 16, "OPEN>");
    snprintf(vals[7], 16, "EXIT>");
    vals[8][0]=0;
    for (int i = 0; i < SET_ROWS; i++) {
        int y = 58 + i * 16;
        if (i == s_set_sel)
            for (int yy = y - 2; yy < y + 13; yy++)
                for (int xx = 34; xx < 206; xx++) {
                    int dx = xx - 120, dy = yy - 120;
                    if (dx * dx + dy * dy < 110 * 110)
                        ov_px(fb, xx, yy, ov_c(24, 60, 86));
                }
        uint16_t col = i == 7 ? ov_c(255, 170, 90) : ov_c(225, 240, 255);
        if (i == s_set_sel) ov_text(fb, 36, y, ">", 1, ov_c(255, 224, 90));
        ov_text(fb, 46, y, labels[i], 1, col);
        ov_text(fb, 202 - ov_text_w(vals[i], 1), y, vals[i], 1, ov_c(170, 230, 255));
    }
    ov_text_c(fb, 120, 208, "HOLD BTN 5S EXIT", 1, ov_c(150, 180, 205));
}
static void draw_hold_overlay(uint16_t *fb, float p) {
    // progress arc around the rim + countdown in the middle
    static const int8_t ax[36] = {0,17,34,50,64,77,87,94,98,100,98,94,87,77,64,50,34,17,0,-17,-34,-50,-64,-77,-87,-94,-98,-100,-98,-94,-87,-77,-64,-50,-34,-17};
    static const int8_t ay[36] = {-100,-98,-94,-87,-77,-64,-50,-34,-17,0,17,34,50,64,77,87,94,98,100,98,94,87,77,64,50,34,17,0,-17,-34,-50,-64,-77,-87,-94,-98};
    int segs = (int)(p * 36.0f);
    for (int i = 0; i < segs && i < 36; i++) {
        int x = 120 + ax[i] * 112 / 100, y = 120 + ay[i] * 112 / 100;
        ov_disc(fb, x, y, 4, p > 0.8f ? ov_c(255, 90, 70) : ov_c(255, 190, 60));
    }
    ov_disc(fb, 120, 120, 36, ov_c(10, 16, 26));
    ov_ring(fb, 120, 120, 34, 36, ov_c(255, 190, 60));
    ov_text_c(fb, 120, 94, "EXIT", 2, ov_c(255, 224, 90));
    char d[2] = {(char)('0' + (5 - (int)(p * 5.0f))), 0};
    if (d[0] < '1') d[0] = '1';
    ov_text_c(fb, 120, 112, d, 4, ov_c(255, 255, 255));
    ov_text_c(fb, 120, 166, "RELEASE TO CANCEL", 1, ov_c(200, 225, 245));
}
static const uint16_t *s_last_fb;
static void sim_shot_fb(const uint16_t *fb);
static volatile int s_shot_pending;
static void overlay_draw(uint16_t *fb) {
    s_last_fb = fb;
    if (!fb) return;
    if (m5_running_is_game()) { // launcher draws its own gear
        if (s_set_open) draw_settings_overlay(fb);
        else draw_gear_overlay(fb);
        float p = m5_exit_hold_progress();
        if (p > 0.02f) draw_hold_overlay(fb, p);
    }
    if (s_shot_pending) { s_shot_pending = 0; sim_shot_fb(fb); }
}

// ---- SIM console: serial input injection + frame dump (playtest) ----------
// Commands (one per line): sim enc <n> <interval_ms> | sim touch <x> <y> <ms>
// sim btn <ms> | sim gear | sim shot | sim state | sim exit
// Touch coords are physical 240x240. shot dumps base64 RGB565-swapped fb.
static int64_t s_sim_btn_until_us;
void m5_sim_button(int ms) {
    s_sim_btn_until_us = esp_timer_get_time() + (int64_t)ms * 1000;
    printf("SIM btn %dms\n", ms);
}
bool m5_sim_button_down(void) {
    return s_sim_btn_until_us && esp_timer_get_time() < s_sim_btn_until_us;
}
void kc_sim_detent_once(int dir);
void kc_sim_touch(int px, int py, int ms);
static void sim_shot_fb(const uint16_t *fb) {
    static const char b64[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    if (!fb) { printf("SIM shot no frame yet\n"); return; }
    const uint8_t *p = (const uint8_t *)fb;
    int n = 240 * 240 * 2;
    printf("SIMSHOT BEGIN %d\n", n);
    char line[97]; int li = 0;
    for (int i = 0; i < n; i += 3) {
        int rem = n - i;
        uint32_t v = (uint32_t)p[i] << 16;
        if (rem > 1) v |= (uint32_t)p[i + 1] << 8;
        if (rem > 2) v |= p[i + 2];
        line[li++] = b64[(v >> 18) & 63];
        line[li++] = b64[(v >> 12) & 63];
        line[li++] = rem > 1 ? b64[(v >> 6) & 63] : '=';
        line[li++] = rem > 2 ? b64[v & 63] : '=';
        if (li >= 96) { line[li] = 0; printf("%s\n", line); li = 0; }
    }
    if (li) { line[li] = 0; printf("%s\n", line); }
    printf("SIMSHOT END\n");
    fflush(stdout);
}
static void sim_task(void *arg) {
    (void)arg;
    char buf[96];
    printf("SIM console ready: sim enc|touch|btn|gear|shot|state|exit\n");
    fflush(stdout);
    int bi = 0;
    while (1) {
        char ch;
        int r = read(STDIN_FILENO, &ch, 1); // byte-wise: no stdio buffering
        if (r <= 0) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        if (ch != '\n' && ch != '\r') {
            if (bi < 95) buf[bi++] = ch;
            continue;
        }
        if (!bi) continue;
        buf[bi] = 0; bi = 0;
        printf("SIM rx: %s\n", buf); fflush(stdout);
        char cmd[16] = {0};
        if (sscanf(buf, "sim %15s", cmd) != 1) continue;
        if (!strcmp(cmd, "enc")) {
            int n = 0, ms = 100;
            sscanf(buf, "sim enc %d %d", &n, &ms);
            int dir = n < 0 ? -1 : 1, cnt = n < 0 ? -n : n;
            printf("SIM enc %d interval %dms\n", n, ms);
            for (int i = 0; i < cnt; i++) {
                kc_sim_detent_once(dir);
                if (ms > 0) vTaskDelay(pdMS_TO_TICKS(ms));
            }
            printf("SIM enc done\n");
        } else if (!strcmp(cmd, "touch")) {
            int x = 120, y = 120, ms = 200;
            sscanf(buf, "sim touch %d %d %d", &x, &y, &ms);
            kc_sim_touch(x, y, ms);
        } else if (!strcmp(cmd, "btn")) {
            int ms = 200; sscanf(buf, "sim btn %d", &ms); m5_sim_button(ms);
        } else if (!strcmp(cmd, "gear")) {
            m5_settings_open_overlay();
        } else if (!strcmp(cmd, "shot")) {
            s_shot_pending = 1; // dumped in next push, post-overlay
        } else if (!strcmp(cmd, "state")) {
            const esp_partition_t *run = esp_ota_get_running_partition();
            uint32_t tk, gt, un, bo, bd; int pk;
            m5_audio_stats(&tk, &gt, &un, &pk, &bo, &bd);
            printf("SIM state running=%s game=%d settings=%d sel=%d hold=%.2f "
                   "aud_ticks=%u gated=%u under=%u peak_dev=%d buzz=%u/%u\n",
                   run ? run->label : "?", (int)m5_running_is_game(),
                   (int)s_set_open, s_set_sel, (double)m5_exit_hold_progress(),
                   (unsigned)tk, (unsigned)gt, (unsigned)un, pk,
                   (unsigned)bo, (unsigned)bd);
        } else if (!strcmp(cmd, "exit")) {
            m5_exit_to_launcher();
        }
        fflush(stdout);
    }
    vTaskDelete(NULL);
}
static void sim_console_start(void) {
    static bool started;
    if (started) return;
    started = true;
    xTaskCreatePinnedToCore(sim_task, "sim", 4096, NULL, 3, NULL, 0);
}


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

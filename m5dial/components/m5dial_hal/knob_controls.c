#include "knob_controls.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <string.h>

// ---- encoder: quadrature x4, A41 B40 -------------------------------------
#define ENC_A 41
#define ENC_B 40
// CW positive assuming A leads B clockwise. Set -1 if hardware says else.
#define KC_ENC_DIR_SIGN 1
// Transition table indexed by (prev_state<<2)|cur_state, state=(A<<1)|B.
// CW sequence (A leads): 00 -> 10 -> 11 -> 01 -> 00 counts +1 per step.
static const int8_t kQuad[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0,
};
static volatile int32_t s_total;      // detents
static int32_t s_last_poll;
static volatile int32_t s_pulses;     // quarter-steps toward next detent
static volatile uint8_t s_enc_state;
static volatile uint32_t s_last_det_us;
static volatile int32_t s_vel_x100;   // detents/sec x100, signed EMA (integer: no FPU in ISR)

static void IRAM_ATTR enc_isr(void *arg) {
    (void)arg;
    uint8_t cur = (uint8_t)((gpio_get_level(ENC_A) << 1) | gpio_get_level(ENC_B));
    int8_t d = kQuad[(s_enc_state << 2) | cur];
    s_enc_state = cur;
    if (!d) return; // bounce / invalid transition: net zero by construction
    s_pulses += d * KC_ENC_DIR_SIGN;
    int dir = 0;
    if (s_pulses >= 4)       { s_pulses -= 4; dir = +1; }
    else if (s_pulses <= -4) { s_pulses += 4; dir = -1; }
    if (dir) {
        s_total += dir;
        uint32_t now = (uint32_t)esp_timer_get_time();
        if (s_last_det_us) {
            uint32_t dt_us = now - s_last_det_us;
            if (dt_us > 2000 && dt_us < 500000) {
                int32_t inst_x100 = (int32_t)(dir * 100000000 / (int32_t)dt_us);
                s_vel_x100 = (s_vel_x100 * 6 + inst_x100 * 4) / 10;
            }
        }
        s_last_det_us = now;
    }
}
void kc_encoder_init(void) {
    gpio_config_t c = {
        .pin_bit_mask = (1ULL << ENC_A) | (1ULL << ENC_B),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    gpio_config(&c);
    s_enc_state = (uint8_t)((gpio_get_level(ENC_A) << 1) | gpio_get_level(ENC_B));
    esp_err_t e = gpio_install_isr_service(0);
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE)
        ESP_LOGW("kc", "gpio isr service: %d", e);
    gpio_isr_handler_add(ENC_A, enc_isr, NULL);
    gpio_isr_handler_add(ENC_B, enc_isr, NULL);
}
int kc_encoder_poll(float *vel) {
    int32_t t = s_total;
    int d = (int)(t - s_last_poll);
    s_last_poll = t;
    // decay velocity when the dial has been still >300ms
    if ((uint32_t)esp_timer_get_time() - s_last_det_us > 300000) s_vel_x100 = s_vel_x100 * 9 / 10;
    if (vel) *vel = s_vel_x100 / 100.0f;
    return d;
}
int32_t kc_encoder_total(void) { return s_total; }
uint32_t kc_encoder_rate(void) {
    int32_t v = s_vel_x100 / 100;
    return v < 0 ? (uint32_t)(-v) : (uint32_t)v;
}

// ---- touch: FT3267 @0x38, INT GPIO14 --------------------------------------
// Hardware report: panel reports X/Y swapped vs display orientation, so
// swap by default. Flip to 0 (and/or set the INVERT flags) if a unit
// tracks rotated/mirrored on the bench -- one-line fix, no logic change.
#define KC_TOUCH_SWAP_XY 1
#define KC_TOUCH_INVERT_X 0
#define KC_TOUCH_INVERT_Y 0
#define TOUCH_INT 14
#define TOUCH_ADDR 0x38
static i2c_master_dev_handle_t s_touch;
static volatile uint32_t s_int_edges;
static volatile uint32_t s_int_us;
static int s_tx, s_ty;                 // 360-virtual
static uint32_t s_last_down_us;
static bool s_down;

static void IRAM_ATTR touch_isr(void *arg) {
    (void)arg;
    s_int_edges++;
    s_int_us = (uint32_t)esp_timer_get_time();
}
void kc_touch_init(i2c_master_bus_handle_t bus) {
    if (bus && !s_touch) {
        i2c_device_config_t d = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = TOUCH_ADDR,
            .scl_speed_hz = 400000,
        };
        if (i2c_master_bus_add_device(bus, &d, &s_touch) != ESP_OK)
            ESP_LOGW("kc", "FT3267 add_device failed");
    }
    gpio_config_t c = {
        .pin_bit_mask = 1ULL << TOUCH_INT,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&c);
    esp_err_t e = gpio_install_isr_service(0);
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE)
        ESP_LOGW("kc", "gpio isr service: %d", e);
    gpio_isr_handler_add(TOUCH_INT, touch_isr, NULL);
}
bool kc_touch_poll(int *x, int *y) {
    uint32_t now = (uint32_t)esp_timer_get_time();
    bool got = false;
    if (s_touch) {
        // FT3267: reg 0x02 = TD_STATUS (low nibble = touch points),
        // 0x03/0x04 = P1 XH/XL, 0x05/0x06 = P1 YH/YL.
        uint8_t reg = 0x02, buf[5] = {0};
        if (i2c_master_transmit_receive(s_touch, &reg, 1, buf, sizeof(buf), 20) == ESP_OK
            && (buf[0] & 0x0F) > 0) {
            int px = ((buf[1] & 0x0F) << 8) | buf[2];
            int py = ((buf[3] & 0x0F) << 8) | buf[4];
#if KC_TOUCH_SWAP_XY
            int tmp = px; px = py; py = tmp;
#endif
#if KC_TOUCH_INVERT_X
            px = 239 - px;
#endif
#if KC_TOUCH_INVERT_Y
            py = 239 - py;
#endif
            if (px < 0) px = 0;
            if (px > 239) px = 239;
            if (py < 0) py = 0;
            if (py > 239) py = 239;
            // 240 panel -> 360 virtual (x1.5), centre-preserving enough
            // for launcher hit boxes (they are tens of virtual px wide).
            s_tx = px * 3 / 2;
            if (s_tx > 359) s_tx = 359;
            s_ty = py * 3 / 2;
            if (s_ty > 359) s_ty = 359;
            got = true;
        }
    }
    if (got) {
        s_down = true;                 // first-contact immediate
        s_last_down_us = now;
    } else if (now - s_last_down_us > 100000) {
        s_down = false;                // 100ms release latch (tap capture)
    }
    (void)s_int_us;
    if (x) *x = s_tx;
    if (y) *y = s_ty;
    return s_down;
}
uint32_t kc_touch_int_edges(void) { return s_int_edges; }

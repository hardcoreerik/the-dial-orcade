#include "knob_controls.h"
#include "m5dial_hal.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>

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
static volatile uint32_t s_raw_trans; // valid A/B transitions (calibration)
static volatile uint32_t s_last_interval_ms;
static volatile int s_pulses_per_det = 4; // 64/detents_rev (16 detents = 4)

static void IRAM_ATTR enc_isr(void *arg) {
    (void)arg;
    uint8_t cur = (uint8_t)((gpio_get_level(ENC_A) << 1) | gpio_get_level(ENC_B));
    int8_t d = kQuad[(s_enc_state << 2) | cur];
    s_enc_state = cur;
    if (!d) return; // bounce / invalid transition: net zero by construction
    s_raw_trans++;
    s_pulses += d; // raw quadrature direction; cal enc_dir applied at poll
    // Emit 1 transition early (threshold ppd-1, carry remainder): the step
    // lands as the click completes instead of after it, still exactly
    // 1 step per physical detent in either direction.
    int ppd = s_pulses_per_det, dir = 0;
    if (s_pulses >= ppd - 1)       { s_pulses -= ppd; dir = +1; }
    else if (s_pulses <= -(ppd - 1)) { s_pulses += ppd; dir = -1; }
    if (dir) {
        s_total += dir;
        uint32_t now = (uint32_t)esp_timer_get_time();
        if (s_last_det_us) {
            uint32_t dt_us = now - s_last_det_us;
            s_last_interval_ms = dt_us / 1000;
            if (dt_us > 2000 && dt_us < 500000) {
                int32_t inst_x100 = (int32_t)(dir * 100000000 / (int32_t)dt_us);
                // smoother at speed (interval jitter -> gain jumps): alpha
                // 1/4 fast, 1/2 slow. Integer only (FPU in ISR = panic).
                if (dt_us < 30000) s_vel_x100 = (s_vel_x100 * 3 + inst_x100) / 4;
                else s_vel_x100 = (s_vel_x100 + inst_x100) / 2;
            }
        }
        s_last_det_us = now;
    }
}
void kc_encoder_init(void) {
    const m5_cal_t *cal = m5_cal_get();
    int ppd = 64 / (cal->detents_rev > 0 ? cal->detents_rev : 16);
    s_pulses_per_det = ppd < 2 ? 2 : ppd > 8 ? 8 : ppd;
    ESP_LOGI("kc", "encoder cal dir=%d gain=%d det_rev=%d pulses/detent=%d",
             cal->enc_dir, cal->enc_gain_pct, cal->detents_rev, s_pulses_per_det);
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
    m5_boot_arm_launcher(); // next reset/power-cycle -> launcher
}
// SIM injection: one detent with ISR-like velocity EMA (integer only)
void kc_sim_detent_once(int dir) {
    s_total += dir;
    uint32_t now = (uint32_t)esp_timer_get_time();
    if (s_last_det_us) {
        uint32_t dt_us = now - s_last_det_us;
        s_last_interval_ms = dt_us / 1000;
        if (dt_us > 2000 && dt_us < 500000) {
            int32_t inst_x100 = (int32_t)(dir * 100000000 / (int32_t)dt_us);
            if (dt_us < 30000) s_vel_x100 = (s_vel_x100 * 3 + inst_x100) / 4;
            else s_vel_x100 = (s_vel_x100 + inst_x100) / 2;
        }
    }
    s_last_det_us = now;
}
void m5_exit_hold_update(int touch_center);
static int poll_common(float *vel, bool apply_gain) {
    m5_exit_hold_update(0); // button 5s hold -> launcher, every game
    m5_settings_button_poll();
    if (m5_settings_is_open()) { // dial belongs to settings, game gets 0
        int32_t t0 = s_total;
        int raw0 = (int)(t0 - s_last_poll);
        s_last_poll = t0;
        if (vel) *vel = 0;
        if (raw0) m5_settings_encoder(raw0 * m5_cal_get()->enc_dir);
        return 0;
    }
    const m5_cal_t *cal = m5_cal_get();
    int32_t t = s_total;
    int raw = (int)(t - s_last_poll);
    s_last_poll = t;
    if ((uint32_t)esp_timer_get_time() - s_last_det_us > 300000) s_vel_x100 = s_vel_x100 * 9 / 10;
    if (vel) *vel = s_vel_x100 / 100.0f * cal->enc_dir *
                    (apply_gain ? cal->enc_base_pct * cal->enc_gain_pct / 10000.0f
                                : 1.0f);
    int d = raw * cal->enc_dir;
    if (!d) return 0;
    // Velocity gain curve (smooth, integer): slow precise 1 click = 1
    // step, medium spin 2-3x, fast spin up to 8x in games. Menus stay
    // 1:1 until a fast flick, then wrap 2-3x. Fractional accumulator:
    // no lost detents, no jumps when the curve crosses a band.
    int rate = s_vel_x100 < 0 ? -s_vel_x100 / 100 : s_vel_x100 / 100;
    int curve_pct;
    if (apply_gain) {
        if (rate <= 3) curve_pct = 100;
        else if (rate <= 8) curve_pct = 100 + (rate - 3) * 60;   // ->400
        else if (rate <= 16) curve_pct = 400 + (rate - 8) * 75;  // ->1000
        else curve_pct = 1100;                                   // fast flick (cap ~12x total)
        // total = base step + velocity bonus x gain: slow 1.75x,
        // medium ~5.5x, fast spin 12-15x (lock-to-lock steering).
        curve_pct = cal->enc_base_pct +
                    (curve_pct - 100) * cal->enc_gain_pct / 100;
    } else {
        if (rate <= 6) curve_pct = 100;
        else if (rate <= 12) curve_pct = 200;
        else curve_pct = 300;
    }
    if (curve_pct == 100) return d;
    static int gain_rem, menu_rem;
    int *rem = apply_gain ? &gain_rem : &menu_rem;
    int scaled = d * curve_pct + *rem;
    int out = scaled / 100;
    *rem = scaled - out * 100;
    return out;
}
int kc_encoder_poll(float *vel) { return poll_common(vel, true); }
int kc_encoder_poll_menu(float *vel) { return poll_common(vel, false); }
uint32_t kc_encoder_raw_transitions(void) { return s_raw_trans; }
int kc_encoder_pulses(void) { return s_pulses; }
int kc_encoder_state_ab(void) { return s_enc_state; }
uint32_t kc_encoder_last_interval_ms(void) { return s_last_interval_ms; }
int32_t kc_encoder_raw_total(void) { return s_total; }
void kc_encoder_zero_align(void) { s_pulses = 0; }
void kc_encoder_apply_cal(void) {
    const m5_cal_t *cal = m5_cal_get();
    int ppd = 64 / (cal->detents_rev > 0 ? cal->detents_rev : 16);
    s_pulses_per_det = ppd < 2 ? 2 : ppd > 8 ? 8 : ppd;
    s_pulses = 0;
}
int32_t kc_encoder_total(void) { return s_total; }
uint32_t kc_encoder_rate(void) {
    int32_t v = s_vel_x100 / 100; // raw rate; sign/gain are poll-side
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
static int s_raw_px = -1, s_raw_py = -1; // panel coords pre-affine
static uint32_t s_last_poll_us, s_last_int_seen;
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
bool kc_touch_raw(int *px, int *py) {
    if (px) *px = s_raw_px;
    if (py) *py = s_raw_py;
    return s_raw_px >= 0;
}
static int64_t s_sim_touch_until_us;
static int s_sim_tx, s_sim_ty;
static bool s_prev_got;
void kc_sim_touch(int px, int py, int ms) {
    s_sim_tx = px; s_sim_ty = py;
    s_sim_touch_until_us = esp_timer_get_time() + (int64_t)ms * 1000;
    printf("SIM touch %d,%d %dms\n", px, py, ms);
}
bool kc_touch_poll(int *x, int *y) {
    m5_exit_hold_update(0);
    m5_settings_button_poll();
    uint32_t now = (uint32_t)esp_timer_get_time();
    // Throttle I2C: no INT edge + not down + polled <8ms ago = cached.
    // (Polling FT3267 every loop iteration was pure latency/bus load.)
    int sens = m5_cal_get()->touch_sens;
    uint32_t poll_us = sens == 2 ? 4000 : sens == 0 ? 16000 : 8000;
    if (!s_down && !s_sim_touch_until_us && s_int_edges == s_last_int_seen &&
        now - s_last_poll_us < poll_us) {
        if (x) *x = s_tx;
        if (y) *y = s_ty;
        return false;
    }
    s_last_poll_us = now;
    s_last_int_seen = s_int_edges;
    bool got = false;
    if (s_touch) {
        // FT3267: reg 0x02 = TD_STATUS (low nibble = touch points),
        // 0x03/0x04 = P1 XH/XL, 0x05/0x06 = P1 YH/YL.
        uint8_t reg = 0x02, buf[5] = {0};
        if (i2c_master_transmit_receive(s_touch, &reg, 1, buf, sizeof(buf), 20) == ESP_OK
            && (buf[0] & 0x0F) > 0) {
            int px = ((buf[1] & 0x0F) << 8) | buf[2];
            int py = ((buf[3] & 0x0F) << 8) | buf[4];
            const m5_cal_t *cal = m5_cal_get();
            int raw_px0 = px, raw_py0 = py;
            if (cal->touch_swap) { int tmp = px; px = py; py = tmp; }
            (void)raw_px0; (void)raw_py0;
            if (cal->touch_inv_x) px = 239 - px;
            if (cal->touch_inv_y) py = 239 - py;
            if (px < 0) px = 0;
            if (px > 239) px = 239;
            if (py < 0) py = 0;
            if (py > 239) py = 239;
            s_raw_px = px; s_raw_py = py;
            // affine calibration range -> full panel
            px = (px - cal->touch_x0) * 239 / (cal->touch_x1 - cal->touch_x0);
            py = (py - cal->touch_y0) * 239 / (cal->touch_y1 - cal->touch_y0);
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
    int phys_x = -1, phys_y = -1;
    if (got) { phys_x = s_tx * 2 / 3; phys_y = s_ty * 2 / 3; }
    if (s_sim_touch_until_us && esp_timer_get_time() < s_sim_touch_until_us) {
        got = true; phys_x = s_sim_tx; phys_y = s_sim_ty;
        s_tx = phys_x * 3 / 2; if (s_tx > 359) s_tx = 359;
        s_ty = phys_y * 3 / 2; if (s_ty > 359) s_ty = 359;
        s_raw_px = phys_x; s_raw_py = phys_y;
    } else s_sim_touch_until_us = 0;
    bool edge = got && !s_prev_got;
    if (edge && phys_x >= 0)
        printf("TOUCH down phys=%d,%d virt=%d,%d int_edges=%u swap=%d inv=%d,%d\n",
               phys_x, phys_y, s_tx, s_ty, (unsigned)s_int_edges,
               m5_cal_get()->touch_swap, m5_cal_get()->touch_inv_x,
               m5_cal_get()->touch_inv_y);
    s_prev_got = got;
    if (got) {
        s_down = true;                 // first-contact immediate
        s_last_down_us = now;
    } else if (now - s_last_down_us >
               (uint32_t)(sens == 2 ? 150000 : sens == 0 ? 50000 : 100000)) {
        s_down = false;                // release latch by sensitivity
        s_raw_px = s_raw_py = -1;
    }
    (void)s_int_us;
    if (x) *x = s_tx;
    if (y) *y = s_ty;
    // Gear/settings intercept (games only): gear tap opens the HAL
    // settings overlay; while open, touch belongs to it, not gameplay.
    // Touch-centre hold is NOT an exit trigger (centre hold is gameplay:
    // brake/handbrake/nova). Button 5s + gear LAUNCHER row are the exits.
    if (m5_running_is_game()) {
        if (m5_settings_is_open()) {
            if (edge && phys_x >= 0) m5_settings_touch(phys_x, phys_y);
            return false;
        }
        if (edge && phys_x >= 0) {
            int dx = phys_x - 192, dy = phys_y - 48;
            if (dx * dx + dy * dy <= 34 * 34) { // enlarged rim zone
                m5_settings_open_overlay();
                return false;
            }
        }
    }
    return s_down;
}
uint32_t kc_touch_int_edges(void) { return s_int_edges; }

#pragma once
#include <stdint.h>
#include <stdbool.h>
// Shared controls API (same kc_* surface as the Guition knob build),
// M5Dial implementation:
//  Encoder: true quadrature A=GPIO41 B=GPIO40, 16 detents/rev,
//  64 pulses/rev (x4 decode). GPIO ISR, detent every 4 pulses,
//  CW positive (flip KC_ENC_DIR_SIGN in knob_controls.c if a unit
//  reports reversed).
//  Touch: FT3267 @0x38, INT GPIO14. Coordinates returned in the
//  Orcade 360x360 virtual space (240 panel scaled x1.5), so launcher
//  hit-testing is unchanged from the 360 knob build.
void kc_encoder_init(void);
// Returns detents since last poll (signed, CW+). velocity_det_s optional.
int kc_encoder_poll(float *velocity_det_s);
int32_t kc_encoder_total(void);
uint32_t kc_encoder_rate(void); // detents/sec recent (abs)
// Touch: call after m5_i2c_init() (bus passed in, FT3267 @0x38).
struct i2c_master_bus_t; typedef struct i2c_master_bus_t *i2c_master_bus_handle_t;
void kc_touch_init(i2c_master_bus_handle_t bus);
// Poll: true if finger down (first-contact immediate, 100ms release
// latch). x/y in 360-virtual coords, 0..359.
bool kc_touch_poll(int *x, int *y);
uint32_t kc_touch_int_edges(void);

// Menu poll: exactly 1 detent = 1 step, gain bypassed, direction applied.
int kc_encoder_poll_menu(float *velocity_det_s);
// Raw diagnostics for calibration: A/B transitions, quarter pulses toward
// next detent, AB state (A<<1|B), last detent interval ms, raw detents.
uint32_t kc_encoder_raw_transitions(void);
int kc_encoder_pulses(void);
int kc_encoder_state_ab(void);
uint32_t kc_encoder_last_interval_ms(void);
int32_t kc_encoder_raw_total(void);
void kc_encoder_zero_align(void); // call resting in a detent: align emit phase
// Touch raw panel coords (after swap/invert, before affine cal), -1 if none.
bool kc_touch_raw(int *px, int *py);
void kc_encoder_apply_cal(void); // re-read detents/rev -> pulses/detent

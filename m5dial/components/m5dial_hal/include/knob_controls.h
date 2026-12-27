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

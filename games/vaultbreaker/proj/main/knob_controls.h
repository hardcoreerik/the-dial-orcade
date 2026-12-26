#pragma once
#include <stdint.h>
#include <stdbool.h>
// Shared controls for Guition JC3636F118C knob.
// Encoder truth (measured 2026-12-25 capture): direction-switch, NOT quadrature.
// One pin pulses per detent: A=GPIO7 pulses one direction, B=GPIO6 the other.
// Pulse low 8-15ms, bounce bursts <0.5ms (median raw gap 4us), detent interval
// down to ~11ms at fast spin. Decoder: 1.5ms stable debounce per pin, emit on
// debounced falling edge, 6ms per-pin refractory, 3ms opposite-pin blanking.
// A fall = +1, B fall = -1 (apps apply their own sign convention if needed).
void kc_encoder_init(void);
// Returns detents since last poll (signed). velocity_det_s optional out.
int kc_encoder_poll(float *velocity_det_s);
int32_t kc_encoder_total(void);
uint32_t kc_encoder_rate(void); // detents/sec recent
// Touch: CST816 INT GPIO8. Call kc_touch_init after I2C bus created (addr 0x15).
// Writes FE=1 (no auto-sleep), FA=0x70, EC=0x07. INT ISR timestamps contact.
struct i2c_master_bus_t; typedef struct i2c_master_bus_t *i2c_master_bus_handle_t;
void kc_touch_init(i2c_master_bus_handle_t bus);
// Poll: returns true if finger down (first-contact immediate, 100ms release latch).
bool kc_touch_poll(int *x, int *y);
uint32_t kc_touch_int_edges(void);

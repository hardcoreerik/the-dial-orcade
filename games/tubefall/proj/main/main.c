// TUBEFALL — pseudo-3D tube flyer for Guition JC3636F118C (ESP32-S31 knob)
// Game #5, launcher ota_5. KNOB rides ship around tube wall (shared
// knob_controls direction-switch decode), TAP=boost/phase, HOLD=brake.
// Realism: baked metal tube panels (rivets/wear/light strips/nebula/
// depth fog/filmic/dither) in 16 PSRAM phase frames, volumetric laser
// beams w/ light spill, glass-canopy ship. Per frame = memcpy + sprites,
// 60fps. Audio synth to PCM5100A jack, buzzer parked, DRV2605L haptics.
// Host: -DTUBE_HOST renders preview PPMs + logic tests.
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#ifndef TUBE_HOST
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/ledc.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_err.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "knob_controls.h" // shared encoder+touch (direction-switch decode)
#endif
#define W 360
#define H 360
#define CX 180.0f
#define CY 180.0f
#define PI_F 3.14159265f
#define TAU_F 6.2831853f

static uint16_t *g_fb;
static uint16_t *bg_fb;
static inline uint16_t swap16(uint16_t v) { return (v >> 8) | (v << 8); }
static inline uint16_t C(int r, int g, int b) {
    if (r > 255) r = 255;
    if (g > 255) g = 255;
    if (b > 255) b = 255;
    if (r < 0) r = 0;
    if (g < 0) g = 0;
    if (b < 0) b = 0;
    return swap16((uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)));
}
static inline void unpack(uint16_t c, int *r, int *g, int *b) {
    uint16_t v = swap16(c);
    *r = ((v >> 11) & 31) << 3; *g = ((v >> 5) & 63) << 2; *b = (v & 31) << 3;
}
static uint32_t rng_state = 0x9E3779B9u;
static inline uint32_t rnd32(void) {
    rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5;
    return rng_state;
}
static inline float rndf(void) { return (rnd32() >> 8) * (1.0f / 16777216.0f); }
static inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
static inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
static float ang_wrap(float a) { while (a > PI_F) a -= TAU_F; while (a < -PI_F) a += TAU_F; return a; }
static float ang_diff(float a, float b) { return ang_wrap(a - b); }
static float sin_lut[1024];
static int sin_lut_ready;
static inline float fsin(float a) {
    if (!sin_lut_ready) { for (int i = 0; i < 1024; i++) sin_lut[i] = sinf(i * TAU_F / 1024); sin_lut_ready = 1; }
    int idx = (int)(a * (1024.0f / TAU_F)) & 1023;
    return sin_lut[idx];
}
static inline float fcos(float a) { return fsin(a + PI_F / 2); }


// ---------- drawing primitives ----------
static inline void px(int x, int y, uint16_t c) {
    if ((unsigned)x < W && (unsigned)y < H) g_fb[y * W + x] = c;
}
static inline void add_px(int x, int y, int r, int g, int b) { // fast saturating
    if ((unsigned)x >= W || (unsigned)y >= H) return;
    uint16_t v = swap16(g_fb[y * W + x]);
    int cr = ((v >> 11) & 31) + (r >> 3); if (cr > 31) cr = 31;
    int cg = ((v >> 5) & 63) + (g >> 2); if (cg > 63) cg = 63;
    int cb = (v & 31) + (b >> 3); if (cb > 31) cb = 31;
    g_fb[y * W + x] = swap16((uint16_t)((cr << 11) | (cg << 5) | cb));
}
static inline void blend_px(int x, int y, int r, int g, int b, int a) { // a 0..255
    if ((unsigned)x >= W || (unsigned)y >= H) return;
    int cr, cg, cb; unpack(g_fb[y * W + x], &cr, &cg, &cb);
    g_fb[y * W + x] = C(cr + ((r - cr) * a >> 8), cg + ((g - cg) * a >> 8), cb + ((b - cb) * a >> 8));
}
static void span(int y, int x0, int x1, uint16_t c) {
    if (y < 0 || y >= H) return;
    if (x0 < 0) x0 = 0;
    if (x1 >= W) x1 = W - 1;
    uint16_t *row = &g_fb[y * W];
    for (int x = x0; x <= x1; x++) row[x] = c;
}
static void rect(int x, int y, int w, int h, uint16_t c) {
    for (int j = y; j < y + h; j++) span(j, x, x + w - 1, c);
}
static void disc(float cx, float cy, float r, uint16_t c) {
    int y0 = (int)(cy - r), y1 = (int)(cy + r + 0.5f);
    for (int y = y0; y <= y1; y++) {
        float dy = y - cy, t = r * r - dy * dy;
        if (t < 0) continue;
        int dx = (int)sqrtf(t);
        span(y, (int)cx - dx, (int)cx + dx, c);
    }
}
// AA ring: analytic radial falloff, additive glow. Annular row segments
// only (outer/inner extent per row) -- the old bounding-square scan ran
// sqrtf over the whole square (loot ring r118: 71k px for a 24k annulus).
static void ring_glow(float cx, float cy, float r, float width, int cr, int cg, int cb, float gain) {
    float ro = r + width, ri = r - width;
    int y0 = (int)(cy - ro), y1 = (int)(cy + ro + 0.5f);
    if (y0 < 0) y0 = 0;
    if (y1 >= H) y1 = H - 1;
    for (int y = y0; y <= y1; y++) {
        float dy = y - cy;
        float to = ro * ro - dy * dy;
        if (to < 0) continue;
        int xo = (int)sqrtf(to);
        float ti = ri > 0 ? ri * ri - dy * dy : -1;
        int xi = ti > 0 ? (int)sqrtf(ti) : -1;
        for (int seg = 0; seg < 2; seg++) {
            int xa = seg == 0 ? (int)cx - xo : (int)cx + xi + 1;
            int xb = seg == 0 ? (int)cx - xi - 1 : (int)cx + xo;
            if (xi < 0 && seg == 1) continue;
            if (xa < 0) xa = 0;
            if (xb >= W) xb = W - 1;
            for (int x = xa; x <= xb; x++) {
                float dx = x - cx;
                float d = sqrtf(dx * dx + dy * dy);
                float a = 1.0f - fabsf(d - r) / width;
                if (a <= 0) continue;
                a = a * a * gain;
                add_px(x, y, (int)(cr * a), (int)(cg * a), (int)(cb * a));
            }
        }
    }
}
// glow line: 3 passes (wide faint, mid, core) with round falloff stamps
static void glow_line(float x0, float y0, float x1, float y1, int cr, int cg, int cb, float gain) {
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    int steps = (int)(len * 1.4f) + 1;
    for (int i = 0; i <= steps; i++) {
        float t = (float)i / steps;
        float x = x0 + dx * t, y = y0 + dy * t;
        add_px((int)x, (int)y, (int)(cr * gain), (int)(cg * gain), (int)(cb * gain));
        add_px((int)x + 1, (int)y, (int)(cr * gain * 0.35f), (int)(cg * gain * 0.35f), (int)(cb * gain * 0.35f));
        add_px((int)x - 1, (int)y, (int)(cr * gain * 0.35f), (int)(cg * gain * 0.35f), (int)(cb * gain * 0.35f));
        add_px((int)x, (int)y + 1, (int)(cr * gain * 0.35f), (int)(cg * gain * 0.35f), (int)(cb * gain * 0.35f));
        add_px((int)x, (int)y - 1, (int)(cr * gain * 0.35f), (int)(cg * gain * 0.35f), (int)(cb * gain * 0.35f));
    }
}
static void poly_fill(const float *xs, const float *ys, int n, uint16_t c) {
    float ymin = 1e9f, ymax = -1e9f;
    for (int i = 0; i < n; i++) { if (ys[i] < ymin) ymin = ys[i]; if (ys[i] > ymax) ymax = ys[i]; }
    int y0 = (int)ymin, y1 = (int)ymax;
    if (y0 < 0) y0 = 0;
    if (y1 >= H) y1 = H - 1;
    for (int y = y0; y <= y1; y++) {
        float nodes[16]; int nn = 0;
        for (int i = 0, j = n - 1; i < n; j = i++) {
            if ((ys[i] <= y && ys[j] > y) || (ys[j] <= y && ys[i] > y)) {
                if (nn < 16) nodes[nn++] = xs[i] + (y - ys[i]) / (ys[j] - ys[i]) * (xs[j] - xs[i]);
            }
        }
        for (int i = 0; i < nn; i++)
            for (int j = i + 1; j < nn; j++)
                if (nodes[j] < nodes[i]) { float t = nodes[i]; nodes[i] = nodes[j]; nodes[j] = t; }
        for (int i = 0; i + 1 < nn; i += 2) span(y, (int)nodes[i], (int)nodes[i + 1], c);
    }
}
static void poly_glow(const float *xs, const float *ys, int n, int cr, int cg, int cb, float gain) {
    for (int i = 0, j = n - 1; i < n; j = i++)
        glow_line(xs[j], ys[j], xs[i], ys[i], cr, cg, cb, gain);
}
static void arc_glow(float cx, float cy, float r, float a0, float a1, int cr, int cg, int cb, float gain) {
    int steps = (int)(fabsf(a1 - a0) * r * 1.2f) + 1;
    for (int i = 0; i <= steps; i++) {
        float a = a0 + (a1 - a0) * i / steps;
        float x = cx + r * fcos(a), y = cy + r * fsin(a);
        add_px((int)x, (int)y, (int)(cr * gain), (int)(cg * gain), (int)(cb * gain));
        add_px((int)x + 1, (int)y, (int)(cr * gain * 0.4f), (int)(cg * gain * 0.4f), (int)(cb * gain * 0.4f));
        add_px((int)x, (int)y + 1, (int)(cr * gain * 0.4f), (int)(cg * gain * 0.4f), (int)(cb * gain * 0.4f));
    }
}

// ---------- 5x7 font ----------
typedef struct { char ch; const char *rows[7]; } glyph_t;
static const glyph_t font[] = {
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
 {'!',{"  #  ","  #  ","  #  ","  #  ","  #  ","     ","  #  "}},
 {'-',{"     ","     ","     ","#####","     ","     ","     "}},
 {'+',{"     ","  #  ","  #  ","#####","  #  ","  #  ","     "}},
 {'%',{"##  #","## # ","    #","   # ","  #  "," # ##","#  ##"}},
 {'x',{"     ","     ","#   #"," # # ","  #  "," # # ","#   #"}},
 {'$',{"  #  "," ####","# #  "," ### ","  # #","#### ","  #  "}},
 {' ',{"     ","     ","     ","     ","     ","     ","     "}},
};
static const glyph_t *glyph_for(char ch) {
    if (ch >= 'a' && ch <= 'z' && ch != 'x') ch -= 32;
    for (size_t i = 0; i < sizeof(font) / sizeof(font[0]); i++)
        if (font[i].ch == ch) return &font[i];
    return &font[sizeof(font) / sizeof(font[0]) - 1];
}
static int text_w(const char *s, int scale) { return (int)strlen(s) * 6 * scale - scale; }
static void draw_text(int x, int y, const char *s, int scale, int r, int g, int b) {
    for (; *s; s++) {
        const glyph_t *gl = glyph_for(*s);
        for (int row = 0; row < 7; row++)
            for (int col = 0; col < 5; col++)
                if (gl->rows[row][col] == '#')
                    for (int j = 0; j < scale; j++)
                        for (int i = 0; i < scale; i++)
                            add_px(x + col * scale + i, y + row * scale + j, r, g, b);
        x += 6 * scale;
    }
}
static void draw_text_c(int cx, int y, const char *s, int scale, int r, int g, int b) {
    draw_text(cx - text_w(s, scale) / 2, y, s, scale, r, g, b);
}

// ---------- background: pre-rendered nebula + vignette ----------
static float hash2(int x, int y) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return ((h ^ (h >> 16)) & 0xFFFF) / 65535.0f;
}
static float vnoise(float x, float y) {
    int xi = (int)floorf(x), yi = (int)floorf(y);
    float xf = x - xi, yf = y - yi;
    float u = xf * xf * (3 - 2 * xf), v = yf * yf * (3 - 2 * yf);
    return lerpf(lerpf(hash2(xi, yi), hash2(xi + 1, yi), u),
                 lerpf(hash2(xi, yi + 1), hash2(xi + 1, yi + 1), u), v);
}
// ---------- audio synth: engine/wind + events (24k mono -> 48k jack) ----------
// Buzzer parked per Erik: buzz() kept as no-op queue for shared-settings
// compat, never sounded. All audio is PCM5100A jack synth.
#define AUD_SR 24000.0f
static volatile int aud_mode;        // 0 music+sfx 1 sfx 2 mute
static volatile int aud_vol_pct = 100;
static volatile int buzzer_on = 0;   // parked
static volatile int aud_underruns, aud_peak_milli, aud_wr_fail;
static volatile float aud_speed;     // 0..1 normalized flight speed
static volatile int aud_flying;
static volatile int ev_zap, ev_whoosh, ev_crash, ev_pickup, ev_clear, ev_boost, ev_beep, ev_sting;
static volatile int aud_combo; static volatile float aud_hull = 100;
static volatile int ev_beep_freq = 880;
static uint32_t aud_rng = 22222u;
static inline float aud_noise(void) {
    aud_rng ^= aud_rng << 13; aud_rng ^= aud_rng >> 17; aud_rng ^= aud_rng << 5;
    return ((aud_rng >> 8) & 0xFFFF) / 32768.0f - 1.0f;
}
static inline float soft_clip(float x) { return x / (1.0f + fabsf(x)); }
static float eng_ph, eng_ph2, wind_lp, wind_lp2, master_ramp, aud_spd_sm;
static float zp_env, zp_ph, wh_env, wh_lp, cr_env, cr_ph, pk_env, pk_ph, bp_env, bp_ph, bo_env, bo_lp;
static int seen_zap, seen_whoosh, seen_crash, seen_pickup, seen_clear, seen_boost, seen_beep, seen_sting;
static int sting_idx = 3, sting_timer, heart_timer; static float heart_env, heart_ph;
static int fan_idx = 5, fan_timer;
static const float fan_notes[5] = {587.3f, 739.99f, 880.0f, 1174.7f, 1479.98f};
static void audio_engine_init(void) { master_ramp = 0; }
static void audio_render(float *out, int n) {
    if (ev_zap != seen_zap) { seen_zap = ev_zap; zp_env = 1.0f; zp_ph = 0; }
    if (ev_whoosh != seen_whoosh) { seen_whoosh = ev_whoosh; wh_env = 1.0f; }
    if (ev_crash != seen_crash) { seen_crash = ev_crash; cr_env = 1.0f; cr_ph = 0; }
    if (ev_pickup != seen_pickup) { seen_pickup = ev_pickup; pk_env = 0.9f; pk_ph = 0; }
    if (ev_clear != seen_clear) { seen_clear = ev_clear; fan_idx = 0; fan_timer = 0; }
    if (ev_boost != seen_boost) { seen_boost = ev_boost; bo_env = 1.0f; }
    if (ev_beep != seen_beep) { seen_beep = ev_beep; bp_env = 0.8f; bp_ph = 0; }
    if (ev_sting != seen_sting) { seen_sting = ev_sting; sting_idx = 0; sting_timer = 0; }
    for (int i = 0; i < n; i++) {
        float s = 0;
        aud_spd_sm += (aud_speed - aud_spd_sm) * 0.0006f;
        if (aud_flying && aud_mode != 2) { // engine + wind, pitch by speed
            float f = 52.0f + aud_spd_sm * 118.0f;
            eng_ph += f / AUD_SR; if (eng_ph >= 1) eng_ph -= 1;
            eng_ph2 += (f * 2.02f) / AUD_SR; if (eng_ph2 >= 1) eng_ph2 -= 1;
            float saw = eng_ph * 2.0f - 1.0f;
            float nz = aud_noise();
            wind_lp += (0.04f + aud_spd_sm * 0.22f) * (nz - wind_lp);
            wind_lp2 += 0.012f * (wind_lp - wind_lp2);
            s += (saw * 0.16f + sinf(eng_ph2 * TAU_F) * 0.10f) * (0.55f + aud_spd_sm * 0.6f);
            s += (wind_lp - wind_lp2) * (0.35f + aud_spd_sm * 1.15f);
        }
        if (zp_env > 0.002f) { // laser proximity zap: descending buzz + crackle
            float f = 2400.0f * zp_env + 300.0f;
            zp_ph += f / AUD_SR; if (zp_ph >= 1) zp_ph -= 1;
            s += ((zp_ph < 0.5f ? 0.5f : -0.5f) + aud_noise() * 0.6f) * zp_env * 0.30f;
            zp_env *= 0.99955f;
        }
        if (wh_env > 0.002f) { // near-miss whoosh: swept filtered noise
            float nz = aud_noise();
            float coef = 0.05f + 0.5f * sinf((1.0f - wh_env) * 3.14159f);
            wh_lp += coef * (nz - wh_lp);
            s += wh_lp * wh_env * 0.85f;
            wh_env *= 0.99972f;
        }
        if (bo_env > 0.002f) { // boost rush
            float nz = aud_noise();
            bo_lp += (0.08f + 0.35f * (1.0f - bo_env)) * (nz - bo_lp);
            s += bo_lp * bo_env * 0.7f;
            bo_env *= 0.99988f;
        }
        if (cr_env > 0.002f) { // crash: thump + debris noise
            cr_ph += 58.0f / AUD_SR; if (cr_ph >= 1) cr_ph -= 1;
            float nz = aud_noise(); wind_lp2 += 0.2f * (nz - wind_lp2);
            s += (sinf(cr_ph * TAU_F) * 0.95f + wind_lp2 * 0.9f) * cr_env * 0.85f;
            cr_env *= 0.99965f;
        }
        if (pk_env > 0.002f) { // pickup chirp up
            float f = 760.0f + (aud_combo > 24 ? 24 : aud_combo) * 38.0f + (1.0f - pk_env) * 1100.0f;
            pk_ph += f / AUD_SR; if (pk_ph >= 1) pk_ph -= 1;
            s += sinf(pk_ph * TAU_F) * pk_env * 0.34f;
            pk_env *= 0.99945f;
        }
        if (bp_env > 0.001f) {
            bp_ph += ev_beep_freq / AUD_SR; if (bp_ph >= 1) bp_ph -= 1;
            s += sinf(bp_ph * TAU_F) * bp_env * 0.30f;
            bp_env *= 0.9992f;
        }
        if (sting_idx < 3) { // sector-event sting: rising triad
            if (--sting_timer <= 0) {
                sting_timer = (int)(AUD_SR * 0.11f);
                ev_beep_freq = (int)fan_notes[sting_idx * 2 > 4 ? 4 : sting_idx * 2];
                sting_idx++; bp_env = 0.85f; bp_ph = 0;
            }
        }
        if (aud_flying && aud_hull < 30 && aud_mode != 2) { // low-hull heartbeat
            if (--heart_timer <= 0) { heart_timer = (int)(AUD_SR * 0.85f); heart_env = 1.0f; }
        }
        if (heart_env > 0.002f) {
            heart_ph += 52.0f / AUD_SR; if (heart_ph >= 1) heart_ph -= 1;
            s += sinf(heart_ph * TAU_F) * heart_env * 0.55f;
            heart_env *= 0.99955f;
        }
        if (fan_idx < 5) {
            if (--fan_timer <= 0) {
                fan_timer = (int)(AUD_SR * 0.15f);
                ev_beep_freq = (int)fan_notes[fan_idx++];
                bp_env = 0.9f; bp_ph = 0;
            }
        }
        if (master_ramp < 1.0f) master_ramp += 1.0f / (0.12f * AUD_SR);
        float v = (aud_mode == 2) ? 0.0f : soft_clip(s * 1.25f) * 0.92f
                * (aud_vol_pct / 100.0f) * (master_ramp > 1 ? 1 : master_ramp);
        out[i] = v;
    }
}
typedef struct { int freq, ms; } buzz_note_t;
static buzz_note_t buzz_q[24];
static int buzz_head, buzz_tail, buzz_left_ms, buzz_cur_freq;
static void buzz(int freq, int ms) { (void)freq; (void)ms; } // parked: silent
static void buzz_seq(const int *freqs, const int *mss, int n) { (void)freqs; (void)mss; (void)n; }
#ifndef TUBE_HOST
static void buzzer_hw_set(int freq);
#else
static void buzzer_hw_set(int freq) { (void)freq; }
#endif
static void buzzer_update(int dt_ms) {
    (void)dt_ms; (void)buzz_q; (void)buzz_head; (void)buzz_tail;
    (void)buzz_left_ms; (void)buzz_cur_freq;
}
// ---------- levels / palettes ----------
typedef struct {
    const char *name, *tip;
    int metal[3], accent[3], accent2[3], fog[3], laser[3];
    float speed;      // m/s base
    float gap_z;      // obstacle spacing m (density)
    float length;     // sector length m
    float gap_half;   // laser/iris gap half-angle rad
} level_t;
static const level_t levels[6] = {
 {"NEON DOCK",   "RIDE THE WALL - FIND THE GAP", {52,66,84},  {40,230,255}, {255,80,200}, {8,18,38},   {255,60,90},  26, 46, 1100, 0.62f},
 {"REACTOR RUN", "MINES ARM FAST - KEEP MOVING", {84,58,48},  {255,150,40}, {255,60,60},  {34,12,10},  {255,90,40},  30, 42, 1250, 0.58f},
 {"VOID GARDEN", "SPOKES TURN WITH YOU",         {48,74,60},  {90,255,170}, {170,90,255}, {10,26,22},  {120,255,120},34, 39, 1400, 0.55f},
 {"CRYO SHAFT",  "ICE MAKES BRAKES HONEST",      {62,78,98},  {150,220,255},{240,250,255},{12,24,44},  {90,200,255}, 38, 36, 1550, 0.52f},
 {"MAGMA CORE",  "BOOST THROUGH - DO NOT LINGER",{78,44,44},  {255,80,50},  {255,190,60}, {36,8,12},   {255,50,50},  42, 33, 1700, 0.50f},
 {"EVENT HORIZON","THE TUBE LOOKS BACK",        {58,50,88},  {190,120,255},{255,210,90}, {16,8,34},   {220,90,255}, 47, 30, 1900, 0.47f},
};
static int level;                 // 0..5 (+ endless beyond via sector_no)
static int sector_no = 1;         // display sector (7+ = endless scaling)
static const level_t *LV(void) { return &levels[level < 6 ? level : 5]; }

// ---------- tube bake: pre-rendered metal panels, 16 scroll phases ----------
// Realism at 60fps: all per-pixel work (panel lines, rivets, wear,
// scratches, light strips, nebula, depth fog, filmic grade, Bayer
// dither) happens ONCE per sector into 16 phase frames in PSRAM.
// Per frame = one memcpy + obstacle/ship sprites. No sqrt/atan2 hot loop.
#define TUBE_PHASES 16
#define TUBE_SEG 16
static uint16_t *tube_frames[TUBE_PHASES];
static int tube_baked_level = -1;
static uint8_t *geo_seg, *geo_u, *geo_v, *geo_light, *geo_fog, *geo_noise, *geo_scratch, *geo_neb, *geo_star, *geo_r;
static float smooth01(float a, float b, float x) {
    float t = clampf((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t);
}
static void geo_prerender(void) {
    if (geo_seg) return;
#ifndef TUBE_HOST
    geo_seg = heap_caps_malloc(W * H * 10, MALLOC_CAP_SPIRAM);
#else
    geo_seg = malloc(W * H * 10);
#endif
    geo_u = geo_seg + W * H; geo_v = geo_u + W * H; geo_light = geo_v + W * H;
    geo_fog = geo_light + W * H; geo_noise = geo_fog + W * H;
    geo_scratch = geo_noise + W * H; geo_neb = geo_scratch + W * H;
    geo_star = geo_neb + W * H; geo_r = geo_star + W * H;
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
        int i = y * W + x;
        float dx = x - CX, dy = y - CY;
        float r = sqrtf(dx * dx + dy * dy);
        float a = atan2f(dy, dx); if (a < 0) a += TAU_F;
        float segf = a / TAU_F * TUBE_SEG;
        int seg = (int)segf; if (seg >= TUBE_SEG) seg = TUBE_SEG - 1;
        geo_seg[i] = seg;
        geo_u[i] = (uint8_t)((segf - seg) * 255);
        // perspective depth of this radius: r = 176/(1+z*0.055)
        float z = r > 4 ? (176.0f / r - 1.0f) / 0.055f : 400.0f;
        float v = z / 8.0f; v = v - floorf(v);
        geo_v[i] = (uint8_t)(v * 255);
        float sheen = 0.5f + 0.5f * cosf(a - 2.2f); // fixed light direction
        geo_light[i] = (uint8_t)(sheen * 255);
        geo_fog[i] = (uint8_t)(clampf(1.0f - r / 150.0f, 0, 1) * 255);
        float n = vnoise(x * 0.045f, y * 0.045f) * 0.6f + vnoise(x * 0.16f + 9, y * 0.16f) * 0.4f;
        geo_noise[i] = (uint8_t)(n * 255);
        // scratches: thin noise ridges, mostly radial streaks
        float sc = vnoise(a * 40.0f, r * 0.02f);
        geo_scratch[i] = sc > 0.86f ? (uint8_t)((sc - 0.86f) * 1400) : 0;
        float neb = vnoise(x * 0.03f + 31, y * 0.03f + 7) * 0.65f
                  + vnoise(x * 0.09f + 3, y * 0.09f + 19) * 0.35f;
        geo_neb[i] = (uint8_t)(clampf((neb - 0.32f) * 1.9f, 0, 1) * 255);
        geo_star[i] = hash2(x, y) > 0.9985f ? 255 : 0;
        geo_r[i] = (uint8_t)clampf(r / 180.0f * 255, 0, 255);
    }
}
static const int bayer4[4][4] = {{0,8,2,10},{12,4,14,6},{3,11,1,9},{15,7,13,5}};
static void tube_bake(int lv) {
    geo_prerender();
    const level_t *L = &levels[lv < 6 ? lv : 5];
    for (int p = 0; p < TUBE_PHASES; p++) {
        if (!tube_frames[p]) {
#ifndef TUBE_HOST
            tube_frames[p] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
#else
            tube_frames[p] = malloc(W * H * 2);
#endif
        }
        uint16_t *dst = tube_frames[p];
        float phase = (float)p / TUBE_PHASES;
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
            int i = y * W + x;
            int seg = geo_seg[i];
            float u = geo_u[i] / 255.0f;
            float v = geo_v[i] / 255.0f + phase; v -= floorf(v);
            float light = geo_light[i] / 255.0f;
            float fog = geo_fog[i] / 255.0f;
            float noise = geo_noise[i] / 255.0f;
            float r_n = geo_r[i] / 255.0f;
            // brushed metal base, consistent light, panel tint by segment
            float tint = 0.82f + hash2(seg, 41) * 0.36f;
            float shade = (0.34f + 0.66f * light) * tint * (0.78f + noise * 0.44f);
            shade *= 0.45f + 0.55f * r_n; // nearer wall brighter
            float cr = L->metal[0] * shade, cg = L->metal[1] * shade, cb = L->metal[2] * shade;
            // sub-panel split on plain segments
            if ((seg & 3) == 1 || (seg & 3) == 3) {
                float du2 = fabsf(u - 0.5f);
                if (du2 < 0.012f) { cr *= 0.55f; cg *= 0.55f; cb *= 0.55f; }
                else if (du2 < 0.03f) { cr *= 1.18f; cg *= 1.18f; cb *= 1.18f; }
            }
            // vent slats
            if ((seg & 3) == 2 && u > 0.22f && u < 0.78f) {
                float slat = 0.5f + 0.5f * sinf(v * 44.0f);
                float f = 0.45f + 0.55f * slat;
                cr *= f; cg *= f; cb *= f;
            }
            // hazard chevrons
            if ((seg & 7) == 6) {
                float d = fmodf(u * 1.4f + v * 1.4f, 1.0f);
                if (d < 0.5f) { cr = cr * 0.4f + L->accent2[0] * 0.34f * shade + 18;
                                cg = cg * 0.4f + L->accent2[1] * 0.30f * shade + 12;
                                cb = cb * 0.4f + L->accent2[2] * 0.22f * shade; }
            }
            // longitudinal light strip (every 4th segment): core+halo, dashed by band
            if ((seg & 3) == 0) {
                float du = fabsf(u - 0.5f);
                float dash = smooth01(0.02f, 0.10f, v) * smooth01(0.98f, 0.90f, v);
                float core = expf(-du * du * 900.0f) * dash;
                float halo = expf(-du * du * 90.0f) * dash;
                cr += L->accent[0] * (core * 0.95f + halo * 0.30f) * (0.35f + r_n);
                cg += L->accent[1] * (core * 0.95f + halo * 0.30f) * (0.35f + r_n);
                cb += L->accent[2] * (core * 0.95f + halo * 0.30f) * (0.35f + r_n);
            }
            // panel seams: dark line + bevel highlight (analytic AA)
            float du = u < 0.5f ? u : 1.0f - u;
            float dv = v < 0.5f ? v : 1.0f - v;
            float seam = smooth01(0.045f, 0.008f, du) * 0.75f + smooth01(0.055f, 0.010f, dv) * 0.8f;
            seam = clampf(seam, 0, 0.88f);
            cr *= 1.0f - seam; cg *= 1.0f - seam; cb *= 1.0f - seam;
            float bevel = (smooth01(0.075f, 0.045f, du) - smooth01(0.045f, 0.02f, du)) * 22.0f
                        + (smooth01(0.09f, 0.055f, dv) - smooth01(0.055f, 0.025f, dv)) * 26.0f;
            cr += bevel; cg += bevel; cb += bevel * 1.05f;
            // ring seam accent tick at band start
            if (v < 0.018f && (seg & 1) == 0) {
                cr += L->accent[0] * 0.35f; cg += L->accent[1] * 0.35f; cb += L->accent[2] * 0.35f;
            }
            // rivets near panel corners: dark socket + specular dot
            {
                float ru = (u < 0.5f ? u - 0.09f : u - 0.91f) * 1.6f;
                float rv = (v < 0.5f ? v - 0.11f : v - 0.89f);
                float rd = ru * ru + rv * rv;
                if (rd < 0.0016f) { cr *= 0.45f; cg *= 0.45f; cb *= 0.45f; }
                float su = ru + 0.012f, sv = rv + 0.012f;
                if (su * su + sv * sv < 0.00035f) { cr += 95; cg += 100; cb += 108; }
            }
            // wear: scratches brighten, grime darkens low-noise patches
            float scr = geo_scratch[i] / 255.0f;
            cr += scr * 70; cg += scr * 74; cb += scr * 80;
            if (noise < 0.34f) { float g = 0.82f + noise * 0.5f; cr *= g; cg *= g; cb *= g; }
            // nebula vanishing point + stars, depth fog toward center
            float neb_mix = smooth01(0.38f, 0.12f, r_n);
            if (neb_mix > 0) {
                float neb = geo_neb[i] / 255.0f;
                float nr = L->fog[0] + L->accent[0] * neb * 1.05f + L->accent2[0] * neb * neb * 0.45f;
                float ng = L->fog[1] + L->accent[1] * neb * 1.05f + L->accent2[1] * neb * neb * 0.45f;
                float nb = L->fog[2] + L->accent[2] * neb * 1.15f + L->accent2[2] * neb * neb * 0.45f;
                cr = lerpf(cr, nr, neb_mix); cg = lerpf(cg, ng, neb_mix); cb = lerpf(cb, nb, neb_mix);
                if (geo_star[i]) { cr += 160 * neb_mix; cg += 170 * neb_mix; cb += 190 * neb_mix; }
            }
            float fogf = fog * fog * 0.62f;
            cr = lerpf(cr, L->fog[0] * 1.6f + L->accent[0] * 0.10f, fogf);
            cg = lerpf(cg, L->fog[1] * 1.6f + L->accent[1] * 0.10f, fogf);
            cb = lerpf(cb, L->fog[2] * 1.6f + L->accent[2] * 0.12f, fogf);
            // rim: glow ring + outer vignette falloff
            float rim = expf(-powf((r_n - 0.965f) * 22.0f, 2.0f));
            cr += L->accent[0] * rim * 0.55f; cg += L->accent[1] * rim * 0.55f; cb += L->accent[2] * rim * 0.55f;
            float vig = clampf(1.08f - r_n * r_n * 0.42f, 0.30f, 1.0f);
            cr *= vig; cg *= vig; cb *= vig;
            // filmic grade: gentle S-curve + split tone, then Bayer dither
            cr = cr * (0.92f + cr / 900.0f); cg = cg * (0.94f + cg / 950.0f); cb = cb * (0.98f + cb / 850.0f);
            float dith = (bayer4[y & 3][x & 3] - 7.5f) * 0.55f;
            dst[i] = C((int)(cr + dith), (int)(cg + dith), (int)(cb + dith));
        }
    }
    tube_baked_level = lv;
}
static void blit_tube(float dist_m, int dx, int dy) {
    float ph = dist_m / 8.0f; ph -= floorf(ph);
    int p = (int)(ph * TUBE_PHASES) % TUBE_PHASES;
    uint16_t *src = tube_frames[p];
    if (!src) { memset(g_fb, 0, W * H * 2); return; }
    if (dx == 0 && dy == 0) { memcpy(g_fb, src, W * H * 2); return; }
    memset(g_fb, 0, W * H * 2);
    for (int y = 0; y < H; y++) {
        int sy = y - dy; if (sy < 0 || sy >= H) continue;
        int x0 = dx > 0 ? dx : 0, sx0 = dx > 0 ? 0 : -dx;
        int n = W - (dx > 0 ? dx : -dx); if (n <= 0) continue;
        memcpy(&g_fb[y * W + x0], &src[sy * W + sx0], n * 2);
    }
}
static float proj_r(float z) { return 176.0f / (1.0f + z * 0.055f); }
// ---------- game state ----------
enum { ST_TITLE, ST_HOWTO, ST_INTRO, ST_PLAY, ST_OVER, ST_CLEAR, ST_UNLOCK };
enum { OB_LASER, OB_WALL, OB_SPOKE, OB_MINE, OB_IRIS, OB_ARC, OB_BLOCKER, OB_DRONE };
enum { PU_SHIELD, PU_SLOW, PU_GHOST, PU_MAGNET, PU_REPAIR, PU_2X, PU_BOMB };
#define MAX_OB 24
#define MAX_PICK 40
#define MAX_PART 220
typedef struct { int alive, type, passed; float z, angle, width, rot, phase, seed; } ob_t;
typedef struct { int alive, kind, ptype; float z, angle; } pick_t; // kind 0 orb 1 ring 2 powerup
typedef struct { int alive; float x, y, vx, vy, life, size; int r, g, b; } part_t;
static ob_t obs[MAX_OB];
static pick_t picks[MAX_PICK];
static part_t parts[MAX_PART];
static int part_cursor;
static int state = ST_TITLE;
static float state_t, shake_t, flash_t, banner_t, game_t;
static char banner[44];
static int settings_open, bright_pct = 100;
static float osd_until; static char osd_text[44];
// persistent (NVS "tubefall" v1)
static int hi_score, best_dist, best_level, unlocked_levels = 1;
static int bank_points, owned_mask, skin_sel;
static int new_unlock_flag;
// run
static float ship_a, ship_vel;       // angle on wall, rad (0=right, CCW+ math; screen y down)
static float dist_m, speed_m, hull, hull_max;
static int score, orbs_got, near_miss_ct, hits_ct;
static float boost_t, boost_cd, brake_meter, invuln_t, shield_t, ghost_t, slow_t, magnet_t, x2_t;
static int boost_charges;
static float spawn_z, pick_z;
static int attract, detents_sec;
static float touch_down_t; static int touch_held, brake_active;
static float warn_t, zap_cd;
static int run_banked, last_bank, clear_bonus;
static int combo, best_combo; static float combo_t, overdrive_t, trail_acc;
static int event_stage, ob_spawn_ct; static float last_gap_a; static int have_last_gap;
static int combo_level(void) { int l = combo / 8; return l > 4 ? 4 : l; }
static void haptic(uint8_t effect, int min_gap_ms);
static void show_banner(const char *s) { snprintf(banner, sizeof(banner), "%s", s); banner_t = 1.8f; }
static void osd(const char *s, float t) { snprintf(osd_text, sizeof(osd_text), "%s", s); osd_until = t + 1.8f; }
static int count_parts(void) { int n = 0; for (int i = 0; i < MAX_PART; i++) n += parts[i].alive; return n; }
static void spawn_part(float x, float y, float vx, float vy, float life, float size, int r, int g, int b) {
    part_t *p = &parts[part_cursor]; part_cursor = (part_cursor + 1) % MAX_PART;
    p->alive = 1; p->x = x; p->y = y; p->vx = vx; p->vy = vy;
    p->life = life; p->size = size; p->r = r; p->g = g; p->b = b;
}
static void burst(float x, float y, int n, int r, int g, int b, float spd) {
    for (int i = 0; i < n; i++) {
        float a = rndf() * TAU_F, s = spd * (0.3f + rndf());
        spawn_part(x, y, cosf(a) * s, sinf(a) * s, 0.35f + rndf() * 0.7f,
                   1.2f + rndf() * 2.2f, r, g, b);
    }
}
// unlocks: skins x3, shield start, boost cap, magnet, multiplier, hull
typedef struct { const char *name, *desc; int cost; } unlock_t;
static const unlock_t unlocks[8] = {
 {"SKIN CRIMSON", "RED RACER LIVERY", 300},
 {"SKIN SOLAR",   "GOLD RACER LIVERY", 600},
 {"SKIN VOID",    "VIOLET RACER LIVERY", 1200},
 {"AEGIS START",  "BEGIN EACH RUN SHIELDED", 500},
 {"BOOST CAP+",   "FASTER BOOST RECHARGE", 450},
 {"MAGNET CORE",  "ORBS PULL FROM WIDER", 700},
 {"SCORE AMP",    "+50% ALL SCORE", 1000},
 {"HULL PLATING", "+50 MAX HULL", 800},
};
static int unlock_sel;
static int score_mult(void) { return (owned_mask & (1 << 6)) ? 3 : 2; } // x1.5 via /2 math below
static void add_score(int base) {
    int v = base + base * combo_level() / 4; // combo streak: up to +100%
    if (owned_mask & (1 << 6)) v = v * 3 / 2;
    if (x2_t > 0) v *= 2;
    score += v;
}
// obstacle blocked-arc test: returns clearance rad (>0 safe margin, <0 inside)
static float ob_clearance(const ob_t *o, float a) {
    float d;
    switch (o->type) {
    case OB_LASER: case OB_IRIS: // blocked everywhere except gap at o->angle
        d = fabsf(ang_diff(a, o->angle));
        return o->width - d; // width = gap half; + = inside gap (safe)
    case OB_SPOKE: {
        float best = 9;
        int n = o->width > 2.5f ? 3 : 2;
        for (int i = 0; i < n; i++) {
            float sa = o->angle + i * TAU_F / n;
            float dd = fabsf(ang_diff(a, sa));
            if (dd < best) best = dd;
        }
        return best - 0.15f;
    }
    default: // WALL MINE ARC BLOCKER: blocked arc o->width around angle
        d = fabsf(ang_diff(a, o->angle));
        return o->width - d > 0 ? -(o->width - d) : (d - o->width);
    }
}
static float ob_gap_center(const ob_t *o) {
    if (o->type == OB_LASER || o->type == OB_IRIS) return o->angle;
    if (o->type == OB_SPOKE) return o->angle + PI_F / (o->width > 2.5f ? 3 : 2);
    return o->angle + PI_F;
}
static void spawn_obstacle(float z) {
    for (int i = 0; i < MAX_OB; i++) if (!obs[i].alive) {
        ob_t *o = &obs[i];
        memset(o, 0, sizeof(*o));
        o->alive = 1; o->z = z; o->seed = rndf() * 100;
        float roll = rndf();
        int lv = level;
        // mix ramps with sector: early laser/wall/mine, later all
        if (lv == 0)      o->type = roll < 0.42f ? OB_LASER : roll < 0.72f ? OB_WALL : OB_MINE;
        else if (lv == 1) o->type = roll < 0.34f ? OB_LASER : roll < 0.58f ? OB_WALL : roll < 0.78f ? OB_MINE : OB_ARC;
        else if (lv == 2) o->type = roll < 0.26f ? OB_LASER : roll < 0.44f ? OB_WALL : roll < 0.58f ? OB_MINE : roll < 0.74f ? OB_SPOKE : roll < 0.88f ? OB_ARC : OB_DRONE;
        else { o->type = (int)(rndf() * 8); if (o->type > 7) o->type = 7; }
        o->angle = rndf() * TAU_F - PI_F;
        switch (o->type) {
        case OB_LASER: case OB_IRIS: o->width = LV()->gap_half * (0.92f + rndf() * 0.2f); break;
        case OB_WALL: o->width = 1.15f + rndf() * 0.75f + lv * 0.06f; break;
        case OB_BLOCKER: o->width = 0.85f + rndf() * 0.4f; o->phase = rndf() * TAU_F; o->rot = 0.7f + rndf() * 0.7f; break;
        case OB_MINE: o->width = 0.30f; break;
        case OB_ARC: o->width = 0.75f + rndf() * 0.6f; break;
        case OB_SPOKE: o->width = (lv >= 3 && rndf() < 0.45f) ? 3 : 2;
                       o->rot = (rndf() < 0.5f ? -1 : 1) * (0.35f + rndf() * 0.45f + lv * 0.05f); break;
        case OB_DRONE: o->width = 0.34f; o->rot = 0.50f + lv * 0.07f; break; // seek rate rad/s
        }
        // spawn director: consecutive gaps stay reachable at sector speed,
        // first three obstacles of a run are gentler (fair opener)
        if (ob_spawn_ct < 3) {
            if (o->type == OB_LASER || o->type == OB_IRIS) o->width *= 1.28f;
            else o->width *= 0.78f;
        }
        float gap_a = ob_gap_center(o);
        if (have_last_gap) {
            float jump = ang_diff(gap_a, last_gap_a);
            float max_jump = 2.05f;
            if (jump > max_jump || jump < -max_jump) {
                float adj = (jump > 0 ? max_jump : -max_jump) - jump;
                o->angle = ang_wrap(o->angle + adj);
                gap_a = ob_gap_center(o);
            }
        }
        last_gap_a = gap_a; have_last_gap = 1; ob_spawn_ct++;
        return;
    }
}
static void spawn_pick(float z) {
    float roll = rndf();
    if (roll < 0.52f) { // orb trail: 3 orbs along an arc
        float a = rndf() * TAU_F - PI_F;
        for (int k = 0; k < 3; k++)
            for (int i = 0; i < MAX_PICK; i++) if (!picks[i].alive) {
                picks[i].alive = 1; picks[i].kind = 0; picks[i].z = z + k * 7;
                picks[i].angle = a + k * 0.22f; break;
            }
    } else if (roll < 0.68f) { // golden score ring
        for (int i = 0; i < MAX_PICK; i++) if (!picks[i].alive) {
            picks[i].alive = 1; picks[i].kind = 1; picks[i].z = z; picks[i].angle = 0; break;
        }
    } else { // powerup
        for (int i = 0; i < MAX_PICK; i++) if (!picks[i].alive) {
            picks[i].alive = 1; picks[i].kind = 2; picks[i].z = z;
            picks[i].angle = rndf() * TAU_F - PI_F;
            picks[i].ptype = (int)(rndf() * 7); if (picks[i].ptype > 6) picks[i].ptype = 6;
            break;
        }
    }
}
static void reset_field(int attract_mode) {
    memset(obs, 0, sizeof(obs)); memset(picks, 0, sizeof(picks));
    dist_m = 0; ship_a = -PI_F / 2; ship_vel = 0;
    hull_max = 100 + ((owned_mask & (1 << 7)) ? 50 : 0);
    hull = hull_max;
    score = 0; orbs_got = 0; near_miss_ct = 0; hits_ct = 0;
    boost_t = 0; boost_cd = 0; brake_meter = 100; invuln_t = 0;
    shield_t = (owned_mask & (1 << 3)) && !attract_mode ? 9999 : 0;
    ghost_t = slow_t = magnet_t = x2_t = 0;
    spawn_z = 70; pick_z = 45; run_banked = 0; last_bank = 0; clear_bonus = 0;
    combo = 0; best_combo = 0; combo_t = 0; overdrive_t = 0; event_stage = 0;
    ob_spawn_ct = 0; have_last_gap = 0; trail_acc = 0;
    for (float z = 70; z < 150; z += LV()->gap_z) spawn_obstacle(z);
    spawn_z = 150;
    for (float z = 45; z < 150; z += 34) spawn_pick(z);
    pick_z = 150;
}
static void start_run(void) {
    if (tube_baked_level != level) tube_bake(level);
    attract = 0;
    reset_field(0);
    state = ST_INTRO; state_t = 0;
    ev_beep_freq = 784; ev_beep++;
}
static void bank_run(int cleared) {
    if (run_banked) return;
    run_banked = 1;
    clear_bonus = cleared ? 400 + level * 150 : 0;
    if (cleared) add_score(clear_bonus);
    last_bank = score / 25 + orbs_got * 2 + near_miss_ct * 3;
    bank_points += last_bank;
    if (score > hi_score) hi_score = score;
    if ((int)dist_m > best_dist) best_dist = (int)dist_m;
    if (sector_no > best_level) best_level = sector_no;
    new_unlock_flag = 0;
    for (int i = 0; i < 8; i++)
        if (!(owned_mask & (1 << i)) && bank_points >= unlocks[i].cost) new_unlock_flag = 1;
}
static void save_game(void);
static void apply_powerup(int pt) {
    ev_pickup++; haptic(10, 0);
    switch (pt) {
    case PU_SHIELD: shield_t = 9999; show_banner("SHIELD UP"); break;
    case PU_SLOW: slow_t = 4.0f; show_banner("SLOW-MO"); break;
    case PU_GHOST: ghost_t = 4.0f; show_banner("GHOST PHASE"); break;
    case PU_MAGNET: magnet_t = 8.0f; show_banner("MAGNET"); break;
    case PU_REPAIR: hull = clampf(hull + 35, 0, hull_max); show_banner("HULL +35"); break;
    case PU_2X: x2_t = 10.0f; show_banner("SCORE x2"); break;
    case PU_BOMB: { // nova bomb: clears every obstacle inside 75m
        int cleared = 0;
        for (int i = 0; i < MAX_OB; i++) if (obs[i].alive && obs[i].z < 75) {
            float ro = proj_r(obs[i].z < 0 ? 0 : obs[i].z) * 0.86f;
            burst(CX + ro * cosf(obs[i].angle), CY + ro * sinf(obs[i].angle),
                  16, 255, 190, 90, 170);
            obs[i].alive = 0; cleared++;
        }
        flash_t = 0.8f; shake_t = 0.55f; ev_crash++; ev_boost++;
        add_score(cleared * 60);
        show_banner("NOVA BOMB!");
        break; }
    }
    add_score(75);
}
static void hit_obstacle(const ob_t *o) {
    if (attract) return;
    if (boost_t > 0 || ghost_t > 0) { // phase through one / ghost
        show_banner(boost_t > 0 ? "PHASED!" : "GHOSTED!");
        add_score(120); ev_whoosh++; haptic(4, 0);
        if (boost_t > 0) boost_t = 0.25f;
        return;
    }
    if (invuln_t > 0) return;
    if (shield_t > 0) {
        shield_t = 0; invuln_t = 1.4f; shake_t = 0.5f; flash_t = 0.7f;
        combo /= 2; show_banner("SHIELD DOWN"); ev_crash++; haptic(14, 0);
        float sx = CX + 148 * cosf(ship_a), sy = CY + 148 * sinf(ship_a);
        burst(sx, sy, 26, 120, 220, 255, 150);
        return;
    }
    float dmg = o->type == OB_MINE ? 38 : o->type == OB_LASER ? 30 : 26;
    hull -= dmg; hits_ct++; combo = 0; combo_t = 0; invuln_t = 1.4f; shake_t = 0.85f; flash_t = 1.0f;
    ev_crash++; haptic(12, 0);
    float sx = CX + 148 * cosf(ship_a), sy = CY + 148 * sinf(ship_a);
    burst(sx, sy, 34, 255, 150, 60, 190);
    burst(sx, sy, 16, 255, 240, 200, 120);
    show_banner(hull > 30 ? "HULL HIT!" : "HULL CRITICAL!");
    if (hull <= 0) {
        hull = 0; bank_run(0); save_game();
        state = ST_OVER; state_t = 0; aud_flying = 0;
        burst(sx, sy, 60, 255, 120, 50, 240);
    }
}
static void game_update(float dt, float t) {
    game_t = t; state_t += dt;
    if (banner_t > 0) banner_t -= dt;
    if (shake_t > 0) shake_t -= dt * 1.6f;
    if (flash_t > 0) flash_t -= dt * 2.2f;
    for (int i = 0; i < MAX_PART; i++) if (parts[i].alive) {
        part_t *p = &parts[i];
        p->x += p->vx * dt; p->y += p->vy * dt;
        p->vx *= 0.96f; p->vy *= 0.96f; p->life -= dt;
        if (p->life <= 0) p->alive = 0;
    }
    int flying = (state == ST_PLAY || state == ST_TITLE || state == ST_HOWTO || state == ST_INTRO || state == ST_UNLOCK);
    aud_flying = flying && state == ST_PLAY;
    if (!flying) { aud_speed = 0; return; }
    // speed model
    float base = LV()->speed + (sector_no > 6 ? (sector_no - 6) * 2.5f : 0);
    if (attract) base *= 0.72f;
    if (state == ST_INTRO) base *= 0.45f;
    float mult = 1.0f;
    if (boost_t > 0) { mult *= 1.9f; boost_t -= dt; }
    if (brake_active && state == ST_PLAY && brake_meter > 0) {
        mult *= 0.35f; brake_meter -= 34 * dt; if (brake_meter < 0) brake_meter = 0;
    } else if (brake_meter < 100) brake_meter = clampf(brake_meter + 17 * dt, 0, 100);
    if (slow_t > 0) { mult *= 0.5f; slow_t -= dt; }
    if (overdrive_t > 0) { mult *= 1.18f; overdrive_t -= dt; }
    if (combo_t > 0) { combo_t -= dt; if (combo_t <= 0) combo = 0; }
    aud_combo = combo; aud_hull = hull;
    if (ghost_t > 0) ghost_t -= dt;
    if (magnet_t > 0) magnet_t -= dt;
    if (x2_t > 0) x2_t -= dt;
    if (invuln_t > 0) invuln_t -= dt;
    if (boost_cd > 0) boost_cd -= dt;
    if (zap_cd > 0) zap_cd -= dt;
    speed_m = base * mult;
    aud_speed = clampf(speed_m / 80.0f, 0, 1);
    float dz = speed_m * dt;
    if (state == ST_PLAY) {
        dist_m += dz;
        add_score(0); // multiplier timers tick above
        score += (int)(dz * 2 * ((owned_mask & (1 << 6)) ? 1.5f : 1.0f) * (x2_t > 0 ? 2 : 1));
        if (event_stage == 0 && dist_m > LV()->length * 0.33f) {
            event_stage = 1; show_banner("ORB RAIN!"); ev_sting++; haptic(10, 0);
            float a0 = ship_a;
            for (int k = 0; k < 12; k++)
                for (int i = 0; i < MAX_PICK; i++) if (!picks[i].alive) {
                    picks[i].alive = 1; picks[i].kind = 0; picks[i].ptype = 0;
                    picks[i].z = 55 + k * 6; picks[i].angle = a0 + k * 0.30f; break;
                }
        } else if (event_stage == 1 && dist_m > LV()->length * 0.66f) {
            event_stage = 2; overdrive_t = 8.0f;
            show_banner("OVERDRIVE!"); ev_sting++; ev_boost++; haptic(10, 0);
        }
        if (dist_m >= LV()->length) {
            bank_run(1);
            if (level + 1 < 6 && unlocked_levels < level + 2) unlocked_levels = level + 2;
            save_game();
            state = ST_CLEAR; state_t = 0; aud_flying = 0; ev_clear++;
            haptic(10, 0);
            return;
        }
    } else dist_m += dz; // attract scroll (reset on start_run)
    // autopilot (title attract): steer to nearest gap
    if (attract) {
        ob_t *near = NULL; float bz = 1e9f;
        for (int i = 0; i < MAX_OB; i++)
            if (obs[i].alive && obs[i].z > 0 && obs[i].z < bz) { bz = obs[i].z; near = &obs[i]; }
        if (near) {
            float target = ob_gap_center(near);
            // spokes keep turning: lead the gap
            if (near->type == OB_SPOKE) target += near->rot * (near->z / speed_m);
            float d = ang_diff(target, ship_a);
            ship_vel = clampf(d * 2.4f, -2.6f, 2.6f);
        }
        ship_a = ang_wrap(ship_a + ship_vel * dt);
    } else if (state == ST_PLAY || state == ST_INTRO) {
        ship_a = ang_wrap(ship_a + ship_vel * dt);
        ship_vel *= powf(0.0015f, dt); // strong damping: knob sets velocity
        if (fabsf(ship_vel) < 0.02f) ship_vel = 0;
    }
    // obstacles advance
    warn_t = 0;
    for (int i = 0; i < MAX_OB; i++) if (obs[i].alive) {
        ob_t *o = &obs[i];
        float prev_z = o->z;
        o->z -= dz;
        if (o->type == OB_SPOKE) o->angle = ang_wrap(o->angle + o->rot * dt * (slow_t > 0 || brake_active ? 0.6f : 1.0f));
        if (o->type == OB_BLOCKER) o->angle = ang_wrap(o->phase + sinf(t * o->rot + o->seed) * 1.5f);
        if (o->type == OB_DRONE && o->z < 95 && o->z > 4 && state == ST_PLAY) {
            float d = ang_diff(ship_a, o->angle);
            float step = o->rot * dt * (slow_t > 0 || brake_active ? 0.55f : 1.0f);
            o->angle = ang_wrap(o->angle + clampf(d, -step, step));
        }
        if (o->z < 38 && o->z > 0 && state == ST_PLAY && ob_clearance(o, ship_a) < 0.05f) {
            warn_t = 1;
            if (o->z < 20 && zap_cd <= 0 && (o->type == OB_LASER || o->type == OB_ARC)) {
                ev_zap++; zap_cd = 0.55f;
            }
        }
        if (prev_z > 0 && o->z <= 0 && !o->passed) {
            o->passed = 1;
            if (state == ST_PLAY) {
                float clr = ob_clearance(o, ship_a);
                if (clr < 0) hit_obstacle(o);
                else {
                    combo++; combo_t = 6.0f;
                    if (combo > best_combo) best_combo = combo;
                    if (combo == 8 || combo == 16 || combo == 24 || combo == 32)
                        show_banner("COMBO UP!");
                    if (clr < 0.34f) {
                        near_miss_ct++;
                        int tier = clr < 0.10f ? 3 : clr < 0.20f ? 2 : 1;
                        add_score(tier == 3 ? 320 : tier == 2 ? 220 : 150);
                        ev_whoosh++; haptic(tier == 3 ? 12 : 4, 30);
                        show_banner(tier == 3 ? "HAIRBREADTH +320" :
                                    tier == 2 ? "THREADED +220" : "NEAR MISS +150");
                        float sx = CX + 148 * cosf(ship_a), sy = CY + 148 * sinf(ship_a);
                        burst(sx, sy, 8 + tier * 5, 180, 240, 255, 90 + tier * 25);
                    } else add_score(40);
                }
            }
        }
        if (o->z < -14) o->alive = 0;
    }
    // pickups advance
    float collect_arc = 0.20f + (magnet_t > 0 || (owned_mask & (1 << 5)) ? 0.30f : 0);
    for (int i = 0; i < MAX_PICK; i++) if (picks[i].alive) {
        pick_t *p = &picks[i];
        float prev_z = p->z;
        p->z -= dz;
        if (prev_z > 0 && p->z <= 0 && state == ST_PLAY) {
            if (p->kind == 1) { add_score(100); ev_pickup++; show_banner("RING +100"); haptic(1, 40); }
            else if (fabsf(ang_diff(ship_a, p->angle)) < collect_arc) {
                if (p->kind == 0) {
                    orbs_got++; combo++; combo_t = 6.0f; if (combo > best_combo) best_combo = combo;
                    add_score(50); ev_pickup++; haptic(1, 40);
                    float sx = CX + 148 * cosf(ship_a), sy = CY + 148 * sinf(ship_a);
                    burst(sx, sy, 8, 255, 220, 90, 80);
                } else apply_powerup(p->ptype);
            }
        }
        if (p->z < -10) p->alive = 0;
    }
    // spawning keeps field filled to z=150
    spawn_z -= dz; pick_z -= dz;
    float gap = LV()->gap_z * (sector_no > 6 ? 0.92f : 1.0f);
    while (spawn_z < 150) { spawn_obstacle(spawn_z + gap); spawn_z += gap; }
    while (pick_z < 150) { spawn_pick(pick_z + 34); pick_z += 34; }
    // ship engine trail (skin-accent via sector accent, banked opposite turn)
    trail_acc += dt;
    if (trail_acc > 0.016f && (state == ST_PLAY || attract)) {
        trail_acc = 0;
        float sx = CX + 158 * cosf(ship_a), sy = CY + 158 * sinf(ship_a);
        spawn_part(sx, sy, cosf(ship_a) * 55 - sinf(ship_a) * ship_vel * 9,
                   sinf(ship_a) * 55 + cosf(ship_a) * ship_vel * 9,
                   0.38f, boost_t > 0 ? 3.2f : 2.0f,
                   LV()->accent[0], LV()->accent[1], LV()->accent[2]);
    }
    // speed-line particles rushing outward
    int nsp = boost_t > 0 ? 8 : overdrive_t > 0 ? 5 : 2;
    for (int i = 0; i < nsp; i++) if (rndf() < 0.75f) {
        float a = rndf() * TAU_F;
        float r0 = 30 + rndf() * 60;
        float sp = 130 + speed_m * 5.5f;
        spawn_part(CX + r0 * cosf(a), CY + r0 * sinf(a), cosf(a) * sp, sinf(a) * sp,
                   0.55f, 1.1f, LV()->accent[0] / 2, LV()->accent[1] / 2, LV()->accent[2] / 2);
    }
    if (state == ST_INTRO && state_t > 1.7f) { state = ST_PLAY; state_t = 0; show_banner("GO!"); ev_beep_freq = 1175; ev_beep++; }
}
// ---------- rendering: sprites/segments over baked tube ----------
static void stamp(float x, float y, float rad, int r, int g, int b, float gain) {
    int ri = (int)(rad + 0.5f);
    for (int j = -ri; j <= ri; j++) for (int i = -ri; i <= ri; i++) {
        float d2 = (float)(i * i + j * j) / (rad * rad + 0.01f);
        if (d2 > 1) continue;
        float a = (1.0f - d2) * gain;
        add_px((int)x + i, (int)y + j, (int)(r * a), (int)(g * a), (int)(b * a));
    }
}
// volumetric beam along an arc: concentric bloom passes + white core.
// (Stamp-disc version cost ~100k add_px for a near gate and dragged fps
// 61->48 on device; arc passes are ~15x cheaper, same layered look.)
static void arc_pass(float ro, float a0, float a1, int r, int g, int b, float gain) {
    int steps = (int)(fabsf(a1 - a0) * ro / 2.0f) + 2;
    if (steps > 460) steps = 460;
    int ar = (int)(r * gain), ag = (int)(g * gain), ab = (int)(b * gain);
    for (int i = 0; i <= steps; i++) {
        float a = a0 + (a1 - a0) * i / steps;
        int x = (int)(CX + ro * fcos(a)), y = (int)(CY + ro * fsin(a));
        add_px(x, y, ar, ag, ab);
        add_px(x + 1, y + 1, ar >> 1, ag >> 1, ab >> 1);
    }
}
static void arc_beam(float ro, float a0, float a1, const int *col, float gain, float thick, float t, float seed) {
    float flick = 0.88f + 0.12f * sinf(t * 47.0f + seed) + 0.06f * sinf(t * 113.0f + seed * 2);
    float g = gain * flick;
    float hw = thick * 2.0f; // bloom half-width px
    // spill halo beyond the bloom
    arc_pass(ro - hw * 1.7f, a0, a1, col[0], col[1], col[2], 0.13f * g);
    arc_pass(ro + hw * 1.7f, a0, a1, col[0], col[1], col[2], 0.13f * g);
    for (int i = -4; i <= 4; i++) {
        float f = i / 2.3f;
        float gg = expf(-f * f) * 0.85f * g;
        arc_pass(ro + i * hw / 4.0f, a0, a1, col[0], col[1], col[2], gg);
    }
    arc_pass(ro, a0, a1, 255, 255, 255, 0.95f * g); // white core
}
static void thick_beam_line(float x0, float y0, float x1, float y1, const int *col, float gain, float thick, float t, float seed) {
    float flick = 0.88f + 0.12f * sinf(t * 51.0f + seed);
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    if (len < 1) return;
    float px = -dy / len, py = dx / len;
    float ts = thick * 0.55f;
    const float offs[5] = {-6, -3.5f, -1.6f, 1.6f, 3.5f};
    const float gains[5] = {0.16f, 0.38f, 0.70f, 0.70f, 0.38f};
    for (int i = 0; i < 5; i++)
        glow_line(x0 + px * offs[i] * ts, y0 + py * offs[i] * ts,
                  x1 + px * offs[i] * ts, y1 + py * offs[i] * ts,
                  col[0], col[1], col[2], gains[i] * gain * flick);
    glow_line(x0 + px * 6 * ts, y0 + py * 6 * ts, x1 + px * 6 * ts, y1 + py * 6 * ts,
              col[0], col[1], col[2], 0.16f * gain * flick);
    glow_line(x0, y0, x1, y1, 255, 255, 255, 0.95f * gain * flick); // core
}
static void sector_fill(float ro, float r_in, float a0, float a1, int r, int g, int b, float shade_var) {
    int steps = (int)(fabsf(a1 - a0) * ro / 14.0f) + 2;
    if (steps > 26) steps = 26;
    for (int i = 0; i < steps; i++) {
        float aa0 = a0 + (a1 - a0) * i / steps, aa1 = a0 + (a1 - a0) * (i + 1) / steps;
        float f = 1.0f - shade_var * 0.5f + shade_var * hash2(i, (int)(ro));
        uint16_t c = C((int)(r * f), (int)(g * f), (int)(b * f));
        float xs[4] = {CX + r_in * cosf(aa0), CX + ro * cosf(aa0), CX + ro * cosf(aa1), CX + r_in * cosf(aa1)};
        float ys[4] = {CY + r_in * sinf(aa0), CY + ro * sinf(aa0), CY + ro * sinf(aa1), CY + r_in * sinf(aa1)};
        poly_fill(xs, ys, 4, c);
    }
}
static void draw_obstacle(const ob_t *o, float t) {
    const level_t *L = LV();
    float ro = proj_r(o->z < 0 ? 0 : o->z);
    float sc = clampf(ro / 176.0f, 0.08f, 1.15f);
    float near_gain = 0.45f + 0.55f * sc;
    int warn = (state == ST_PLAY && o->z < 38 && o->z > 0 && ob_clearance(o, ship_a) < 0.05f);
    float pulse = warn ? 0.75f + 0.45f * sinf(t * 14.0f) : 1.0f;
    switch (o->type) {
    case OB_LASER: {
        float g0 = o->angle + o->width, g1 = o->angle - o->width + TAU_F;
        arc_beam(ro, g0, g1, L->laser, near_gain * pulse, 1.6f + 2.6f * sc, t, o->seed);
        // emitters at gap ends + faint chord across gate plane
        float ex0 = CX + ro * cosf(g0), ey0 = CY + ro * sinf(g0);
        float ex1 = CX + ro * cosf(o->angle - o->width), ey1 = CY + ro * sinf(o->angle - o->width);
        glow_line(ex0, ey0, ex1, ey1, L->laser[0], L->laser[1], L->laser[2], 0.16f * near_gain);
        disc(ex0, ey0, 3 + 5 * sc, C(70, 76, 88)); disc(ex1, ey1, 3 + 5 * sc, C(70, 76, 88));
        stamp(ex0, ey0, 4 + 7 * sc, L->laser[0], L->laser[1], L->laser[2], 0.8f);
        stamp(ex1, ey1, 4 + 7 * sc, L->laser[0], L->laser[1], L->laser[2], 0.8f);
        // gap guide ticks (fair telegraph)
        arc_glow(CX, CY, ro, o->angle - o->width, o->angle + o->width,
                 120, 255, 170, 0.35f * near_gain);
        break;
    }
    case OB_WALL: case OB_BLOCKER: {
        float a0 = o->angle - o->width, a1 = o->angle + o->width;
        sector_fill(ro, ro * 0.50f, a0, a1, L->metal[0] + 34, L->metal[1] + 28, L->metal[2] + 26, 0.65f);
        // chevron hazard stripes across the barrier face
        for (int i = 0; i < 7; i++) {
            float aa0 = a0 + (a1 - a0) * i / 7, aa1 = a0 + (a1 - a0) * (i + 0.45f) / 7;
            if (i & 1) sector_fill(ro * 0.97f, ro * 0.54f, aa0, aa1,
                                   L->accent2[0] / 2 + 30, L->accent2[1] / 2 + 24, L->accent2[2] / 2 + 20, 0.3f);
        }
        arc_glow(CX, CY, ro * 0.50f, a0, a1, 255, 240, 220, 0.5f * near_gain);
        // hazard edge + panel ribs
        arc_beam(ro * 0.50f, a0, a1, L->accent2, 0.55f * near_gain * pulse, 1.2f + 1.8f * sc, t, o->seed);
        for (int i = 0; i <= 6; i++) {
            float a = a0 + (a1 - a0) * i / 6;
            glow_line(CX + ro * 0.52f * cosf(a), CY + ro * 0.52f * sinf(a),
                      CX + ro * cosf(a), CY + ro * sinf(a), 200, 210, 225, 0.28f * near_gain);
        }
        break;
    }
    case OB_IRIS: {
        float g0 = o->angle + o->width, g1 = o->angle - o->width + TAU_F;
        sector_fill(ro, ro * 0.60f, g0, g1, L->metal[0] + 14, L->metal[1] + 14, L->metal[2] + 18, 0.45f);
        arc_beam(ro * 0.60f, g0, g1, L->accent, 0.6f * near_gain * pulse, 1.1f + 1.6f * sc, t, o->seed);
        int teeth = 18;
        for (int i = 0; i < teeth; i++) {
            float a = g0 + (g1 - g0) * i / teeth;
            float xs[3] = {CX + ro * 0.60f * cosf(a), CX + ro * 0.60f * cosf(a + 0.10f),
                           CX + ro * 0.48f * cosf(a + 0.05f)};
            float ys[3] = {CY + ro * 0.60f * sinf(a), CY + ro * 0.60f * sinf(a + 0.10f),
                           CY + ro * 0.48f * sinf(a + 0.05f)};
            poly_fill(xs, ys, 3, C(L->metal[0] + 44, L->metal[1] + 44, L->metal[2] + 50));
        }
        arc_glow(CX, CY, ro * 0.60f, o->angle - o->width, o->angle + o->width, 120, 255, 170, 0.4f * near_gain);
        break;
    }
    case OB_SPOKE: {
        int n = o->width > 2.5f ? 3 : 2;
        for (int i = 0; i < n; i++) {
            float a = o->angle + i * TAU_F / n;
            thick_beam_line(CX, CY, CX + ro * cosf(a), CY + ro * sinf(a),
                            L->laser, near_gain * pulse, 1.4f + 2.2f * sc, t, o->seed + i * 7);
            disc(CX + ro * cosf(a), CY + ro * sinf(a), 3 + 5 * sc, C(70, 76, 88));
        }
        disc(CX, CY, 4 + 8 * sc, C(80, 86, 100));
        stamp(CX, CY, 5 + 9 * sc, L->laser[0], L->laser[1], L->laser[2], 0.7f);
        break;
    }
    case OB_MINE: {
        float mr = ro * 0.86f;
        float x = CX + mr * cosf(o->angle), y = CY + mr * sinf(o->angle);
        float sz = clampf(ro * 0.115f, 3, 21);
        for (int i = 0; i < 8; i++) {
            float a = i * TAU_F / 8 + o->seed;
            glow_line(x, y, x + sz * 1.5f * cosf(a), y + sz * 1.5f * sinf(a), 190, 200, 215, 0.8f * near_gain);
            disc(x + sz * 1.5f * cosf(a), y + sz * 1.5f * sinf(a), sz * 0.16f + 1, C(200, 210, 225));
        }
        disc(x, y, sz, C(52, 58, 70));
        disc(x - sz * 0.32f, y - sz * 0.32f, sz * 0.62f, C(96, 106, 124));
        disc(x - sz * 0.42f, y - sz * 0.42f, sz * 0.28f, C(170, 182, 200));
        float blink = 0.5f + 0.5f * sinf(t * (warn ? 16 : 6) + o->seed);
        stamp(x, y, sz * 0.55f, 255, 50, 50, 0.35f + 0.75f * blink * near_gain);
        disc(x, y, sz * 0.22f, C(255, (int)(60 + 120 * blink), 60));
        break;
    }
    case OB_ARC: {
        float a0 = o->angle - o->width, a1 = o->angle + o->width;
        int steps = 26;
        float px_ = 0, py_ = 0;
        for (int i = 0; i <= steps; i++) {
            float a = a0 + (a1 - a0) * i / steps;
            float jit = (hash2(i * 7 + (int)(t * 18), (int)o->seed) - 0.5f) * ro * 0.13f;
            float rr = ro * 0.92f + jit;
            float x = CX + rr * cosf(a), y = CY + rr * sinf(a);
            if (i > 0) thick_beam_line(px_, py_, x, y, L->accent, near_gain * pulse, 1.1f + 1.7f * sc, t, o->seed + i);
            px_ = x; py_ = y;
        }
        disc(CX + ro * cosf(a0), CY + ro * sinf(a0), 3 + 5 * sc, C(70, 76, 88));
        disc(CX + ro * cosf(a1), CY + ro * sinf(a1), 3 + 5 * sc, C(70, 76, 88));
        break;
    }
    case OB_DRONE: { // hunter drone: shaded hull, fins, tracking eye
        float mr = ro * 0.86f;
        float x = CX + mr * cosf(o->angle), y = CY + mr * sinf(o->angle);
        float sz = clampf(ro * 0.13f, 3, 23);
        float ox = cosf(o->angle), oy = sinf(o->angle), tx = -oy, ty = ox;
        for (int s = -1; s <= 1; s += 2) { // swept fins
            float wx[3] = {x + tx * s * sz * 0.4f, x + ox * sz * 1.15f + tx * s * sz * 1.5f,
                           x + ox * sz * 1.35f + tx * s * sz * 0.5f};
            float wy[3] = {y + ty * s * sz * 0.4f, y + oy * sz * 1.15f + ty * s * sz * 1.5f,
                           y + oy * sz * 1.35f + ty * s * sz * 0.5f};
            poly_fill(wx, wy, 3, C(s < 0 ? 62 : 88, s < 0 ? 68 : 96, s < 0 ? 84 : 112));
            stamp(wx[1], wy[1], sz * 0.32f, 255, 70, 70, 0.7f * near_gain);
        }
        disc(x, y, sz, C(48, 54, 68));
        disc(x - sz * 0.30f, y - sz * 0.30f, sz * 0.66f, C(104, 116, 136));
        disc(x - sz * 0.44f, y - sz * 0.44f, sz * 0.30f, C(186, 198, 216));
        float blink = 0.5f + 0.5f * sinf(t * (warn ? 18 : 7) + o->seed);
        stamp(x, y, sz * 0.62f, 255, 45, 45, (0.35f + 0.8f * blink) * near_gain);
        disc(x, y, sz * 0.26f, C(255, (int)(50 + 130 * blink), 55));
        ring_glow(x, y, sz * 1.55f, 2.4f, 255, 80, 80, (warn ? 0.95f : 0.45f) * near_gain);
        break;
    }
    }
}
static const int pu_cols[7][3] = {{90,210,255},{170,140,255},{200,255,240},{255,220,90},{120,255,150},{255,170,60},{255,90,70}};
static const char *pu_letters[7] = {"S", "T", "G", "M", "+", "2", "B"};
static void draw_pick(const pick_t *p, float t) {
    float ro = proj_r(p->z < 0 ? 0 : p->z);
    float sc = clampf(ro / 176.0f, 0.08f, 1.1f);
    if (p->kind == 1) { // golden score ring
        arc_pass(ro - 3, 0, TAU_F, 255, 205, 70, 0.4f);
        arc_pass(ro + 3, 0, TAU_F, 255, 205, 70, 0.4f);
        arc_pass(ro, 0, TAU_F, 255, 225, 120, 0.95f);
        return;
    }
    float mr = ro * 0.86f;
    float x = CX + mr * cosf(p->angle), y = CY + mr * sinf(p->angle);
    if (p->kind == 0) {
        float sz = clampf(ro * 0.055f, 2, 10) * (1 + 0.12f * sinf(t * 6 + p->angle * 3));
        stamp(x, y, sz * 2.1f, 255, 200, 70, 0.5f);
        disc(x, y, sz, C(255, 205, 80));
        disc(x - sz * 0.35f, y - sz * 0.35f, sz * 0.45f, C(255, 248, 215));
    } else {
        const int *c = pu_cols[p->ptype];
        float sz = clampf(ro * 0.085f, 3, 15);
        stamp(x, y, sz * 2.3f, c[0], c[1], c[2], 0.55f);
        disc(x, y, sz, C(c[0] / 3, c[1] / 3, c[2] / 3));
        ring_glow(x, y, sz, 2.2f, c[0], c[1], c[2], 0.95f);
        if (sz > 7) draw_text_c((int)x, (int)y - 7, pu_letters[p->ptype], 2, 255, 255, 255);
    }
}
// ship skins: hull, accent, canopy tint
static const int skins[4][3][3] = {
 {{196,208,224},{40,200,255},{90,190,255}},
 {{224,120,110},{255,70,60},{255,170,120}},
 {{230,200,120},{255,180,40},{255,230,160}},
 {{150,130,220},{190,110,255},{210,180,255}},
};
static void draw_ship(float t) {
    float a = ship_a;
    float ox = cosf(a), oy = sinf(a);        // outward radial
    float tx = -oy, ty = ox;                 // CW tangent
    float cx = CX + 146 * ox, cy = CY + 146 * oy;
    float bank = clampf(ship_vel * 0.10f, -0.5f, 0.5f); // roll into turn
    float bx = tx * cosf(bank) + ox * sinf(bank), by = ty * cosf(bank) + oy * sinf(bank);
    const int (*sk)[3] = skins[skin_sel & 3];
    float dim = ghost_t > 0 ? 0.45f : 1.0f;
    if (invuln_t > 0 && ((int)(t * 14) & 1) && state == ST_PLAY) dim *= 0.45f;
    // engine flame (tail = outward), flicker + boost length
    float fl = (16 + (boost_t > 0 ? 26 : 0) + 6 * sinf(t * 43)) * (0.7f + speed_m / 60.0f);
    float fx[3] = {cx + ox * 12 - bx * 6, cx + ox * 12 + bx * 6, cx + ox * (12 + fl)};
    float fy[3] = {cy + oy * 12 - by * 6, cy + oy * 12 + by * 6, cy + oy * (12 + fl)};
    poly_fill(fx, fy, 3, C((int)(255 * dim), (int)(140 * dim), (int)(40 * dim)));
    float fx2[3] = {cx + ox * 12 - bx * 3, cx + ox * 12 + bx * 3, cx + ox * (12 + fl * 0.62f)};
    float fy2[3] = {cy + oy * 12 - by * 3, cy + oy * 12 + by * 3, cy + oy * (12 + fl * 0.62f)};
    poly_fill(fx2, fy2, 3, C(255, 240, 200));
    stamp(cx + ox * 14, cy + oy * 14, 13, sk[1][0], sk[1][1], sk[1][2], 0.55f * dim);
    // wings (swept, shaded facets)
    for (int s = -1; s <= 1; s += 2) {
        float wx[4] = {cx - ox * 2 + bx * s * 7, cx + ox * 10 + bx * s * 30,
                       cx + ox * 16 + bx * s * 31, cx + ox * 13 + bx * s * 8};
        float wy[4] = {cy - oy * 2 + by * s * 7, cy + oy * 10 + by * s * 30,
                       cy + oy * 16 + by * s * 31, cy + oy * 13 + by * s * 8};
        float f = (s < 0 ? 0.62f : 0.92f) * dim; // consistent light side
        poly_fill(wx, wy, 4, C((int)(sk[0][0] * f), (int)(sk[0][1] * f), (int)(sk[0][2] * f)));
        glow_line(wx[1], wy[1], wx[2], wy[2], sk[1][0], sk[1][1], sk[1][2], 0.9f * dim);
        if ((int)(t * 2.4f) % 2 == (s < 0 ? 0 : 1))
            stamp(wx[1], wy[1], 6, s < 0 ? 255 : 80, s < 0 ? 70 : 255, 80, 0.8f * dim);
    }
    // fuselage: nose toward center (forward), shaded halves
    for (int s = -1; s <= 1; s += 2) {
        float hx[4] = {cx - ox * 30, cx - ox * 6 + bx * s * 9, cx + ox * 14 + bx * s * 8, cx + ox * 15};
        float hy[4] = {cy - oy * 30, cy - oy * 6 + by * s * 9, cy + oy * 14 + by * s * 8, cy + oy * 15};
        float f = (s < 0 ? 0.72f : 1.08f) * dim;
        poly_fill(hx, hy, 4, C((int)(sk[0][0] * f), (int)(sk[0][1] * f), (int)(sk[0][2] * f)));
    }
    glow_line(cx - ox * 30, cy - oy * 30, cx + ox * 15, cy + oy * 15,
              sk[1][0], sk[1][1], sk[1][2], 0.55f * dim);
    // glass canopy: tinted dome + specular streak + reflection band
    float gx = cx - ox * 8, gy = cy - oy * 8;
    float cxs[10], cys[10];
    for (int i = 0; i < 10; i++) {
        float aa = i * TAU_F / 10;
        float lx = cosf(aa) * 7.5f, ly = sinf(aa) * 12.0f; // ly along body (outward+)
        cxs[i] = gx + bx * lx + ox * ly;
        cys[i] = gy + by * lx + oy * ly;
    }
    poly_fill(cxs, cys, 10, C((int)(sk[2][0] * 0.42f * dim), (int)(sk[2][1] * 0.5f * dim), (int)(sk[2][2] * 0.62f * dim)));
    float sx0 = gx - bx * 4 - ox * 8, sy0 = gy - by * 4 - oy * 8;
    float sx1 = gx - bx * 1 + ox * 3, sy1 = gy - by * 1 + oy * 3;
    glow_line(sx0, sy0, sx1, sy1, 255, 255, 255, 0.95f * dim);
    glow_line(sx0 + bx * 2.5f, sy0 + by * 2.5f, sx1 + bx * 2.5f, sy1 + by * 2.5f, 200, 235, 255, 0.45f * dim);
    disc(cx + ox * 13, cy + oy * 13, 4.5f, C(255, 250, 230)); // engine core
    if (shield_t > 0) ring_glow(cx, cy, 34, 4, 90, 210, 255, 0.65f + 0.3f * sinf(t * 5));
    if (boost_t > 0) ring_glow(cx, cy, 26 + (0.9f - boost_t) * 60, 5, 160, 240, 255, boost_t * 0.8f);
}
static void draw_hud(float t) {
    char buf[56];
    const level_t *L = LV();
    snprintf(buf, sizeof(buf), "%d", score);
    draw_text_c(180, 16, buf, 3, 255, 244, 210);
    snprintf(buf, sizeof(buf), "SECTOR %d  %dm", sector_no, (int)dist_m);
    draw_text_c(180, 42, buf, 1, 190, 220, 245);
    if (combo >= 4) {
        snprintf(buf, sizeof(buf), "COMBO %d  x%.2f", combo, 1.0f + combo_level() * 0.25f);
        draw_text_c(180, 54, buf, 1, 255, 214, 120);
    }
    snprintf(buf, sizeof(buf), "%d KM/H%s", (int)(speed_m * 3.6f), overdrive_t > 0 ? " OD" : "");
    draw_text_c(180, 326, buf, 1, overdrive_t > 0 ? 255 : 170, overdrive_t > 0 ? 190 : 215, 235);
    { // next-gap guide arrow on rim (fair telegraph)
        ob_t *near = NULL; float bz = 60;
        for (int i = 0; i < MAX_OB; i++)
            if (obs[i].alive && obs[i].z > 2 && obs[i].z < bz) { bz = obs[i].z; near = &obs[i]; }
        if (near && state == ST_PLAY) {
            float ga = ob_gap_center(near);
            float gx = CX + 158 * cosf(ga), gy = CY + 158 * sinf(ga);
            float pulse = 0.6f + 0.4f * sinf(t * 9);
            stamp(gx, gy, 9, 110, 255, 170, 0.55f * pulse);
            disc(gx, gy, 3.2f, C(190, 255, 215));
            arc_glow(CX, CY, 158, ga - 0.16f, ga + 0.16f, 110, 255, 170, 0.8f * pulse);
        }
    }
    // sector progress arc (top)
    float pf = clampf(dist_m / L->length, 0, 1);
    arc_glow(CX, CY, 172, -PI_F * 0.82f, -PI_F * 0.82f + PI_F * 0.64f * pf,
             L->accent[0], L->accent[1], L->accent[2], 0.95f);
    // hull arc (left) + boost arc (right) + brake arc (bottom-left)
    float hf = clampf(hull / hull_max, 0, 1);
    arc_glow(CX, CY, 172, PI_F * 0.62f, PI_F * 0.62f + PI_F * 0.55f * hf,
             hf > 0.35f ? 110 : 255, hf > 0.35f ? 255 : 90, 140, 1.0f);
    arc_glow(CX, CY, 167, PI_F * 0.62f, PI_F * 0.62f + PI_F * 0.55f * hf,
             hf > 0.35f ? 110 : 255, hf > 0.35f ? 255 : 90, 140, 0.8f);
    draw_text_c(46, 196, "HULL", 1, 170, 240, 200);
    float bf = boost_cd > 0 ? 1.0f - boost_cd / ((owned_mask & (1 << 4)) ? 2.4f : 4.0f) : 1.0f;
    arc_glow(CX, CY, 172, -PI_F * 0.13f, -PI_F * 0.13f + PI_F * 0.55f * clampf(bf, 0, 1),
             90, 220, 255, boost_cd <= 0 ? 1.0f : 0.55f);
    arc_glow(CX, CY, 167, -PI_F * 0.13f, -PI_F * 0.13f + PI_F * 0.55f * clampf(bf, 0, 1),
             90, 220, 255, boost_cd <= 0 ? 0.8f : 0.45f);
    draw_text_c(314, 196, "BOOST", 1, 150, 225, 255);
    arc_glow(CX, CY, 164, PI_F * 0.30f, PI_F * 0.30f + PI_F * 0.34f * (brake_meter / 100.0f),
             190, 160, 255, brake_active ? 1.1f : 0.6f);
    draw_text_c(96, 300, "BRAKE", 1, 205, 190, 255);
    // active powerup tags
    int tag_y = 62;
    if (shield_t > 0) { draw_text_c(180, tag_y, "SHIELD", 1, 140, 225, 255); tag_y += 12; }
    if (ghost_t > 0) { draw_text_c(180, tag_y, "GHOST", 1, 210, 255, 245); tag_y += 12; }
    if (slow_t > 0) { draw_text_c(180, tag_y, "SLOW-MO", 1, 200, 185, 255); tag_y += 12; }
    if (magnet_t > 0) { draw_text_c(180, tag_y, "MAGNET", 1, 255, 230, 140); tag_y += 12; }
    if (x2_t > 0) { draw_text_c(180, tag_y, "x2 SCORE", 1, 255, 200, 110); tag_y += 12; }
    if (banner_t > 0) {
        float f = clampf(banner_t, 0, 1);
        draw_text_c(180, 92, banner, 2, (int)(255 * f), (int)(238 * f), (int)(190 * f));
    }
    (void)t;
}
static void render_scene(float t) {
    int dx = 0, dy = 0;
    if (shake_t > 0) { dx = (int)((rndf() - 0.5f) * 12 * shake_t); dy = (int)((rndf() - 0.5f) * 9 * shake_t); }
    blit_tube(dist_m, dx, dy);
    // vanishing-point energy pulse
    float pulse = 0.5f + 0.5f * sinf(t * 3.2f);
    ring_glow(CX + dx, CY + dy, 26 + pulse * 7, 7, LV()->accent[0], LV()->accent[1], LV()->accent[2], 0.30f + 0.2f * pulse);
    stamp(CX + dx, CY + dy, 15, LV()->accent2[0], LV()->accent2[1], LV()->accent2[2], 0.30f);
    // far-to-near obstacles + pickups
    int idx[MAX_OB]; int n = 0;
    for (int i = 0; i < MAX_OB; i++) if (obs[i].alive) idx[n++] = i;
    for (int i = 0; i < n; i++) for (int j = i + 1; j < n; j++)
        if (obs[idx[j]].z > obs[idx[i]].z) { int tmp = idx[i]; idx[i] = idx[j]; idx[j] = tmp; }
    for (int i = 0; i < n; i++) if (obs[idx[i]].z < 125) draw_obstacle(&obs[idx[i]], t);
    for (int i = 0; i < MAX_PICK; i++) if (picks[i].alive && picks[i].z < 115) draw_pick(&picks[i], t);
    // particles (speed lines drawn as streaks via velocity)
    for (int i = 0; i < MAX_PART; i++) if (parts[i].alive) {
        part_t *p = &parts[i];
        float f = clampf(p->life, 0, 1);
        glow_line(p->x, p->y, p->x - p->vx * 0.035f, p->y - p->vy * 0.035f,
                  (int)(p->r * f), (int)(p->g * f), (int)(p->b * f), 0.85f);
    }
    draw_ship(t);
    if (warn_t > 0 && state == ST_PLAY) { // warning vignette
        float a = 0.45f + 0.4f * sinf(t * 14);
        arc_pass(170, 0, TAU_F, 255, 50, 50, a);
        arc_pass(164, 0, TAU_F, 255, 50, 50, a * 0.55f);
    }
    if (brake_active && state == ST_PLAY) { arc_pass(170, 0, TAU_F, 150, 120, 255, 0.55f); arc_pass(164, 0, TAU_F, 150, 120, 255, 0.3f); }
    if ((boost_t > 0 || overdrive_t > 0) && state == ST_PLAY) { // FOV-kick rim streaks
        for (int i = 0; i < 14; i++) {
            float a = i * TAU_F / 14 + t * 0.7f;
            glow_line(CX + 128 * cosf(a), CY + 128 * sinf(a),
                      CX + 172 * cosf(a), CY + 172 * sinf(a),
                      LV()->accent[0], LV()->accent[1], LV()->accent[2], 0.35f);
        }
    }
    if (flash_t > 0) {
        int a = (int)(clampf(flash_t, 0, 1) * 80);
        for (int i = 0; i < W * H; i += 2) {
            int r, g, b; unpack(g_fb[i], &r, &g, &b);
            g_fb[i] = C(r + a, g + a / 2, b + a / 3);
        }
    }
}
static void draw_gear(int cx, int cy) {
    for (int k = 0; k < 8; k++) {
        float a = k * TAU_F / 8;
        glow_line(cx + 7 * cosf(a), cy + 7 * sinf(a), cx + 12 * cosf(a), cy + 12 * sinf(a),
                  170, 210, 240, 0.8f);
    }
    ring_glow(cx, cy, 7, 3, 170, 210, 240, 0.9f);
    disc(cx, cy, 2.5f, C(220, 240, 255));
}
static void panel(int x, int y, int w, int h) {
    rect(x, y, w, h, C(8, 14, 34));
    glow_line(x, y, x + w, y, 90, 200, 255, 0.7f);
    glow_line(x, y + h, x + w, y + h, 90, 200, 255, 0.7f);
    glow_line(x, y, x, y + h, 90, 200, 255, 0.7f);
    glow_line(x + w, y, x + w, y + h, 90, 200, 255, 0.7f);
}
static void draw_settings(void) {
    panel(55, 48, 250, 264);
    draw_text_c(180, 60, "SETTINGS", 3, 235, 250, 255);
    char buf[40];
    snprintf(buf, sizeof(buf), "VOLUME %d%%", aud_vol_pct);
    draw_text_c(180, 96, buf, 2, 200, 230, 255);
    rect(95, 120, 170, 8, C(40, 60, 100));
    rect(95, 120, 170 * aud_vol_pct / 100, 8, C(255, 205, 100));
    draw_text_c(78, 112, "-", 3, 255, 255, 255);
    draw_text_c(282, 112, "+", 3, 255, 255, 255);
    snprintf(buf, sizeof(buf), "AUDIO %s", aud_mode == 0 ? "MUSIC+SFX" : aud_mode == 1 ? "SFX" : "MUTE");
    draw_text_c(180, 140, buf, 2, 200, 230, 255);
    snprintf(buf, sizeof(buf), "BUZZER %s", buzzer_on ? "ON" : "OFF");
    draw_text_c(180, 166, buf, 2, 200, 230, 255);
    snprintf(buf, sizeof(buf), "BRIGHT %d%%", bright_pct);
    draw_text_c(180, 192, buf, 2, 200, 230, 255);
    draw_text_c(78, 186, "-", 3, 255, 255, 255);
    draw_text_c(282, 186, "+", 3, 255, 255, 255);
    rect(105, 218, 150, 30, C(70, 52, 18));
    rect(105, 218, 150, 2, C(255, 205, 100));
    rect(105, 246, 150, 2, C(255, 205, 100));
    rect(105, 218, 2, 30, C(255, 205, 100));
    rect(253, 218, 2, 30, C(255, 205, 100));
    draw_text_c(180, 223, "LAUNCHER", 3, 255, 232, 180);
    draw_text_c(180, 260, "CLOSE", 3, 255, 224, 120);
    draw_text_c(180, 290, "KNOB = VOLUME", 1, 180, 190, 210);
}
static void render_ui(float t) {
    char buf[64];
    const level_t *L = LV();
    if (state == ST_TITLE) {
        rect(58, 34, 244, 62, C(5, 10, 26));
        glow_line(54, 100, 306, 100, L->accent[0], L->accent[1], L->accent[2], 0.8f);
        draw_text_c(182, 44, "TUBEFALL", 5, 30, 90, 130);
        draw_text_c(180, 40, "TUBEFALL", 5, 190, 245, 255);
        draw_text_c(180, 82, "TUBE FLYER", 2, L->accent[0], L->accent[1], L->accent[2]);
        panel(56, 230, 248, 92);
        snprintf(buf, sizeof(buf), "SECTOR %d/%d %s", level + 1, unlocked_levels, L->name);
        draw_text_c(180, 240, buf, 2, 240, 240, 220);
        draw_text_c(180, 262, "KNOB PICKS SECTOR", 1, 170, 200, 230);
        snprintf(buf, sizeof(buf), "HI %d  BANK %d PTS", hi_score, bank_points);
        draw_text_c(180, 278, buf, 2, 255, 220, 130);
        { int owned_ct = 0; for (int i = 0; i < 8; i++) owned_ct += (owned_mask >> i) & 1;
          static const char *skin_names[4] = {"STOCK", "CRIMSON", "SOLAR", "VOID"};
          snprintf(buf, sizeof(buf), "UNLOCKS %d/8  SHIP %s", owned_ct, skin_names[skin_sel & 3]);
          draw_text_c(180, 124, buf, 1, 170, 225, 245);
          for (int i = 0; i < 6; i++) {
              float dx = 180 + (i - 2.5f) * 22;
              if (i < unlocked_levels)
                  disc(dx, 140, i == level ? 6 : 4, i == level ? C(255, 232, 160) : C(120, 220, 255));
              else ring_glow(dx, 140, 4, 1.6f, 120, 135, 160, 0.7f);
          } }
        if ((int)(t * 1.6f) & 1) draw_text_c(180, 300, "TAP TO FLY", 2, 255, 240, 170);
        draw_text_c(180, 214, "TAP LOW = UNLOCKS", 1, 200, 220, 255);
        if (new_unlock_flag) draw_text_c(180, 196, "NEW UNLOCK READY!", 2, 140, 255, 180);
    } else if (state == ST_HOWTO) {
        panel(34, 46, 292, 268);
        draw_text_c(180, 58, "HOW TO FLY", 3, 255, 240, 200);
        draw_text_c(180, 96, "KNOB = RIDE THE WALL", 2, 235, 245, 255);
        draw_text_c(180, 120, "THREAD THE GAP ARC", 2, 180, 255, 200);
        draw_text_c(180, 144, "TAP = BOOST + PHASE", 2, 150, 230, 255);
        draw_text_c(180, 168, "HOLD = BRAKE SLOW-MO", 2, 210, 195, 255);
        draw_text_c(180, 192, "B = NOVA BOMB CLEARS TUBE", 1, 255, 170, 140);
        draw_text_c(180, 212, "COMBO + NEAR MISS = BONUS", 1, 255, 205, 150);
        draw_text_c(180, 240, "GEAR = SETTINGS", 1, 180, 205, 235);
        if ((int)(t * 1.6f) & 1) draw_text_c(180, 272, "TAP TO LAUNCH", 3, 255, 240, 170);
    } else if (state == ST_INTRO) {
        panel(44, 104, 272, 140);
        snprintf(buf, sizeof(buf), "SECTOR %d", sector_no);
        draw_text_c(180, 120, buf, 3, L->accent[0], L->accent[1], L->accent[2]);
        draw_text_c(180, 152, L->name, 3, 255, 244, 215);
        snprintf(buf, sizeof(buf), "%dm  SPEED %d", (int)L->length, (int)L->speed);
        draw_text_c(180, 186, buf, 2, 200, 228, 250);
        draw_text_c(180, 212, L->tip, 1, 255, 220, 160);
    } else if (state == ST_PLAY) {
        draw_hud(t);
    } else if (state == ST_OVER) {
        panel(40, 78, 280, 208);
        draw_text_c(180, 94, "SHIP DOWN", 4, 255, 130, 105);
        snprintf(buf, sizeof(buf), "SCORE %d  HI %d", score, hi_score);
        draw_text_c(180, 140, buf, 2, 245, 248, 255);
        snprintf(buf, sizeof(buf), "DIST %dm  ORBS %d", (int)dist_m, orbs_got);
        draw_text_c(180, 164, buf, 2, 205, 232, 250);
        snprintf(buf, sizeof(buf), "NEAR MISS %d  BEST COMBO %d", near_miss_ct, best_combo);
        draw_text_c(180, 188, buf, 2, 255, 220, 165);
        snprintf(buf, sizeof(buf), "BANKED +%d PTS  TOTAL %d", last_bank, bank_points);
        draw_text_c(180, 216, buf, 2, 150, 255, 190);
        if (new_unlock_flag) draw_text_c(180, 240, "NEW UNLOCK READY!", 2, 140, 255, 180);
        if (state_t > 1.0f && ((int)(t * 1.6f) & 1))
            draw_text_c(180, 262, "TAP RETRY - LOW = TITLE", 1, 220, 245, 255);
    } else if (state == ST_CLEAR) {
        panel(40, 84, 280, 192);
        draw_text_c(180, 100, "SECTOR CLEAR!", 3, 150, 255, 190);
        snprintf(buf, sizeof(buf), "BONUS +%d", clear_bonus);
        draw_text_c(180, 140, buf, 3, 255, 232, 160);
        snprintf(buf, sizeof(buf), "SCORE %d  BANK +%d PTS", score, last_bank);
        draw_text_c(180, 178, buf, 2, 240, 248, 255);
        if (level + 1 < 6) {
            snprintf(buf, sizeof(buf), "NEXT: %s", levels[level + 1].name);
            draw_text_c(180, 206, buf, 2, 200, 232, 250);
        } else draw_text_c(180, 206, "ENDLESS SECTORS AHEAD", 2, 200, 232, 250);
        if (new_unlock_flag) draw_text_c(180, 230, "NEW UNLOCK READY!", 2, 140, 255, 180);
        if (state_t > 1.0f && ((int)(t * 1.6f) & 1))
            draw_text_c(180, 252, "TAP = NEXT SECTOR", 2, 255, 240, 170);
    } else if (state == ST_UNLOCK) {
        panel(30, 34, 300, 292);
        draw_text_c(180, 44, "UNLOCKS", 3, 255, 240, 200);
        snprintf(buf, sizeof(buf), "BANK %d PTS", bank_points);
        draw_text_c(180, 74, buf, 2, 150, 255, 190);
        for (int i = 0; i < 8; i++) {
            int y = 98 + i * 26;
            int owned = (owned_mask & (1 << i)) != 0;
            int sel = (i == unlock_sel);
            if (sel) rect(44, y - 3, 272, 23, C(28, 52, 86));
            snprintf(buf, sizeof(buf), "%s", unlocks[i].name);
            draw_text(52, y, buf, 2, sel ? 255 : 205, sel ? 244 : 222, sel ? 210 : 240);
            if (i < 3 && owned)
                snprintf(buf, sizeof(buf), "%s", skin_sel == i + 1 ? "WORN" : "OWNED");
            else if (owned) snprintf(buf, sizeof(buf), "OWNED");
            else snprintf(buf, sizeof(buf), "%d", unlocks[i].cost);
            int can = !owned && bank_points >= unlocks[i].cost;
            draw_text(316 - text_w(buf, 2), y, buf, 2,
                      owned ? 140 : can ? 150 : 255, owned ? 255 : can ? 255 : 170, 170);
        }
        draw_text_c(180, 308, "KNOB PICK - TAP BUY/EQUIP", 1, 190, 218, 245);
    }
    if (!settings_open) draw_gear(316, 46);
    if (settings_open) draw_settings();
    if (t < osd_until) draw_text_c(180, 316, osd_text, 2, 255, 240, 190);
}

// ---------- input ----------
#ifndef TUBE_HOST
static void save_settings(void);
static int goto_launcher(void);
static void set_brightness(int pct);
#else
static void save_settings(void) {}
static void save_game(void) {}
static int goto_launcher(void) { return 0; }
static void haptic(uint8_t e, int g) { (void)e; (void)g; }
static void set_brightness(int p) { (void)p; }
#endif
static void try_boost(float t) {
    if (state != ST_PLAY || boost_cd > 0 || boost_t > 0) return;
    boost_t = 0.9f;
    boost_cd = (owned_mask & (1 << 4)) ? 2.4f : 4.0f;
    ev_boost++; haptic(10, 0);
    float sx = CX + 146 * cosf(ship_a), sy = CY + 146 * sinf(ship_a);
    burst(sx, sy, 18, 150, 235, 255, 130);
    (void)t;
}
static void handle_input(int detents, int detent_rate, int touching, int tx, int ty,
                         int touch_edge, float dt, float t) {
    detents_sec = detent_rate;
    if (settings_open) {
        if (detents) {
            aud_vol_pct += detents * 5;
            if (aud_vol_pct < 0) aud_vol_pct = 0;
            if (aud_vol_pct > 100) aud_vol_pct = 100;
            ev_beep_freq = 900 + aud_vol_pct * 9; ev_beep++; save_settings();
        }
        if (touch_edge) {
            if (ty > 100 && ty < 136) {
                aud_vol_pct += (tx < 180 ? -10 : 10);
                if (aud_vol_pct < 0) aud_vol_pct = 0;
                if (aud_vol_pct > 100) aud_vol_pct = 100;
                ev_beep_freq = 900 + aud_vol_pct * 9; ev_beep++; save_settings();
            } else if (ty >= 136 && ty < 160) { aud_mode = (aud_mode + 1) % 3; ev_beep_freq = 1175; ev_beep++; save_settings(); }
            else if (ty >= 160 && ty < 184) { buzzer_on = !buzzer_on; ev_beep_freq = 1175; ev_beep++; save_settings(); }
            else if (ty >= 184 && ty < 212) {
                bright_pct += (tx < 180 ? -10 : 10);
                if (bright_pct < 20) bright_pct = 20;
                if (bright_pct > 100) bright_pct = 100;
                set_brightness(bright_pct); save_settings();
            } else if (ty >= 214 && ty < 252 && tx > 100 && tx < 260) {
                if (!goto_launcher()) osd("NO LAUNCHER (STANDALONE)", t);
            } else if (ty >= 254 && ty < 286) settings_open = 0;
            else if (tx < 48 || tx > 312 || ty < 42 || ty > 318) settings_open = 0;
        }
        brake_active = 0; touch_held = 0;
        return;
    }
    if (touch_edge && tx > 282 && ty < 88) { settings_open = 1; ev_beep_freq = 880; ev_beep++; brake_active = 0; return; }
    // touch tap/hold discrimination (play): release <0.22s = boost tap,
    // held >=0.22s = brake while held. Gear handled above, never boosts.
    if (state == ST_PLAY) {
        if (touch_edge) { touch_held = 1; touch_down_t = t; brake_active = 0; }
        if (touch_held && touching && t - touch_down_t >= 0.22f) brake_active = 1;
        if (touch_held && !touching) {
            if (!brake_active && t - touch_down_t < 0.35f) try_boost(t);
            touch_held = 0; brake_active = 0;
        }
    } else { touch_held = 0; brake_active = 0; }
    if (detents && (state == ST_PLAY || state == ST_INTRO)) {
        // CW knob (+1) = ship moves clockwise around wall (right at top)
        float gain = detent_rate <= 14 ? 0.34f : detent_rate <= 28 ? 0.55f
                   : detent_rate <= 45 ? 0.85f : 1.25f;
        ship_vel += detents * gain;
        if (ship_vel > 7.5f) ship_vel = 7.5f;
        if (ship_vel < -7.5f) ship_vel = -7.5f;
        haptic(1, 55);
    }
    if (state == ST_TITLE) {
        if (detents) {
            level += (detents > 0 ? 1 : -1);
            if (level < 0) level = 0;
            if (level > unlocked_levels - 1) level = unlocked_levels - 1;
            if (level > 5) level = 5;
            sector_no = level + 1;
            if (tube_baked_level != level) tube_bake(level);
            ev_beep_freq = 700 + level * 120; ev_beep++; haptic(1, 30);
        }
        if (touch_edge) {
            if (ty > 196 && ty < 234) { state = ST_UNLOCK; state_t = 0; ev_beep_freq = 988; ev_beep++; }
            else { state = ST_HOWTO; state_t = 0; ev_beep_freq = 1175; ev_beep++; }
        }
        return;
    }
    if (state == ST_UNLOCK) {
        if (detents) {
            unlock_sel += (detents > 0 ? 1 : -1);
            if (unlock_sel < 0) unlock_sel = 0;
            if (unlock_sel > 7) unlock_sel = 7;
            ev_beep_freq = 760 + unlock_sel * 60; ev_beep++; haptic(1, 30);
        }
        if (touch_edge) {
            if (ty > 300 || ty < 40) { state = ST_TITLE; state_t = 0; attract = 1; return; }
            int i = unlock_sel;
            if (owned_mask & (1 << i)) {
                if (i < 3) { skin_sel = (skin_sel == i + 1) ? 0 : i + 1; osd("SKIN EQUIPPED", t); }
                else osd("ALREADY OWNED", t);
                ev_beep_freq = 1175; ev_beep++;
            } else if (bank_points >= unlocks[i].cost) {
                bank_points -= unlocks[i].cost;
                owned_mask |= (1 << i);
                if (i < 3) skin_sel = i + 1;
                new_unlock_flag = 0;
                for (int k = 0; k < 8; k++)
                    if (!(owned_mask & (1 << k)) && bank_points >= unlocks[k].cost) new_unlock_flag = 1;
                osd("UNLOCKED!", t); ev_clear++; haptic(10, 0);
                save_game();
            } else { osd("NOT ENOUGH PTS", t); ev_beep_freq = 440; ev_beep++; haptic(4, 0); }
        }
        return;
    }
    if (state == ST_HOWTO) {
        if (touch_edge && state_t > 0.25f) start_run();
        return;
    }
    if (state == ST_INTRO) {
        if (touch_edge && state_t > 0.35f) { state = ST_PLAY; state_t = 0; show_banner("GO!"); }
        return;
    }
    if (state == ST_OVER) {
        if (touch_edge && state_t > 1.0f) {
            if (ty > 286) { // low tap = title attract
                attract = 1; reset_field(1); state = ST_TITLE; state_t = 0;
            } else start_run();
        }
        return;
    }
    if (state == ST_CLEAR) {
        if (touch_edge && state_t > 1.0f) {
            if (level < 5) level++;
            sector_no++;
            if (sector_no <= 6) level = sector_no - 1;
            start_run();
        }
        return;
    }
    (void)dt;
}
#ifndef TUBE_HOST
// ---------- device platform (JC3636F118C, patterns from RINGFALL) ----------
#define LCD_SCLK 12
#define LCD_CS   13
#define LCD_D0   14
#define LCD_D1   15
#define LCD_D2   16
#define LCD_D3   17
#define LCD_RST  18
#define LCD_TE   19
#define LCD_BL   5
#define TOUCH_SCL 10
#define TOUCH_SDA 11
#define TOUCH_RST 9
// TOUCH_INT GPIO8 + encoder A=GPIO7/B=GPIO6 owned by knob_controls module
#define XSMT_PIN 50
#define I2S_BCLK 53
#define I2S_WS   51
#define I2S_DOUT 52
#define BUZZER_PIN 44

typedef struct { uint8_t cmd; const uint8_t *data; uint8_t len; uint16_t delay_ms; } init_cmd_t;
#define C1(c,v) {c,(const uint8_t[]){v},1,0}
static const init_cmd_t lcd_init_cmds[] = {
 C1(0xf0,0x28),C1(0xf2,0x28),C1(0x73,0xf0),C1(0x7c,0xd1),C1(0x83,0xe0),C1(0x84,0x61),
 C1(0xf2,0x82),C1(0xf0,0x00),C1(0xf0,0x01),C1(0xf1,0x01),C1(0xb0,0x56),C1(0xb1,0x4d),
 C1(0xb2,0x24),C1(0xb4,0x87),C1(0xb5,0x44),C1(0xb6,0x8b),C1(0xb7,0x40),C1(0xb8,0x86),
 C1(0xba,0x00),C1(0xbb,0x08),C1(0xbc,0x08),C1(0xbd,0x00),C1(0xc0,0x80),C1(0xc1,0x10),
 C1(0xc2,0x37),C1(0xc3,0x80),C1(0xc4,0x10),C1(0xc5,0x37),C1(0xc6,0xa9),C1(0xc7,0x41),
 C1(0xc8,0x01),C1(0xc9,0xa9),C1(0xca,0x41),C1(0xcb,0x01),C1(0xd0,0x91),C1(0xd1,0x68),
 C1(0xd2,0x68),
 {0xf5,(const uint8_t[]){0x00,0xa5},2,0},
 C1(0xdd,0x4f),C1(0xde,0x4f),C1(0xf1,0x10),C1(0xf0,0x00),C1(0xf0,0x02),
 {0xe0,(const uint8_t[]){0xf0,0x0a,0x10,0x09,0x09,0x36,0x35,0x33,0x4a,0x29,0x15,0x15,0x2e,0x34},14,0},
 {0xe1,(const uint8_t[]){0xf0,0x0a,0x0f,0x08,0x08,0x05,0x34,0x33,0x4a,0x39,0x15,0x15,0x2d,0x33},14,0},
 C1(0xf0,0x10),C1(0xf3,0x10),C1(0xe0,0x07),C1(0xe1,0x00),C1(0xe2,0x00),C1(0xe3,0x00),
 C1(0xe4,0xe0),C1(0xe5,0x06),C1(0xe6,0x21),C1(0xe7,0x01),C1(0xe8,0x05),C1(0xe9,0x02),
 C1(0xea,0xda),C1(0xeb,0x00),C1(0xec,0x00),C1(0xed,0x0f),C1(0xee,0x00),C1(0xef,0x00),
 C1(0xf8,0x00),C1(0xf9,0x00),C1(0xfa,0x00),C1(0xfb,0x00),C1(0xfc,0x00),C1(0xfd,0x00),
 C1(0xfe,0x00),C1(0xff,0x00),
 C1(0x60,0x40),C1(0x61,0x04),C1(0x62,0x00),C1(0x63,0x42),C1(0x64,0xd9),C1(0x65,0x00),
 C1(0x66,0x00),C1(0x67,0x00),C1(0x68,0x00),C1(0x69,0x00),C1(0x6a,0x00),C1(0x6b,0x00),
 C1(0x70,0x40),C1(0x71,0x03),C1(0x72,0x00),C1(0x73,0x42),C1(0x74,0xd8),C1(0x75,0x00),
 C1(0x76,0x00),C1(0x77,0x00),C1(0x78,0x00),C1(0x79,0x00),C1(0x7a,0x00),C1(0x7b,0x00),
 C1(0x80,0x48),C1(0x81,0x00),C1(0x82,0x06),C1(0x83,0x02),C1(0x84,0xd6),C1(0x85,0x04),
 C1(0x86,0x00),C1(0x87,0x00),C1(0x88,0x48),C1(0x89,0x00),C1(0x8a,0x08),C1(0x8b,0x02),
 C1(0x8c,0xd8),C1(0x8d,0x04),C1(0x8e,0x00),C1(0x8f,0x00),C1(0x90,0x48),C1(0x91,0x00),
 C1(0x92,0x0a),C1(0x93,0x02),C1(0x94,0xda),C1(0x95,0x04),C1(0x96,0x00),C1(0x97,0x00),
 C1(0x98,0x48),C1(0x99,0x00),C1(0x9a,0x0c),C1(0x9b,0x02),C1(0x9c,0xdc),C1(0x9d,0x04),
 C1(0x9e,0x00),C1(0x9f,0x00),C1(0xa0,0x48),C1(0xa1,0x00),C1(0xa2,0x05),C1(0xa3,0x02),
 C1(0xa4,0xd5),C1(0xa5,0x04),C1(0xa6,0x00),C1(0xa7,0x00),C1(0xa8,0x48),C1(0xa9,0x00),
 C1(0xaa,0x07),C1(0xab,0x02),C1(0xac,0xd7),C1(0xad,0x04),C1(0xae,0x00),C1(0xaf,0x00),
 C1(0xb0,0x48),C1(0xb1,0x00),C1(0xb2,0x09),C1(0xb3,0x02),C1(0xb4,0xd9),C1(0xb5,0x04),
 C1(0xb6,0x00),C1(0xb7,0x00),C1(0xb8,0x48),C1(0xb9,0x00),C1(0xba,0x0b),C1(0xbb,0x02),
 C1(0xbc,0xdb),C1(0xbd,0x04),C1(0xbe,0x00),C1(0xbf,0x00),C1(0xc0,0x10),C1(0xc1,0x47),
 C1(0xc2,0x56),C1(0xc3,0x65),C1(0xc4,0x74),C1(0xc5,0x88),C1(0xc6,0x99),C1(0xc7,0x01),
 C1(0xc8,0xbb),C1(0xc9,0xaa),C1(0xd0,0x10),C1(0xd1,0x47),C1(0xd2,0x56),C1(0xd3,0x65),
 C1(0xd4,0x74),C1(0xd5,0x88),C1(0xd6,0x99),C1(0xd7,0x01),C1(0xd8,0xbb),C1(0xd9,0xaa),
 C1(0xf3,0x01),C1(0xf0,0x00),C1(0x21,0x00),
 {0x11,(const uint8_t[]){0x00},1,120},
 C1(0x29,0x00),
};


static esp_lcd_panel_io_handle_t io_handle;
static SemaphoreHandle_t trans_done;
static uint16_t *fb[2];
static bool on_trans_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *e, void *ctx) {
    BaseType_t hp = pdFALSE;
    xSemaphoreGiveFromISR(trans_done, &hp);
    return hp == pdTRUE;
}
static void lcd_cmd(uint8_t cmd, const uint8_t *data, size_t len) {
    int c = (0x02 << 24) | (cmd << 8);
    esp_lcd_panel_io_tx_param(io_handle, c, data, len);
}
static void lcd_push_async(uint16_t *buf) {
    uint8_t col[4] = {0, 0, (W - 1) >> 8, (W - 1) & 0xFF};
    uint8_t row[4] = {0, 0, (H - 1) >> 8, (H - 1) & 0xFF};
    lcd_cmd(0x2A, col, 4);
    lcd_cmd(0x2B, row, 4);
    int c = (0x32 << 24) | (0x2C << 8);
    esp_lcd_panel_io_tx_color(io_handle, c, buf, (size_t)W * H * 2);
}
static void set_brightness(int pct) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (uint32_t)(1023 * pct / 100));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}
static void lcd_init(void) {
    spi_bus_config_t bus = {
        .sclk_io_num = LCD_SCLK, .mosi_io_num = LCD_D0, .miso_io_num = LCD_D1,
        .quadwp_io_num = LCD_D2, .quadhd_io_num = LCD_D3,
        .max_transfer_sz = W * H * 2,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = LCD_CS, .dc_gpio_num = -1, .spi_mode = 0,
        .pclk_hz = 80 * 1000 * 1000, .trans_queue_depth = 4,
        .on_color_trans_done = on_trans_done,
        .lcd_cmd_bits = 32, .lcd_param_bits = 8,
        .flags = {.quad_mode = true},
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_cfg, &io_handle));
    gpio_config_t rst = {.pin_bit_mask = 1ULL << LCD_RST, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&rst);
    gpio_set_level(LCD_RST, 0); vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(LCD_RST, 1); vTaskDelay(pdMS_TO_TICKS(120));
    for (size_t i = 0; i < sizeof(lcd_init_cmds) / sizeof(lcd_init_cmds[0]); i++) {
        lcd_cmd(lcd_init_cmds[i].cmd, lcd_init_cmds[i].data, lcd_init_cmds[i].len);
        if (lcd_init_cmds[i].delay_ms) vTaskDelay(pdMS_TO_TICKS(lcd_init_cmds[i].delay_ms));
    }
    uint8_t madctl = 0x00, colmod = 0x55;
    lcd_cmd(0x36, &madctl, 1);
    lcd_cmd(0x3A, &colmod, 1);
    ledc_timer_config_t blt = {.speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000, .clk_cfg = LEDC_AUTO_CLK};
    ledc_timer_config(&blt);
    ledc_channel_config_t blc = {.gpio_num = LCD_BL, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0, .timer_sel = LEDC_TIMER_0,
        .duty = (uint32_t)(1023 * bright_pct / 100), .hpoint = 0};
    ledc_channel_config(&blc);
    gpio_config_t te = {.pin_bit_mask = 1ULL << LCD_TE, .mode = GPIO_MODE_INPUT};
    gpio_config(&te);
    printf("LCD QSPI 80MHz init OK\n");
}
// buzzer GPIO44 on LEDC timer1/channel1
static void buzzer_hw_set(int freq) {
    if (freq <= 0) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        return;
    }
    ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_1, freq);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 380);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}
static void buzzer_init(void) {
    ledc_timer_config_t bt = {.speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = LEDC_TIMER_1,
        .freq_hz = 2000, .clk_cfg = LEDC_AUTO_CLK};
    ledc_timer_config(&bt);
    ledc_channel_config_t bc = {.gpio_num = BUZZER_PIN, .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1, .timer_sel = LEDC_TIMER_1, .duty = 0, .hpoint = 0};
    ledc_channel_config(&bc);
    printf("BUZZER GPIO44 LEDC init OK\n");
}
// I2C touch + haptics
static i2c_master_dev_handle_t hap_dev; // touch device owned by knob_controls
static bool i2c_wr(i2c_master_dev_handle_t d, uint8_t reg, uint8_t v) {
    uint8_t b[2] = {reg, v};
    return d && i2c_master_transmit(d, b, 2, 50) == ESP_OK;
}
static void i2c_init(void) {
    gpio_config_t trst = {.pin_bit_mask = 1ULL << TOUCH_RST, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&trst);
    gpio_set_level(TOUCH_RST, 0); vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(TOUCH_RST, 1); vTaskDelay(pdMS_TO_TICKS(50));
    i2c_master_bus_config_t cfg = {
        .i2c_port = 0, .scl_io_num = TOUCH_SCL, .sda_io_num = TOUCH_SDA,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags = {.enable_internal_pullup = true},
    };
    i2c_master_bus_handle_t bus = NULL;
    if (i2c_new_master_bus(&cfg, &bus) != ESP_OK) { printf("I2C bus FAILED\n"); return; }
    i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .scl_speed_hz = 400000};
    int touch_ok = (i2c_master_probe(bus, 0x15, 20) == ESP_OK);
    // Shared touch: kc_touch_init adds CST816 @0x15, writes FE=1/FA=0x70/EC=0x07,
    // arms INT GPIO8 ISR. First-contact immediate + 100ms release latch.
    kc_touch_init(touch_ok ? bus : NULL);
    dc.device_address = 0x5A;
    if (i2c_master_probe(bus, 0x5A, 20) == ESP_OK) i2c_master_bus_add_device(bus, &dc, &hap_dev);
    printf("I2C touch(kc)=%d haptics=%p\n", touch_ok, hap_dev);
    if (hap_dev) {
        i2c_wr(hap_dev, 0x01, 0x00);
        i2c_wr(hap_dev, 0x03, 0x01);
        i2c_wr(hap_dev, 0x04, 0x01);
        i2c_wr(hap_dev, 0x05, 0x00);
    }
}
static int64_t last_haptic_us;
static void haptic(uint8_t effect, int min_gap_ms) {
    if (!hap_dev) return;
    int64_t now = esp_timer_get_time();
    if (now - last_haptic_us < (int64_t)min_gap_ms * 1000) return;
    last_haptic_us = now;
    i2c_wr(hap_dev, 0x04, effect);
    i2c_wr(hap_dev, 0x05, 0x00);
    i2c_wr(hap_dev, 0x0C, 0x01);
}
// Touch via shared module: first-contact coordinates feed the existing
// rim-zone tool/gear/settings hit tests unchanged; 100ms release latch
// debounces lift-off without delaying the initial touch_edge.
static bool touch_read(int *tx, int *ty) { return kc_touch_poll(tx, ty); }
// ---------- encoder: shared knob_controls module ----------
// Direction-switch truth (2026-12-25 capture): one pin pulses per detent,
// A=GPIO7 one way, B=GPIO6 the other; module decodes 1.5ms stable debounce,
// emit on debounced falling edge, 6ms refractory, 3ms opposite blanking.
// Module sign: A fall = +1, B fall = -1.
// TUBEFALL ship sign (preserved from pair-order decode, ENC_DIR_SIGN -1
// where A-first = LEFT): CW knob turn = RIGHT = ship moves CLOCKWISE
// (combo_dir +1, dial_detent dir +1). CW pulses B, so app detents are the
// NEGATION of kc_encoder_poll(): CW -> kc -1 -> app +1 -> ship_vel += gain;
// CCW -> kc +1 -> app -1 -> ship CCW. Same negation for velocity/total.
// 
// ---------- NVS ----------
static void load_nvs(void) {
    nvs_handle_t h;
    int32_t v;
    if (nvs_open("tubefall", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "ver", &v) == ESP_OK && v == 1) {
            if (nvs_get_i32(h, "hi", &v) == ESP_OK) hi_score = v;
            if (nvs_get_i32(h, "bdist", &v) == ESP_OK) best_dist = v;
            if (nvs_get_i32(h, "blvl", &v) == ESP_OK) best_level = v;
            if (nvs_get_i32(h, "unlocked", &v) == ESP_OK) unlocked_levels = v;
            if (nvs_get_i32(h, "bank", &v) == ESP_OK) bank_points = v;
            if (nvs_get_i32(h, "owned", &v) == ESP_OK) owned_mask = v;
            if (nvs_get_i32(h, "skin", &v) == ESP_OK) skin_sel = v;
        }
        nvs_close(h);
    }
    if (nvs_open("knob", NVS_READONLY, &h) == ESP_OK) { // shared launcher settings
        if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
        if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
        nvs_close(h);
        printf("NVS shared knob settings applied\n");
    }
    if (aud_vol_pct < 0) aud_vol_pct = 0;
    if (aud_vol_pct > 100) aud_vol_pct = 100;
    if (aud_mode < 0 || aud_mode > 2) aud_mode = 0;
    buzzer_on = buzzer_on ? 1 : 0;
    if (bright_pct < 20) bright_pct = 20;
    if (bright_pct > 100) bright_pct = 100;
    if (unlocked_levels < 1) unlocked_levels = 1;
    if (unlocked_levels > 6) unlocked_levels = 6;
    if (skin_sel < 0 || skin_sel > 3) skin_sel = 0;
    if (skin_sel > 0 && !(owned_mask & (1 << (skin_sel - 1)))) skin_sel = 0;
    level = unlocked_levels - 1; sector_no = level + 1;
    new_unlock_flag = 0;
    for (int i = 0; i < 8; i++)
        if (!(owned_mask & (1 << i)) && bank_points >= unlocks[i].cost) new_unlock_flag = 1;
    printf("NVS hi=%d bdist=%d blvl=%d unlocked=%d bank=%d owned=0x%x skin=%d vol=%d mode=%d buzz=%d bright=%d\n",
           hi_score, best_dist, best_level, unlocked_levels, bank_points,
           owned_mask, skin_sel, aud_vol_pct, aud_mode, buzzer_on, bright_pct);
}
static void save_settings(void) {
    nvs_handle_t h;
    if (nvs_open("tubefall", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", aud_vol_pct);
        nvs_set_i32(h, "mode", aud_mode);
        nvs_set_i32(h, "buzz", buzzer_on);
        nvs_set_i32(h, "bright", bright_pct);
        nvs_commit(h); nvs_close(h);
    }
    if (nvs_open("knob", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", aud_vol_pct);
        nvs_set_i32(h, "mode", aud_mode);
        nvs_set_i32(h, "buzz", buzzer_on);
        nvs_set_i32(h, "bright", bright_pct);
        nvs_commit(h); nvs_close(h);
    }
}
static void save_game(void) {
    nvs_handle_t h;
    if (nvs_open("tubefall", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "ver", 1);
    nvs_set_i32(h, "hi", hi_score);
    nvs_set_i32(h, "bdist", best_dist);
    nvs_set_i32(h, "blvl", best_level);
    nvs_set_i32(h, "unlocked", unlocked_levels);
    nvs_set_i32(h, "bank", bank_points);
    nvs_set_i32(h, "owned", owned_mask);
    nvs_set_i32(h, "skin", skin_sel);
    nvs_commit(h); nvs_close(h);
}
static int goto_launcher(void) {
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (run && run->subtype == ESP_PARTITION_SUBTYPE_APP_FACTORY) {
        printf("LAUNCHER: running from factory, no launcher to return to\n");
        return 0;
    }
    const esp_partition_t *f = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    if (!f) {
        printf("LAUNCHER: no factory partition found\n");
        return 0;
    }
    esp_err_t e = esp_ota_set_boot_partition(f);
    if (e != ESP_OK) {
        printf("LAUNCHER: set_boot_partition(factory) failed: %s\n", esp_err_to_name(e));
        return 0;
    }
    printf("LAUNCHER: boot factory @0x%lx, restarting\n", (unsigned long)f->address);
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_restart();
    return 1; // unreachable
}
// Escape hatch: finger held on the screen during power-on returns to the
// launcher. Requires a sustained ~600ms hold sampled right after touch
// init, so a normal boot (no touch = zero delay) or a lingering tap from
// launching the game can never false-trigger it.
static void launcher_escape_check(void) {
    int tx = -1, ty = -1;
    if (!touch_read(&tx, &ty)) return;
    printf("LAUNCHER escape: touch down at boot, hold to return to launcher...\n");
    int down_polls = 0, misses = 0;
    while (down_polls < 30) { // 30 x 20ms = 600ms of confirmed touch-down
        vTaskDelay(pdMS_TO_TICKS(20));
        if (touch_read(&tx, &ty)) { down_polls++; misses = 0; }
        else if (++misses > 2) {
            printf("LAUNCHER escape: released, staying in game\n");
            return;
        }
    }
    printf("LAUNCHER escape: held at boot, returning to launcher\n");
    if (!goto_launcher())
        printf("LAUNCHER escape: no factory launcher, staying in game\n");
}
// audio task core1: I2S1 48k APLL slot32 ws32, XSMT high after start (factory)
static bool aud_ok;
static void audio_task(void *arg) {
    (void)arg;
    gpio_config_t xm = {.pin_bit_mask = 1ULL << XSMT_PIN, .mode = GPIO_MODE_INPUT_OUTPUT};
    gpio_config(&xm); gpio_set_level(XSMT_PIN, 0); // muted during init
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(1, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 8;
    chan_cfg.dma_frame_num = 256;
    i2s_chan_handle_t tx = NULL;
    if (i2s_new_channel(&chan_cfg, &tx, NULL) != ESP_OK) {
        printf("AUDIO channel FAILED\n"); vTaskDelete(NULL); return;
    }
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(48000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {.mclk = I2S_GPIO_UNUSED, .bclk = I2S_BCLK, .ws = I2S_WS,
                     .dout = I2S_DOUT, .din = I2S_GPIO_UNUSED,
                     .invert_flags = {.mclk_inv = false, .bclk_inv = false, .ws_inv = false}},
    };
    std_cfg.clk_cfg.clk_src = I2S_CLK_SRC_APLL;
    std_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
    std_cfg.slot_cfg.ws_width = 32;
    if (i2s_channel_init_std_mode(tx, &std_cfg) != ESP_OK ||
        i2s_channel_enable(tx) != ESP_OK) {
        printf("AUDIO i2s init FAILED\n"); vTaskDelete(NULL); return;
    }
    static int16_t buf[512 * 2];
    static float mono[256];
    memset(buf, 0, sizeof(buf));
    size_t w = 0;
    for (int i = 0; i < 6; i++) i2s_channel_write(tx, buf, sizeof(buf), &w, portMAX_DELAY);
    gpio_set_level(XSMT_PIN, 1); // unmute after start + settle silence
    audio_engine_init();
    aud_ok = true;
    printf("AUDIO jack I2S1 48K APLL slot32 XSMT=%d mode=%d vol=%d\n",
           gpio_get_level(XSMT_PIN), aud_mode, aud_vol_pct);
    while (1) {
        int64_t t0 = esp_timer_get_time();
        audio_render(mono, 256);
        if (esp_timer_get_time() - t0 > 10000) aud_underruns++;
        float peak = 0;
        for (int i = 0; i < 256; i++) {
            float a = fabsf(mono[i]);
            if (a > peak) peak = a;
            float nxt = mono[i + 1 < 256 ? i + 1 : 255];
            for (int k = 0; k < 2; k++) {
                float v = mono[i] + (nxt - mono[i]) * (k * 0.5f);
                int32_t smp = (int32_t)(v * 30000.0f);
                if (smp > 32767) smp = 32767;
                if (smp < -32768) smp = -32768;
                buf[(i * 2 + k) * 2] = (int16_t)smp;
                buf[(i * 2 + k) * 2 + 1] = (int16_t)smp;
            }
        }
        int pm = (int)(peak * 1000.0f);
        if (pm > aud_peak_milli) aud_peak_milli = pm;
        size_t written = 0;
        if (i2s_channel_write(tx, buf, 512 * 4, &written, portMAX_DELAY) != ESP_OK ||
            written != (size_t)(512 * 4)) aud_wr_fail++;
    }
}

void app_main(void) {
    printf("\n=== TUBEFALL knob tube flyer (ota_5) ===\n");
    printf("Controls: knob=ride wall, tap=boost/phase, hold=brake, gear=settings\n");
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); nvs_flash_init();
    }
    load_nvs();
    trans_done = xSemaphoreCreateBinary();
    xSemaphoreGive(trans_done);
    fb[0] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    fb[1] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    bg_fb = NULL;
    if (!fb[0]) fb[0] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    if (!fb[1]) fb[1] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    printf("Framebuffers %p %p bg %p heap_psram_free=%u heap_int_free=%u\n",
           fb[0], fb[1], bg_fb,
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    g_fb = fb[0];
    tube_bake(level);
    attract = 1; reset_field(1);
    lcd_init();
    buzzer_init();
    i2c_init();
    launcher_escape_check(); // touch-held-at-boot -> factory launcher
    kc_encoder_init(); // shared module; sign mapping at poll site below
    xTaskCreatePinnedToCore(audio_task, "audio", 8192, NULL, 5, NULL, 1);
    attract = 1;
    state = ST_TITLE;
    printf("TITLE attract hi=%d unlocked=%d bank=%d level=%d\n", hi_score, unlocked_levels, bank_points, level);
    printf("OTA mark-valid at title: %s\n",
           esp_err_to_name(esp_ota_mark_app_valid_cancel_rollback()));
    int cur = 0;
    int64_t stat_us = esp_timer_get_time();
    int frames = 0; double frame_ms_sum = 0, frame_ms_max = 0;
    double render_ms_sum = 0, render_ms_max = 0;
    float t = 0;
    int was_touching = 0;
    int64_t last_us = esp_timer_get_time();
    while (1) {
        int64_t frame_start = esp_timer_get_time();
        float dt = (frame_start - last_us) / 1000000.0f;
        last_us = frame_start;
        if (dt > 0.05f) dt = 0.05f;
        if (dt <= 0) dt = 1.0f / 60.0f;
        t += dt;
        float kc_vel = 0;
        int detents = -kc_encoder_poll(&kc_vel); // CW(B pulse,kc-1)=+1 right/numbers up
        int rate = (int)kc_encoder_rate();       // smoothed |det/s|
        if (rate > 90) rate = 90;                // cap feeding gain curve
        int tx = -1, ty = -1;
        int touching = touch_read(&tx, &ty) ? 1 : 0;
        int touch_edge = touching && !was_touching;
        was_touching = touching;
        handle_input(detents, rate, touching, tx, ty, touch_edge, dt, t);
        buzzer_update(17);
        if (!settings_open) game_update(dt, t);
        g_fb = fb[cur];
        int64_t render_start = esp_timer_get_time();
        render_scene(t);
        render_ui(t);
        double render_ms = (esp_timer_get_time() - render_start) / 1000.0;
        render_ms_sum += render_ms;
        if (render_ms > render_ms_max) render_ms_max = render_ms;
        xSemaphoreTake(trans_done, portMAX_DELAY);
        lcd_push_async(fb[cur]);
        cur ^= 1;
        int64_t elapsed = esp_timer_get_time() - frame_start;
        double ms = elapsed / 1000.0;
        frame_ms_sum += ms;
        if (ms > frame_ms_max) frame_ms_max = ms;
        frames++;
        if (frame_start - stat_us >= 1000000) {
            printf("STATS fps=%d frame_ms avg=%.2f max=%.2f render_ms avg=%.2f max=%.2f state=%d sector=%d score=%d dist=%.0f speed=%.0f hull=%.0f ship_a=%.2f detents=%ld det_rate=%d parts=%d audio=%d aud_under=%d aud_peak=%.2f aud_wr_fail=%d heap_int=%u heap_psram=%u\n",
                   frames, frame_ms_sum / frames, frame_ms_max,
                   render_ms_sum / frames, render_ms_max, state, sector_no, score,
                   dist_m, speed_m, hull, ship_a,
                   (long)(-kc_encoder_total()), detents_sec, count_parts(), aud_ok,
                   aud_underruns, aud_peak_milli / 1000.0f, aud_wr_fail,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
            aud_peak_milli = 0;
            frames = 0; frame_ms_sum = 0; frame_ms_max = 0;
            render_ms_sum = 0; render_ms_max = 0;
            stat_us = frame_start;
        }
        if (elapsed < 15600) vTaskDelay(pdMS_TO_TICKS((15600 - elapsed) / 1000));
    }
}
#else
// ---------- host preview harness ----------
static void write_ppm(const char *path) {
    FILE *f = fopen(path, "wb");
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (int i = 0; i < W * H; i++) {
        int r, g, b; unpack(g_fb[i], &r, &g, &b);
        int x = i % W, y = i / W;
        float dx = x - CX, dy = y - CY;
        if (dx * dx + dy * dy > 179.0f * 179.0f) { r = g = b = 0; }
        fputc(r, f); fputc(g, f); fputc(b, f);
    }
    fclose(f);
    printf("wrote %s\n", path);
}
int main(void) {
    g_fb = malloc(W * H * 2);
    audio_engine_init();
    hi_score = 48200; unlocked_levels = 4; bank_points = 1350; level = 0; sector_no = 1;
    float dt = 1.0f / 60.0f, t = 0;
    tube_bake(0);
    attract = 1; reset_field(1); state = ST_TITLE;
    for (int i = 0; i < 292; i++) { t += dt; game_update(dt, t); }
    render_scene(t); render_ui(t);
    write_ppm("tubefall-title.ppm");
    // gameplay: sector 2 palette, mid-run, obstacles + orbs inbound
    level = 1; sector_no = 2; start_run();
    state = ST_PLAY; state_t = 3;
    dist_m = 420; score = 12450; hull = 74;
    ship_a = -2.25f;
    memset(obs, 0, sizeof(obs)); memset(picks, 0, sizeof(picks));
    obs[0].alive = 1; obs[0].type = OB_WALL; obs[0].z = 26; obs[0].angle = 0.7f; obs[0].width = 1.45f; obs[0].seed = 3;
    obs[1].alive = 1; obs[1].type = OB_MINE; obs[1].z = 52; obs[1].angle = -1.2f; obs[1].width = 0.3f; obs[1].seed = 7;
    obs[2].alive = 1; obs[2].type = OB_SPOKE; obs[2].z = 88; obs[2].angle = 0.4f; obs[2].width = 2; obs[2].seed = 11;
    picks[0].alive = 1; picks[0].kind = 0; picks[0].z = 16; picks[0].angle = -2.0f;
    picks[1].alive = 1; picks[1].kind = 0; picks[1].z = 23; picks[1].angle = -1.78f;
    picks[2].alive = 1; picks[2].kind = 2; picks[2].ptype = PU_SHIELD; picks[2].z = 40; picks[2].angle = 2.4f;
    picks[3].alive = 1; picks[3].kind = 1; picks[3].z = 66;
    obs[3].alive = 1; obs[3].type = OB_DRONE; obs[3].z = 38; obs[3].angle = -1.7f; obs[3].width = 0.34f; obs[3].seed = 4;
    picks[4].alive = 1; picks[4].kind = 2; picks[4].ptype = PU_BOMB; picks[4].z = 30; picks[4].angle = 0.9f;
    combo = 18; combo_t = 6; best_combo = 18;
    shield_t = 9999; boost_cd = 1.4f; brake_meter = 68;
    for (int i = 0; i < 40; i++) { t += dt; game_update(dt, t); }
    // restore staged composition after sim drift
    obs[0].z = 24; obs[1].z = 50; obs[2].z = 84; obs[3].z = 36; picks[4].z = 28; combo = 18;
    render_scene(t); render_ui(t);
    write_ppm("tubefall-gameplay.ppm");
    // laser gate close-up: sector 1, gate approaching, ship in gap
    level = 0; sector_no = 1; start_run();
    state = ST_PLAY; state_t = 3; dist_m = 260; score = 8320; hull = 100;
    memset(obs, 0, sizeof(obs)); memset(picks, 0, sizeof(picks));
    obs[0].alive = 1; obs[0].type = OB_LASER; obs[0].z = 15; obs[0].angle = -2.3f; obs[0].width = 0.62f; obs[0].seed = 5;
    obs[1].alive = 1; obs[1].type = OB_IRIS; obs[1].z = 58; obs[1].angle = 0.9f; obs[1].width = 0.55f; obs[1].seed = 9;
    obs[2].alive = 1; obs[2].type = OB_ARC; obs[2].z = 96; obs[2].angle = -0.4f; obs[2].width = 1.0f; obs[2].seed = 13;
    picks[0].alive = 1; picks[0].kind = 0; picks[0].z = 30; picks[0].angle = -2.3f;
    ship_a = -2.3f; boost_t = 0.55f;
    for (int i = 0; i < 24; i++) { t += dt; game_update(dt, t); }
    obs[0].z = 13; obs[1].z = 54; obs[2].z = 92; ship_a = -2.3f; boost_t = 0.5f;
    render_scene(t); render_ui(t);
    write_ppm("tubefall-lasergate.ppm");
    // logic tests: clearance, hit, near-miss, boost phase, bank, unlock math
    ob_t o; memset(&o, 0, sizeof(o)); o.type = OB_LASER; o.angle = 0; o.width = 0.6f;
    printf("logic laser gap clr=%.2f blocked clr=%.2f\n", ob_clearance(&o, 0.1f), ob_clearance(&o, 2.0f));
    o.type = OB_WALL; o.width = 1.2f;
    printf("logic wall inside clr=%.2f outside clr=%.2f\n", ob_clearance(&o, 0.5f), ob_clearance(&o, 2.5f));
    level = 0; sector_no = 1; start_run(); state = ST_PLAY;
    hull = 100; invuln_t = 0; shield_t = 0; boost_t = 0; ghost_t = 0;
    ob_t m; memset(&m, 0, sizeof(m)); m.type = OB_MINE;
    hit_obstacle(&m);
    printf("logic mine hit hull=%.0f hits=%d\n", hull, hits_ct);
    invuln_t = 0; boost_t = 0.8f; float h0 = hull;
    hit_obstacle(&m);
    printf("logic boost phase hull %.0f->%.0f boost_t=%.2f\n", h0, hull, boost_t);
    score = 10000; orbs_got = 10; near_miss_ct = 4; dist_m = 800; bank_points = 0;
    bank_run(0);
    printf("logic bank +%d total=%d hi=%d best_dist=%d\n", last_bank, bank_points, hi_score, best_dist);
    // new systems: drone seek, bomb clear, combo score, director, events
    level = 2; sector_no = 3; start_run(); state = ST_PLAY; ship_a = 1.0f;
    memset(obs, 0, sizeof(obs));
    obs[0].alive = 1; obs[0].type = OB_DRONE; obs[0].z = 60; obs[0].angle = 0.0f; obs[0].width = 0.34f; obs[0].rot = 0.6f;
    float da0 = obs[0].angle;
    for (int i = 0; i < 60; i++) { t += dt; game_update(dt, t); }
    printf("logic drone seek %.2f -> %.2f (ship 1.00)\n", da0, obs[0].angle);
    memset(obs, 0, sizeof(obs));
    for (int i = 0; i < 4; i++) { obs[i].alive = 1; obs[i].type = OB_WALL; obs[i].z = 20 + i * 20; obs[i].angle = i; obs[i].width = 1; }
    apply_powerup(PU_BOMB);
    int alive_ct = 0; for (int i = 0; i < MAX_OB; i++) alive_ct += obs[i].alive;
    printf("logic nova bomb alive_after=%d (expect 1 far)\n", alive_ct);
    combo = 16; score = 0; x2_t = 0; owned_mask = 0; add_score(100);
    printf("logic combo16 add100 score=%d (expect 150)\n", score);
    level = 0; sector_no = 1; start_run(); state = ST_PLAY;
    float maxjump = 0; float prev_gap = 0; int first = 1;
    for (int i = 0; i < 40; i++) {
        memset(obs, 0, sizeof(obs)); spawn_obstacle(120);
        float g = ob_gap_center(&obs[0]);
        if (!first) { float j = fabsf(ang_diff(g, prev_gap)); if (j > maxjump) maxjump = j; }
        prev_gap = g; first = 0;
    }
    printf("logic director max_gap_jump=%.2f (expect <=2.05)\n", maxjump);
    level = 0; sector_no = 1; start_run(); state = ST_PLAY; dist_m = LV()->length * 0.34f;
    t += dt; game_update(dt, t);
    printf("logic event_stage=%d after 1/3 (expect 1 orb rain)\n", event_stage);
    // render bench (host x86, relative only)
    level = 3; sector_no = 4; start_run(); state = ST_PLAY;
    for (int i = 0; i < 120; i++) { t += dt; game_update(dt, t); }
    extern long clock(void);
    double bench_ms = 0;
    for (int i = 0; i < 600; i++) {
        t += dt; game_update(dt, t);
        long c0 = clock();
        render_scene(t); render_ui(t);
        long c1 = clock();
        bench_ms += (double)(c1 - c0) * 1000.0 / 1000000.0;
    }
    printf("host render bench avg=%.3f ms/frame (x86, not device) parts=%d\n",
           bench_ms / 600, count_parts());
    static float abuf[24000];
    aud_mode = 0; aud_flying = 1; aud_speed = 0.8f; ev_crash++; ev_pickup++;
    audio_render(abuf, 24000);
    float peak = 0, rms = 0;
    for (int i = 0; i < 24000; i++) { float a = fabsf(abuf[i]); if (a > peak) peak = a; rms += abuf[i] * abuf[i]; }
    printf("audio 1s peak=%.3f rms=%.3f\n", peak, sqrtf(rms / 24000));
    return 0;
}
#endif

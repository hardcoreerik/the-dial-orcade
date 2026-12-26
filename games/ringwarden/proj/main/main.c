// RINGWARDEN â€” circular arena shooter for Guition JC3636F118C (ESP32-S31 knob)
// Tempest-meets-Geometry-Wars on the round 360x360 display. Ship rides the
// outer ring, KNOB rotation moves it 1:1 around the ring (~30 detents/rev =
// one full revolution), enemies spiral out from the core. AUTO-FIRE always
// on in play; TAP screen = BOMB (start 3, clears screen). Progression:
// 10 levels (5 waves each, boss at end) -> points bank on death -> buy
// unlocks (exotic guns into drop pool, perks, skins) -> deeper levels. 60fps: PSRAM double buffer, QSPI
// 80MHz DMA overlapped, nebula+arena rings baked into bg (memcpy/frame),
// annular glow (no bounding-box sqrt scan -- that was the 94ms/11fps bug),
// adaptive quality, real-dt update, shared knob_controls module
// (direction-switch encoder, 1.5ms debounce task; CST816 INT touch).
// Entities capped (enemies<=64, bullets<=128, particles<=512).
// Audio: code synth -> PCM5100A 3.5mm jack (I2S1 48k APLL, XSMT GPIO50) +
// buzzer GPIO44 SFX. No speaker on F118. BT A2DP: future port (ElfOffRoad
// gets it first). Host build: -DRINGFALL_HOST renders preview PPMs.
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#ifndef RINGFALL_HOST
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
#include "esp_cpu.h"
#include "knob_controls.h"
#endif
#ifdef RINGFALL_HOST
#define IRAM_ATTR
#endif

#define W 360
#define H 360
#define CX 180.0f
#define CY 180.0f
#define RING_R 156.0f
#define CORE_R 34.0f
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

// ---------- drawing primitives ----------
static inline void px(int x, int y, uint16_t c) {
    if ((unsigned)x < W && (unsigned)y < H) g_fb[y * W + x] = c;
}
// fast saturating additive RGB565 (fb stored byte-swapped for QSPI)
static inline void add_px(int x, int y, int r, int g, int b) {
    if ((unsigned)x >= W || (unsigned)y >= H) return;
    uint16_t *p = &g_fb[y * W + x];
    uint16_t v = swap16(*p);
    int cr = ((v >> 11) & 31) + (r >> 3); if (cr > 31) cr = 31; if (cr < 0) cr = 0;
    int cg = ((v >> 5) & 63) + (g >> 2);  if (cg > 63) cg = 63; if (cg < 0) cg = 0;
    int cb = (v & 31) + (b >> 3);         if (cb > 31) cb = 31; if (cb < 0) cb = 0;
    *p = swap16((uint16_t)((cr << 11) | (cg << 5) | cb));
}
static inline void blend_px(int x, int y, int r, int g, int b, int a) { // a 0..255
    if ((unsigned)x >= W || (unsigned)y >= H) return;
    uint16_t *p = &g_fb[y * W + x];
    uint16_t v = swap16(*p);
    int cr = ((v >> 11) & 31) << 3, cg = ((v >> 5) & 63) << 2, cb = (v & 31) << 3;
    *p = C(cr + ((r - cr) * a >> 8), cg + ((g - cg) * a >> 8), cb + ((b - cb) * a >> 8));
}
static int qlevel; // adaptive quality 0=high 1=med 2=low (set by frame EMA)
static void span(int y, int x0, int x1, uint16_t c) {
    if (y < 0 || y >= H) return;
    if (x0 < 0) x0 = 0;
    if (x1 >= W) x1 = W - 1;
    uint16_t *row = &g_fb[y * W];
    int x = x0;
    if ((x & 1) && x <= x1) row[x++] = c;
    uint32_t c2 = ((uint32_t)c << 16) | c;
    uint32_t *row32 = (uint32_t *)row;
    for (; x + 1 <= x1; x += 2) row32[x >> 1] = c2;
    if (x <= x1) row[x] = c;
}
static void add_span(int x, int y, int w, int r, int g, int b) {
    for (int i = 0; i < w; i++) add_px(x + i, y, r, g, b);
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
// AA ring: annular scan only (per-row x intervals). Falloff from squared
// distance for large r (no per-pixel sqrt); exact sqrt only for small r.
// Old bounding-box version scanned ~335k px/frame on title = 94ms @11fps.
static void IRAM_ATTR ring_glow(float cx, float cy, float r, float width, int cr, int cg, int cb, float gain) {
    float ro = r + width, ri = r - width;
    int y0 = (int)(cy - ro - 1), y1 = (int)(cy + ro + 1);
    if (y0 < 0) y0 = 0;
    if (y1 >= H) y1 = H - 1;
    float ro2 = ro * ro, ri2 = ri > 0 ? ri * ri : 0, r2 = r * r;
    float inv = 1.0f / (2.0f * r * width); // |d-r|/w ~= |d2-r2|/(2rw)
    for (int y = y0; y <= y1; y++) {
        float dy = y - cy, dy2 = dy * dy;
        if (dy2 >= ro2) continue;
        int dxo = (int)sqrtf(ro2 - dy2);
        int dxi = dy2 < ri2 ? (int)sqrtf(ri2 - dy2) : 0;
        for (int seg = 0; seg < 2; seg++) {
            int xa = seg == 0 ? (int)cx - dxo : (int)cx + dxi;
            int xb = seg == 0 ? (int)cx - dxi : (int)cx + dxo;
            if (seg == 1 && dxi == 0) break; // solid disc rows done in seg 0
            if (xa < 0) xa = 0;
            if (xb >= W) xb = W - 1;
            for (int x = xa; x <= xb; x++) {
                float dx = x - cx;
                float d2 = dx * dx + dy2;
                float a;
                if (r >= 20.0f) a = 1.0f - fabsf(d2 - r2) * inv;
                else a = 1.0f - fabsf(sqrtf(d2) - r) / width;
                if (a <= 0) continue;
                a = a * a * gain;
                add_px(x, y, (int)(cr * a), (int)(cg * a), (int)(cb * a));
            }
        }
    }
}
// glow line: core stamp + cross falloff (cross shed at qlevel>=1)
static void IRAM_ATTR glow_line(float x0, float y0, float x1, float y1, int cr, int cg, int cb, float gain) {
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    int steps = (int)len + 1;
    int R = (int)(cr * gain), G = (int)(cg * gain), B = (int)(cb * gain);
    int r2 = (int)(R * 0.35f), g2 = (int)(G * 0.35f), b2 = (int)(B * 0.35f);
    float sx = dx / steps, sy = dy / steps, x = x0, y = y0;
    for (int i = 0; i <= steps; i++, x += sx, y += sy) {
        int ix = (int)x, iy = (int)y;
        add_px(ix, iy, R, G, B);
        if (qlevel == 0) {
            add_px(ix + 1, iy, r2, g2, b2);
            add_px(ix - 1, iy, r2, g2, b2);
            add_px(ix, iy + 1, r2, g2, b2);
            add_px(ix, iy - 1, r2, g2, b2);
        }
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
static void IRAM_ATTR arc_glow(float cx, float cy, float r, float a0, float a1, int cr, int cg, int cb, float gain) {
    int steps = (int)(fabsf(a1 - a0) * r) + 1;
    float da = (a1 - a0) / steps;
    float ca = cosf(a0), sa = sinf(a0), cd = cosf(da), sd = sinf(da);
    int R = (int)(cr * gain), G = (int)(cg * gain), B = (int)(cb * gain);
    int r2 = (int)(R * 0.4f), g2 = (int)(G * 0.4f), b2 = (int)(B * 0.4f);
    for (int i = 0; i <= steps; i++) {
        int ix = (int)(cx + r * ca), iy = (int)(cy + r * sa);
        add_px(ix, iy, R, G, B);
        if (qlevel == 0) { add_px(ix + 1, iy, r2, g2, b2); add_px(ix, iy + 1, r2, g2, b2); }
        float nca = ca * cd - sa * sd; sa = sa * cd + ca * sd; ca = nca;
        if ((i & 63) == 63) { float m = 1.0f / sqrtf(ca * ca + sa * sa); ca *= m; sa *= m; }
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
        for (int row = 0; row < 7; row++) {
            int col = 0;
            while (col < 5) {
                if (gl->rows[row][col] != '#') { col++; continue; }
                int c0 = col;
                while (col < 5 && gl->rows[row][col] == '#') col++;
                for (int j = 0; j < scale; j++)
                    add_span(x + c0 * scale, y + row * scale + j, (col - c0) * scale, r, g, b);
            }
        }
        x += 6 * scale;
    }
}
static void draw_text_c(int cx, int y, const char *s, int scale, int r, int g, int b) {
    draw_text(cx - text_w(s, scale) / 2, y, s, scale, r, g, b);
}

// ---------- background: pre-rendered nebula + vignette ----------
static float hash2(int x, int y) {
    uint32_t h = (uint32_t)(x * 374761393 + y * 668265263);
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
static int pal_r = 34, pal_g = 26, pal_b = 62; // level nebula palette
static void bg_prerender(void) {
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            float dx = (x - CX) / 180.0f, dy = (y - CY) / 180.0f;
            float d = sqrtf(dx * dx + dy * dy);
            float n = vnoise(x * 0.012f, y * 0.012f) * 0.55f
                    + vnoise(x * 0.035f + 7, y * 0.035f) * 0.30f
                    + vnoise(x * 0.09f, y * 0.09f + 3) * 0.15f;
            float n2 = vnoise(x * 0.02f + 31, y * 0.02f + 17);
            float vig = clampf(1.15f - d * d * 0.85f, 0.05f, 1.0f);
            int r = (int)((6 + n * pal_r + n2 * pal_r * 0.3f) * vig);
            int g = (int)((4 + n * pal_g * 0.55f + n2 * pal_g) * vig);
            int b = (int)((16 + n * pal_b + n2 * pal_b * 0.5f) * vig);
            // hot core glow baked in
            float core = clampf(1.0f - d * 2.6f, 0, 1); core *= core;
            r += (int)(70 * core); g += (int)(22 * core); b += (int)(40 * core);
            bg_fb[y * W + x] = C(r, g, b);
        }
    // static stars
    for (int i = 0; i < 340; i++) {
        float a = rndf() * TAU_F, rr = sqrtf(rndf()) * 176.0f;
        int x = (int)(CX + rr * cosf(a)), y = (int)(CY + rr * sinf(a));
        int br = 40 + (int)(rndf() * 150);
        uint16_t *p = &bg_fb[y * W + x];
        int cr, cg, cb; unpack(*p, &cr, &cg, &cb);
        *p = C(cr + br, cg + br, cb + br + 20);
    }
    // bake static arena rings + lane ticks into bg: zero per-frame cost
    uint16_t *save_fb = g_fb;
    g_fb = bg_fb;
    ring_glow(CX, CY, RING_R, 3.5f, 70, 190, 255, 0.85f);
    ring_glow(CX, CY, RING_R + 9, 2.5f, 50, 110, 220, 0.4f);
    ring_glow(CX, CY, RING_R - 34, 2.0f, 60, 90, 200, 0.22f);
    ring_glow(CX, CY, 86, 2.0f, 90, 70, 190, 0.18f);
    for (int k = 0; k < 24; k++) {
        float a = k * TAU_F / 24;
        glow_line(CX + (RING_R - 7) * cosf(a), CY + (RING_R - 7) * sinf(a),
                  CX + (RING_R + 7) * cosf(a), CY + (RING_R + 7) * sinf(a), 80, 160, 255, 0.35f);
    }
    g_fb = save_fb;
}
typedef struct { float ang, rad, tw; } star_t;
static star_t stars[90];
static void stars_init(void) {
    for (int i = 0; i < 90; i++) {
        stars[i].ang = rndf() * TAU_F;
        stars[i].rad = 20 + sqrtf(rndf()) * 155;
        stars[i].tw = rndf() * TAU_F;
    }
}

// ---------- audio synth (24kHz mono, upsampled to 48k jack) ----------
#define AUD_SR 24000.0f
static volatile int aud_mode;        // 0 music+sfx 1 sfx 2 mute
static volatile int aud_vol_pct = 100;
static volatile int buzzer_on = 1;
static volatile int aud_intensity;   // 0 title 1 play 2 boss 3 over
static volatile int ev_zap, ev_boom, ev_power, ev_nova, ev_hit, ev_dash, ev_tick, ev_beep;
static volatile int aud_underruns, aud_peak_milli, aud_wr_fail;
static float mfreq[128];
static uint32_t aud_rng = 22222u;
static inline float aud_noise(void) {
    aud_rng = aud_rng * 1664525u + 1013904223u;
    return ((int32_t)(aud_rng >> 9) & 0xFFFF) / 32768.0f - 1.0f;
}
static inline float soft_clip(float x) { return x / (1.0f + fabsf(x)); }
// sequencer: A minor driving arp Am F C G, 132bpm 16ths
static const int8_t mus_root[4] = {33, 29, 36, 31};
static const int8_t mus_third[4] = {3, 4, 4, 4};
static const int8_t arp_pat[16] = {0,1,2,1, 3,2,1,2, 0,1,2,1, 3,2,3,2};
static int mus_step; static float mus_acc;
static float v_bass_ph, v_bass_fr, v_bass_env, v_bass_lp;
static float v_arp_ph, v_arp_fr, v_arp_env;
static float v_pad_ph[3], v_pad_fr[3], v_pad_env;
static float d_kick_env, d_kick_ph, d_hat_env, d_snare_env, d_noise_lp;
static float s_zap_env, s_zap_ph, s_boom_env, s_boom_lp, s_pow_env, s_pow_ph;
static int s_pow_idx, s_pow_timer; static float s_pow_fr[4];
static float s_nova_env, s_nova_ph, s_hit_env, s_hit_ph, s_dash_env, s_dash_lp;
static float s_beep_env, s_beep_ph, s_beep_fr; static int s_beep_left;
static float s_tick_env, s_tick_ph, master_ramp, duck_env;
static int seen_zap, seen_boom, seen_power, seen_nova, seen_hit, seen_dash, seen_tick, seen_beep;
static int chord_tone2(int bar, int idx, int oct) {
    int off = idx == 0 ? 0 : idx == 1 ? mus_third[bar] : idx == 2 ? 7 : 12;
    return mus_root[bar] + oct + off;
}
static void mus_step_trig(int inten) {
    int bar = (mus_step >> 4) & 3, step = mus_step & 15;
    if (step % 2 == 0) { // bass 8ths
        int midi = mus_root[bar] + 12 + (step == 14 ? 12 : 0);
        v_bass_fr = mfreq[midi]; v_bass_env = 0.9f;
    }
    int tone = arp_pat[step];
    v_arp_fr = mfreq[chord_tone2(bar, tone, 36)];
    v_arp_env = inten >= 2 ? 0.34f : 0.26f;
    if (step == 0) {
        for (int i = 0; i < 3; i++) v_pad_fr[i] = mfreq[chord_tone2(bar, i, 24)];
        v_pad_env = 0.30f;
    }
    if (inten >= 1) {
        if (step % 4 == 0) { d_kick_env = 1.0f; d_kick_ph = 0; }
        if (step == 4 || step == 12) d_snare_env = 0.8f;
        if (step % 2 == 0) d_hat_env = step % 4 == 2 ? 0.5f : 0.25f;
    }
}
static void audio_engine_init(void) {
    for (int i = 0; i < 128; i++) mfreq[i] = 440.0f * powf(2.0f, (i - 69) / 12.0f);
}
static void audio_render(float *out, int n) {
    if (ev_zap != seen_zap) { seen_zap = ev_zap; s_zap_env = 1.0f; }
    if (ev_boom != seen_boom) { seen_boom = ev_boom; s_boom_env = 1.0f; duck_env = 0.7f; }
    if (ev_power != seen_power) { seen_power = ev_power; s_pow_idx = 0; s_pow_timer = 0; s_pow_env = 0;
        s_pow_fr[0]=880; s_pow_fr[1]=1175; s_pow_fr[2]=1568; s_pow_fr[3]=2093; }
    if (ev_nova != seen_nova) { seen_nova = ev_nova; s_nova_env = 1.0f; duck_env = 1.0f; }
    if (ev_hit != seen_hit) { seen_hit = ev_hit; s_hit_env = 1.0f; duck_env = 1.0f; }
    if (ev_dash != seen_dash) { seen_dash = ev_dash; s_dash_env = 1.0f; }
    if (ev_tick != seen_tick) { seen_tick = ev_tick; s_tick_env = 1.0f; }
    if (ev_beep != seen_beep) { seen_beep = ev_beep; s_beep_fr = (ev_beep & 1) ? 990.0f : 660.0f;
        s_beep_env = 1.0f; s_beep_left = (int)(0.25f * AUD_SR); }
    int inten = aud_intensity;
    float sps = AUD_SR * 60.0f / 132.0f / 4.0f;
    for (int i = 0; i < n; i++) {
        float music = 0, sfx = 0;
        if (aud_mode == 0 && inten != 3) {
            mus_acc += 1.0f;
            if (mus_acc >= sps) { mus_acc -= sps; mus_step_trig(inten); mus_step++; }
            v_bass_ph += v_bass_fr / AUD_SR; if (v_bass_ph >= 1) v_bass_ph -= 1;
            float bs = 2 * v_bass_ph - 1;
            v_bass_lp += 0.16f * (bs - v_bass_lp);
            music += v_bass_lp * v_bass_env * 0.55f; v_bass_env *= 0.99965f;
            v_arp_ph += v_arp_fr / AUD_SR; if (v_arp_ph >= 1) v_arp_ph -= 1;
            float arp = v_arp_ph < 0.5f ? v_arp_ph * 4 - 1 : 3 - v_arp_ph * 4;
            music += arp * v_arp_env * 0.30f; v_arp_env *= 0.99955f;
            float pad = 0;
            for (int k = 0; k < 3; k++) {
                v_pad_ph[k] += v_pad_fr[k] / AUD_SR; if (v_pad_ph[k] >= 1) v_pad_ph[k] -= 1;
                pad += sinf(v_pad_ph[k] * TAU_F);
            }
            music += pad * v_pad_env * 0.16f; v_pad_env *= 0.99992f;
            float nz = aud_noise();
            d_noise_lp += 0.25f * (nz - d_noise_lp);
            if (d_kick_env > 0.001f) {
                float fr = 48 + 110 * d_kick_env;
                d_kick_ph += fr / AUD_SR;
                music += sinf(d_kick_ph * TAU_F) * d_kick_env * 0.85f;
                d_kick_env *= 0.99955f;
            }
            if (d_snare_env > 0.001f) { music += (nz - d_noise_lp) * d_snare_env * 0.35f; d_snare_env *= 0.9993f; }
            if (d_hat_env > 0.001f) { music += (nz - d_noise_lp) * d_hat_env * 0.18f; d_hat_env *= 0.9988f; }
        }
        if (aud_mode < 2) {
            float nz = aud_noise();
            if (s_zap_env > 0.001f) {
                float fr = 380 + 1500 * s_zap_env;
                s_zap_ph += fr / AUD_SR; if (s_zap_ph >= 1) s_zap_ph -= 1;
                sfx += (s_zap_ph < 0.5f ? 1.0f : -1.0f) * s_zap_env * 0.16f;
                s_zap_env *= 0.9982f;
            }
            if (s_boom_env > 0.001f) {
                s_boom_lp += 0.08f * (nz - s_boom_lp);
                sfx += s_boom_lp * s_boom_env * 1.5f;
                s_boom_env *= 0.99945f;
            }
            if (s_pow_idx < 4) {
                if (s_pow_timer <= 0) { s_pow_env = 1.0f; s_pow_timer = (int)(0.07f * AUD_SR); s_pow_idx++; }
                s_pow_timer--;
                if (s_pow_env > 0.001f && s_pow_idx > 0) {
                    s_pow_ph += s_pow_fr[s_pow_idx - 1] / AUD_SR; if (s_pow_ph >= 1) s_pow_ph -= 1;
                    sfx += sinf(s_pow_ph * TAU_F) * s_pow_env * 0.30f;
                    s_pow_env *= 0.9995f;
                }
            }
            if (s_nova_env > 0.001f) {
                float fr = 120 + 900 * (1 - s_nova_env) * (1 - s_nova_env);
                s_nova_ph += fr / AUD_SR; if (s_nova_ph >= 1) s_nova_ph -= 1;
                s_boom_lp += 0.05f * (nz - s_boom_lp);
                sfx += sinf(s_nova_ph * TAU_F) * s_nova_env * 0.5f + s_boom_lp * s_nova_env * 1.2f;
                s_nova_env *= 0.99972f;
            }
            if (s_hit_env > 0.001f) {
                s_hit_ph += 110.0f / AUD_SR; if (s_hit_ph >= 1) s_hit_ph -= 1;
                sfx += sinf(s_hit_ph * TAU_F) * s_hit_env * 0.8f;
                s_hit_env *= 0.99935f;
            }
            if (s_dash_env > 0.001f) {
                s_dash_lp += 0.30f * (nz - s_dash_lp);
                sfx += (nz - s_dash_lp) * s_dash_env * 0.30f;
                s_dash_env *= 0.9990f;
            }
            if (s_beep_left > 0) {
                s_beep_left--;
                s_beep_ph += s_beep_fr / AUD_SR; if (s_beep_ph >= 1) s_beep_ph -= 1;
                sfx += sinf(s_beep_ph * TAU_F) * 0.45f;
            }
            if (s_tick_env > 0.001f) {
                s_tick_ph += 2100.0f / AUD_SR; if (s_tick_ph >= 1) s_tick_ph -= 1;
                sfx += sinf(s_tick_ph * TAU_F) * s_tick_env * 0.18f;
                s_tick_env *= 0.9975f;
            }
        }
        duck_env *= 0.99985f;
        if (master_ramp < 1.0f) master_ramp += 1.0f / (0.12f * AUD_SR);
        float mix = music * (1.0f - 0.45f * duck_env) + sfx;
        out[i] = soft_clip(mix * 1.25f) * 0.92f * (aud_vol_pct / 100.0f)
               * (master_ramp > 1 ? 1 : master_ramp);
    }
}
// buzzer note queue (GPIO44 LEDC, updated from game loop; host = no-op)
typedef struct { int freq, ms; } buzz_note_t;
static buzz_note_t buzz_q[24];
static int buzz_head, buzz_tail, buzz_left_ms, buzz_cur_freq;
static void buzz(int freq, int ms) {
    if (!buzzer_on || aud_mode == 2) return;
    int nxt = (buzz_head + 1) % 24;
    if (nxt == buzz_tail) return;
    buzz_q[buzz_head].freq = freq; buzz_q[buzz_head].ms = ms;
    buzz_head = nxt;
}
static void buzz_seq(const int *freqs, const int *mss, int n) {
    for (int i = 0; i < n; i++) buzz(freqs[i], mss[i]);
}
#ifndef RINGFALL_HOST
static void buzzer_hw_set(int freq);
#else
static void buzzer_hw_set(int freq) { (void)freq; }
#endif
static void buzzer_update(int dt_ms) {
    if (buzz_left_ms > 0) { buzz_left_ms -= dt_ms; if (buzz_left_ms > 0) return; }
    if (buzz_tail != buzz_head) {
        buzz_cur_freq = buzz_q[buzz_tail].freq;
        buzz_left_ms = buzz_q[buzz_tail].ms;
        buzz_tail = (buzz_tail + 1) % 24;
        buzzer_hw_set(buzz_cur_freq);
    } else if (buzz_cur_freq != 0) {
        buzz_cur_freq = 0; buzzer_hw_set(0);
    }
}

// ---------- game ----------
enum { ST_TITLE, ST_COUNT, ST_PLAY, ST_OVER, ST_INITIALS, ST_UNLOCKS };
enum { EN_CHASER, EN_WEAVER, EN_DART, EN_TANK, EN_SPLIT, EN_SNIPER, EN_CARRIER };
enum { PU_SPREAD, PU_RAPID, PU_SHIELD, PU_BOMB, PU_REPAIR,
       PU_LASER, PU_MISSILE, PU_TESLA, PU_FLAK, PU_ORBITAL,
       PU_ARMOR, PU_WINGMAN, PU_MAGNET, PU_SLOWMO, PU_NOVA, PU_COUNT };
enum { GUN_BASE, GUN_LASER, GUN_MISSILE, GUN_TESLA, GUN_FLAK, GUN_ORBITAL, GUN_NOVA };
#define MAX_EN 64
#define MAX_BUL 128
#define MAX_EBUL 64
#define MAX_PART 512
#define MAX_PU 8
typedef struct { int alive, type, hp, hp_max, elite; float ang, rad, spd, spin, wob, flash, fire_t; } enemy_t;
typedef struct { int alive, kind, dmg; float x, y, vx, vy, life; } bullet_t;
typedef struct { int alive; float x, y, vx, vy, life, drag, size; int r, g, b; } part_t;
typedef struct { int alive, type; float ang, rad; } powerup_t;
typedef struct { float x, y, life; char txt[16]; int r, g, b; } float_txt_t;
static enemy_t enemies[MAX_EN];
static bullet_t bullets[MAX_BUL], ebullets[MAX_EBUL];
static part_t parts[MAX_PART];
static powerup_t powerups[MAX_PU];
static float_txt_t ftxt[10];
static int part_cursor, ftxt_cursor;

static int state = ST_TITLE;
static float state_t, game_t, timescale = 1.0f, slowmo_t;
static float ship_ang = -PI_F / 2, ship_target = -PI_F / 2, ship_vel;
static int last_dir = 1, lane_idx;
static float health = 100, shield_t, spread_t, rapid_t, invuln_t;
static float nova_wave_r = -1; // bomb shockwave ring
static int bombs = 3, armor_plates;
static int gun_type = GUN_BASE; static float gun_t;
static float wingman_t, magnet_t, slowmo_pu_t;
static int kills_since_drop;
typedef struct { float x0, y0, x1, y1, life; } arc_t;
static arc_t arcs[12]; static int arc_cursor;
// --- meta progression (NVS "ringfall": bank/unl/skin/lvl/lvbest*) ---
static int bank_points, unlock_mask, skin_id, unlocked_level = 1;
static int wave;
static int level_best[11];
static int sel_level = 1, endless_mode, run_banked, run_start_level = 1;
static int extra_life_used;
enum { UN_LASER, UN_MISSILE, UN_TESLA, UN_FLAK, UN_ORBITAL, UN_BOMB1,
       UN_BOMB2, UN_ARMOR, UN_WINGMAN, UN_MAGNET, UN_EXTRALIFE,
       UN_SKIN_GOLD, UN_SKIN_MAGENTA, UN_SKIN_ICE, UN_COUNT };
static const char *UN_NAMES[UN_COUNT] = {
    "LASER GUN POOL", "MISSILES POOL", "TESLA POOL", "FLAK POOL",
    "ORBITAL POOL", "+1 START BOMB", "+1 START BOMB II", "START ARMOR",
    "WINGMAN +10S", "MAGNET RADIUS+", "EXTRA LIFE", "SKIN GOLD",
    "SKIN MAGENTA", "SKIN ICE" };
static const int UN_COST[UN_COUNT] = {
    1500, 2500, 4000, 6000, 9000, 3000, 8000, 3500,
    4500, 2500, 12000, 2000, 5000, 10000 };
static int has_unlock(int u) { return (unlock_mask >> u) & 1; }
static int unlocks_owned(void) { int n = 0; for (int i = 0; i < UN_COUNT; i++) n += has_unlock(i); return n; }
static int next_unlock_cost(void) {
    int best = -1;
    for (int i = 0; i < UN_COUNT; i++)
        if (!has_unlock(i) && (best < 0 || UN_COST[i] < best)) best = UN_COST[i];
    return best;
}
static const char *LEVEL_NAMES[11] = { "", "FIRST LIGHT", "EMBER DRIFT",
    "CRIMSON DRIFT", "VERDANT SWARM", "SOLAR FLARE", "VOID BLOOM",
    "ION STORM", "OBSIDIAN RING", "EVENT HORIZON", "CORE OF CORES" };
static const int LEVEL_PAL[11][3] = { {34,26,62}, {34,26,62}, {62,30,20},
    {70,16,26}, {16,58,30}, {66,48,14}, {44,16,66}, {14,44,66},
    {30,30,38}, {58,20,58}, {76,34,18} };
static int cur_level(void) {
    int l = (wave - 1) / 5 + 1; if (l < 1) l = 1; if (l > 10) l = 10; return l;
}
static void save_meta(void);
static float fire_cd, shake_t, flash_t, banner_t;
static char banner[32];
static int score, hi_score, combo, combo_best;
static float combo_t;
static int spawn_left, spawn_total;
static float spawn_timer;
static int boss_active, boss_hp, boss_hp_max, boss_phase;
static int wave_mod, grazes, elites_killed, combo_milestone; // 0 none 1 surge 2 gravity 3 bounty
static float boss_ang, boss_fire_t, boss_spawn_t, boss_flash;
static float count_t; static int count_last;
static char initials[4] = "ACE"; static int init_pos;
static int attract; // title AI demo
static int settings_open;
static int bright_pct = 100;
static float osd_until; static char osd_text[32];

static int count_enemies(void) { int n = 0; for (int i = 0; i < MAX_EN; i++) n += enemies[i].alive; return n; }
static int count_bullets(void) { int n = 0; for (int i = 0; i < MAX_BUL; i++) n += bullets[i].alive; return n; }
static int count_parts(void) { int n = 0; for (int i = 0; i < MAX_PART; i++) n += parts[i].alive; return n; }
static void spawn_part(float x, float y, float vx, float vy, float life, float size, int r, int g, int b) {
    part_t *p = &parts[part_cursor]; part_cursor = (part_cursor + 1) % MAX_PART;
    p->alive = 1; p->x = x; p->y = y; p->vx = vx; p->vy = vy;
    p->life = life; p->drag = 2.2f; p->size = size; p->r = r; p->g = g; p->b = b;
}
static void explode(float x, float y, int n, int r, int g, int b, float spd) {
    if (qlevel == 1) n = n * 3 / 5;
    else if (qlevel >= 2) n = n / 3;
    for (int i = 0; i < n; i++) {
        float a = rndf() * TAU_F, s = spd * (0.25f + rndf());
        spawn_part(x, y, cosf(a) * s, sinf(a) * s, 0.35f + rndf() * 0.6f,
                   1.2f + rndf() * 2.2f, r, g, b);
    }
}
static void float_text(float x, float y, const char *txt, int r, int g, int b) {
    float_txt_t *f = &ftxt[ftxt_cursor]; ftxt_cursor = (ftxt_cursor + 1) % 10;
    f->x = x; f->y = y; f->life = 0.9f; f->r = r; f->g = g; f->b = b;
    snprintf(f->txt, sizeof(f->txt), "%s", txt);
}
static void show_banner(const char *txt) {
    snprintf(banner, sizeof(banner), "%.31s", txt); banner_t = 1.8f;
}
static void enemy_color(int type, int *r, int *g, int *b) {
    switch (type) {
        case EN_WEAVER: *r = 255; *g = 60; *b = 220; break;
        case EN_DART:   *r = 255; *g = 150; *b = 40; break;
        case EN_TANK:   *r = 255; *g = 50; *b = 50; break;
        case EN_SPLIT:  *r = 120; *g = 255; *b = 90; break;
        case EN_SNIPER: *r = 255; *g = 240; *b = 120; break;
        case EN_CARRIER:*r = 170; *g = 130; *b = 255; break;
        default:        *r = 60; *g = 220; *b = 255; break;
    }
}
static float enemy_radius(int type) {
    return type == EN_TANK ? 17 : type == EN_CARRIER ? 16 : type == EN_DART ? 8 : type == EN_SPLIT ? 13 : 11;
}
static void spawn_enemy(int type, float ang, float rad) {
    for (int i = 0; i < MAX_EN; i++) if (!enemies[i].alive) {
        enemy_t *e = &enemies[i];
        e->alive = 1; e->type = type; e->ang = ang; e->rad = rad; e->fire_t = 1.4f + rndf();
        e->elite = (!attract && wave >= 4 && rndf() < 0.07f) ? 1 : 0;
        e->spin = rndf() * TAU_F; e->wob = rndf() * TAU_F; e->flash = 0;
        float ws = 1.0f + wave * 0.045f;
        switch (type) {
            case EN_WEAVER: e->hp = 2; e->spd = 26 * ws; break;
            case EN_DART:   e->hp = 1; e->spd = 58 * ws; break;
            case EN_TANK:   e->hp = 9 + wave / 2; e->spd = 13 * ws; break;
            case EN_SPLIT:  e->hp = 3; e->spd = 22 * ws; break;
            case EN_SNIPER: e->hp = 3; e->spd = 24 * ws; break;
            case EN_CARRIER:e->hp = 12 + wave / 2; e->spd = 11 * ws; break;
            default:        e->hp = 1 + (wave > 6); e->spd = 32 * ws; break;
        }
        if (e->elite) { e->hp *= 3; e->spd *= 0.82f; }
        e->hp_max = e->hp;
        int r, g, b; enemy_color(type, &r, &g, &b);
        explode(CX + rad * cosf(ang), CY + rad * sinf(ang), e->elite ? 16 : 5, e->elite ? 255 : r, e->elite ? 215 : g, e->elite ? 80 : b, 40);
        return;
    }
}
static int pick_enemy_type(void) {
    // debuts: L1 chaser, L2 weaver, L3 dart, L4 tank, L5 splitter
    float u = rndf(); int lv = cur_level();
    if (lv >= 4 && u < 0.10f + lv * 0.008f) return EN_TANK;
    if (lv >= 3 && u < 0.26f) return EN_DART;
    if (lv >= 2 && u < 0.48f) return EN_WEAVER;
    if (lv >= 6 && u < 0.66f) return EN_SNIPER;
    if (lv >= 7 && u < 0.72f) return EN_CARRIER;
    if (lv >= 5 && u < 0.60f) return EN_SPLIT;
    return EN_CHASER;
}
static void start_wave(int w) {
    wave = w;
    int lv = cur_level();
    if (pal_r != LEVEL_PAL[lv][0] || pal_g != LEVEL_PAL[lv][1] || pal_b != LEVEL_PAL[lv][2]) {
        pal_r = LEVEL_PAL[lv][0]; pal_g = LEVEL_PAL[lv][1]; pal_b = LEVEL_PAL[lv][2];
        if (bg_fb) bg_prerender(); // bake level palette (wave transition only)
    }
    boss_active = (w % 5 == 0); boss_phase = 0;
    wave_mod = (!boss_active && w >= 3) ? (w % 4 == 3 ? 1 : w % 4 == 0 ? 2 : w % 4 == 1 ? 3 : 0) : 0;
    if (boss_active) {
        boss_hp_max = boss_hp = 55 + w * 9 + lv * 14 + (lv == 10 && !endless_mode ? 160 : 0);
        boss_ang = 0; boss_fire_t = 1.2f; boss_spawn_t = 2.0f; boss_flash = 0;
        spawn_left = 0;
        show_banner(lv == 10 && !endless_mode ? "MEGA CORE" : "CORE AWAKENS");
        ev_beep += 2;
        static const int bf[] = {392, 392, 587}, bm[] = {120, 120, 260};
        buzz_seq(bf, bm, 3);
    } else {
        spawn_total = spawn_left = (7 + w * 4) * (wave_mod == 1 ? 3 : 2) / 2;
        spawn_timer = 0.4f;
        char buf[40];
        if (w % 5 == 1 && !attract)
            snprintf(buf, sizeof(buf), "LEVEL %d %s", lv, LEVEL_NAMES[lv]);
        else if (wave_mod) snprintf(buf, sizeof(buf), "WAVE %d %s", w,
            wave_mod == 1 ? "SURGE" : wave_mod == 2 ? "GRAVITY" : "BOUNTY");
        else snprintf(buf, sizeof(buf), "WAVE %d", w);
        show_banner(buf);
    }
    aud_intensity = boss_active ? 2 : 1;
    printf("WAVE %d boss=%d spawn=%d\n", w, boss_active, spawn_left);
}
static void reset_run(void) {
    memset(enemies, 0, sizeof(enemies));
    memset(bullets, 0, sizeof(bullets));
    memset(ebullets, 0, sizeof(ebullets));
    memset(powerups, 0, sizeof(powerups));
    score = 0; combo = 0; combo_best = 0; combo_t = 0;
    health = 100; shield_t = spread_t = rapid_t = 0;
    nova_wave_r = -1; invuln_t = 1.0f;
    bombs = 3 + has_unlock(UN_BOMB1) + has_unlock(UN_BOMB2);
    if (bombs > 5) bombs = 5;
    armor_plates = has_unlock(UN_ARMOR) ? 1 : 0;
    gun_type = GUN_BASE; gun_t = 0; wingman_t = magnet_t = slowmo_pu_t = 0;
    kills_since_drop = 0; run_banked = 0; extra_life_used = 0; grazes = elites_killed = combo_milestone = 0;
    memset(arcs, 0, sizeof(arcs));
    ship_ang = ship_target = -PI_F / 2; ship_vel = 0;
    boss_active = 0;
}
static void drop_powerup(float ang, float rad) {
    kills_since_drop++;
    float chance = (wave_mod == 3 ? 0.30f : 0.16f) + (kills_since_drop > 14 ? (kills_since_drop - 14) * 0.06f : 0);
    if (rndf() > chance) return; // pity timer: guaranteed by ~28 kills dry
    // weighted pool; exotic guns only once unlocked (meta progression)
    static const struct { int type, w, unl; } pool[] = {
        {PU_SPREAD, 16, -1}, {PU_RAPID, 16, -1}, {PU_SHIELD, 12, -1},
        {PU_BOMB, 10, -1}, {PU_REPAIR, 10, -1}, {PU_ARMOR, 12, -1},
        {PU_WINGMAN, 7, -1}, {PU_MAGNET, 7, -1}, {PU_SLOWMO, 6, -1}, {PU_NOVA, 8, -1},
        {PU_LASER, 11, UN_LASER}, {PU_MISSILE, 11, UN_MISSILE},
        {PU_TESLA, 10, UN_TESLA}, {PU_FLAK, 10, UN_FLAK},
        {PU_ORBITAL, 9, UN_ORBITAL} };
    int total = 0;
    for (unsigned i = 0; i < sizeof(pool) / sizeof(pool[0]); i++)
        if (pool[i].unl < 0 || has_unlock(pool[i].unl)) total += pool[i].w;
    int roll = (int)(rndf() * total), type = PU_SPREAD;
    for (unsigned i = 0; i < sizeof(pool) / sizeof(pool[0]); i++) {
        if (pool[i].unl >= 0 && !has_unlock(pool[i].unl)) continue;
        if (roll < pool[i].w) { type = pool[i].type; break; }
        roll -= pool[i].w;
    }
    for (int i = 0; i < MAX_PU; i++) if (!powerups[i].alive) {
        powerups[i].alive = 1; powerups[i].type = type;
        powerups[i].ang = ang; powerups[i].rad = rad;
        kills_since_drop = 0;
        return;
    }
}
static void kill_enemy(enemy_t *e, int by_nova) {
    float x = CX + e->rad * cosf(e->ang), y = CY + e->rad * sinf(e->ang);
    int r, g, b; enemy_color(e->type, &r, &g, &b);
    explode(x, y, e->type == EN_TANK ? 42 : 20, r, g, b, 130);
    explode(x, y, 8, 255, 255, 255, 70);
    e->alive = 0;
    if (!attract) {
        combo++; combo_t = 3.0f;
        if (combo > combo_best) combo_best = combo;
        int mult = 1 + combo / 8; if (mult > 8) mult = 8;
        int base = e->type == EN_CARRIER ? 400 : e->type == EN_TANK ? 250 :
                   e->type == EN_SNIPER ? 200 : e->type == EN_DART ? 150 : 100;
        if (e->elite) { base *= 4; elites_killed++; kills_since_drop = 99; float_text(x, y - 28, "ELITE!", 255, 215, 80); }
        if (e->type == EN_CARRIER) kills_since_drop = 99; // guaranteed drop roll
        if (combo >= (combo_milestone + 1) * 50) {
            combo_milestone++;
            if (combo_milestone % 2) { bombs = bombs < 5 ? bombs + 1 : 5; show_banner("COMBO +BOMB"); }
            else { health = clampf(health + 20, 0, 100); show_banner("COMBO REPAIR"); }
            buzz_seq((const int[]){784, 1047, 1319}, (const int[]){70, 70, 160}, 3);
        }
        int pts = (int)(base * mult * (1.0f + (cur_level() - 1) * 0.15f));
        score += pts;
        char buf[16]; snprintf(buf, sizeof(buf), "+%d", pts);
        float_text(x, y - 14, buf, 255, 240, 160);
        drop_powerup(e->ang, e->rad);
    }
    if (e->type == EN_SPLIT && !by_nova) {
        spawn_enemy(EN_DART, e->ang - 0.16f, e->rad);
        spawn_enemy(EN_DART, e->ang + 0.16f, e->rad);
    }
    ev_boom++;
    buzz(180 + (combo < 24 ? combo * 18 : 432), 45); // kill pitch ladder
}
static void damage_player(float amt, const char *why) {
    if (attract || invuln_t > 0) return;
    if (shield_t > 0) {
        shield_t = 0; invuln_t = 0.8f;
        show_banner("SHIELD DOWN");
        ev_hit++; buzz(660, 90);
        printf("SHIELD BLOCK %s\n", why);
        return;
    }
    if (armor_plates > 0) {
        armor_plates--; invuln_t = 0.8f;
        show_banner("ARMOR HIT");
        ev_hit++; buzz(880, 80);
        printf("ARMOR BLOCK %s plates=%d\n", why, armor_plates);
        return;
    }
    health -= amt;
    combo = 0; combo_t = 0;
    flash_t = 0.35f; shake_t = 0.45f; invuln_t = 0.7f;
    ev_hit++;
    static const int hf[] = {220, 147}, hm[] = {90, 160};
    buzz_seq(hf, hm, 2);
    printf("HIT %s dmg=%.0f health=%.0f\n", why, amt, health);
    if (health <= 0 && has_unlock(UN_EXTRALIFE) && !extra_life_used) {
        extra_life_used = 1; health = 50; invuln_t = 2.0f; bombs = bombs < 5 ? bombs + 1 : 5;
        show_banner("EXTRA LIFE!");
        ev_power++; buzz_seq((const int[]){523, 784, 1047}, (const int[]){90, 90, 200}, 3);
        printf("EXTRA LIFE used\n");
        return;
    }
    if (health <= 0) {
        health = 0;
        if (!run_banked) { // points ALWAYS bank, even on death
            run_banked = 1; bank_points += score;
            int lv = cur_level();
            if (score > level_best[lv]) level_best[lv] = score;
            save_meta();
            printf("BANK +%d total=%d level=%d\n", score, bank_points, lv);
        }
        slowmo_t = 1.3f; timescale = 0.22f;
        float sx = CX + RING_R * cosf(ship_ang), sy = CY + RING_R * sinf(ship_ang);
        explode(sx, sy, 90, 120, 230, 255, 190);
        explode(sx, sy, 40, 255, 190, 80, 130);
        ev_boom++; ev_nova++;
        static const int df[] = {587, 440, 330, 196}, dm[] = {140, 140, 180, 380};
        buzz_seq(df, dm, 4);
        state = ST_OVER; state_t = 0;
        aud_intensity = 3;
        printf("GAMEOVER score=%d wave=%d combo_best=%d hi=%d\n", score, wave, combo_best, hi_score);
    }
}
static void spawn_bullet(float x, float y, float a, float spd, int kind, int dmg, float life) {
    for (int i = 0; i < MAX_BUL; i++) if (!bullets[i].alive) {
        bullets[i].alive = 1; bullets[i].kind = kind; bullets[i].dmg = dmg;
        bullets[i].x = x; bullets[i].y = y;
        bullets[i].vx = cosf(a) * spd; bullets[i].vy = sinf(a) * spd;
        bullets[i].life = life;
        return;
    }
}
static void fire_from(float ang, int full_gun) {
    float sx = CX + (RING_R - 14) * cosf(ang);
    float sy = CY + (RING_R - 14) * sinf(ang);
    float base_a = ang + PI_F;
    int n = spread_t > 0 ? 3 : 1;
    int g = full_gun ? gun_type : GUN_BASE;
    for (int k = 0; k < n; k++) {
        float a = base_a + (k - (n - 1) / 2.0f) * 0.085f;
        switch (g) {
            case GUN_LASER: spawn_bullet(sx, sy, a, 780, 1, 2, 0.55f); break;
            case GUN_MISSILE: spawn_bullet(sx, sy, a + (k ? 0.3f : -0.3f), 300, 2, 3, 1.7f); break;
            case GUN_TESLA: spawn_bullet(sx, sy, a, 430, 3, 2, 0.8f); break;
            case GUN_FLAK: spawn_bullet(sx, sy, a, 440, 4, 2, 0.42f); break;
            case GUN_NOVA: for (int q = -2; q <= 2; q++) {
                spawn_bullet(sx, sy, a + q * 0.16f, 500, 4, 2, 0.38f); } break;
            default: spawn_bullet(sx, sy, a, 540, 0, 1, 0.85f); break;
        }
    }
    if (g == GUN_ORBITAL) { // two drones flanking, firing inward parallel
        for (int d = -1; d <= 1; d += 2) {
            float da = ang + d * 0.55f;
            spawn_bullet(CX + (RING_R - 20) * cosf(da), CY + (RING_R - 20) * sinf(da),
                         base_a, 560, 0, 1, 0.8f);
        }
    }
    spawn_part(sx, sy, -cosf(ang) * 30, -sinf(ang) * 30, 0.12f, 3.2f, 180, 240, 255);
}
static void fire_bullets(void) {
    fire_from(ship_ang, 1);
    if (wingman_t > 0) fire_from(ship_ang + PI_F, 0); // double ship mirrors
    ev_zap++;
    buzz(1568, 22);
}
static void do_bomb(void) {
    if (attract || state != ST_PLAY) return;
    if (bombs <= 0) {
        show_banner("NO BOMBS");
        buzz_seq((const int[]){196, 147}, (const int[]){80, 140}, 2);
        printf("BOMB denied\n");
        return;
    }
    bombs--;
    nova_wave_r = 6;
    int killed = 0;
    for (int i = 0; i < MAX_EN; i++)
        if (enemies[i].alive) { kill_enemy(&enemies[i], 1); killed++; }
    memset(ebullets, 0, sizeof(ebullets));
    if (boss_active) { boss_hp -= 30; boss_flash = 0.35f; } // heavy, not instant
    invuln_t = invuln_t > 1.2f ? invuln_t : 1.2f;
    shake_t = 0.65f; flash_t = 0.3f;
    ev_nova++;
    buzz_seq((const int[]){131, 262, 523, 1047}, (const int[]){90, 80, 90, 220}, 4);
    show_banner("BOMB!");
    printf("BOMB fired killed=%d left=%d score=%d\n", killed, bombs, score);
}
static void apply_powerup(int type, float x, float y) {
    const char *name = "";
    switch (type) {
        case PU_SPREAD: spread_t = 12; name = "SPREAD"; break;
        case PU_RAPID: rapid_t = 12; name = "RAPID"; break;
        case PU_SHIELD: shield_t = 20; name = "SHIELD"; break;
        case PU_BOMB: bombs = bombs < 5 ? bombs + 1 : 5; name = "+1 BOMB"; break;
        case PU_LASER: gun_type = GUN_LASER; gun_t = 14; name = "LASER"; break;
        case PU_MISSILE: gun_type = GUN_MISSILE; gun_t = 14; name = "MISSILES"; break;
        case PU_TESLA: gun_type = GUN_TESLA; gun_t = 14; name = "TESLA"; break;
        case PU_FLAK: gun_type = GUN_FLAK; gun_t = 14; name = "FLAK"; break;
        case PU_ORBITAL: gun_type = GUN_ORBITAL; gun_t = 14; name = "ORBITAL"; break;
        case PU_ARMOR: armor_plates = armor_plates < 3 ? armor_plates + 1 : 3; name = "ARMOR +1"; break;
        case PU_WINGMAN: wingman_t = has_unlock(UN_WINGMAN) ? 30 : 20; name = "DOUBLE SHIP"; break;
        case PU_MAGNET: magnet_t = 15; name = "MAGNET"; break;
        case PU_SLOWMO: slowmo_pu_t = 5; name = "TIME DILATION"; break;
        case PU_NOVA: gun_type = GUN_NOVA; gun_t = 14; name = "NOVA BURST"; break;
        default: health = clampf(health + 25, 0, 100); name = "REPAIR +25"; break;
    }
    show_banner(name);
    float_text(x, y - 16, name, 140, 255, 190);
    ev_power++;
    buzz_seq((const int[]){880, 1175, 1568}, (const int[]){60, 60, 120}, 3);
    printf("POWERUP %s\n", name);
}

// ---------- update ----------
static int in_fire; // auto-fire in play/attract
static void game_update(float dt) {
    game_t += dt;
    if (banner_t > 0) banner_t -= dt;
    if (shake_t > 0) shake_t -= dt;
    if (flash_t > 0) flash_t -= dt;
    if (combo_t > 0) { combo_t -= dt; if (combo_t <= 0) combo = 0; }
    if (shield_t > 0) shield_t -= dt;
    if (spread_t > 0) spread_t -= dt;
    if (rapid_t > 0) rapid_t -= dt;
    if (gun_t > 0) { gun_t -= dt; if (gun_t <= 0) gun_type = GUN_BASE; }
    if (wingman_t > 0) wingman_t -= dt;
    if (magnet_t > 0) magnet_t -= dt;
    if (slowmo_pu_t > 0) slowmo_pu_t -= dt;
    for (int i = 0; i < 12; i++) if (arcs[i].life > 0) arcs[i].life -= dt;
    float edt = dt * (slowmo_pu_t > 0 && !attract ? 0.55f : 1.0f); // enemy dt
    if (invuln_t > 0) invuln_t -= dt;
    if (boss_flash > 0) boss_flash -= dt;
    if (nova_wave_r >= 0) { nova_wave_r += dt * 420; if (nova_wave_r > 240) nova_wave_r = -1; }

    // ship follow: first-order, tau=26ms. Detent applied this frame moves
    // ship ~47% of the step immediately (old spring k=90 lagged ~150ms).
    float diff = ang_diff(ship_target, ship_ang);
    float alpha = 1.0f - expf(-dt * 38.0f);
    float step = diff * alpha;
    ship_ang = ang_wrap(ship_ang + step);
    float inst_vel = dt > 0 ? step / dt : 0;
    ship_vel += (inst_vel - ship_vel) * 0.45f;
    int lane = (int)floorf((ship_ang + PI_F) / (TAU_F / 24.0f));
    if (lane != lane_idx) { lane_idx = lane; /* haptic tick in platform layer via flag */ }
    // engine trail
    float sx = CX + RING_R * cosf(ship_ang), sy = CY + RING_R * sinf(ship_ang);
    if (state == ST_PLAY || state == ST_TITLE) {
        float ta = ship_ang - ship_vel * 0.02f;
        spawn_part(CX + (RING_R + 9) * cosf(ta), CY + (RING_R + 9) * sinf(ta),
                   cosf(ship_ang) * 26 + (rndf() - 0.5f) * 22,
                   sinf(ship_ang) * 26 + (rndf() - 0.5f) * 22,
                   0.30f, 2.4f, 70, 190, 255);
    }
    (void)sx; (void)sy;

    if (attract) { // AI demo: chase nearest enemy, auto-fire
        float best = 1e9f, ba = ship_target;
        for (int i = 0; i < MAX_EN; i++) if (enemies[i].alive) {
            float d = fabsf(ang_diff(enemies[i].ang, ship_ang)) - enemies[i].rad * 0.002f;
            if (d < best) { best = d; ba = enemies[i].ang; }
        }
        ship_target = ba;
        in_fire = 1;
        if (count_enemies() == 0 && spawn_left == 0) start_wave(1 + (int)(game_t / 25) % 4);
    }

    // spawning
    if ((state == ST_PLAY || attract) && spawn_left > 0) {
        spawn_timer -= edt;
        if (spawn_timer <= 0) {
            spawn_timer = clampf(1.05f - wave * 0.07f, 0.34f, 1.05f);
            int batch = wave >= 6 && rndf() < 0.4f ? 2 : 1;
            for (int i = 0; i < batch && spawn_left > 0; i++, spawn_left--)
                spawn_enemy(pick_enemy_type(), rndf() * TAU_F, CORE_R + 6);
        }
    }
    // boss behavior
    if (boss_active && (state == ST_PLAY || attract)) {
        if (!boss_phase && boss_hp_max && boss_hp < boss_hp_max * 35 / 100) {
            boss_phase = 1; show_banner("CORE ENRAGED!"); shake_t = 0.5f; flash_t = 0.3f;
            buzz_seq((const int[]){196, 196, 392}, (const int[]){100, 100, 240}, 3);
            printf("BOSS ENRAGE hp=%d/%d\n", boss_hp, boss_hp_max);
        }
        boss_ang += edt * (0.35f + wave * 0.02f) * (boss_phase ? 1.7f : 1.0f);
        boss_fire_t -= edt;
        if (boss_fire_t <= 0) {
            boss_fire_t = clampf(1.7f - wave * 0.06f, 0.85f, 1.7f) * (boss_phase ? 0.62f : 1.0f);
            int n = 5 + wave / 3 + (boss_phase ? 4 : 0); if (n > 14) n = 14;
            for (int k = 0; k < n; k++) {
                float a = boss_ang + k * TAU_F / n;
                for (int i = 0; i < MAX_EBUL; i++) if (!ebullets[i].alive) {
                    ebullets[i].alive = 1;
                    ebullets[i].x = CX + 46 * cosf(a); ebullets[i].y = CY + 46 * sinf(a);
                    ebullets[i].vx = cosf(a) * 92; ebullets[i].vy = sinf(a) * 92;
                    ebullets[i].life = 2.2f;
                    break;
                }
            }
            ev_zap++;
        }
        boss_spawn_t -= edt;
        if (boss_spawn_t <= 0 && count_enemies() < 10) {
            boss_spawn_t = 3.2f;
            spawn_enemy(pick_enemy_type(), rndf() * TAU_F, CORE_R + 8);
            spawn_enemy(pick_enemy_type(), rndf() * TAU_F, CORE_R + 8);
        }
        if (boss_hp <= 0 && boss_active) {
            boss_active = 0;
            explode(CX, CY, 130, 255, 170, 70, 230);
            explode(CX, CY, 60, 255, 255, 255, 150);
            shake_t = 0.8f; flash_t = 0.4f; ev_boom++; ev_nova++;
            if (!attract) {
                int lv = cur_level();
                int bonus = 1000 * lv;
                score += bonus;
                bombs = bombs < 5 ? bombs + 1 : 5;
                health = clampf(health + 20, 0, 100);
                if (lv >= unlocked_level && lv < 10) unlocked_level = lv + 1;
                if (score > level_best[lv]) level_best[lv] = score;
                save_meta();
                char buf[40];
                if (lv == 10 && !endless_mode)
                    snprintf(buf, sizeof(buf), "VICTORY! ENDLESS OPEN");
                else
                    snprintf(buf, sizeof(buf), "LEVEL %d CLEAR +%d", lv, bonus);
                show_banner(buf);
                printf("LEVEL CLEAR lv=%d bonus=%d unlocked=%d score=%d\n",
                       lv, bonus, unlocked_level, score);
                start_wave(wave + 1);
            }
        }
    }
    // wave clear
    if (state == ST_PLAY && !attract && !boss_active && spawn_left == 0 && count_enemies() == 0) {
        int bonus = 200 + wave * 50;
        score += bonus;
        char buf[32]; snprintf(buf, sizeof(buf), "WAVE CLEAR +%d", bonus);
        show_banner(buf);
        ev_power++;
        start_wave(wave + 1);
    }

    // AUTO-FIRE: always on in play + attract; tap = bomb (handle_input)
    if (state == ST_PLAY || attract) {
        fire_cd -= dt;
        if (fire_cd <= 0) {
            float base = gun_type == GUN_MISSILE ? 0.42f :
                         gun_type == GUN_TESLA ? 0.34f :
                         gun_type == GUN_NOVA ? 0.46f : gun_type == GUN_FLAK ? 0.30f :
                         gun_type == GUN_LASER ? 0.20f : 0.16f;
            fire_cd = rapid_t > 0 ? base * 0.55f : base;
            fire_bullets();
        }
    }

    // enemies
    for (int i = 0; i < MAX_EN; i++) {
        enemy_t *e = &enemies[i];
        if (!e->alive) continue;
        e->spin += dt * 2.4f; e->wob += dt * 3.1f;
        if (e->flash > 0) e->flash -= dt;
        if (e->type == EN_SNIPER && e->rad > 92 && e->rad < 118) {
            e->fire_t -= edt; // holds station, telegraphs, fires aimed orb
            if (e->fire_t <= 0 && state == ST_PLAY && !attract) {
                e->fire_t = 2.4f;
                float ex = CX + e->rad * cosf(e->ang), ey = CY + e->rad * sinf(e->ang);
                float txp = CX + RING_R * cosf(ship_ang), typ = CY + RING_R * sinf(ship_ang);
                float aa = atan2f(typ - ey, txp - ex);
                for (int i2 = 0; i2 < MAX_EBUL; i2++) if (!ebullets[i2].alive) {
                    ebullets[i2].alive = 1; ebullets[i2].x = ex; ebullets[i2].y = ey;
                    ebullets[i2].vx = cosf(aa) * 118; ebullets[i2].vy = sinf(aa) * 118;
                    ebullets[i2].life = 2.0f; break;
                }
                buzz(1760, 35);
            }
        }
        if (e->type == EN_CARRIER) {
            e->fire_t -= edt;
            if (e->fire_t <= 0 && count_enemies() < 40) {
                e->fire_t = 3.4f;
                spawn_enemy(EN_DART, e->ang - 0.12f, e->rad);
                spawn_enemy(EN_DART, e->ang + 0.12f, e->rad);
            }
        }
        float spiral = e->type == EN_WEAVER ? sinf(e->wob) * 0.55f : 0.18f;
        e->ang = ang_wrap(e->ang + spiral * edt * (e->type == EN_DART ? 0.4f : 1.0f));
        // mild homing toward ship lane late in flight
        if (e->rad > 95 && e->type != EN_TANK)
            e->ang = ang_wrap(e->ang + ang_diff(ship_ang, e->ang) * edt * 0.22f);
        float spd_mul = (e->type == EN_SNIPER && e->rad > 92 && e->rad < 118) ? 0.18f :
                        wave_mod == 2 ? 1.28f : 1.0f; // gravity wave pulls faster
        e->rad += e->spd * spd_mul * edt;
        if (e->rad >= RING_R - 4) {
            float x = CX + e->rad * cosf(e->ang), y = CY + e->rad * sinf(e->ang);
            int r, g, b; enemy_color(e->type, &r, &g, &b);
            explode(x, y, 26, r, g, b, 150);
            e->alive = 0;
            float da = fabsf(ang_diff(e->ang, ship_ang));
            if (state == ST_PLAY && !attract) {
                if (da < 0.14f) damage_player(e->type == EN_TANK ? 22 : 15, "ram");
                else if (da < 0.30f) { // graze: near breach, no damage, bonus
                    grazes++; score += 75; combo_t = 3.0f;
                    float_text(x, y - 16, "GRAZE +75", 160, 255, 230); buzz(2349, 30);
                } else damage_player(7, "breach");
            }
            ev_boom++;
        }
    }
    // enemy screen pos once per frame (was cosf/sinf per bullet x enemy)
    static float en_x[MAX_EN], en_y[MAX_EN];
    for (int j = 0; j < MAX_EN; j++) if (enemies[j].alive) {
        en_x[j] = CX + enemies[j].rad * cosf(enemies[j].ang);
        en_y[j] = CY + enemies[j].rad * sinf(enemies[j].ang);
    }
    // bullets
    for (int i = 0; i < MAX_BUL; i++) {
        bullet_t *bl = &bullets[i];
        if (!bl->alive) continue;
        bl->life -= dt;
        if (bl->kind == 2) { // missile homing toward nearest enemy / core
            float tx2 = CX, ty2 = CY, bd = 1e9f;
            for (int j = 0; j < MAX_EN; j++) if (enemies[j].alive) {
                float ddx = en_x[j] - bl->x, ddy = en_y[j] - bl->y;
                float d = ddx * ddx + ddy * ddy;
                if (d < bd) { bd = d; tx2 = en_x[j]; ty2 = en_y[j]; }
            }
            float want = atan2f(ty2 - bl->y, tx2 - bl->x);
            float cur = atan2f(bl->vy, bl->vx);
            float na = cur + clampf(ang_diff(want, cur), -3.2f * dt, 3.2f * dt);
            float spd = sqrtf(bl->vx * bl->vx + bl->vy * bl->vy) + 260 * dt;
            if (spd > 520) spd = 520;
            bl->vx = cosf(na) * spd; bl->vy = sinf(na) * spd;
            spawn_part(bl->x, bl->y, -bl->vx * 0.1f, -bl->vy * 0.1f, 0.25f, 2.2f, 255, 170, 80);
        }
        bl->x += bl->vx * dt; bl->y += bl->vy * dt;
        float dx = bl->x - CX, dy = bl->y - CY;
        float rad = sqrtf(dx * dx + dy * dy);
        if (bl->life <= 0 || rad < 8) {
            if (bl->kind == 4 && bl->life <= 0) { // flak airburst AoE
                explode(bl->x, bl->y, 22, 255, 200, 90, 150);
                for (int j = 0; j < MAX_EN; j++) if (enemies[j].alive) {
                    float ddx = en_x[j] - bl->x, ddy = en_y[j] - bl->y;
                    if (ddx * ddx + ddy * ddy < 48 * 48) {
                        enemies[j].hp -= 2; enemies[j].flash = 0.12f;
                        if (enemies[j].hp <= 0) kill_enemy(&enemies[j], 0);
                    }
                }
                if (boss_active && rad < 90) { boss_hp -= 2; boss_flash = 0.15f; }
                buzz(392, 50);
            }
            bl->alive = 0; continue;
        }
        // boss weak points: 4 nodes on rotating core rim
        if (boss_active && rad < 58) {
            float ba = atan2f(dy, dx);
            int hit_node = 0;
            for (int k = 0; k < 4; k++) {
                float na = boss_ang + k * PI_F / 2;
                if (fabsf(ang_diff(ba, na)) < 0.30f && rad > 30) hit_node = 1;
            }
            if (hit_node) {
                if (bl->kind != 1) bl->alive = 0; // laser pierces
                if (!attract) boss_hp -= bl->dmg;
                boss_flash = 0.15f;
                explode(bl->x, bl->y, 7, 255, 200, 90, 110);
                if (!attract) { score += 25; combo_t = 3.0f; }
                buzz(1319, 25);
                continue;
            }
            if (rad < 34) { bl->alive = 0; explode(bl->x, bl->y, 3, 160, 160, 200, 60); continue; }
        }
        for (int j = 0; j < MAX_EN; j++) {
            enemy_t *e = &enemies[j];
            if (!e->alive) continue;
            float ddx = bl->x - en_x[j], ddy = bl->y - en_y[j];
            float rr = enemy_radius(e->type) + 4;
            if (ddx * ddx + ddy * ddy < rr * rr) {
                if (bl->kind == 1 && e->flash > 0) continue; // laser pierce gate
                if (bl->kind != 1) bl->alive = 0;
                e->hp -= bl->dmg; e->flash = 0.12f;
                explode(bl->x, bl->y, 5, 255, 255, 220, 90);
                float hx = en_x[j], hy = en_y[j];
                int died = e->hp <= 0;
                if (died) kill_enemy(e, 0);
                if (bl->kind == 2) { // missile splash
                    explode(hx, hy, 24, 255, 170, 80, 170);
                    for (int m = 0; m < MAX_EN; m++) if (enemies[m].alive) {
                        float mx = en_x[m] - hx, my = en_y[m] - hy;
                        if (mx * mx + my * my < 42 * 42) {
                            enemies[m].hp -= 2; enemies[m].flash = 0.12f;
                            if (enemies[m].hp <= 0) kill_enemy(&enemies[m], 0);
                        }
                    }
                    buzz(294, 60);
                }
                if (bl->kind == 3) { // tesla chain to 3 nearest within 75px
                    int chained = 0;
                    for (int m = 0; m < MAX_EN && chained < 3; m++) if (enemies[m].alive) {
                        float mx = en_x[m] - hx, my = en_y[m] - hy;
                        float d2 = mx * mx + my * my;
                        if (d2 > 20 && d2 < 75 * 75) {
                            arcs[arc_cursor] = (arc_t){hx, hy, en_x[m], en_y[m], 0.14f};
                            arc_cursor = (arc_cursor + 1) % 12;
                            enemies[m].hp -= 2; enemies[m].flash = 0.12f;
                            if (enemies[m].hp <= 0) kill_enemy(&enemies[m], 0);
                            chained++;
                        }
                    }
                    buzz(2093, 40);
                }
                break;
            }
        }
    }
    // enemy orbs
    for (int i = 0; i < MAX_EBUL; i++) {
        bullet_t *bl = &ebullets[i];
        if (!bl->alive) continue;
        bl->life -= edt;
        bl->x += bl->vx * edt; bl->y += bl->vy * edt;
        float dx = bl->x - CX, dy = bl->y - CY;
        float rad = sqrtf(dx * dx + dy * dy);
        if (bl->life <= 0 || rad > RING_R + 16) { bl->alive = 0; continue; }
        if (state == ST_PLAY && !attract && rad > RING_R - 13) {
            float ba = atan2f(dy, dx);
            if (fabsf(ang_diff(ba, ship_ang)) < 0.10f) {
                bl->alive = 0;
                damage_player(12, "orb");
            }
        }
    }
    // powerups drift outward, collect at ring
    for (int i = 0; i < MAX_PU; i++) {
        powerup_t *p = &powerups[i];
        if (!p->alive) continue;
        p->rad += dt * 30;
        if (magnet_t > 0 && state == ST_PLAY && !attract && p->rad > 80) {
            float pull = has_unlock(UN_MAGNET) ? 1.6f : 1.0f;
            p->ang = ang_wrap(p->ang + ang_diff(ship_ang, p->ang) * dt * pull);
        }
        if (p->rad >= RING_R - 2) {
            p->alive = 0;
            if (state == ST_PLAY && !attract &&
                fabsf(ang_diff(p->ang, ship_ang)) < (magnet_t > 0 ? 0.30f : 0.17f)) {
                apply_powerup(p->type, CX + RING_R * cosf(p->ang), CY + RING_R * sinf(p->ang));
            }
        }
    }
    // particles + floaters (drag factor once, was expf per particle)
    float part_drag = expf(-2.2f * dt);
    for (int i = 0; i < MAX_PART; i++) {
        part_t *p = &parts[i];
        if (!p->alive) continue;
        p->life -= dt;
        if (p->life <= 0) { p->alive = 0; continue; }
        float dr = part_drag;
        p->vx *= dr; p->vy *= dr;
        p->x += p->vx * dt; p->y += p->vy * dt;
    }
    for (int i = 0; i < 10; i++) if (ftxt[i].life > 0) {
        ftxt[i].life -= dt; ftxt[i].y -= dt * 26;
    }
    for (int i = 0; i < 90; i++) stars[i].ang += dt * 0.012f;
}

// ---------- render ----------
static void draw_ship_at(float ang, float t, int wing) {
    float sx = CX + RING_R * cosf(ang), sy = CY + RING_R * sinf(ang);
    float a = ang + PI_F; // nose toward center
    float ca = cosf(a), sa = sinf(a), pa = a + PI_F / 2, cp = cosf(pa), sp = sinf(pa);
    float lean = clampf(ship_vel * 2.2f, -7, 7);
    // local: nose, right wing, tail notch, left wing (x fwd, y side)
    static const float lx[4] = {17, -11, -6, -11};
    static const float ly[4] = {0, 13, 0, -13};
    float xs[4], ys[4];
    for (int i = 0; i < 4; i++) {
        xs[i] = sx + lx[i] * ca + (ly[i] + lean * (i == 0 ? 0.2f : 1.0f)) * cp;
        ys[i] = sy + lx[i] * sa + (ly[i] + lean * (i == 0 ? 0.2f : 1.0f)) * sp;
    }
    int blink = invuln_t > 0 && state == ST_PLAY && ((int)(t * 14) & 1);
    if (!blink) {
        static const int SKIN[4][3] = {{90,220,255},{255,200,60},{255,80,220},{190,250,255}};
        int sk = wing ? 0 : (skin_id & 3);
        poly_fill(xs, ys, 4, C(SKIN[sk][0]/5, SKIN[sk][1]/5, SKIN[sk][2]/5));
        float tx[3] = {xs[0], xs[1], sx}, ty[3] = {ys[0], ys[1], sy};
        poly_fill(tx, ty, 3, C(SKIN[sk][0]/2, SKIN[sk][1]/2, SKIN[sk][2]/2));
        poly_glow(xs, ys, 4, SKIN[sk][0], SKIN[sk][1], SKIN[sk][2], 0.95f);
        disc(sx + ca * 3, sy + sa * 3, 4.5f, C(200, 250, 255));
        disc(sx + ca * 4 - 1, sy + sa * 4 - 1, 1.8f, C(255, 255, 255));
    }
    if (!wing && shield_t > 0) ring_glow(sx, sy, 24 + sinf(t * 6) * 2, 4, 90, 255, 170, 0.55f);
    if (!wing) for (int i = 0; i < armor_plates; i++) // ablative plate segments
        arc_glow(sx, sy, 27, a + i * 2.1f, a + i * 2.1f + 1.5f, 255, 180, 90, 0.9f);
}
static void draw_ship(float t) {
    draw_ship_at(ship_ang, t, 0);
    if (wingman_t > 0) draw_ship_at(ship_ang + PI_F, t, 1); // double ship
    if (gun_type == GUN_ORBITAL) for (int d = -1; d <= 1; d += 2) {
        float da = ship_ang + d * 0.55f;
        float dx = CX + (RING_R - 20) * cosf(da), dy = CY + (RING_R - 20) * sinf(da);
        ring_glow(dx, dy, 7, 3, 160, 255, 220, 0.9f);
        disc(dx, dy, 3.5f, C(220, 255, 240));
    }
}
static void draw_enemy(enemy_t *e, float t) {
    float x = CX + e->rad * cosf(e->ang), y = CY + e->rad * sinf(e->ang);
    int r, g, b; enemy_color(e->type, &r, &g, &b);
    if (e->flash > 0) { r = 255; g = 255; b = 255; }
    float rad = enemy_radius(e->type);
    int sides = e->type == EN_TANK || e->type == EN_CARRIER ? 6 : e->type == EN_WEAVER || e->type == EN_SNIPER ? 5 : e->type == EN_DART ? 3 : 4;
    float xs[6], ys[6];
    float rot = e->spin + (e->type == EN_DART ? e->ang : 0);
    for (int i = 0; i < sides; i++) {
        float a = rot + i * TAU_F / sides;
        float rr = rad * (e->type == EN_DART && i == 0 ? 1.45f : 1.0f);
        xs[i] = x + rr * cosf(a); ys[i] = y + rr * sinf(a);
    }
    poly_fill(xs, ys, sides, C(r / 5, g / 5, b / 5));
    // inner shaded core
    float ix[6], iy[6];
    for (int i = 0; i < sides; i++) { ix[i] = x + (xs[i] - x) * 0.52f; iy[i] = y + (ys[i] - y) * 0.52f; }
    poly_fill(ix, iy, sides, C(r / 2, g / 2, b / 2));
    poly_glow(xs, ys, sides, r, g, b, 0.95f);
    disc(x, y, 2.6f, C(255, 255, 255));
    if (e->elite) ring_glow(x, y, rad + 5 + sinf(t * 8) * 1.5f, 3, 255, 215, 80, 0.95f);
    if (e->hp_max > 3) { // hp pips for heavies/elites
        float f = clampf((float)e->hp / e->hp_max, 0, 1);
        rect((int)x - 12, (int)y - (int)rad - 8, 24, 3, C(70, 30, 30));
        rect((int)x - 12, (int)y - (int)rad - 8, (int)(24 * f), 3, C(255, 190, 80));
    }
    if (e->type == EN_SNIPER && e->fire_t < 0.45f) // aim telegraph
        glow_line(x, y, CX + RING_R * cosf(ship_ang), CY + RING_R * sinf(ship_ang), 255, 240, 120, 0.35f);
    (void)t;
}
static void draw_core(float t) {
    float pulse = 1.0f + sinf(t * 3.2f) * 0.06f;
    float cr = (boss_active ? 46 : CORE_R) * pulse;
    // layered gradient core
    for (int i = 5; i >= 0; i--) {
        float rr = cr * (0.35f + i * 0.14f);
        int heat = boss_flash > 0 ? 255 : 150 + i * 16;
        disc(CX, CY, rr, C(heat - i * 18, 40 + i * 8, 90 + i * 22));
    }
    disc(CX, CY, cr * 0.30f, C(255, 240, 210));
    ring_glow(CX, CY, cr + 3, 5, 255, 120, 70, 0.8f);
    ring_glow(CX, CY, cr + 11 + sinf(t * 2.1f) * 2, 3, 255, 80, 160, 0.45f);
    // rotating rune ticks
    for (int k = 0; k < 12; k++) {
        float a = t * 0.5f + k * TAU_F / 12;
        float r0 = cr + 16, r1 = cr + 22;
        glow_line(CX + r0 * cosf(a), CY + r0 * sinf(a), CX + r1 * cosf(a), CY + r1 * sinf(a),
                  255, 160, 90, 0.5f);
    }
    if (boss_active) {
        for (int k = 0; k < 4; k++) {
            float a = boss_ang + k * PI_F / 2;
            float nx = CX + 44 * cosf(a), ny = CY + 44 * sinf(a);
            ring_glow(nx, ny, 10 + sinf(t * 7 + k) * 1.5f, 4, 255, 210, 80, 0.95f);
            disc(nx, ny, 5.5f, C(255, 190, 60));
            disc(nx - 1, ny - 1, 2.2f, C(255, 255, 235));
        }
        // boss hp arc
        float frac = boss_hp_max ? (float)boss_hp / boss_hp_max : 0;
        arc_glow(CX, CY, 66, -PI_F / 2, -PI_F / 2 + TAU_F * clampf(frac, 0, 1),
                 255, 90, 60, 0.9f);
    }
}
static const char *pu_label(int type) {
    switch (type) {
        case PU_SPREAD: return "S"; case PU_RAPID: return "R";
        case PU_SHIELD: return "O"; case PU_BOMB: return "B";
        case PU_LASER: return "L"; case PU_MISSILE: return "M";
        case PU_TESLA: return "T"; case PU_FLAK: return "F";
        case PU_ORBITAL: return "D"; case PU_ARMOR: return "A";
        case PU_WINGMAN: return "W"; case PU_MAGNET: return "G";
        case PU_SLOWMO: return "Z"; case PU_NOVA: return "N";
        default: return "+";
    }
}
static void render_scene(float t) {
    memcpy(g_fb, bg_fb, W * H * 2);
    float shx = shake_t > 0 ? (rndf() * 2 - 1) * 9 * shake_t : 0;
    float shy = shake_t > 0 ? (rndf() * 2 - 1) * 9 * shake_t : 0;
    // twinkling parallax stars (shed at low quality)
    for (int i = 0; i < (qlevel >= 2 ? 0 : qlevel == 1 ? 45 : 90); i++) {
        float x = CX + stars[i].rad * cosf(stars[i].ang) + shx * 0.4f;
        float y = CY + stars[i].rad * sinf(stars[i].ang) + shy * 0.4f;
        int br = 60 + (int)(70 * (0.5f + 0.5f * sinf(t * 2.4f + stars[i].tw)));
        add_px((int)x, (int)y, br, br, br + 30);
    }
    // arena rings + lane ticks are baked into bg_fb (see bg_prerender)
    // ship lane highlight
    arc_glow(CX + shx, CY + shy, RING_R, ship_ang - 0.16f, ship_ang + 0.16f,
             160, 240, 255, 0.9f);
    draw_core(t);
    // powerups
    for (int i = 0; i < MAX_PU; i++) if (powerups[i].alive) {
        float x = CX + powerups[i].rad * cosf(powerups[i].ang);
        float y = CY + powerups[i].rad * sinf(powerups[i].ang);
        float bob = sinf(t * 6 + i) * 2;
        ring_glow(x, y + bob, 11, 4, 120, 255, 170, 0.9f);
        disc(x, y + bob, 8, C(14, 70, 44));
        draw_text_c((int)x, (int)(y + bob) - 4, pu_label(powerups[i].type), 1, 170, 255, 200);
    }
    for (int i = 0; i < MAX_EN; i++) if (enemies[i].alive) draw_enemy(&enemies[i], t);
    // bullets: glow streaks
    for (int i = 0; i < MAX_BUL; i++) if (bullets[i].alive) {
        bullet_t *bl = &bullets[i];
        static const int BC[5][3] = {{140,235,255},{255,80,80},{255,170,80},{160,120,255},{255,220,120}};
        int k = bl->kind < 5 ? bl->kind : 0;
        float tail = bl->kind == 1 ? 0.07f : 0.028f;
        glow_line(bl->x - bl->vx * tail, bl->y - bl->vy * tail, bl->x, bl->y,
                  BC[k][0], BC[k][1], BC[k][2], 1.0f);
        if (bl->kind == 2) disc(bl->x, bl->y, 3.5f, C(255, 210, 160));
        add_px((int)bl->x, (int)bl->y, 255, 255, 255);
    }
    for (int i = 0; i < 12; i++) if (arcs[i].life > 0) // tesla chain arcs
        glow_line(arcs[i].x0, arcs[i].y0, arcs[i].x1, arcs[i].y1, 170, 140, 255, 0.95f);
    for (int i = 0; i < MAX_EBUL; i++) if (ebullets[i].alive) {
        bullet_t *bl = &ebullets[i];
        ring_glow(bl->x, bl->y, 5, 4, 255, 90, 60, 0.95f);
        disc(bl->x, bl->y, 3, C(255, 210, 170));
    }
    // particles additive (stride-shed at low quality)
    for (int i = 0; i < MAX_PART; i += (qlevel >= 2 ? 2 : 1)) {
        part_t *p = &parts[i];
        if (!p->alive) continue;
        float f = clampf(p->life * 1.8f, 0, 1);
        int s = (int)(p->size * f) + 1;
        for (int j = 0; j < s; j++)
            for (int k = 0; k < s; k++)
                add_px((int)p->x + k, (int)p->y + j,
                       (int)(p->r * f), (int)(p->g * f), (int)(p->b * f));
    }
    if (nova_wave_r >= 0) {
        ring_glow(CX, CY, nova_wave_r, 9, 190, 240, 255, 0.95f);
        ring_glow(CX, CY, nova_wave_r * 0.82f, 6, 120, 180, 255, 0.6f);
    }
    if (state != ST_OVER && state != ST_INITIALS) draw_ship(t);
    // floating texts
    for (int i = 0; i < 10; i++) if (ftxt[i].life > 0) {
        float f = clampf(ftxt[i].life, 0, 1);
        draw_text_c((int)ftxt[i].x, (int)ftxt[i].y, ftxt[i].txt, 2,
                    (int)(ftxt[i].r * f), (int)(ftxt[i].g * f), (int)(ftxt[i].b * f));
    }
    if (flash_t > 0) { // hit flash vignette
        float f = clampf(flash_t * 2.2f, 0, 0.8f);
        ring_glow(CX, CY, 168, 26, (int)(255 * f), (int)(40 * f), (int)(40 * f), 0.8f);
    }
}
static void panel(int x, int y, int w, int h) {
    for (int j = y; j < y + h; j++) span(j, x, x + w - 1, C(8, 14, 34));
    glow_line(x, y, x + w, y, 90, 200, 255, 0.7f);
    glow_line(x, y + h, x + w, y + h, 90, 200, 255, 0.7f);
    glow_line(x, y, x, y + h, 90, 200, 255, 0.7f);
    glow_line(x + w, y, x + w, y + h, 90, 200, 255, 0.7f);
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
static void draw_hud(float t) {
    char buf[40];
    // health arc left, nova arc right, combo top
    float hf = clampf(health / 100.0f, 0, 1);
    arc_glow(CX, CY, 170, PI_F * 0.72f, PI_F * 0.72f + PI_F * 0.56f * hf,
             health > 30 ? 80 : 255, health > 30 ? 255 : 70, 140, 0.95f);
    arc_glow(CX, CY, 170, -PI_F * 0.28f, -PI_F * 0.28f + PI_F * 0.56f * (bombs / 5.0f),
             255, 190, 80, bombs > 0 ? 0.9f : 0.35f);
    draw_text_c(66, 282, "HULL", 1, 120, 255, 180);
    snprintf(buf, sizeof(buf), "BOMBS %d TAP!", bombs);
    draw_text_c(288, 282, buf, 1, bombs > 0 ? 255 : 150, bombs > 0 ? 210 : 120, 120);
    for (int i = 0; i < 5; i++) { // bomb pips bottom center
        float bx = 180 + (i - 2) * 22;
        if (i < bombs) { disc(bx, 338, 7, C(255, 180, 60)); disc(bx - 2, 336, 2.5f, C(255, 255, 230)); }
        else ring_glow(bx, 338, 7, 2, 120, 100, 80, 0.5f);
    }
    snprintf(buf, sizeof(buf), "%d", score);
    draw_text_c(180, 16, buf, 3, 235, 250, 255);
    snprintf(buf, sizeof(buf), "LV%d %s W%d", cur_level(), endless_mode ? "ENDLESS" : LEVEL_NAMES[cur_level()], wave);
    draw_text_c(180, 42, buf, 2, 150, 200, 255);
    if (combo >= 4) {
        int mult = 1 + combo / 8; if (mult > 8) mult = 8;
        snprintf(buf, sizeof(buf), "%d COMBO x%d", combo, mult);
        draw_text_c(180, 62, buf, 2, 255, 214, 90);
        rect(130, 80, (int)(100 * clampf(combo_t / 3.0f, 0, 1)), 4, C(255, 190, 70));
    }
    {
        static const char *GN[7] = {"BLASTER","LASER","MISSILES","TESLA","FLAK","ORBITAL","NOVA"};
        snprintf(buf, sizeof(buf), "%s%s%s%s%s%s", GN[gun_type],
                 spread_t > 0 ? " +SPREAD" : "", rapid_t > 0 ? " +RAPID" : "",
                 wingman_t > 0 ? " +WING" : "", magnet_t > 0 ? " +MAG" : "",
                 slowmo_pu_t > 0 ? " +SLOW" : "");
        draw_text_c(180, 312, buf, 1, 140, 255, 190);
        if (gun_t > 0) rect(130, 324, (int)(100 * clampf(gun_t / 14.0f, 0, 1)), 4, C(140, 255, 190));
    }
    // threat arrows: enemies closing on ring, at their angle on rim
    for (int i = 0; i < MAX_EN; i++) if (enemies[i].alive && enemies[i].rad > 118) {
        float a = enemies[i].ang;
        float ax = CX + 164 * cosf(a), ay = CY + 164 * sinf(a);
        int pulse = ((int)(t * 6) & 1) ? 255 : 150;
        disc(ax, ay, enemies[i].elite ? 6 : 4, C(pulse, enemies[i].elite ? 215 : 70, 60));
    }
    if (!boss_active && spawn_total > 0) { // wave progress pips top arc
        float f = 1.0f - (float)(spawn_left + count_enemies()) / (spawn_total + 1);
        arc_glow(CX, CY, 164, -PI_F * 0.78f, -PI_F * 0.78f + PI_F * 0.56f * clampf(f, 0, 1), 120, 220, 255, 0.8f);
    }
    if (boss_active) {
        snprintf(buf, sizeof(buf), "CORE %d%%", boss_hp_max ? boss_hp * 100 / boss_hp_max : 0);
        draw_text_c(180, 82, buf, 1, boss_phase ? 255 : 255, boss_phase ? 90 : 170, 90);
    }
    if (health <= 25 && state == ST_PLAY && ((int)(t * 3) & 1))
        draw_text_c(180, 296, "HULL CRITICAL", 2, 255, 80, 70);
    if (banner_t > 0) {
        float f = clampf(banner_t, 0, 1);
        draw_text_c(180, 96, banner, 3, (int)(255 * f), (int)(236 * f), (int)(170 * f));
    }
}
static void draw_settings(void) {
    panel(55, 48, 250, 264);
    draw_text_c(180, 60, "SETTINGS", 3, 235, 250, 255);
    char buf[40];
    snprintf(buf, sizeof(buf), "VOLUME %d%%", aud_vol_pct);
    draw_text_c(180, 96, buf, 2, 200, 230, 255);
    rect(95, 120, 170, 8, C(40, 60, 100));
    rect(95, 120, 170 * aud_vol_pct / 100, 8, C(90, 220, 255));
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
    // LAUNCHER button: return to factory-partition knob launcher
    rect(105, 218, 150, 30, C(24, 70, 110));
    rect(105, 218, 150, 2, C(90, 200, 255));
    rect(105, 246, 150, 2, C(90, 200, 255));
    rect(105, 218, 2, 30, C(90, 200, 255));
    rect(253, 218, 2, 30, C(90, 200, 255));
    draw_text_c(180, 223, "LAUNCHER", 3, 180, 240, 255);
    draw_text_c(180, 260, "CLOSE", 3, 255, 224, 120);
    draw_text_c(180, 290, "KNOB = VOLUME", 1, 140, 180, 220);
}
static int unl_sel, unl_arm; static float unl_arm_t;
static void draw_unlocks(float t) {
    panel(38, 34, 284, 292);
    char buf[48];
    draw_text_c(180, 44, "UNLOCKS", 3, 255, 224, 120);
    snprintf(buf, sizeof(buf), "BANK %d PTS  %d/%d OWNED", bank_points, unlocks_owned(), UN_COUNT);
    draw_text_c(180, 72, buf, 1, 200, 240, 255);
    for (int row = 0; row < 7; row++) {
        int idx = unl_sel - 3 + row;
        if (idx < 0 || idx >= UN_COUNT) continue;
        int y = 96 + row * 30;
        int sel = idx == unl_sel;
        if (sel) rect(52, y - 3, 256, 26, C(30, 60, 100));
        int owned = has_unlock(idx);
        int afford = bank_points >= UN_COST[idx];
        snprintf(buf, sizeof(buf), "%s%s", sel ? "> " : "  ", UN_NAMES[idx]);
        draw_text(58, y, buf, 2, owned ? 140 : afford ? 240 : 150,
                  owned ? 255 : afford ? 240 : 150, owned ? 170 : 200);
        if (owned) {
            const char *st = "OWNED";
            if (idx >= UN_SKIN_GOLD) st = skin_id == idx - UN_SKIN_GOLD + 1 ? "EQUIPPED" : "TAP EQUIP";
            draw_text_c(262, y + 2, st, 1, 140, 255, 170);
        } else {
            snprintf(buf, sizeof(buf), "%d", UN_COST[idx]);
            draw_text_c(262, y + 2, buf, 2, afford ? 255 : 255, afford ? 224 : 110, afford ? 120 : 110);
        }
    }
    if (unl_arm && t < unl_arm_t)
        draw_text_c(180, 306, "TAP AGAIN TO BUY", 2, 255, 200, 90);
    else
        draw_text_c(180, 306, "KNOB SCROLL  TAP BUY  GEAR BACK", 1, 160, 200, 240);
}
static void render_ui(float t) {
    if (state == ST_UNLOCKS) {
        draw_unlocks(t);
    } else if (state == ST_TITLE) {
        draw_text_c(180, 40, "RINGWARDEN", 4, 40, 90, 160);
        draw_text_c(180, 38, "RINGWARDEN", 4, 150, 235, 255);
        char buf[56];
        // progression summary: level / bank / unlocks / next cost
        snprintf(buf, sizeof(buf), "LEVEL %d/10  BANK %d  UNLOCKS %d/%d",
                 unlocked_level, bank_points, unlocks_owned(), UN_COUNT);
        draw_text_c(180, 80, buf, 1, 255, 224, 150);
        int nc = next_unlock_cost();
        if (nc >= 0) {
            snprintf(buf, sizeof(buf), "NEXT UNLOCK %d PTS", nc);
            draw_text_c(180, 94, buf, 1, 170, 220, 255);
        }
        // level select (knob scroll) + unlocks button
        if (sel_level > 10) snprintf(buf, sizeof(buf), "< ENDLESS >");
        else snprintf(buf, sizeof(buf), "< LEVEL %d %s >", sel_level, LEVEL_NAMES[sel_level]);
        draw_text_c(180, 112, buf, 2, 190, 255, 220);
        if (sel_level <= 10 && level_best[sel_level] > 0) {
            snprintf(buf, sizeof(buf), "BEST %d", level_best[sel_level]);
            draw_text_c(180, 132, buf, 1, 200, 200, 160);
        }
        rect(118, 146, 124, 30, C(50, 38, 10));
        rect(118, 146, 124, 2, C(255, 200, 80));
        draw_text_c(180, 152, "UNLOCKS", 3, 255, 224, 120);
        if ((int)(t * 1.6f) & 1) draw_text_c(180, 190, "TAP TO START", 3, 255, 240, 170);
        snprintf(buf, sizeof(buf), "HI %d %s", hi_score, initials);
        draw_text_c(180, 216, buf, 2, 255, 214, 90);
        panel(48, 238, 264, 96);
        draw_text_c(180, 248, "KNOB - MOVE / SELECT", 2, 220, 240, 255);
        draw_text_c(180, 268, "AUTO-FIRE ALWAYS ON", 2, 160, 230, 255);
        draw_text_c(180, 288, "TAP SCREEN - BOMB x3", 2, 255, 200, 120);
        draw_text_c(180, 308, "CLEAR LEVELS - BANK PTS", 2, 210, 180, 255);
    } else if (state == ST_COUNT) {
        draw_hud(t);
        char buf[16];
        int c = (int)ceilf(count_t);
        if (c > 0) { snprintf(buf, sizeof(buf), "%d", c); draw_text_c(180, 140, buf, 8, 255, 240, 190); }
        else draw_text_c(180, 150, "GO!", 6, 140, 255, 180);
    } else if (state == ST_PLAY) {
        draw_hud(t);
    } else if (state == ST_OVER || state == ST_INITIALS) {
        panel(45, 92, 270, 180);
        draw_text_c(180, 108, "GAME OVER", 4, 255, 120, 110);
        char buf[48];
        snprintf(buf, sizeof(buf), "SCORE %d", score);
        draw_text_c(180, 152, buf, 3, 240, 250, 255);
        snprintf(buf, sizeof(buf), "LEVEL %d WAVE %d COMBO %d", cur_level(), wave, combo_best);
        draw_text_c(180, 184, buf, 2, 170, 210, 255);
        snprintf(buf, sizeof(buf), "+%d PTS BANKED  BANK %d", score, bank_points);
        { char b2[48]; snprintf(b2, sizeof(b2), "GRAZES %d  ELITES %d", grazes, elites_killed);
          draw_text_c(180, 190, b2, 1, 170, 240, 220); }
        draw_text_c(180, 202, buf, 1, 255, 224, 150);
        {
            int nc2 = next_unlock_cost();
            if (nc2 >= 0 && bank_points >= nc2)
                draw_text_c(180, 216, "NEW UNLOCK AVAILABLE!", 1, 140, 255, 170);
        }
        if (state == ST_INITIALS) {
            draw_text_c(180, 228, "NEW HI! KNOB + TOUCH", 1, 255, 224, 120);
            for (int i = 0; i < 3; i++) {
                char s[2] = {initials[i], 0};
                int sel = i == init_pos;
                draw_text_c(140 + i * 40, 234, s, 4, sel ? 255 : 170, sel ? 240 : 200, sel ? 150 : 230);
                if (sel) rect(124 + i * 40, 266, 32, 4, C(255, 224, 120));
            }
        } else {
            snprintf(buf, sizeof(buf), "HI %d %s", hi_score, initials);
            draw_text_c(180, 212, buf, 2, 255, 214, 90);
            if (state_t > 1.2f && ((int)(t * 1.6f) & 1))
                draw_text_c(180, 240, "TOUCH TO RETRY", 2, 220, 245, 255);
        }
    }
    if (!settings_open) draw_gear(296, 68);
    if (settings_open) draw_settings();
    if (t < osd_until) draw_text_c(180, 330, osd_text, 2, 255, 236, 170);
}


// ---------- encoder: shared knob_controls (direction-switch) ----------
// Truth (2026-12-25 capture, knob_controls.h): NOT quadrature. One pin
// pulses per detent, A=GPIO7 / B=GPIO6, 1.5ms stable debounce in the
// module's 1kHz task, 6ms refractory + 3ms opposite blanking. Module raw
// sign: A fall = +1, B fall = -1.
// Sign to ship: ElfOffRoad M0 pair-order decode emitted A-first as +1 and
// that steered inverted (knob right = cart left), so A-first = LEFT/CCW
// and ENC_DIR_SIGN=-1 made CW/right = +steer (Erik-verified right=right).
// Ringfall ship_target += detents*(TAU/30) and screen y is down, so
// +detent = clockwise ship. Therefore invert module raw: A pulse (CCW
// knob) -> -1 -> ship CCW; B pulse (CW knob) -> +1 -> ship clockwise.
// CW knob = clockwise ship, same convention as the old decoder's
// A-fall-first = -1.
#define KC_ENC_SIGN (-1)
// Velocity gain, gentler than the old 2.5x curve: 1:1 up to 15 det/s,
// continuous ramp to a 1.8x cap at ~59 det/s, no steps/jumps. Module
// velocity is already EMA-smoothed; encoder_poll smooths rate again.
static float knob_gain(float det_per_sec) {
    if (det_per_sec <= 15.0f) return 1.0f;
    float g = 1.0f + (det_per_sec - 15.0f) / 55.0f;
    return g > 1.8f ? 1.8f : g;
}

// ---------- input / state transitions (shared host+device) ----------
#ifndef RINGFALL_HOST
static void save_settings(void);
static void save_hi(void);
static int goto_launcher(void);
static void haptic(uint8_t effect, int min_gap_ms);
static void set_brightness(int pct);
#else
static void save_settings(void) {}
static void save_hi(void) {}
static void save_meta(void) {}
static int goto_launcher(void) { return 0; }
static void haptic(uint8_t e, int g) { (void)e; (void)g; }
static void set_brightness(int p) { (void)p; }
#endif
static int run_start_wave = 1;
static void start_game(void) {
    attract = 0;
    endless_mode = sel_level > 10;
    run_start_level = endless_mode ? 10 : sel_level;
    run_start_wave = endless_mode ? 51 : (sel_level - 1) * 5 + 1;
    reset_run();
    state = ST_COUNT; state_t = 0; count_t = 3.0f; count_last = 4;
    aud_intensity = 1;
    printf("START countdown\n");
}
static int prev_lane_for_haptic;
static void handle_input(int detents, float knob_steps, int touching, int tx, int ty, int touch_edge, float dt, float t) {
    // gear tap toggles settings (pause); in UNLOCKS gear = back
    if (touch_edge && state == ST_UNLOCKS && !settings_open) {
        int dx = tx - 296, dy = ty - 68;
        if (dx * dx + dy * dy < 28 * 28) {
            state = ST_TITLE; state_t = 0; attract = 1;
            reset_run(); start_wave(1); aud_intensity = 0;
            ev_tick++; buzz(1175, 40);
            return;
        }
    }
    if (touch_edge) {
        int dx = tx - 296, dy = ty - 68;
        if (dx * dx + dy * dy < 28 * 28) {
            settings_open = !settings_open;
            ev_tick++; buzz(1319, 40);
            printf("SETTINGS %s\n", settings_open ? "open" : "closed");
            if (!settings_open) save_settings();
            return;
        }
    }
    if (settings_open) {
        if (detents) {
            aud_vol_pct += detents * 10;
            if (aud_vol_pct < 0) aud_vol_pct = 0;
            if (aud_vol_pct > 100) aud_vol_pct = 100;
            ev_tick++; buzz(1568, 35);
        }
        if (touch_edge) {
            if (ty > 84 && ty < 132) {
                if (tx < 110) aud_vol_pct = aud_vol_pct > 10 ? aud_vol_pct - 10 : 0;
                else if (tx > 250) aud_vol_pct = aud_vol_pct < 90 ? aud_vol_pct + 10 : 100;
                ev_tick++; buzz(1568, 35);
            } else if (ty >= 132 && ty < 158) {
                aud_mode = (aud_mode + 1) % 3;
                snprintf(osd_text, sizeof(osd_text), "AUDIO %s",
                         aud_mode == 0 ? "MUSIC+SFX" : aud_mode == 1 ? "SFX" : "MUTE");
                osd_until = t + 1.6f; ev_tick++; buzz(1175, 45);
            } else if (ty >= 158 && ty < 184) {
                buzzer_on = !buzzer_on;
                ev_tick++; buzz(1319, 60);
            } else if (ty >= 184 && ty < 214) {
                if (tx < 110) bright_pct = bright_pct > 30 ? bright_pct - 10 : 20;
                else if (tx > 250) bright_pct = bright_pct < 90 ? bright_pct + 10 : 100;
                set_brightness(bright_pct);
                ev_tick++; buzz(1568, 35);
            } else if (ty >= 214 && ty < 254) {
                // LAUNCHER button: persist settings, boot factory, restart
                save_settings(); ev_tick++; buzz(1568, 60);
                printf("SETTINGS LAUNCHER pressed\n");
                if (!goto_launcher()) {
                    snprintf(osd_text, sizeof(osd_text), "NO LAUNCHER FOUND");
                    osd_until = t + 1.6f;
                }
            } else if (ty >= 254) {
                settings_open = 0; save_settings(); ev_tick++; buzz(1319, 40);
            }
        }
        in_fire = 0;
        return;
    }
    switch (state) {
        case ST_TITLE:
            if (detents) { // knob scrolls level select (unlocked + endless)
                sel_level += detents > 0 ? 1 : -1;
                if (sel_level < 1) sel_level = 1;
                int maxsel = unlocked_level >= 10 ? 11 : unlocked_level;
                if (sel_level > maxsel) sel_level = maxsel;
                ev_tick++; buzz(1319, 30);
            }
            if (touch_edge) {
                if (tx > 108 && tx < 252 && ty > 138 && ty < 186) {
                    state = ST_UNLOCKS; state_t = 0; unl_arm = 0;
                    ev_tick++; buzz(1568, 45);
                    printf("UNLOCKS open bank=%d owned=%d/%d\n", bank_points, unlocks_owned(), UN_COUNT);
                } else start_game();
            }
            break;
        case ST_UNLOCKS:
            if (detents) {
                unl_sel += detents > 0 ? 1 : -1;
                if (unl_sel < 0) unl_sel = 0;
                if (unl_sel >= UN_COUNT) unl_sel = UN_COUNT - 1;
                unl_arm = 0; ev_tick++; buzz(1319, 30);
            }
            if (touch_edge) {
                if (ty < 84) { // back to title
                    state = ST_TITLE; state_t = 0; attract = 1;
                    reset_run(); start_wave(1); aud_intensity = 0;
                    ev_tick++; buzz(1175, 40);
                } else {
                    int idx = unl_sel;
                    if (has_unlock(idx)) {
                        if (idx >= UN_SKIN_GOLD) {
                            skin_id = idx - UN_SKIN_GOLD + 1;
                            save_meta(); show_banner("SKIN EQUIPPED");
                            ev_power++; buzz(1568, 60);
                        } else { buzz(880, 40); }
                        unl_arm = 0;
                    } else if (bank_points < UN_COST[idx]) {
                        show_banner("NOT ENOUGH PTS");
                        buzz_seq((const int[]){196, 147}, (const int[]){80, 140}, 2);
                        printf("UNLOCK denied %s cost=%d bank=%d\n", UN_NAMES[idx], UN_COST[idx], bank_points);
                        unl_arm = 0;
                    } else if (!unl_arm || t > unl_arm_t) {
                        unl_arm = 1; unl_arm_t = t + 3.0f; // confirm tap
                        ev_tick++; buzz(1175, 45);
                    } else {
                        bank_points -= UN_COST[idx];
                        unlock_mask |= (1 << idx);
                        if (idx >= UN_SKIN_GOLD) skin_id = idx - UN_SKIN_GOLD + 1;
                        save_meta();
                        show_banner("UNLOCKED!");
                        ev_power++;
                        buzz_seq((const int[]){659, 880, 1175, 1568}, (const int[]){70, 70, 90, 180}, 4);
                        printf("UNLOCK bought %s cost=%d bank=%d owned=%d/%d\n",
                               UN_NAMES[idx], UN_COST[idx], bank_points, unlocks_owned(), UN_COUNT);
                        unl_arm = 0;
                    }
                }
            }
            break;
        case ST_COUNT:
            if (detents) {
                ship_target = ang_wrap(ship_target + knob_steps * (TAU_F / 30.0f));
                last_dir = detents > 0 ? 1 : -1;
            }
            break;
        case ST_PLAY: {
            if (detents) {
                ship_target = ang_wrap(ship_target + knob_steps * (TAU_F / 30.0f));
                last_dir = detents > 0 ? 1 : -1;
            }
            if (lane_idx != prev_lane_for_haptic) {
                prev_lane_for_haptic = lane_idx;
                haptic(24, 90); // lane-crossing tick
            }
            // TAP anywhere = BOMB (first contact, one per tap, hold
            // does not repeat; gear tap above already won). Auto-fire
            // needs no touch.
            if (touch_edge) do_bomb();
            break;
        }
        case ST_OVER:
            in_fire = 0;
            if (state_t > 1.2f && (touch_edge || detents)) {
                if (score > hi_score) {
                    hi_score = score; init_pos = 0;
                    state = ST_INITIALS; state_t = 0;
                    printf("NEW HI %d initials entry\n", hi_score);
                } else {
                    state = ST_TITLE; state_t = 0; attract = 1;
                    reset_run(); start_wave(1); aud_intensity = 0;
                }
            }
            break;
        case ST_INITIALS:
            if (detents) {
                int c = initials[init_pos] - 'A' + detents;
                c = ((c % 26) + 26) % 26;
                initials[init_pos] = (char)('A' + c);
                ev_tick++; buzz(1568, 30);
            }
            if (touch_edge) {
                init_pos++;
                ev_tick++; buzz(1976, 45);
                if (init_pos >= 3) {
                    save_hi();
                    printf("HI saved %d %s\n", hi_score, initials);
                    state = ST_TITLE; state_t = 0; attract = 1;
                    reset_run(); start_wave(1); aud_intensity = 0;
                }
            }
            break;
    }
    (void)dt;
}
static void state_update(float dt) {
    state_t += dt;
    if (slowmo_t > 0) { slowmo_t -= dt; if (slowmo_t <= 0) timescale = 1.0f; }
    if (state == ST_COUNT) {
        count_t -= dt;
        int c = (int)ceilf(count_t);
        if (c != count_last && c >= 0) {
            count_last = c;
            ev_beep += (c == 0 ? 1 : 2); // parity: odd=GO 990, even=660
            buzz(c == 0 ? 990 : 660, c == 0 ? 260 : 130);
            haptic(24, 0);
            printf("COUNT %d\n", c);
        }
        if (count_t <= -0.55f) {
            state = ST_PLAY; state_t = 0;
            start_wave(run_start_wave);
            printf("GO\n");
        }
    }
}

#ifndef RINGFALL_HOST
// ---------- platform: Guition JC3636F118C ----------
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
#define TOUCH_INT 8
#define ENC_A 7
#define ENC_B 6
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
static volatile int64_t push_start_us, push_done_us;
static uint16_t *fb[2];
static bool on_trans_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *e, void *ctx) {
    push_done_us = esp_timer_get_time();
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
static i2c_master_dev_handle_t touch_dev, hap_dev;
static i2c_master_bus_handle_t i2c_bus;
static bool i2c_wr(i2c_master_dev_handle_t d, uint8_t reg, uint8_t v) {
    uint8_t b[2] = {reg, v};
    return d && i2c_master_transmit(d, b, 2, 50) == ESP_OK;
}
static bool i2c_rd(i2c_master_dev_handle_t d, uint8_t reg, uint8_t *out, size_t n) {
    return d && i2c_master_transmit_receive(d, &reg, 1, out, n, 50) == ESP_OK;
}
static void i2c_init(void) {
    gpio_config_t trst = {.pin_bit_mask = 1ULL << TOUCH_RST, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&trst);
    gpio_set_level(TOUCH_RST, 0); vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(TOUCH_RST, 1); vTaskDelay(pdMS_TO_TICKS(50));
    gpio_config_t tint = {.pin_bit_mask = 1ULL << TOUCH_INT, .mode = GPIO_MODE_INPUT, .pull_up_en = 1};
    gpio_config(&tint);
    i2c_master_bus_config_t cfg = {
        .i2c_port = 0, .scl_io_num = TOUCH_SCL, .sda_io_num = TOUCH_SDA,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags = {.enable_internal_pullup = true},
    };
    i2c_master_bus_handle_t bus = NULL;
    if (i2c_new_master_bus(&cfg, &bus) != ESP_OK) { printf("I2C bus FAILED\n"); return; }
    i2c_bus = bus;
    i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .scl_speed_hz = 400000};
    dc.device_address = 0x15;
    if (i2c_master_probe(bus, 0x15, 20) == ESP_OK) i2c_master_bus_add_device(bus, &dc, &touch_dev);
    dc.device_address = 0x5A;
    if (i2c_master_probe(bus, 0x5A, 20) == ESP_OK) i2c_master_bus_add_device(bus, &dc, &hap_dev);
    printf("I2C touch=%p haptics=%p\n", touch_dev, hap_dev);
    // Shared touch: CST816 config (FE no-sleep, FA, EC) + INT ISR on the
    // existing bus. touch_dev stays for the boot launcher-escape read.
    if (touch_dev) kc_touch_init(i2c_bus);
    if (hap_dev) {
        i2c_wr(hap_dev, 0x01, 0x00);
        i2c_wr(hap_dev, 0x03, 0x01);
        i2c_wr(hap_dev, 0x04, 0x01);
        i2c_wr(hap_dev, 0x05, 0x00);
    }
}
static int64_t last_haptic_us;
static volatile int hap_pending;
static TaskHandle_t hap_task_handle;
static void haptic(uint8_t effect, int min_gap_ms) { // queue only, never blocks frame
    if (!hap_dev) return;
    int64_t now = esp_timer_get_time();
    if (now - last_haptic_us < (int64_t)min_gap_ms * 1000) return;
    last_haptic_us = now;
    hap_pending = effect;
    if (hap_task_handle) xTaskNotifyGive(hap_task_handle);
}
static void haptic_task(void *arg) {
    (void)arg;
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int e = hap_pending;
        if (e && hap_dev) {
            hap_pending = 0;
            i2c_wr(hap_dev, 0x04, (uint8_t)e);
            i2c_wr(hap_dev, 0x05, 0x00);
            i2c_wr(hap_dev, 0x0C, 0x01);
        }
    }
}
static bool touch_read(int *tx, int *ty) {
    if (!touch_dev || gpio_get_level(TOUCH_INT) != 0) return false;
    uint8_t t[6] = {0};
    if (!i2c_rd(touch_dev, 0x01, t, 6)) return false;
    if (t[1] == 0 || t[1] > 2) return false;
    *tx = ((t[2] & 0x0F) << 8) | t[3];
    *ty = ((t[4] & 0x0F) << 8) | t[5];
    return true;
}
// kc_touch_poll: first-contact immediate (INT ISR catches between-frame
// taps), 100ms release latch. Augment with the direct CST816 read as a
// fallback if the module has no contact but INT is low.
static bool touch_read_latched(int *tx, int *ty) {
    if (kc_touch_poll(tx, ty)) return true;
    return touch_read(tx, ty);
}
// Encoder via shared module: detents polled once per frame and applied
// to ship_target in handle_input the same frame (no added latency).
static float enc_rate_ema; // detents/sec smoothed, for gain + STATS
static int encoder_poll(float dt_frame, float *knob_steps) {
    (void)dt_frame;
    float vel = 0;
    int d = KC_ENC_SIGN * kc_encoder_poll(&vel);
    float rate = vel < 0 ? -vel : vel;
    enc_rate_ema += (rate - enc_rate_ema) * 0.35f;
    float steps = d * knob_gain(enc_rate_ema);
    if (steps > 7.0f) steps = 7.0f;   // hitch guard: no teleport jumps
    if (steps < -7.0f) steps = -7.0f;
    *knob_steps = steps;
    return d;
}
static void encoder_init(void) {
    kc_encoder_init();
    printf("ENCODER knob_controls direction-switch A=GPIO7 B=GPIO6 debounce=1.5ms sign=%d (CW knob=CW ship) gain<=1.8x\n",
           KC_ENC_SIGN);
}
// NVS
static void load_nvs(void) {
    nvs_handle_t h;
    int32_t v;
    // own namespace: hi-score/initials + settings fallback
    if (nvs_open("ringfall", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "hi", &v) == ESP_OK) hi_score = v;
        size_t len = sizeof(initials);
        nvs_get_str(h, "ini", initials, &len);
        if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
        if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
        // meta progression v1 (missing keys = fresh defaults, migration safe)
        if (nvs_get_i32(h, "bank", &v) == ESP_OK) bank_points = v;
        if (nvs_get_i32(h, "unl", &v) == ESP_OK) unlock_mask = v;
        if (nvs_get_i32(h, "skin", &v) == ESP_OK) skin_id = v;
        if (nvs_get_i32(h, "lvl", &v) == ESP_OK) unlocked_level = v;
        for (int i = 1; i <= 10; i++) {
            char k[12]; snprintf(k, sizeof(k), "lvbest%d", i);
            if (nvs_get_i32(h, k, &v) == ESP_OK) level_best[i] = v;
        }
        nvs_close(h);
    }
    if (unlocked_level < 1) unlocked_level = 1;
    if (unlocked_level > 10) unlocked_level = 10;
    sel_level = unlocked_level;
    if (bank_points < 0) bank_points = 0;
    // shared knob-launcher settings override when present (hi-score untouched)
    if (nvs_open("knob", NVS_READONLY, &h) == ESP_OK) {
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
    printf("NVS hi=%d ini=%s vol=%d mode=%d buzz=%d bright=%d bank=%d unl=%d/%d lvl=%d skin=%d\n",
           hi_score, initials, aud_vol_pct, aud_mode, buzzer_on, bright_pct,
           bank_points, unlocks_owned(), UN_COUNT, unlocked_level, skin_id);
}
static void save_meta(void) {
    nvs_handle_t h;
    if (nvs_open("ringfall", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "metaver", 1);
        nvs_set_i32(h, "bank", bank_points);
        nvs_set_i32(h, "unl", unlock_mask);
        nvs_set_i32(h, "skin", skin_id);
        nvs_set_i32(h, "lvl", unlocked_level);
        for (int i = 1; i <= 10; i++) {
            char k[12]; snprintf(k, sizeof(k), "lvbest%d", i);
            nvs_set_i32(h, k, level_best[i]);
        }
        nvs_commit(h); nvs_close(h);
    }
}
static void save_settings(void) {
    nvs_handle_t h;
    // own namespace (unchanged keys; hi-score/initials live here too)
    if (nvs_open("ringfall", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", aud_vol_pct);
        nvs_set_i32(h, "mode", aud_mode);
        nvs_set_i32(h, "buzz", buzzer_on);
        nvs_set_i32(h, "bright", bright_pct);
        nvs_commit(h); nvs_close(h);
    }
    // shared knob namespace write-back (only our 4 keys; launcher's
    // last/auto keys are left untouched)
    if (nvs_open("knob", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", aud_vol_pct);
        nvs_set_i32(h, "mode", aud_mode);
        nvs_set_i32(h, "buzz", buzzer_on);
        nvs_set_i32(h, "bright", bright_pct);
        nvs_commit(h); nvs_close(h);
    }
}
// Return to the knob launcher in the factory partition. Returns 0 (and
// stays in game) when there is no launcher to return to, e.g. this game
// itself is running from factory in a standalone install.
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
static void save_hi(void) {
    nvs_handle_t h;
    if (nvs_open("ringfall", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "hi", hi_score);
    nvs_set_str(h, "ini", initials);
    nvs_commit(h); nvs_close(h);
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
    static const int bf[] = {880, 1175, 1568}, bm[] = {70, 70, 140};
    buzz_seq(bf, bm, 3);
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
    printf("\n=== RINGWARDEN knob arena shooter ===\n");
    printf("Controls: knob=move ring, touch L=fire R=dash center-hold=nova, gear=settings\n");
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); nvs_flash_init();
    }
    load_nvs();
    trans_done = xSemaphoreCreateBinary();
    xSemaphoreGive(trans_done);
    fb[0] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    fb[1] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    bg_fb = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    if (!fb[0]) fb[0] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    if (!fb[1]) fb[1] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    printf("Framebuffers %p %p bg %p heap_psram_free=%u heap_int_free=%u\n",
           fb[0], fb[1], bg_fb,
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    bg_prerender();
    stars_init();
    lcd_init();
    buzzer_init();
    i2c_init();
    launcher_escape_check(); // touch-held-at-boot -> factory launcher
    encoder_init();
    xTaskCreatePinnedToCore(haptic_task, "haptic", 4096, NULL, 3, &hap_task_handle, 1);
    xTaskCreatePinnedToCore(audio_task, "audio", 8192, NULL, 5, NULL, 1);
    attract = 1;
    reset_run();
    start_wave(1);
    aud_intensity = 0;
    state = ST_TITLE;
    printf("TITLE attract hi=%d\n", hi_score);
    // Title reached = healthy: cancel OTA rollback for this slot.
    // (ESP_ERR_INVALID_STATE on later boots = nothing pending, harmless.)
    printf("OTA mark-valid at title: %s\n",
           esp_err_to_name(esp_ota_mark_app_valid_cancel_rollback()));

    int cur = 0;
    int64_t stat_us = esp_timer_get_time();
    int frames = 0;
    double frame_ms_sum = 0, frame_ms_max = 0;   // frame period
    double render_ms_sum = 0, render_ms_max = 0; // scene+ui CPU
    double pushwait_ms_sum = 0, pushdma_ms_sum = 0;
    int det_window = 0;
    float t = 0;
    int was_touching = 0;
    int64_t prev_frame_start = esp_timer_get_time();
    int64_t deadline = prev_frame_start + 16667;
    float render_ema = 8.0f;
    int q_cooldown = 0, q_up_frames = 0;
    while (1) {
        int64_t frame_start = esp_timer_get_time();
        // real dt (fixed 1/60 made the whole game slow-motion below 60fps)
        float dt = (frame_start - prev_frame_start) / 1000000.0f;
        prev_frame_start = frame_start;
        if (dt < 0.004f) dt = 0.004f;
        if (dt > 0.050f) dt = 0.050f;
        t += dt;
        // input sampled first, applied this same frame (<=2 frames to photon:
        // render into back buffer while prev DMA pushes, then push)
        float knob_steps = 0;
        int detents = encoder_poll(dt, &knob_steps);
        det_window += detents < 0 ? -detents : detents;
        int tx = -1, ty = -1;
        int touching = touch_read_latched(&tx, &ty) ? 1 : 0;
        int touch_edge = touching && !was_touching;
        was_touching = touching;
        handle_input(detents, knob_steps, touching, tx, ty, touch_edge, dt, t);
        buzzer_update(dt * 1000.0f < 1 ? 1 : (int)(dt * 1000.0f + 0.5f));
        if (!settings_open) {
            state_update(dt);
            int steps = dt > (1.0f / 60.0f) ? (int)ceilf(dt * 60.0f) : 1;
            if (steps > 3) steps = 3;
            float h = dt / steps;
            for (int i = 0; i < steps; i++) game_update(h * timescale);
        }
        g_fb = fb[cur];
        int64_t render_start = esp_timer_get_time();
        render_scene(t);
        render_ui(t);
        int64_t render_end = esp_timer_get_time();
        double render_ms = (render_end - render_start) / 1000.0;
        render_ms_sum += render_ms;
        if (render_ms > render_ms_max) render_ms_max = render_ms;
        render_ema += ((float)render_ms - render_ema) * 0.05f;
        // adaptive quality: shed glow/particles before shedding fps
        if (q_cooldown > 0) q_cooldown--;
        if (render_ema > 12.5f && qlevel < 2 && q_cooldown == 0) {
            qlevel++; q_cooldown = 60; q_up_frames = 0;
            printf("QUALITY down q=%d render_ema=%.2f\n", qlevel, render_ema);
        } else if (render_ema < 7.0f && qlevel > 0) {
            if (++q_up_frames > 240 && q_cooldown == 0) {
                qlevel--; q_cooldown = 60; q_up_frames = 0;
                printf("QUALITY up q=%d render_ema=%.2f\n", qlevel, render_ema);
            }
        } else q_up_frames = 0;
        // wait only for previous DMA (overlapped with this render), then push
        xSemaphoreTake(trans_done, portMAX_DELAY);
        int64_t push_t0 = esp_timer_get_time();
        pushwait_ms_sum += (push_t0 - render_end) / 1000.0;
        if (push_done_us > push_start_us)
            pushdma_ms_sum += (push_done_us - push_start_us) / 1000.0;
        push_start_us = push_t0;
        lcd_push_async(fb[cur]);
        cur ^= 1;
        double period_ms = dt * 1000.0;
        frame_ms_sum += period_ms;
        if (period_ms > frame_ms_max) frame_ms_max = period_ms;
        frames++;
        if (frame_start - stat_us >= 1000000) {
            double win_s = (frame_start - stat_us) / 1000000.0;
            printf("STATS fps=%d frame_ms avg=%.2f max=%.2f render_ms avg=%.2f max=%.2f pushwait_ms=%.2f pushdma_ms=%.2f q=%d state=%d wave=%d score=%d health=%.0f enemies=%d bullets=%d parts=%d combo=%d bombs=%d gun=%d lv=%d bank=%d det_s=%.0f enc_total=%ld enc_rate=%lu gain=%.2f touch_int=%lu audio=%d aud_under=%d aud_peak=%.2f aud_wr_fail=%d heap_int=%u heap_psram=%u\n",
                   frames, frame_ms_sum / frames, frame_ms_max,
                   render_ms_sum / frames, render_ms_max,
                   pushwait_ms_sum / frames, pushdma_ms_sum / frames, qlevel,
                   state, wave, score, health, count_enemies(), count_bullets(),
                   count_parts(), combo, bombs, gun_type, cur_level(), bank_points,
                   det_window / win_s,
                   (long)(KC_ENC_SIGN * kc_encoder_total()),
                   (unsigned long)kc_encoder_rate(), knob_gain(enc_rate_ema),
                   (unsigned long)kc_touch_int_edges(),
                   aud_ok, aud_underruns, aud_peak_milli / 1000.0f, aud_wr_fail,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
            aud_peak_milli = 0;
            frames = 0; frame_ms_sum = 0; frame_ms_max = 0;
            render_ms_sum = 0; render_ms_max = 0;
            pushwait_ms_sum = 0; pushdma_ms_sum = 0; det_window = 0;
            stat_us = frame_start;
        }
        // deadline pacing to 60fps (self-correcting; no spiral if behind)
        int64_t now = esp_timer_get_time();
        if (deadline > now + 1000)
            vTaskDelay(pdMS_TO_TICKS((deadline - now) / 1000));
        deadline += 16667;
        now = esp_timer_get_time();
        if (deadline < now - 16667) deadline = now + 16667;
    }
}
#else
// ---------- host preview harness ----------
static void write_ppm(const char *path) {
    FILE *f = fopen(path, "wb");
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (int i = 0; i < W * H; i++) {
        int r, g, b; unpack(g_fb[i], &r, &g, &b);
        // round mask like the physical display
        int x = i % W, y = i / W;
        float dx = x - CX, dy = y - CY;
        if (dx * dx + dy * dy > 179.0f * 179.0f) { r = g = b = 0; }
        fputc(r, f); fputc(g, f); fputc(b, f);
    }
    fclose(f);
    printf("wrote %s\n", path);
}

// encoder host checks: sign mapping + gentle gain curve (module itself
// is device-only; A raw +1 -> -1 CCW ship, B raw -1 -> +1 CW ship)
static int encoder_host_tests(void) {
    int fails = 0;
    if (KC_ENC_SIGN * 1 != -1 || KC_ENC_SIGN * -1 != 1) fails++;
    float prev = 0;
    for (float r = 0; r <= 200; r += 5) {
        float g = knob_gain(r);
        if (g < prev || g < 1.0f || g > 1.8f) fails++;
        prev = g;
    }
    printf("ENC_SIGN A->%d B->%d ENC_GAIN 5/s=%.2f 15/s=%.2f 30/s=%.2f 45/s=%.2f 60/s=%.2f 90/s=%.2f 150/s=%.2f %s\n",
           KC_ENC_SIGN, -KC_ENC_SIGN,
           knob_gain(5), knob_gain(15), knob_gain(30), knob_gain(45),
           knob_gain(60), knob_gain(90), knob_gain(150),
           fails ? "FAIL" : "PASS");
    return fails;
}
int main(void) {
    if (encoder_host_tests()) { printf("ENC_TESTS FAILED\n"); return 1; }
    g_fb = malloc(W * H * 2);
    bg_fb = malloc(W * H * 2);
    bg_prerender();
    stars_init();
    audio_engine_init();
    hi_score = 48250;
    float dt = 1.0f / 60.0f, t = 0;
    // title attract 3s
    attract = 1; reset_run(); start_wave(3); aud_intensity = 0; state = ST_TITLE;
    for (int i = 0; i < 180; i++) { t += dt; state_update(dt); game_update(dt); }
    flash_t = 0; shake_t = 0; render_scene(t); render_ui(t);
    write_ppm("ringwarden-title.ppm");
    // gameplay: wave 4, scripted knob sweep + fire, 7s
    attract = 0; reset_run(); state = ST_PLAY; start_wave(4); aud_intensity = 1;
    bombs = 3; combo = 11; combo_t = 2.5f; score = 18400; spread_t = 8;
    for (int i = 0; i < 420; i++) {
        t += dt;
        ship_target = ang_wrap(ship_target + sinf(t * 1.7f) * 0.045f);
        in_fire = 1;
        state_update(dt); game_update(dt);
        if (health < 55) health = 82; // keep demo alive for screenshot
    }
    for (int i = 0; i < 14; i++) spawn_enemy(i % 7, i * TAU_F / 14 + 0.4f, 62 + (i % 4) * 22);
    for (int i = 0; i < 26; i++) { t += dt; state_update(dt); game_update(dt); }
    flash_t = 0; shake_t = 0; render_scene(t); render_ui(t);
    write_ppm("ringwarden-gameplay.ppm");
    printf("IMPROVEMENTS sniper=%d carrier=%d nova_gun=%d wave_mod=%d\n",EN_SNIPER,EN_CARRIER,GUN_NOVA,wave_mod);
    printf("gameplay enemies=%d bullets=%d parts=%d score=%d health=%.0f\n",
           count_enemies(), count_bullets(), count_parts(), score, health);
    // boss wave 5, 6s
    reset_run(); state = ST_PLAY; start_wave(5); aud_intensity = 2;
    bombs = 2; score = 36100; combo = 17; combo_t = 2.8f;
    for (int i = 0; i < 360; i++) {
        t += dt;
        ship_target = ang_wrap(ship_target + cosf(t * 1.3f) * 0.05f);
        in_fire = 1;
        state_update(dt); game_update(dt);
        if (health < 60) health = 88;
    }
    for (int i = 0; i < 8; i++) spawn_enemy(i % 5, i * TAU_F / 8 + 0.9f, 84 + (i % 3) * 24);
    for (int i = 0; i < 20; i++) { t += dt; state_update(dt); game_update(dt); }
    flash_t = 0; shake_t = 0; render_scene(t); render_ui(t);
    write_ppm("ringwarden-boss.ppm");
    printf("boss hp=%d/%d enemies=%d bullets=%d parts=%d\n",
           boss_hp, boss_hp_max, count_enemies(), count_bullets(), count_parts());
    // render bench: worst-case-ish scene, 600 frames
    for (int i = 0; i < 40; i++) spawn_enemy(i % 5, rndf() * TAU_F, 50 + rndf() * 100);
    for (int i = 0; i < 300; i++) explode(CX, CY, 1, 255, 180, 90, 160);
    in_fire = 1;
    double bench_ms = 0;
    for (int i = 0; i < 600; i++) {
        t += dt;
        game_update(dt);
        // host clock via clock()
        extern long clock(void);
        long c0 = clock();
        flash_t = 0; shake_t = 0; render_scene(t); render_ui(t);
        long c1 = clock();
        bench_ms += (double)(c1 - c0) * 1000.0 / 1000000.0;
        if (count_enemies() < 30) spawn_enemy(pick_enemy_type(), rndf() * TAU_F, 60 + rndf() * 80);
    }
    printf("host render bench avg=%.3f ms/frame (x86, not device) enemies=%d parts=%d\n",
           bench_ms / 600, count_enemies(), count_parts());
    // audio render sanity
    static float abuf[24000];
    aud_mode = 0; aud_intensity = 1; ev_boom++; ev_zap++;
    audio_render(abuf, 24000);
    float peak = 0, rms = 0;
    for (int i = 0; i < 24000; i++) { float a = fabsf(abuf[i]); if (a > peak) peak = a; rms += abuf[i] * abuf[i]; }
    printf("audio 1s peak=%.3f rms=%.3f\n", peak, sqrtf(rms / 24000));
    return 0;
}
#endif

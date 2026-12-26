// VAULTBREAKER — safe-cracking by feel for Guition JC3636F118C (ESP32-S31 knob)
// KNOB rotates the dial (shared knob_controls module, velocity-aware),
// haptic gate clicks sharpen near the correct number, reverse to set tumbler.
// TOUCH tools: stethoscope / x-ray / drill / listen. Gear = settings/launcher.
// 60fps: pre-rendered steel door bg memcpy + rotating numeral ring, capped
// particles, QSPI DMA double-buffer overlapped. Audio: synth clicks/clunks to
// PCM5100A jack + buzzer mirror. Host: -DVAULT_HOST renders preview PPMs.
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#ifndef VAULT_HOST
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
static inline void add_px(int x, int y, int r, int g, int b) {
    if ((unsigned)x >= W || (unsigned)y >= H) return;
    int cr, cg, cb; unpack(g_fb[y * W + x], &cr, &cg, &cb);
    g_fb[y * W + x] = C(cr + r, cg + g, cb + b);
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
        float x = cx + r * cosf(a), y = cy + r * sinf(a);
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

// ---------- dial body: baked once, not per frame ----------
// The dial disc shading (sqrtf+atan2f+cosf over a 276x276 box, ~59k disc
// px) was redrawn every frame: that alone was ~100ms of the 115ms frame
// (9fps title). It never changes shape -- only ticks/numerals/hub rotate --
// so bake it into bg_fb at its home position (180,186) and keep a sprite
// copy for the offset cases (door-open swing, shake), blitted by rows.
#define DIAL_R 137
#define DIAL_SZ (2 * (DIAL_R + 1))
static uint16_t *dial_sprite; // DIAL_SZ x DIAL_SZ, center at DIAL_R+1
static uint16_t *bg_clean;    // door bg without baked dial (open/shake)
static void render_dial_disc(uint16_t *dst, int dst_w, float cx, float cy) {
    for (int y = (int)(cy - 138); y < (int)(cy + 138); y++) {
        for (int x = (int)(cx - 138); x < (int)(cx + 138); x++) {
            float dx = x - cx, dy = y - cy;
            float d = sqrtf(dx * dx + dy * dy);
            if (d > 137) continue;
            float ang = atan2f(dy, dx);
            float sheen = 0.5f + 0.5f * cosf(ang - 2.2f); // fixed light source
            float base;
            int r, g, b;
            if (d > 112) { // numeral ring: dark steel
                base = 26 + 30 * sheen;
                r = (int)(base * 0.95f); g = (int)(base); b = (int)(base * 1.16f);
            } else if (d > 104) { // brass divider
                base = 96 + 92 * sheen;
                r = (int)base; g = (int)(base * 0.74f); b = (int)(base * 0.32f);
            } else { // inner face
                base = 44 + 52 * sheen - d * 0.16f;
                r = (int)(base * 0.98f); g = (int)(base * 1.02f); b = (int)(base * 1.14f);
            }
            if (d > 133) { r += 34; g += 32; b += 26; } // rim highlight
            dst[y * dst_w + x] = C(r, g, b);
        }
    }
}
static void blit_dial_sprite(float dcx, float cy) {
    if (!dial_sprite) return;
    for (int sy = 0; sy < DIAL_SZ; sy++) {
        int y = (int)cy - (DIAL_R + 1) + sy;
        if (y < 0 || y >= H) continue;
        float dy = sy - (DIAL_R + 1);
        float t = (float)DIAL_R * DIAL_R - dy * dy;
        if (t < 0) continue;
        int dx = (int)sqrtf(t);
        int sx0 = (DIAL_R + 1) - dx, sx1 = (DIAL_R + 1) + dx;
        int x0 = (int)dcx - dx, x1 = (int)dcx + dx;
        if (x0 < 0) { sx0 -= x0; x0 = 0; }
        if (x1 >= W) { sx1 -= x1 - (W - 1); x1 = W - 1; }
        if (x1 < x0) continue;
        memcpy(&g_fb[y * W + x0], &dial_sprite[sy * DIAL_SZ + sx0],
               (size_t)(x1 - x0 + 1) * 2);
    }
}

// ---------- background: pre-rendered steel vault door ----------
static void bg_prerender(void) {
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++) {
            float dx = x - CX, dy = y - CY;
            float d = sqrtf(dx * dx + dy * dy);
            float ang = atan2f(dy, dx);
            float n = vnoise(x * 0.02f, y * 0.02f) * 0.6f + vnoise(x * 0.09f + 5, y * 0.09f) * 0.4f;
            // brushed steel: radial shading + angular sheen + noise
            float sheen = 0.5f + 0.5f * cosf(ang - 2.2f);
            float base = 34 + 46 * sheen + n * 26 - d * 0.10f;
            int r = (int)(base * 0.92f), g = (int)(base * 0.97f), b = (int)(base * 1.10f);
            // concentric machined rings
            float ring = fabsf(fmodf(d, 26.0f) - 13.0f);
            if (ring > 12.2f) { r += 14; g += 15; b += 17; }
            if (d > 168 && d < 176) { r += 26; g += 24; b += 18; }       // outer rim
            if (d >= 176) { r = r / 3; g = g / 3; b = b / 3; }           // outside door
            float vig = clampf(1.12f - (d / 180.0f) * (d / 180.0f) * 0.55f, 0.25f, 1.0f);
            bg_fb[y * W + x] = C((int)(r * vig), (int)(g * vig), (int)(b * vig));
        }
    // bolts around rim + scratches
    uint16_t *save = g_fb; g_fb = bg_fb;
    for (int i = 0; i < 12; i++) {
        float a = i * TAU_F / 12 + 0.13f;
        float bx = CX + 162 * cosf(a), by = CY + 162 * sinf(a);
        disc(bx, by, 7, C(52, 56, 64));
        disc(bx - 2, by - 2, 3, C(120, 128, 140));
        glow_line(bx - 4, by, bx + 4, by, 20, 22, 26, 1.0f);
    }
    for (int i = 0; i < 46; i++) {
        float a = rndf() * TAU_F, rr = 60 + rndf() * 105;
        float x = CX + rr * cosf(a), y = CY + rr * sinf(a);
        float la = rndf() * TAU_F, len = 6 + rndf() * 26;
        glow_line(x, y, x + len * cosf(la), y + len * sinf(la), 90, 96, 106, 0.35f);
    }
    g_fb = save;
    // bake dial body into bg at home (CX, CY+6); keep clean door + sprite
    // for open/shake offsets. PSRAM on device, malloc on host.
#ifndef VAULT_HOST
    if (!bg_clean) bg_clean = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
    if (!dial_sprite) dial_sprite = heap_caps_malloc(DIAL_SZ * DIAL_SZ * 2, MALLOC_CAP_SPIRAM);
#else
    if (!bg_clean) bg_clean = malloc(W * H * 2);
    if (!dial_sprite) dial_sprite = malloc(DIAL_SZ * DIAL_SZ * 2);
#endif
    if (bg_clean) memcpy(bg_clean, bg_fb, W * H * 2);
    if (dial_sprite) render_dial_disc(dial_sprite, DIAL_SZ, DIAL_R + 1, DIAL_R + 1);
    render_dial_disc(bg_fb, W, CX, CY + 6);
}

// ---------- audio: simple synth clicks/clunks (24k mono -> 48k jack) ----------
#define AUD_SR 24000.0f
static volatile int aud_mode;        // 0 music+sfx 1 sfx 2 mute
static volatile int aud_vol_pct = 100;
static volatile int buzzer_on = 1;
static volatile int aud_underruns, aud_peak_milli, aud_wr_fail;
// events: click freq encodes proximity, others are counters
static volatile int ev_click_freq, ev_clunk, ev_scrape, ev_alarm, ev_fanfare, ev_beep, ev_coin;
static volatile int aud_tension; // 0..100 guard tension for jack heartbeat
static volatile int ev_beep_freq = 880;
static uint32_t aud_rng = 22222u;
static inline float aud_noise(void) {
    aud_rng ^= aud_rng << 13; aud_rng ^= aud_rng >> 17; aud_rng ^= aud_rng << 5;
    return ((aud_rng >> 8) & 0xFFFF) / 32768.0f - 1.0f;
}
static inline float soft_clip(float x) { return x / (1.0f + fabsf(x)); }
static float ck_env, ck_ph, ck_fr, cl_env, cl_ph, sc_env, sc_lp;
static float al_env, al_ph, bp_env, bp_ph, master_ramp;
static int seen_clunk, seen_scrape, seen_alarm, seen_fanfare, seen_beep, seen_coin;
static float heart_ph, coin_env, coin_ph; static int coin_left, coin_timer;
static int fan_idx, fan_timer;
static const float fan_notes[5] = {587.3f, 739.99f, 880.0f, 1174.7f, 1479.98f};
static void audio_engine_init(void) { master_ramp = 0; }
static void audio_render(float *out, int n) {
    if (ev_click_freq) { ck_fr = (float)ev_click_freq; ck_env = 0.85f; ck_ph = 0; ev_click_freq = 0; }
    if (ev_clunk != seen_clunk) { seen_clunk = ev_clunk; cl_env = 1.0f; cl_ph = 0; }
    if (ev_scrape != seen_scrape) { seen_scrape = ev_scrape; sc_env = 0.8f; }
    if (ev_alarm != seen_alarm) { seen_alarm = ev_alarm; al_env = 1.0f; }
    if (ev_fanfare != seen_fanfare) { seen_fanfare = ev_fanfare; fan_idx = 0; fan_timer = 0; }
    if (ev_beep != seen_beep) { seen_beep = ev_beep; bp_env = 0.8f; bp_ph = 0; }
    if (ev_coin != seen_coin) { seen_coin = ev_coin; coin_left = 18; coin_timer = 0; }
    for (int i = 0; i < n; i++) {
        float s = 0;
        if (ck_env > 0.001f) { // stethoscope click: short pitched tick + noise snap
            ck_ph += ck_fr / AUD_SR; if (ck_ph >= 1) ck_ph -= 1;
            s += (sinf(ck_ph * TAU_F) * 0.7f + aud_noise() * 0.5f) * ck_env * 0.42f;
            ck_env *= 0.986f;
        }
        if (cl_env > 0.001f) { // tumbler clunk: low thump
            cl_ph += 92.0f / AUD_SR; if (cl_ph >= 1) cl_ph -= 1;
            s += (sinf(cl_ph * TAU_F) * 0.9f + aud_noise() * 0.25f) * cl_env * 0.75f;
            cl_env *= 0.9986f;
        }
        if (sc_env > 0.001f) { // scrape: filtered noise
            float nz = aud_noise();
            sc_lp += 0.18f * (nz - sc_lp);
            s += sc_lp * sc_env * 0.5f;
            sc_env *= 0.9988f;
        }
        if (al_env > 0.001f) { // alarm warble
            al_ph += (740.0f + 260.0f * sinf(al_env * 40.0f)) / AUD_SR;
            if (al_ph >= 1) al_ph -= 1;
            s += sinf(al_ph * TAU_F) * al_env * 0.34f;
            al_env *= 0.99994f;
        }
        if (bp_env > 0.001f) {
            bp_ph += ev_beep_freq / AUD_SR; if (bp_ph >= 1) bp_ph -= 1;
            s += sinf(bp_ph * TAU_F) * bp_env * 0.34f;
            bp_env *= 0.9992f;
        }
        if (aud_tension > 35 && aud_mode == 0) { // guard heartbeat, faster as tension rises
            float rate = 0.9f + aud_tension / 55.0f;
            heart_ph += rate / AUD_SR; if (heart_ph >= 1) heart_ph -= 1;
            float beat = heart_ph < 0.09f ? sinf(heart_ph / 0.09f * PI_F) : 0;
            s += beat * 0.16f * (aud_tension / 100.0f);
        }
        if (coin_left > 0) { // coin cascade on vault open
            if (--coin_timer <= 0) { coin_timer = (int)(AUD_SR * 0.055f); coin_env = 0.55f; coin_ph = 0; coin_left--; }
        }
        if (coin_env > 0.001f) {
            coin_ph += (2100.0f + (coin_left % 5) * 260.0f) / AUD_SR; if (coin_ph >= 1) coin_ph -= 1;
            s += sinf(coin_ph * TAU_F) * coin_env * 0.22f; coin_env *= 0.996f;
        }
        if (fan_idx < 5) { // loot fanfare arpeggio
            if (--fan_timer <= 0) {
                fan_timer = (int)(AUD_SR * 0.16f);
                ev_beep_freq = (int)fan_notes[fan_idx++];
                bp_env = 0.9f; bp_ph = 0;
            }
        }
        if (master_ramp < 1.0f) master_ramp += 1.0f / (0.12f * AUD_SR);
        float v = (aud_mode == 2) ? 0.0f : soft_clip(s * 1.3f) * 0.92f
                * (aud_vol_pct / 100.0f) * (master_ramp > 1 ? 1 : master_ramp);
        out[i] = v;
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
#ifndef VAULT_HOST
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
enum { ST_TITLE, ST_HOWTO, ST_PLAY, ST_OPEN, ST_FAIL };
#define MAX_TUMBLERS 5
#define MAX_PART 256
#define VAULT_COUNT 8
typedef struct { const char *name; int tumblers; float tol; float time_s; int loot; int decoys; float guard_rate; const char *trait; int ar, ag, ab; } vault_t;
static const vault_t vaults[VAULT_COUNT] = {
    {"PIGGY BANK",    3, 3.0f, 120,   250, 0, 0.55f, "SLEEPY GUARD", 255,190,90},
    {"OFFICE SAFE",   3, 2.5f, 110,   900, 1, 0.70f, "DECOY CLICKS", 120,210,255},
    {"JEWELRY VAULT", 4, 2.0f, 105,  2400, 2, 0.85f, "GEM SENSOR", 255,120,180},
    {"BANK VAULT",    4, 1.6f,  95,  6500, 3, 1.00f, "PATROL SWEEPS", 140,255,190},
    {"FEDERAL RESERVE",5, 1.3f,  90, 18000, 4, 1.18f, "LASER GRID", 255,90,80},
    {"ORC BLACK VAULT",5, 1.0f,  80, 50000, 5, 1.40f, "BLACKOUT DIAL", 170,120,255},
    {"DIAMOND EXCHANGE",5,0.9f,  85, 85000, 5, 1.55f, "TWIN DECOYS", 120,240,255},
    {"THE ORC MINT",  5, 0.8f,  75,150000, 6, 1.75f, "MINT PATROL", 255,214,80},
};
typedef struct { int alive; float x, y, vx, vy, life, size; int r, g, b; } part_t;
static part_t parts[MAX_PART];
static int part_cursor;
static int state = ST_TITLE;
static float state_t, shake_t, flash_t, banner_t;
static char banner[40];
static int settings_open, bright_pct = 100;
static float osd_until; static char osd_text[40];
static int score, hi_score, unlocked = 1, cracked_total;
static int bank, stars_packed; // persistent progression (new NVS keys, old saves preserved)
static int run_perfect, run_slips, run_tools, last_rating, last_gem;
static float patrol_t, last_gate_dist;
static int star_of(int lv) { return (stars_packed >> (lv * 2)) & 3; }
static int level;                 // current vault index
static int combo[MAX_TUMBLERS];   // target numbers 0..99
static int combo_dir[MAX_TUMBLERS]; // +1 right (CW) / -1 left
static int decoy[MAX_TUMBLERS];
static int tumbler;               // current tumbler index
static int tumbler_set[MAX_TUMBLERS];
static float dial;                // dial position in numbers 0..100
static float dial_vel;            // numbers/sec (smoothed, for noise/suspicion)
static int last_move_dir;         // last detent direction this tumbler
static float wrong_travel;        // numbers travelled wrong way
static int gate_armed;            // in zone, correct dir, slow
static int reverse_count;         // detents reversed while armed
static float guard;               // 0..100 suspicion
static float time_left;
static int tools[4];              // steth, xray, drill, listen
static float steth_t, xray_t, listen_t, drill_flash_t;
static float open_t, loot_shown;
static int detents_sec;           // measured, for STATS
static int attract;
static void haptic(uint8_t effect, int min_gap_ms);
static void show_banner(const char *s) { snprintf(banner, sizeof(banner), "%s", s); banner_t = 2.2f; }
static void osd(const char *s, float t) { snprintf(osd_text, sizeof(osd_text), "%s", s); osd_until = t + 1.8f; }
static float num_dist(float a, float b) { // circular distance on 0..100 dial
    float d = fabsf(a - b);
    return d > 50 ? 100 - d : d;
}
static void spawn_part(float x, float y, float vx, float vy, float life, float size, int r, int g, int b) {
    part_t *p = &parts[part_cursor]; part_cursor = (part_cursor + 1) % MAX_PART;
    p->alive = 1; p->x = x; p->y = y; p->vx = vx; p->vy = vy;
    p->life = life; p->size = size; p->r = r; p->g = g; p->b = b;
}
static void burst(float x, float y, int n, int r, int g, int b, float spd) {
    for (int i = 0; i < n; i++) {
        float a = rndf() * TAU_F, v = spd * (0.25f + rndf());
        spawn_part(x, y, v * cosf(a), v * sinf(a), 0.5f + rndf() * 1.1f, 1 + rndf() * 2.2f, r, g, b);
    }
}
static int count_parts(void) { int n = 0; for (int i = 0; i < MAX_PART; i++) n += parts[i].alive; return n; }
static void start_vault(int lv) {
    level = lv;
    const vault_t *v = &vaults[lv];
    int dir = (rnd32() & 1) ? 1 : -1;
    for (int i = 0; i < MAX_TUMBLERS; i++) {
        combo[i] = (int)(rndf() * 100);
        combo_dir[i] = dir; dir = -dir;
        decoy[i] = (combo[i] + 18 + (int)(rndf() * 55)) % 100;
        tumbler_set[i] = 0;
    }
    tumbler = 0; gate_armed = 0; reverse_count = 0; wrong_travel = 0;
    last_move_dir = 0; guard = 0; time_left = v->time_s;
    tools[0] = 3 + (lv >= 4); tools[1] = 2 + (lv >= 6); tools[2] = 1; tools[3] = 3 + (lv >= 3);
    run_perfect = run_slips = run_tools = 0; last_rating = last_gem = 0; patrol_t = 0;
    steth_t = xray_t = listen_t = 0;
    state = ST_PLAY; state_t = 0;
    (void)v;
}
static void tumbler_clunk(float t) {
    tumbler_set[tumbler] = 1;
    ev_clunk++; buzz(180, 90); buzz(90, 120);
    haptic(14, 0); // strong click
    burst(CX, 64, 26, 255, 214, 90, 90);
    score += 150 * (level + 1);
    char buf[40];
    snprintf(buf, sizeof(buf), "TUMBLER %d SET", tumbler + 1);
    osd(buf, t);
    tumbler++; gate_armed = 0; reverse_count = 0; wrong_travel = 0; last_move_dir = 0;
    if (tumbler >= vaults[level].tumblers) {
        state = ST_OPEN; state_t = 0; open_t = 0; loot_shown = 0;
        ev_fanfare++;
        const int bf[] = {587, 740, 880, 1175}, bm[] = {110, 110, 110, 260};
        buzz_seq(bf, bm, 4);
        haptic(10, 0);
        int bonus = (int)time_left * 10 + (int)(100 - guard) * 5;
        last_rating = 1 + (time_left > vaults[level].time_s * 0.25f) + (guard < 35);
        last_gem = guard < 20 ? vaults[level].loot / 5 : guard < 45 ? vaults[level].loot / 10 : 0;
        score += vaults[level].loot / 10 + bonus + last_gem / 10;
        bank += vaults[level].loot / 10 + bonus + last_gem / 10;
        if (last_rating > star_of(level)) {
            stars_packed &= ~(3 << (level * 2));
            stars_packed |= last_rating << (level * 2);
        }
        ev_coin++;
        if (score > hi_score) hi_score = score;
        cracked_total++;
        if (level + 2 > unlocked && unlocked < VAULT_COUNT) unlocked = level + 2;
    }
}
static void fail_vault(const char *why) {
    state = ST_FAIL; state_t = 0; shake_t = 0.7f; flash_t = 0.5f;
    ev_alarm++; buzz(740, 300); buzz(520, 300); buzz(740, 420);
    haptic(12, 0);
    show_banner(why);
    bank += score / 4; // consolation: progress always banks
    if (score > hi_score) hi_score = score;
}
// one detent of dial movement; dir +1 = clockwise/right
static void dial_detent(int dir, float gain, float t) {
    if (state != ST_PLAY) return;
    float step = dir * gain; // numbers
    dial += step;
    while (dial >= 100) dial -= 100;
    while (dial < 0) dial += 100;
    const vault_t *v = &vaults[level];
    float dist = num_dist(dial, (float)combo[tumbler]);
    float decoy_dist = num_dist(dial, (float)decoy[tumbler]);
    int correct_dir = (dir == combo_dir[tumbler]);
    // feedback: click pitch/sharpness rises near gate; decoy gives false click
    float prox = clampf(1.0f - dist / 22.0f, 0, 1);
    float dprox = (v->decoys > tumbler) ? clampf(1.0f - decoy_dist / 10.0f, 0, 1) : 0;
    float amp = steth_t > 0 ? 1.0f : 0.55f;
    int freq = (int)(700 + 1900 * prox * prox + 500 * dprox);
    ev_click_freq = freq;
    if (prox > 0.55f || dprox > 0.7f) buzz(freq, 14);
    haptic(dprox > 0.85f ? 7 : prox > 0.92f ? 4 : prox > 0.75f ? 3 : prox > 0.45f ? 2 : 1,
           prox > 0.8f ? 22 : prox > 0.45f ? 34 : 50); // graduated feel, decoy = dull thud
    (void)amp;
    // noise: fast spinning raises guard
    if (gain > 1.6f) guard += (gain - 1.6f) * 0.55f * v->guard_rate;
    if (gate_armed) {
        if (dir != combo_dir[tumbler]) {
            reverse_count++;
            if (reverse_count >= 2 && dist <= v->tol + 2.0f) { last_gate_dist = dist; if (dist <= v->tol * 0.5f) run_perfect++; tumbler_clunk(t); return; }
            if (dist > v->tol + 3.0f) { gate_armed = 0; reverse_count = 0; ev_scrape++; }
        } else if (dist > v->tol + 1.5f) {
            gate_armed = 0; reverse_count = 0; run_slips++; // overshoot
            ev_scrape++; guard += 1.2f; haptic(7, 0);
        }
    } else if (correct_dir && dist <= v->tol && gain <= 1.6f) {
        gate_armed = 1; reverse_count = 0;
        ev_click_freq = 3200; buzz(2400, 30); haptic(4, 0);
        osd("GATE - REVERSE TO SET", t); haptic(4, 0);
    }
    if (!correct_dir && !gate_armed) {
        wrong_travel += gain;
        if (wrong_travel > 14) { // wrong-way travel resets progress + suspicion
            wrong_travel = 0; guard += 4.0f * v->guard_rate;
            ev_scrape++; osd("WRONG WAY", t);
        }
    } else if (correct_dir) {
        wrong_travel = 0;
    }
    last_move_dir = dir;
}
static void use_tool(int tool, float t) {
    if (state != ST_PLAY || tools[tool] <= 0) { buzz(220, 60); return; }
    run_tools++;
    if (tool == 0) { tools[0]--; steth_t = 6.0f; osd("STETHOSCOPE ON", t); buzz(1568, 60); }
    else if (tool == 1) { tools[1]--; xray_t = 2.2f; osd("X-RAY PULSE", t); buzz(2093, 80); flash_t = 0.18f; }
    else if (tool == 2) { // drill: skip tumbler, loud
        tools[2]--; drill_flash_t = 0.8f; shake_t = 0.5f;
        guard += (steth_t > 0 ? 15.0f : 26.0f) * vaults[level].guard_rate; // stethoscope muffles drill
        ev_scrape++; ev_alarm++;
        osd(steth_t > 0 ? "MUFFLED DRILL!" : "DRILLING!", t);
        tumbler_clunk(t);
    } else { // listen: direction + rough distance beeps
        tools[3]--; listen_t = 2.0f;
        float dist = num_dist(dial, (float)combo[tumbler]);
        int f = dist < 6 ? 2093 : dist < 16 ? 1568 : dist < 32 ? 1175 : 880;
        ev_beep_freq = f; ev_beep++; buzz(f, 120);
        char buf[40];
        snprintf(buf, sizeof(buf), "TURN %s - %s", combo_dir[tumbler] > 0 ? "RIGHT" : "LEFT",
                 dist < 6 ? "VERY CLOSE" : dist < 16 ? "CLOSE" : dist < 32 ? "NEAR" : "FAR");
        osd(buf, t);
    }
}
static void game_update(float dt, float t) {
    state_t += dt;
    if (banner_t > 0) banner_t -= dt;
    if (shake_t > 0) shake_t -= dt;
    if (flash_t > 0) flash_t -= dt;
    if (steth_t > 0) steth_t -= dt;
    if (xray_t > 0) xray_t -= dt;
    if (listen_t > 0) listen_t -= dt;
    if (drill_flash_t > 0) drill_flash_t -= dt;
    dial_vel *= 0.90f;
    for (int i = 0; i < MAX_PART; i++) {
        part_t *p = &parts[i];
        if (!p->alive) continue;
        p->life -= dt;
        if (p->life <= 0) { p->alive = 0; continue; }
        p->x += p->vx * dt; p->y += p->vy * dt;
        p->vy += 130 * dt; p->vx *= 0.985f; p->vy *= 0.99f;
    }
    if (state == ST_TITLE) {
        dial += dt * 7.0f; if (dial >= 100) dial -= 100; // attract spin
        if ((int)(t * 2) != (int)((t - dt) * 2) && rndf() < 0.4f)
            burst(CX + (rndf() - 0.5f) * 220, 90 + rndf() * 60, 4, 255, 214, 120, 36);
    } else if (state == ST_PLAY) {
        time_left -= dt;
        patrol_t += dt; if (patrol_t > 18.0f) patrol_t -= 18.0f;
        int sweep = patrol_t > 12.0f && patrol_t < 15.5f;
        float decay = guard > 70 ? 0.22f : sweep ? 0.10f : 0.72f;
        guard -= dt * decay; if (guard < 0) guard = 0;
        if (sweep && fabsf(dial_vel) > 55.0f) guard += dt * 2.4f * vaults[level].guard_rate;
        aud_tension = (int)guard;
        if (time_left <= 0) fail_vault("TIME UP - ALARM");
        else if (guard >= 100) fail_vault("GUARD CAUGHT YOU");
    } else if (state == ST_OPEN) {
        aud_tension = 0;
        open_t = clampf(open_t + dt * 0.55f, 0, 1);
        loot_shown = lerpf(loot_shown, (float)vaults[level].loot, dt * 2.2f);
        if (rndf() < 0.55f)
            spawn_part(CX + (rndf() - 0.5f) * 190, CY + 40 + rndf() * 70,
                       (rndf() - 0.5f) * 46, -50 - rndf() * 90, 0.9f + rndf(),
                       1.4f + rndf() * 2.4f, 255, 214, 80);
    }
}
static void panel(int x, int y, int w, int h) {
    // was per-pixel blend_px (title panel 284x88=25k, settings 66k px);
    // a=205/255 was near-opaque anyway, so solid span fill looks the same
    rect(x, y, w, h, C(10, 18, 40));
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
static void draw_dial(float t) {
    float cx = CX, cy = CY + 6;
    float shake = shake_t > 0 ? (rndf() - 0.5f) * 7 * shake_t : 0;
    cx += shake; cy += shake * 0.6f;
    float open = (state == ST_OPEN) ? open_t : 0;
    float door_x = cx - open * 215.0f; // door swings left off-screen
    // loot glow behind door
    if (open > 0.02f) {
        disc(cx, cy, 128, C(46, 34, 10));
        ring_glow(cx, cy, 118, 16, 255, 196, 70, 0.55f * open);
        disc(cx, cy + 34, 62, C(120, 88, 26));
        for (int i = 0; i < 26; i++) {
            float a = hash2(i, 7) * TAU_F, rr = hash2(i, 13) * 96;
            disc(cx + rr * cosf(a), cy + 26 + rr * 0.55f * sinf(a), 7, C(232, 190, 74));
            disc(cx + rr * cosf(a) - 2, cy + 24 + rr * 0.55f * sinf(a), 2.6f, C(255, 240, 170));
        }
        // gem sparkles
        for (int i = 0; i < 7; i++) {
            float gx = cx - 80 + hash2(i, 21) * 160, gy = cy - 26 + hash2(i, 29) * 90;
            int cols[3][3] = {{255,80,110},{90,230,255},{140,255,170}};
            disc(gx, gy, 5, C(cols[i % 3][0], cols[i % 3][1], cols[i % 3][2]));
        }
    }
    float dcx = door_x;
    // dial body: baked into bg at home; sprite-blit only when offset
    // (door swinging open or shaking). See render_dial_disc.
    if (state == ST_OPEN || shake != 0) blit_dial_sprite(dcx, cy);
    // tick marks + numerals rotate with dial; number n at angle from dial pos
    for (int n = 0; n < 100; n++) {
        float frac = (n - dial) / 100.0f;
        float a = -PI_F / 2 + frac * TAU_F;
        float ca = cosf(a), sa = sinf(a);
        int major = (n % 5 == 0);
        float r0 = major ? 128 : 129.5f, r1 = 133;
        int br = major ? 225 : 130;
        glow_line(dcx + r0 * ca, cy + r0 * sa, dcx + r1 * ca, cy + r1 * sa,
                  br, br - 8, br - 34, major ? 0.95f : 0.6f);
        if (n % 10 == 0) {
            char buf[4]; snprintf(buf, sizeof(buf), "%d", n);
            float nx = dcx + 124 * ca, ny = cy + 124 * sa;
            // keep numerals upright, centered on ring (inside ticks)
            draw_text_c((int)nx, (int)ny - 4, buf, 1, 245, 232, 200);
        }
    }
    // per-vault accent ring + laser grid on high-security vaults
    arc_glow(dcx, cy, 141, 0, TAU_F, vaults[level].ar, vaults[level].ag, vaults[level].ab, 0.55f);
    if (level >= 4 && state == ST_PLAY) {
        float lp = 0.35f + 0.3f * sinf(t * 5.0f);
        for (int i = 0; i < 3; i++) {
            float a = t * 0.35f + i * TAU_F / 3;
            glow_line(dcx + 96 * cosf(a), cy + 96 * sinf(a), dcx + 138 * cosf(a), cy + 138 * sinf(a),
                      255, 60, 70, lp);
        }
    }
    // x-ray zone reveal
    if (xray_t > 0 && state == ST_PLAY) {
        float frac = (combo[tumbler] - dial) / 100.0f;
        float a = -PI_F / 2 + frac * TAU_F;
        float tol_a = vaults[level].tol / 100.0f * TAU_F;
        arc_glow(dcx, cy, 124, a - tol_a, a + tol_a, 90, 255, 170, 1.1f);
        arc_glow(dcx, cy, 108, a - tol_a, a + tol_a, 90, 255, 170, 0.7f);
        float dfrac = (decoy[tumbler] - dial) / 100.0f;
        float da = -PI_F / 2 + dfrac * TAU_F;
        arc_glow(dcx, cy, 116, da - tol_a, da + tol_a, 255, 80, 80, 0.9f); // decoy marked red
    }
    // fixed marker at top
    float mx = dcx, my = cy - 140;
    float txs[3] = {mx - 9, mx + 9, mx}, tys[3] = {my - 4, my - 4, my + 11};
    poly_fill(txs, tys, 3, gate_armed ? C(120, 255, 170) : C(255, 196, 70));
    // hub + handle spokes
    disc(dcx, cy, 34, C(58, 62, 72));
    ring_glow(dcx, cy, 34, 4, 210, 180, 110, 0.8f);
    for (int i = 0; i < 3; i++) {
        float a = dial / 100.0f * TAU_F + i * TAU_F / 3;
        glow_line(dcx + 12 * cosf(a), cy + 12 * sinf(a),
                  dcx + 52 * cosf(a), cy + 52 * sinf(a), 196, 168, 104, 0.95f);
        disc(dcx + 54 * cosf(a), cy + 54 * sinf(a), 8, C(120, 96, 52));
        disc(dcx + 52 * cosf(a), cy + 52 * sinf(a) - 2, 3, C(235, 205, 140));
    }
    disc(dcx, cy, 13, C(140, 112, 62));
    disc(dcx - 3, cy - 3, 5, C(240, 214, 150));
    // current reading
    if (state == ST_PLAY || state == ST_TITLE) {
        char buf[8]; snprintf(buf, sizeof(buf), "%02d", ((int)lroundf(dial)) % 100);
        draw_text_c((int)dcx, (int)cy + 66, buf, 3, 255, 240, 205);
    }
    // stethoscope waveform
    if (steth_t > 0 && state == ST_PLAY) {
        float dist = num_dist(dial, (float)combo[tumbler]);
        float amp = clampf(1.0f - dist / 26.0f, 0.08f, 1.0f) * 20;
        for (int x = 96; x < 264; x += 3) {
            float ph = (x - 96) * 0.16f - t * 22;
            float y = 322 + sinf(ph) * amp * (0.4f + 0.6f * fabsf(sinf(ph * 0.23f)));
            add_px(x, (int)y, 120, 255, 190);
            add_px(x, (int)y + 1, 60, 170, 120);
        }
        draw_text_c(180, 296, "STETHOSCOPE", 1, 140, 255, 200);
        rect(110, 306, 140, 6, C(30, 50, 44));
        rect(110, 306, (int)(140 * clampf(1.0f - dist / 30.0f, 0, 1)), 6, C(120, 255, 190));
    }
    (void)t;
}
static void draw_tools(void) {
    static const char *names[4] = {"STETH", "XRAY", "DRILL", "LISTEN"};
    static const int tpos[4][2] = {{56,262},{56,150},{304,262},{304,150}};
    for (int i = 0; i < 4; i++) {
        int x = tpos[i][0], y = tpos[i][1];
        int active = (i == 0 && steth_t > 0) || (i == 1 && xray_t > 0) || (i == 3 && listen_t > 0);
        disc(x, y, 21, tools[i] > 0 ? C(24, 34, 52) : C(22, 22, 26));
        ring_glow(x, y, 21, 3, active ? 120 : 210, active ? 255 : 180, active ? 170 : 90,
                  tools[i] > 0 ? 0.9f : 0.25f);
        draw_text_c(x, y - 8, names[i], 1, tools[i] > 0 ? 240 : 110, tools[i] > 0 ? 232 : 110, 200);
        char buf[4]; snprintf(buf, sizeof(buf), "x%d", tools[i]);
        draw_text_c(x, y + 3, buf, 1, 255, 214, 120);
    }
}
static void draw_hud(float t) {
    char buf[48];
    const vault_t *v = &vaults[level];
    snprintf(buf, sizeof(buf), "%s", v->name);
    draw_text_c(180, 14, buf, 2, 240, 226, 190);
    // tumbler lights
    for (int i = 0; i < v->tumblers; i++) {
        int x = 180 + (i - (v->tumblers - 1) / 2) * 26 - ((v->tumblers % 2 == 0) ? 13 : 0);
        int set = tumbler_set[i];
        int cur = (i == tumbler && state == ST_PLAY);
        disc(x, 44, 8, set ? C(90, 230, 140) : cur ? C(255, 196, 70) : C(52, 56, 66));
        if (cur) ring_glow(x, 44, 11, 3, 255, 214, 90, 0.6f + 0.4f * sinf(t * 6));
    }
    if (state == ST_PLAY) {
        snprintf(buf, sizeof(buf), "TURN %s", combo_dir[tumbler] > 0 ? "RIGHT >" : "< LEFT");
        draw_text_c(180, 58, buf, 2, gate_armed ? 140 : 255, gate_armed ? 255 : 226, gate_armed ? 180 : 170);
        // timer arc left, guard arc right
        float tf = clampf(time_left / v->time_s, 0, 1);
        arc_glow(CX, CY, 171, PI_F * 0.74f, PI_F * 0.74f + PI_F * 0.5f * tf,
                 tf > 0.25f ? 120 : 255, tf > 0.25f ? 220 : 80, 160, 0.95f);
        float gf = clampf(guard / 100.0f, 0, 1);
        arc_glow(CX, CY, 171, -PI_F * 0.26f, -PI_F * 0.26f + PI_F * 0.5f * gf,
                 255, (int)(190 - 130 * gf), 60, 0.95f);
        draw_text_c(52, 214, "TIME", 1, 160, 230, 200);
        draw_text_c(308, 214, guard > 70 ? "HUNTING" : (patrol_t > 12 && patrol_t < 15.5f) ? "SWEEP!" : guard > 35 ? "ALERT" : "GUARD",
                    1, 255, guard > 70 ? 90 : 180, 120);
        snprintf(buf, sizeof(buf), "%s", vaults[level].trait);
        draw_text_c(180, 76, buf, 1, vaults[level].ar, vaults[level].ag, vaults[level].ab);
        snprintf(buf, sizeof(buf), "%d", (int)ceilf(time_left));
        draw_text_c(52, 226, buf, 2, 235, 250, 240);
        draw_tools();
    }
    if (state == ST_PLAY) {
        char hist[40] = "SET:";
        for (int i = 0; i < tumbler && i < MAX_TUMBLERS; i++) {
            char b2[8]; snprintf(b2, sizeof(b2), " %02d", combo[i]); strcat(hist, b2);
        }
        if (tumbler == 0) snprintf(hist, sizeof(hist), "PERFECT %d SLIP %d", run_perfect, run_slips);
        draw_text_c(180, 322, hist, 1, 170, 200, 225);
    }
    snprintf(buf, sizeof(buf), "S%d BANK %d", score, bank);
    draw_text_c(180, 334, buf, 2, 255, 232, 180);
    if (banner_t > 0) {
        float f = clampf(banner_t, 0, 1);
        draw_text_c(180, 84, banner, 3, (int)(255 * f), (int)(232 * f), (int)(170 * f));
    }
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
static void render_scene(float t) {
    // bg_fb has the dial baked at home; when it moves (open/shake) start
    // from the clean door so no ghost dial shows behind the sprite
    memcpy(g_fb, (shake_t > 0 || state == ST_OPEN) && bg_clean ? bg_clean : bg_fb,
           W * H * 2);
    draw_dial(t);
    for (int i = 0; i < MAX_PART; i++) {
        part_t *p = &parts[i];
        if (!p->alive) continue;
        float f = clampf(p->life, 0, 1);
        disc(p->x, p->y, p->size, C((int)(p->r * f), (int)(p->g * f), (int)(p->b * f)));
    }
    if (flash_t > 0) {
        int a = (int)(clampf(flash_t, 0, 1) * 90);
        for (int i = 0; i < W * H; i += 2) {
            int r, g, b; unpack(g_fb[i], &r, &g, &b);
            g_fb[i] = C(r + a, g + a, b + a / 2);
        }
    }
    if (drill_flash_t > 0) draw_text_c(180, 120, "DRILLING!", 4, 255, 170, 80);
}
static void render_ui(float t) {
    char buf[56];
    if (state == ST_TITLE) {
        draw_text_c(180, 40, "VAULT", 5, 90, 64, 20);
        draw_text_c(180, 38, "VAULT", 5, 255, 220, 140);
        draw_text_c(180, 78, "BREAKER", 5, 90, 64, 20);
        draw_text_c(180, 76, "BREAKER", 5, 255, 232, 175);
        panel(38, 248, 284, 88);
        draw_text_c(180, 256, "TURN KNOB - FEEL THE GATE", 2, 240, 232, 205);
        draw_text_c(180, 276, "REVERSE TO SET TUMBLER", 2, 200, 225, 255);
        draw_text_c(180, 296, "TOUCH TOOLS - DONT WAKE GUARD", 1, 255, 205, 150);
        if ((int)(t * 1.6f) & 1) draw_text_c(180, 314, "TOUCH TO CRACK", 2, 255, 240, 170);
        snprintf(buf, sizeof(buf), "HI %d BANK %d CRACKED %d", hi_score, bank, cracked_total);
        draw_text_c(180, 222, buf, 2, 255, 214, 90);
        snprintf(buf, sizeof(buf), "VAULT %d/%d %s", level + 1, unlocked, vaults[level].name);
        {
            char st[8] = "---"; for (int i = 0; i < star_of(level); i++) st[i] = '*';
            snprintf(buf, sizeof(buf), "$%d %s %s", vaults[level].loot, vaults[level].trait, st);
            draw_text_c(180, 140, buf, 1, 255, 214, 120);
        }
        draw_text_c(180, 118, buf, 2, 210, 225, 245);
        draw_text_c(180, 168, "KNOB PICKS VAULT", 1, 150, 170, 200);
    } else if (state == ST_HOWTO) {
        panel(30, 52, 300, 256);
        draw_text_c(180, 64, "HOW TO CRACK", 3, 255, 232, 175);
        draw_text_c(180, 104, "1 TURN THE WAY IT SAYS", 2, 235, 240, 250);
        draw_text_c(180, 128, "2 CLICKS SHARPEN NEAR GATE", 2, 235, 240, 250);
        draw_text_c(180, 152, "3 STOP IN ZONE - REVERSE", 2, 140, 255, 190);
        draw_text_c(180, 176, "FAST SPIN + DRILL WAKE GUARD", 2, 255, 190, 130);
        draw_text_c(180, 200, "DECOY GATES CLICK TOO", 2, 255, 170, 150);
        draw_text_c(180, 224, "STETH XRAY DRILL LISTEN", 2, 190, 225, 255);
        draw_text_c(180, 246, "GUARD SWEEPS - FREEZE FAST SPIN", 1, 255, 190, 130);
        if ((int)(t * 1.6f) & 1) draw_text_c(180, 268, "TOUCH TO START", 3, 255, 240, 170);
    } else if (state == ST_PLAY) {
        draw_hud(t);
    } else if (state == ST_OPEN) {
        draw_hud(t);
        draw_text_c(180, 96, "VAULT OPEN!", 4, 255, 232, 150);
        snprintf(buf, sizeof(buf), "$%d", (int)loot_shown);
        {
            char st[8] = "---"; for (int i = 0; i < last_rating; i++) st[i] = '*';
            snprintf(buf, sizeof(buf), "%s GEM +$%d BANK %d", st, last_gem, bank);
            draw_text_c(180, 176, buf, 2, 150, 255, 210);
            snprintf(buf, sizeof(buf), "$%d", (int)loot_shown);
        }
        draw_text_c(180, 138, buf, 5, 255, 214, 80);
        if (open_t >= 1 && state_t > 1.4f && ((int)(t * 1.6f) & 1))
            draw_text_c(180, 300, level + 1 < VAULT_COUNT ? "TOUCH - NEXT VAULT" : "TOUCH - PLAY AGAIN", 2, 235, 250, 235);
    } else if (state == ST_FAIL) {
        panel(40, 104, 280, 164);
        draw_text_c(180, 122, "BUSTED!", 5, 255, 120, 100);
        snprintf(buf, sizeof(buf), "SCORE %d  HI %d", score, hi_score);
        draw_text_c(180, 172, buf, 3, 240, 245, 250);
        snprintf(buf, sizeof(buf), "VAULTS CRACKED %d", cracked_total);
        draw_text_c(180, 204, buf, 2, 255, 214, 130);
        if (state_t > 1.2f && ((int)(t * 1.6f) & 1))
            draw_text_c(180, 236, "TOUCH TO RETRY", 2, 220, 245, 255);
    }
    if (!settings_open) draw_gear(304, 62);
    if (settings_open) draw_settings();
    if (t < osd_until) draw_text_c(180, 316, osd_text, 2, 255, 240, 190);
}

// ---------- input / state transitions (shared host+device) ----------
#ifndef VAULT_HOST
static void save_settings(void);
static void save_hi(void);
static int goto_launcher(void);
static void set_brightness(int pct);
#else
static void save_settings(void) {}
static void save_hi(void) {}
static int goto_launcher(void) { return 0; }
static void haptic(uint8_t e, int g) { (void)e; (void)g; }
static void set_brightness(int p) { (void)p; }
#endif
static const int tool_pos[4][2] = {{56,262},{56,150},{304,262},{304,150}};
static void handle_input(int detents, int detent_rate, int touching, int tx, int ty,
                         int touch_edge, float dt, float t) {
    (void)dt;
    detents_sec = detent_rate;
    if (settings_open) {
        if (detents) {
            aud_vol_pct += detents * 5;
            if (aud_vol_pct < 0) aud_vol_pct = 0;
            if (aud_vol_pct > 100) aud_vol_pct = 100;
            buzz(900 + aud_vol_pct * 9, 24); save_settings();
        }
        if (touch_edge) {
            if (ty > 100 && ty < 136) { // volume -/+
                aud_vol_pct += (tx < 180 ? -10 : 10);
                if (aud_vol_pct < 0) aud_vol_pct = 0;
                if (aud_vol_pct > 100) aud_vol_pct = 100;
                buzz(900 + aud_vol_pct * 9, 30); save_settings();
            } else if (ty >= 136 && ty < 160) { aud_mode = (aud_mode + 1) % 3; buzz(1175, 40); save_settings(); }
            else if (ty >= 160 && ty < 184) { buzzer_on = !buzzer_on; buzz(1175, 40); save_settings(); }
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
        return;
    }
    if (touch_edge && tx > 282 && ty < 88) { settings_open = 1; buzz(880, 30); return; }
    if (state == ST_TITLE) {
        if (detents) {
            level += (detents > 0 ? 1 : -1);
            if (level < 0) level = 0;
            if (level > unlocked - 1) level = unlocked - 1;
            if (level > VAULT_COUNT - 1) level = VAULT_COUNT - 1;
            buzz(700 + level * 120, 26); haptic(1, 30);
        }
        if (touch_edge) { state = ST_HOWTO; state_t = 0; buzz(1175, 40); }
        return;
    }
    if (state == ST_HOWTO) {
        if (touch_edge && state_t > 0.25f) { score = 0; start_vault(level); }
        return;
    }
    if (state == ST_OPEN) {
        if (touch_edge && open_t >= 1 && state_t > 1.2f) {
            save_hi();
            if (level + 1 < VAULT_COUNT) start_vault(level + 1);
            else { state = ST_TITLE; state_t = 0; }
        }
        return;
    }
    if (state == ST_FAIL) {
        if (touch_edge && state_t > 1.0f) { save_hi(); score = 0; start_vault(level); }
        return;
    }
    // ST_PLAY
    if (detents) {
        // velocity-aware gain (curve preserved, capped at 4.0):
        // slow = 1 number/detent precise, fast spin multiplies for sweeps.
        // detent_rate now kc smoothed det/s (was 250ms window count).
        float gain = detent_rate <= 14 ? 1.0f
                   : detent_rate <= 28 ? 1.8f
                   : detent_rate <= 45 ? 2.8f : 4.0f;
        int dir = detents > 0 ? 1 : -1;
        int n = detents > 0 ? detents : -detents;
        dial_vel = dir * gain * detent_rate;
        for (int i = 0; i < n; i++) dial_detent(dir, gain, t);
    }
    if (touch_edge) {
        for (int i = 0; i < 4; i++) {
            int dx = tx - tool_pos[i][0], dy = ty - tool_pos[i][1];
            if (dx * dx + dy * dy < 30 * 30) { use_tool(i, t); return; }
        }
        // tap dial center = listen-lite hint (free, weak)
        int dx = tx - 180, dy = ty - 186;
        if (dx * dx + dy * dy < 44 * 44) {
            float dist = num_dist(dial, (float)combo[tumbler]);
            int f = dist < 6 ? 2093 : dist < 16 ? 1568 : dist < 32 ? 1175 : 880;
            ev_beep_freq = f; ev_beep++;
        }
    }
    (void)touching;
}

#ifndef VAULT_HOST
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
// VAULTBREAKER dial sign (preserved from pair-order decode, ENC_DIR_SIGN -1
// where A-first = LEFT): CW knob turn = RIGHT = dial numbers INCREASE
// (combo_dir +1, dial_detent dir +1). CW pulses B, so app detents are the
// NEGATION of kc_encoder_poll(): CW -> kc -1 -> app +1 -> dial += gain;
// CCW -> kc +1 -> app -1 -> dial -= gain. Same negation for velocity/total.
// Gate/reverse-set logic in dial_detent() is unchanged.
// ---------- NVS ----------
static void load_nvs(void) {
    nvs_handle_t h;
    int32_t v;
    if (nvs_open("vaultbreaker", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "hi", &v) == ESP_OK) hi_score = v;
        if (nvs_get_i32(h, "unlocked", &v) == ESP_OK) unlocked = v;
        if (nvs_get_i32(h, "cracked", &v) == ESP_OK) cracked_total = v;
        if (nvs_get_i32(h, "bank", &v) == ESP_OK) bank = v;
        if (nvs_get_i32(h, "stars", &v) == ESP_OK) stars_packed = v;
        if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
        if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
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
    if (unlocked < 1) unlocked = 1;
    if (unlocked > VAULT_COUNT) unlocked = VAULT_COUNT;
    level = unlocked - 1;
    printf("NVS hi=%d unlocked=%d cracked=%d vol=%d mode=%d buzz=%d bright=%d\n",
           hi_score, unlocked, cracked_total, aud_vol_pct, aud_mode, buzzer_on, bright_pct);
}
static void save_settings(void) {
    nvs_handle_t h;
    if (nvs_open("vaultbreaker", NVS_READWRITE, &h) == ESP_OK) {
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
static void save_hi(void) {
    nvs_handle_t h;
    if (nvs_open("vaultbreaker", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "hi", hi_score);
    nvs_set_i32(h, "unlocked", unlocked);
    nvs_set_i32(h, "cracked", cracked_total);
    nvs_set_i32(h, "bank", bank);
    nvs_set_i32(h, "stars", stars_packed);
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
    printf("\n=== VAULTBREAKER knob safe-cracking ===\n");
    printf("Controls: knob=turn dial, reverse at gate=set tumbler, touch tools, gear=settings\n");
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
    g_fb = fb[0];
    bg_prerender();
    lcd_init();
    buzzer_init();
    i2c_init();
    launcher_escape_check(); // touch-held-at-boot -> factory launcher
    kc_encoder_init(); // shared module; sign mapping at poll site below
    xTaskCreatePinnedToCore(audio_task, "audio", 8192, NULL, 5, NULL, 1);
    attract = 1;
    state = ST_TITLE;
    printf("TITLE attract hi=%d unlocked=%d\n", hi_score, unlocked);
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
            printf("STATS fps=%d frame_ms avg=%.2f max=%.2f render_ms avg=%.2f max=%.2f state=%d level=%d score=%d tumbler=%d/%d dial=%.1f guard=%.0f patrol=%.1f bank=%d stars=%d time=%.0f detents=%ld det_rate=%d parts=%d audio=%d aud_under=%d aud_peak=%.2f aud_wr_fail=%d heap_int=%u heap_psram=%u\n",
                   frames, frame_ms_sum / frames, frame_ms_max,
                   render_ms_sum / frames, render_ms_max, state, level, score,
                   tumbler, vaults[level].tumblers, dial, guard, patrol_t, bank, star_of(level), time_left,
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
    bg_fb = malloc(W * H * 2);
    bg_prerender();
    audio_engine_init();
    hi_score = 12400; unlocked = 8; cracked_total = 7; level = 6; bank = 42000; stars_packed = 0x155 | (2 << 12);
    float dt = 1.0f / 60.0f, t = 0;
    // title attract
    state = ST_TITLE; dial = 37;
    for (int i = 0; i < 150; i++) { t += dt; game_update(dt, t); }
    render_scene(t); render_ui(t);
    write_ppm("vaultbreaker-title.ppm");
    // gameplay: bank vault, 2 tumblers set, stethoscope on, near gate
    score = 3200; start_vault(3);
    combo[0] = 24; combo[1] = 71; combo[2] = 42; combo[3] = 8;
    tumbler_set[0] = 1; tumbler_set[1] = 1; tumbler = 2;
    dial = 39.0f; guard = 34; time_left = 61; steth_t = 5;
    for (int i = 0; i < 90; i++) { t += dt; game_update(dt, t); dial += dt * 2.2f; }
    gate_armed = 0;
    render_scene(t); render_ui(t);
    write_ppm("vaultbreaker-dial.ppm");
    printf("dial state=%d tumbler=%d dial=%.1f target=%d guard=%.0f\n",
           state, tumbler, dial, combo[tumbler], guard);
    // vault open loot reveal
    start_vault(7);
    for (int i = 0; i < MAX_TUMBLERS; i++) tumbler_set[i] = 1;
    tumbler = 5; state = ST_OPEN; state_t = 2.0f; open_t = 0.82f;
    loot_shown = 142119; score = 18900; last_rating = 3; last_gem = 30000;
    for (int i = 0; i < 70; i++) { t += dt; game_update(dt, t); }
    open_t = 0.86f; state_t = 2.2f;
    render_scene(t); render_ui(t);
    write_ppm("vaultbreaker-open.ppm");
    // logic sanity: gate arm + reverse set, wrong-way guard, drill skip
    score = 0; start_vault(0);
    combo[0] = 50; combo_dir[0] = 1; dial = 47.5f; guard = 0;
    for (int i = 0; i < 3; i++) dial_detent(1, 1.0f, t); // 48.5,49.5,50.5 in tol, armed
    int armed = gate_armed;
    dial_detent(-1, 1.0f, t); dial_detent(-1, 1.0f, t); // reverse x2 -> set
    printf("logic gate_armed=%d tumbler_after_set=%d set0=%d score=%d\n",
           armed, tumbler, tumbler_set[0], score);
    float g0 = guard;
    for (int i = 0; i < 20; i++) dial_detent(-combo_dir[tumbler], 1.0f, t);
    printf("logic wrongway guard %.1f -> %.1f\n", g0, guard);
    int tb = tumbler; use_tool(2, t);
    printf("logic drill tumbler %d -> %d guard=%.0f tools_drill=%d\n", tb, tumbler, guard, tools[2]);
    // render bench
    start_vault(3); steth_t = 5;
    for (int i = 0; i < 120; i++) burst(CX, CY, 2, 255, 214, 90, 120);
    extern long clock(void);
    double bench_ms = 0;
    for (int i = 0; i < 600; i++) {
        t += dt; game_update(dt, t); dial += dt * 9;
        long c0 = clock();
        render_scene(t); render_ui(t);
        long c1 = clock();
        bench_ms += (double)(c1 - c0) * 1000.0 / 1000000.0;
    }
    printf("host render bench avg=%.3f ms/frame (x86, not device) parts=%d\n",
           bench_ms / 600, count_parts());
    static float abuf[24000];
    aud_mode = 0; ev_clunk++; ev_click_freq = 2600;
    audio_render(abuf, 24000);
    float peak = 0, rms = 0;
    for (int i = 0; i < 24000; i++) { float a = fabsf(abuf[i]); if (a > peak) peak = a; rms += abuf[i] * abuf[i]; }
    printf("audio 1s peak=%.3f rms=%.3f\n", peak, sqrtf(rms / 24000));
    // upgrade checks: 8 vaults, patrol sweep, rating/bank/stars
    start_vault(7); patrol_t = 13.0f; dial_vel = 90; guard = 20;
    game_update(1.0f, t); float sweep_guard = guard;
    score = 0; bank = 1000; stars_packed = 0; start_vault(0);
    for (int i = 0; i < vaults[0].tumblers; i++) { tumbler = i; tumbler_clunk(t); }
    printf("upgrade vaults=%d sweep_guard=%.1f rating=%d gem=%d bank=%d stars0=%d unlocked=%d\n",
           VAULT_COUNT, sweep_guard, last_rating, last_gem, bank, star_of(0), unlocked);
    return 0;
}
#endif

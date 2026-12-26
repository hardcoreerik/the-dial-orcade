// SPAGHETTI SMITH — uncanny twirl-and-bite game for Guition JC3636F118C
// (ESP32-S31 knob, 360x360 round). Cartoon-caricature parody of the
// uncanny AI-video spaghetti man: photoreal-leaning baked face frames,
// deliberately wrong as combo rises. TWIRL the knob steady to wind a
// forkful (too fast / direction flip = slip), TAP to lift, TAP again
// when the mouth is widest (PERFECT) — mistime and it face-slaps sauce
// everywhere. 6 restaurant levels -> endless, bank points -> unlocks.
// Platform reused from Ringfall: QSPI LCD, knob_controls encoder
// (KC_ENC_SIGN=-1, CW=CW), CST816 touch, I2S jack synth + buzzer queue,
// NVS "spaghetti" + shared "knob" settings, launcher escape, OTA
// mark-valid at title, STATS, adaptive quality, deadline pacing.
// Host build: -DSPAGHETTI_HOST renders preview PPMs + logic tests.

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#ifndef SPAGHETTI_HOST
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
#ifdef SPAGHETTI_HOST
#define IRAM_ATTR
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
static int qlevel = 1; // adaptive quality 0=high 1=med 2=low (set by frame EMA)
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
        float nodes[16] = {0}; int nn = 0;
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
                    span(y + row * scale + j, x + c0 * scale, x + col * scale - 1, C(r, g, b));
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

static float sstep(float a, float b, float x) {
    float t = clampf((x - a) / (b - a), 0, 1);
    return t * t * (3 - 2 * t);
}
// ---------- background: baked warm restaurant + table foreground ----------
// Direct-to-camera AI-video framing: soft bokeh pendants, blurred amber
// windows, burgundy booth back behind the shoulders, wood table with a
// cream runner filling the bottom third. Baked once; per-frame cost 0.
static void bg_prerender(void) {
    static const float bokeh[][3] = { // x, y, r (warm pendant / window lights)
        {52,42,17},{96,26,10},{150,18,8},{238,22,11},{300,44,18},{330,96,12},
        {28,104,13},{70,150,9},{316,158,10},{118,44,6},{268,74,7},{44,196,8},
        {322,210,9},{196,14,6},{86,84,6},{282,128,6} };
    for (int y = 0; y < H; y += 2)
        for (int x = 0; x < W; x += 2) {
            float dx = (x - CX) / 180.0f, dy = (y - CY) / 180.0f;
            float d = sqrtf(dx * dx + dy * dy);
            float n = vnoise(x * 0.012f, y * 0.012f) * 0.14f
                    + vnoise(x * 0.045f, y * 0.045f) * 0.05f;
            // warm wall, darker at top corners, amber glow behind head
            float wall = clampf(y / 240.0f, 0, 1);
            float r = lerpf(52, 96, wall), g = lerpf(32, 56, wall), b = lerpf(26, 34, wall);
            float halo = clampf(1.0f - sqrtf((x-180)*(x-180) + (y-118)*(y-118)) / 210.0f, 0, 1);
            r += 58 * halo * halo; g += 34 * halo * halo; b += 12 * halo * halo;
            // blurred amber windows left/right (soft edges, dark mullions)
            for (int sgn = -1; sgn <= 1; sgn += 2) {
                float wx = 180 + sgn * 128;
                float ex = clampf(1.0f - fabsf(x - wx) / 46.0f, 0, 1);
                float ey = clampf(1.0f - fabsf((float)y - 96.0f) / 78.0f, 0, 1);
                float win = ex * ex * ey * ey;
                if (win > 0.003f) {
                    float mull = (fabsf(x - wx) < 3.0f || fabsf((float)y - 96.0f) < 3.0f) ? 0.58f : 1.0f;
                    float glow = (0.75f + 0.45f * vnoise(x * 0.02f + sgn * 9, y * 0.02f)) * mull;
                    r = lerpf(r, 216 * glow, win * 0.88f);
                    g = lerpf(g, 142 * glow, win * 0.88f);
                    b = lerpf(b, 62 * glow, win * 0.85f);
                }
            }
            // burgundy booth back behind shoulders, soft padded seams
            float booth = sstep(146, 168, y) * sstep(252, 234, y);
            if (booth > 0) {
                float seam = 0.86f + 0.14f * sinf(x * 0.115f);
                float rail = expf(-powf((y - 154) / 5.0f, 2.0f)) * 46;
                r = lerpf(r, 96 * seam + rail, booth);
                g = lerpf(g, 40 * seam + rail * 0.55f, booth);
                b = lerpf(b, 38 * seam + rail * 0.4f, booth);
            }
            // bokeh lights (soft discs, squared falloff)
            for (size_t i = 0; i < sizeof(bokeh) / sizeof(bokeh[0]); i++) {
                float bx = x - bokeh[i][0], by = y - bokeh[i][1], br = bokeh[i][2];
                float q = (bx * bx + by * by) / (br * br);
                if (q < 1.0f) {
                    float a = (1.0f - q) * (1.0f - q) * 0.78f;
                    r += 190 * a; g += 128 * a; b += 52 * a;
                }
            }
            // ---- table foreground (bottom third, perspective) ----
            if (y >= 236) {
                float ty = (y - 236) / 124.0f; // 0 horizon -> 1 near edge
                float grain = vnoise(x * 0.008f, y * 0.14f) * 0.22f
                            + vnoise(x * 0.05f, y * 0.30f) * 0.08f;
                float plank = 0.90f + 0.10f * sinf((x - 180) / (26.0f + ty * 60.0f) * 3.14159f);
                float shade = (0.62f + 0.48f * ty) * plank + grain;
                r = 132 * shade; g = 84 * shade; b = 48 * shade;
                // cream runner widening toward camera, red edge stripes
                float rw = 74.0f + ty * 62.0f;
                float rd = fabsf(x - 180.0f) - rw;
                float cloth = sstep(7, -7, rd);
                if (cloth > 0) {
                    float weave = 0.90f + vnoise(x * 0.16f, y * 0.16f) * 0.14f;
                    float cs = (0.66f + 0.42f * ty) * weave;
                    r = lerpf(r, 222 * cs, cloth);
                    g = lerpf(g, 198 * cs, cloth);
                    b = lerpf(b, 160 * cs, cloth);
                    float stripe = expf(-powf((fabsf(rd) - 9) / 3.5f, 2.0f)) * cloth;
                    r = lerpf(r, 158 * cs, stripe); g = lerpf(g, 52 * cs, stripe);
                    b = lerpf(b, 42 * cs, stripe);
                }
                // table front edge shadow at horizon
                float edge = sstep(236, 246, y);
                r *= 0.55f + 0.45f * edge; g *= 0.55f + 0.45f * edge; b *= 0.55f + 0.45f * edge;
                // plate contact shadow
                float px_ = (x - 180) / 128.0f, py_ = (y - 308) / 52.0f;
                float pd = px_ * px_ + py_ * py_;
                if (pd < 1.0f) { float m = 0.52f + 0.40f * pd; r *= m; g *= m; b *= m; }
            }
            float vig = clampf(1.10f - d * d * 0.82f, 0.16f, 1.0f);
            float s = (0.90f + n) * vig;
            uint16_t bc = C((int)(r * s), (int)(g * s), (int)(b * s));
            bg_fb[y * W + x] = bc; bg_fb[y * W + x + 1] = bc;
            bg_fb[(y + 1) * W + x] = bc; bg_fb[(y + 1) * W + x + 1] = bc;
        }
}

// ---------- audio synth (24kHz mono, upsampled to 48k jack) ----------
// Original tarantella-ish mandolin loop in D major, 6/8: D G D A7.
// Pluck = decaying triangle+harmonic with tremolo re-pick feel.
#define AUD_SR 24000.0f
static volatile int aud_mode;        // 0 music+sfx 1 sfx 2 mute
static volatile int aud_vol_pct = 100;
static volatile int buzzer_on = 1;
static volatile int aud_intensity;   // 0 title 1 play 2 finale 3 over
static volatile int ev_slurp, ev_chew, ev_splat, ev_ding, ev_boing, ev_tick, ev_beep, ev_gulp, ev_slip;
static volatile int aud_combo; static volatile float aud_slurp_pitch = 1.0f; // improvement 8: combo-reactive audio
static volatile int aud_underruns, aud_peak_milli, aud_wr_fail;
static float mfreq[128];
static uint32_t aud_rng = 987654321u;
static inline float aud_noise(void) {
    aud_rng = aud_rng * 1664525u + 1013904223u;
    return ((int32_t)(aud_rng >> 9) & 0xFFFF) / 32768.0f - 1.0f;
}
static inline float soft_clip(float x) { return x / (1.0f + fabsf(x)); }
// 6/8: 12 eighth steps per bar pair feel; chords D(50) G(55) D A(57)
static const int8_t mus_root[4] = {50, 55, 50, 57};
static const int8_t mus_third[4] = {4, 4, 4, 4}; // all major (A7 color via arp 10)
static const int8_t arp_pat[12] = {0,1,2,3,2,1, 0,2,1,3,2,1};
static int mus_step; static float mus_acc;
static float v_pluck_ph, v_pluck_fr, v_pluck_env, v_pluck2_ph, v_pluck2_fr, v_pluck2_env;
static float v_bass_ph, v_bass_fr, v_bass_env;
static float d_tamb_env, d_noise_lp, d_kick_env, d_kick_ph;
static float s_slurp_env, s_slurp_lp, s_chew_env, s_chew_lp, s_splat_env, s_splat_lp;
static float s_ding_env, s_ding_ph, s_boing_env, s_boing_ph, s_gulp_env, s_gulp_ph;
static float s_tick_env, s_tick_ph, s_beep_env, s_beep_ph, s_beep_fr; static int s_beep_left;
static float master_ramp, duck_env;
static int seen_slurp, seen_chew, seen_splat, seen_ding, seen_boing, seen_tick, seen_beep, seen_gulp, seen_slip;
static float s_slip_env, s_slip_lp;
static int chord_tone(int bar, int idx, int oct) {
    int off = idx == 0 ? 0 : idx == 1 ? mus_third[bar] : idx == 2 ? 7 : 12;
    if (bar == 3 && idx == 3) off = 10; // A7
    return mus_root[bar] + oct + off;
}
static void mus_step_trig(int inten) {
    int bar = (mus_step / 12) & 3, step = mus_step % 12;
    int tone = arp_pat[step];
    v_pluck_fr = mfreq[chord_tone(bar, tone, 12)];
    v_pluck_env = inten >= 2 ? 0.42f : 0.34f;
    if (step % 3 == 0) { // harmony pluck a third-ish up on the beat
        v_pluck2_fr = mfreq[chord_tone(bar, (tone + 1) & 3, 12)];
        v_pluck2_env = 0.20f;
    }
    if (step == 0 || step == 6) { // bass on 1 and 4 of 6/8
        v_bass_fr = mfreq[mus_root[bar] - 12 + (step == 6 ? 7 : 0)];
        v_bass_env = 0.85f;
        d_kick_env = 0.7f; d_kick_ph = 0;
    }
    d_tamb_env = (step % 3 == 2) ? 0.5f : 0.18f;
}
static void audio_engine_init(void) {
    for (int i = 0; i < 128; i++) mfreq[i] = 440.0f * powf(2.0f, (i - 69) / 12.0f);
}
static float pluck_osc(float *ph, float fr, float env) {
    *ph += fr / AUD_SR; if (*ph >= 1) *ph -= 1;
    float tri = *ph < 0.5f ? *ph * 4 - 1 : 3 - *ph * 4;
    float harm = sinf(*ph * TAU_F * 2.0f) * 0.35f + sinf(*ph * TAU_F * 3.0f) * 0.12f;
    return (tri * 0.7f + harm) * env;
}
static void audio_render(float *out, int n) {
    if (ev_slurp != seen_slurp) { seen_slurp = ev_slurp; s_slurp_env = 1.0f; }
    if (ev_chew != seen_chew) { seen_chew = ev_chew; s_chew_env = 1.0f; }
    if (ev_splat != seen_splat) { seen_splat = ev_splat; s_splat_env = 1.0f; duck_env = 0.8f; }
    if (ev_ding != seen_ding) { seen_ding = ev_ding; s_ding_env = 1.0f; }
    if (ev_boing != seen_boing) { seen_boing = ev_boing; s_boing_env = 1.0f; }
    if (ev_gulp != seen_gulp) { seen_gulp = ev_gulp; s_gulp_env = 1.0f; }
    if (ev_slip != seen_slip) { seen_slip = ev_slip; s_slip_env = 1.0f; }
    if (ev_tick != seen_tick) { seen_tick = ev_tick; s_tick_env = 1.0f; }
    if (ev_beep != seen_beep) { seen_beep = ev_beep; s_beep_fr = (ev_beep & 1) ? 1046.0f : 698.0f;
        s_beep_env = 1.0f; s_beep_left = (int)(0.22f * AUD_SR); }
    int inten = aud_intensity;
    float bpm8 = (inten >= 2 ? 300.0f : 264.0f) + (aud_combo > 8 ? 24.0f : aud_combo * 2.0f); // eighth notes/min (6/8 bounce)
    float sps = AUD_SR * 60.0f / bpm8;
    for (int i = 0; i < n; i++) {
        float music = 0, sfx = 0;
        if (aud_mode == 0 && inten != 3) {
            mus_acc += 1.0f;
            if (mus_acc >= sps) { mus_acc -= sps; mus_step_trig(inten); mus_step++; }
            music += pluck_osc(&v_pluck_ph, v_pluck_fr, v_pluck_env) * 0.42f;
            v_pluck_env *= 0.99962f;
            music += pluck_osc(&v_pluck2_ph, v_pluck2_fr, v_pluck2_env) * 0.30f;
            v_pluck2_env *= 0.99962f;
            v_bass_ph += v_bass_fr / AUD_SR; if (v_bass_ph >= 1) v_bass_ph -= 1;
            music += sinf(v_bass_ph * TAU_F) * v_bass_env * 0.42f;
            v_bass_env *= 0.99955f;
            float nz = aud_noise();
            d_noise_lp += 0.35f * (nz - d_noise_lp);
            if (d_tamb_env > 0.001f) { music += (nz - d_noise_lp) * d_tamb_env * 0.14f; d_tamb_env *= 0.9986f; }
            if (d_kick_env > 0.001f) {
                d_kick_ph += (52 + 70 * d_kick_env) / AUD_SR;
                music += sinf(d_kick_ph * TAU_F) * d_kick_env * 0.5f;
                d_kick_env *= 0.9994f;
            }
        }
        if (aud_mode < 2) {
            float nz = aud_noise();
            if (s_slurp_env > 0.001f) { // noise sweep up: wet slurp
                float k = (0.04f + 0.5f * (1.0f - s_slurp_env)) * aud_slurp_pitch;
                s_slurp_lp += k * (nz - s_slurp_lp);
                sfx += (nz - s_slurp_lp * 0.6f) * s_slurp_env * 0.34f;
                s_slurp_env *= 0.99935f;
            }
            if (s_chew_env > 0.001f) { // two soft squelches via env wobble
                s_chew_lp += 0.12f * (nz - s_chew_lp);
                float wob = 0.55f + 0.45f * sinf(s_chew_env * 22.0f);
                sfx += s_chew_lp * s_chew_env * wob * 0.9f + (nz - s_chew_lp) * s_chew_env * wob * 0.18f; // crunch layer
                s_chew_env *= 0.99930f;
            }
            if (s_splat_env > 0.001f) {
                s_splat_lp += 0.07f * (nz - s_splat_lp);
                sfx += s_splat_lp * s_splat_env * 1.7f;
                s_splat_env *= 0.99925f;
            }
            if (s_slip_env > 0.001f) {
                s_slip_lp += 0.45f * (nz - s_slip_lp);
                sfx += (nz - s_slip_lp) * s_slip_env * 0.22f;
                s_slip_env *= 0.9988f;
            }
            if (s_ding_env > 0.001f) {
                s_ding_ph += (1568.0f * (1.0f + (aud_combo > 10 ? 10 : aud_combo) * 0.03f)) / AUD_SR; if (s_ding_ph >= 1) s_ding_ph -= 1;
                sfx += (sinf(s_ding_ph * TAU_F) + 0.4f * sinf(s_ding_ph * TAU_F * 2)) * s_ding_env * 0.30f;
                s_ding_env *= 0.99955f;
            }
            if (s_boing_env > 0.001f) {
                float fr = 180 + 520 * s_boing_env * s_boing_env;
                s_boing_ph += fr / AUD_SR; if (s_boing_ph >= 1) s_boing_ph -= 1;
                sfx += sinf(s_boing_ph * TAU_F) * s_boing_env * 0.5f;
                s_boing_env *= 0.99945f;
            }
            if (s_gulp_env > 0.001f) {
                float fr = 420 - 260 * (1.0f - s_gulp_env);
                s_gulp_ph += fr / AUD_SR; if (s_gulp_ph >= 1) s_gulp_ph -= 1;
                sfx += sinf(s_gulp_ph * TAU_F) * s_gulp_env * 0.45f;
                s_gulp_env *= 0.99940f;
            }
            if (s_beep_left > 0) {
                s_beep_left--;
                s_beep_ph += s_beep_fr / AUD_SR; if (s_beep_ph >= 1) s_beep_ph -= 1;
                sfx += sinf(s_beep_ph * TAU_F) * 0.4f;
            }
            if (s_tick_env > 0.001f) {
                s_tick_ph += 1900.0f / AUD_SR; if (s_tick_ph >= 1) s_tick_ph -= 1;
                sfx += sinf(s_tick_ph * TAU_F) * s_tick_env * 0.16f;
                s_tick_env *= 0.9975f;
            }
        }
        duck_env *= 0.99985f;
        if (master_ramp < 1.0f) master_ramp += 1.0f / (0.12f * AUD_SR);
        float mix = music * (1.0f - 0.45f * duck_env) + sfx;
        out[i] = soft_clip(mix * 1.2f) * 0.92f * (aud_vol_pct / 100.0f)
               * (master_ramp > 1 ? 1 : master_ramp);
    }
}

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
#ifndef SPAGHETTI_HOST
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
enum { ST_TITLE, ST_HOWTO, ST_COUNT, ST_PLAY, ST_OVER, ST_UNLOCKS };
enum { PH_TWIRL, PH_BITE, PH_CHEW, PH_SLAP, PH_WATER };
#define MAX_PART 384
typedef struct { int alive; float x, y, vx, vy, life, maxlife, size; int r, g, b, grav; } part_t;
typedef struct { float x, y, life, maxlife; char txt[20]; int r, g, b, scale; } float_txt_t;
typedef struct { float x, y, r, life; int seed; } splat_t;
static part_t parts[MAX_PART];
static float_txt_t ftxt[10];
static splat_t splats[24];
static int part_cursor, ftxt_cursor, splat_cursor;

static int state = ST_TITLE;
static float state_t, game_t;
static int attract = 1;
static int settings_open;
static int bright_pct = 100;
static float osd_until; static char osd_text[36];
static float banner_t; static char banner[36];
static float shake_t, flash_t;

// meta (NVS "spaghetti": hi/bank/unl/lvl/lvbest1..6/vol/mode/buzz/bright)
static int hi_score, bank_points, unlock_mask, unlocked_level = 1;
static int level_best[8];
static int sel_level = 1, endless_mode, run_banked;
enum { UN_GOLDFORK, UN_BIB, UN_BIGPLATE, UN_SLOWBITE, UN_AUTOTWIRL,
       UN_PESTO, UN_ALFREDO, UN_PARMESAN, UN_NAPKIN, UN_METRONOME, UN_COUNT };
static const char *UN_NAMES[UN_COUNT] = {
    "GOLDEN FORK", "BIG BIB", "BIG PLATE +8S", "SLOW BITE",
    "AUTO-TWIRL", "SAUCE PESTO", "SAUCE ALFREDO", "PARMESAN SNOW", "FANCY NAPKIN", "METRONOME" };
static const char *UN_DESC[UN_COUNT] = {
    "SLIP RESIST", "MESS RESIST", "MORE TIME", "MOUTH SLOWER",
    "TWIRL ASSIST", "TAP EQUIP", "TAP EQUIP", "+15% POINTS", "LESS MESS", "WIDER PERFECT" };
static const int UN_COST[UN_COUNT] = { 800, 600, 1200, 1500, 2000, 1000, 1800, 900, 1100, 1600 };
static int sauce_skin; // 0 tomato 1 pesto 2 alfredo (equipped, not saved separately: derived below)
static int has_unlock(int u) { return (unlock_mask >> u) & 1; }
static int unlocks_owned(void) { int n = 0; for (int i = 0; i < UN_COUNT; i++) n += has_unlock(i); return n; }
static int next_unlock_cost(void) {
    int best = -1;
    for (int i = 0; i < UN_COUNT; i++)
        if (!has_unlock(i) && (best < 0 || UN_COST[i] < best)) best = UN_COST[i];
    return best;
}
static void save_meta(void);

// levels: 6 restaurants, then endless scaling
typedef struct {
    const char *name, *dish, *desc;
    float time, slip, twirl_rate, mouth_spd;
    int target, heat;
    int noodle[3], sauce[3];
} level_t;
static const level_t LEVELS[7] = {
    { "", "", "", 45, 35, 1, 1, 6, 0, {0,0,0}, {0,0,0} },
    { "TRATTORIA", "SPAGHETTI", "THE CLASSIC. TWIRL STEADY.",
      45, 50, 1.00f, 1.00f, 6, 0, {242,205,120}, {178,44,30} },
    { "ANGEL HAIR", "CAPELLINI", "SLIPPERY! GENTLE TWIRLS.",
      45, 38, 1.30f, 1.05f, 7, 0, {248,226,170}, {196,70,44} },
    { "FETTUCCINE", "FETTUCCINE", "HEAVY RIBBONS. TWIRL MORE.",
      52, 55, 0.68f, 0.95f, 6, 0, {238,196,110}, {222,164,84} },
    { "SQUID INK", "NERI", "BLACK NOODLES. DARK SAUCE.",
      45, 45, 1.00f, 1.12f, 7, 0, {44,40,52}, {30,24,34} },
    { "ARRABBIATA", "ARRABBIATA", "HOT! PERFECT BITES COOL YOU.",
      46, 44, 1.05f, 1.15f, 8, 1, {244,196,104}, {204,36,22} },
    { "GOLDEN PLATE", "ORO FINALE", "EVERYTHING. FASTER MOUTH.",
      42, 40, 1.12f, 1.38f, 8, 1, {250,214,96}, {186,52,26} },
};
static int level = 1, plate_no = 1;
static const level_t *LV(void) { return &LEVELS[level < 1 ? 1 : level > 6 ? 6 : level]; }
static int plate_modifier(void);
static float lv_slip(void) { float s = LV()->slip; if (plate_modifier()==1) s -= 6; if (has_unlock(UN_GOLDFORK)) s += 12; if (endless_mode) s -= plate_no > 6 ? (plate_no - 6) * 1.5f : 0; return s < 16 ? 16 : s; }
static float lv_mouth_spd(void) { float m = LV()->mouth_spd; if (has_unlock(UN_SLOWBITE)) m *= 0.74f; if (endless_mode && plate_no > 6) m *= 1.0f + (plate_no - 6) * 0.06f; return m; }
static void sauce_color(int *r, int *g, int *b) {
    if (sauce_skin == 1 && has_unlock(UN_PESTO)) { *r = 74; *g = 138; *b = 52; return; }
    if (sauce_skin == 2 && has_unlock(UN_ALFREDO)) { *r = 238; *g = 220; *b = 178; return; }
    *r = LV()->sauce[0]; *g = LV()->sauce[1]; *b = LV()->sauce[2];
}

// run state
static int score, combo, combo_best, forkfuls_done, forkfuls_target;
static float plate_timer, plate_time_max, mess, heat_meter;
static int phase = PH_TWIRL;
static float phase_t, bite_size, fork_angle, twirl_dir, twirl_rate_ema;
static float slip_cd, mouth_phase, mouth_open, chew_t;
static float uncanny;         // 0..1 visual escalation, from combo
static float face_sauce;      // accumulated chin/lip sauce 0..1
static int meat_active; static float meat_angle, meat_t, meat_bonus;
static int meat_kind, meat_streak; // 0 classic 1 golden 2 spicy 3 garlic bread
static float rhythm, strand_sway, strand_vel; // twirl rhythm + noodle spring
static float judge_timing; static int perfect_streak;
static int plate_modifier(void) { return endless_mode ? (plate_no % 4) : 0; }
static const char *modifier_name(void) { return plate_modifier()==1?"SLIPPERY PLATE":plate_modifier()==2?"HEAVY PLATE":plate_modifier()==3?"SPICY PLATE":""; }
static int last_judge;        // 0 none 1 ok 2 good 3 perfect 4 slap
static float judge_t;
static float count_t;
static int attract_step; static float attract_t;
static int steam_seed;

static void spawn_part(float x, float y, float vx, float vy, float life, float size, int r, int g, int b, int grav) {
    if (qlevel >= 2 && (part_cursor & 1)) return; // perf cap at low quality
    part_t *p = &parts[part_cursor]; part_cursor = (part_cursor + 1) % MAX_PART;
    p->alive = 1; p->x = x; p->y = y; p->vx = vx; p->vy = vy;
    p->life = p->maxlife = life; p->size = size; p->r = r; p->g = g; p->b = b; p->grav = grav;
}
static void burst(float x, float y, int n, int r, int g, int b, float spd, int grav) {
    if (qlevel == 1) n = n * 3 / 5; else if (qlevel >= 2) n = n / 3;
    for (int i = 0; i < n; i++) {
        float a = rndf() * TAU_F, s = spd * (0.25f + rndf());
        spawn_part(x, y, cosf(a) * s, sinf(a) * s - spd * 0.25f,
                   0.35f + rndf() * 0.7f, 1.4f + rndf() * 2.6f, r, g, b, grav);
    }
}
static void float_text(float x, float y, const char *txt, int scale, int r, int g, int b) {
    float_txt_t *f = &ftxt[ftxt_cursor]; ftxt_cursor = (ftxt_cursor + 1) % 10;
    f->x = x; f->y = y; f->life = f->maxlife = 1.1f; f->r = r; f->g = g; f->b = b; f->scale = scale;
    snprintf(f->txt, sizeof(f->txt), "%.19s", txt);
}
static void show_banner(const char *txt) { snprintf(banner, sizeof(banner), "%.35s", txt); banner_t = 1.9f; }
static void add_splat(float x, float y, float r) {
    splat_t *s = &splats[splat_cursor]; splat_cursor = (splat_cursor + 1) % 24;
    s->x = x; s->y = y; s->r = r; s->life = 4.5f; s->seed = (int)(rnd32() & 0xFFFF);
}
static int count_parts(void) { int n = 0; for (int i = 0; i < MAX_PART; i++) n += parts[i].alive; return n; }

static void new_forkful(void) {
    phase = PH_TWIRL; phase_t = 0; bite_size = 0; twirl_dir = 0;
    mouth_open = 0; meat_bonus = 0;
    // meatball bonus on ~40% of forkfuls after the first
    meat_active = (forkfuls_done >= 1 && rndf() < 0.48f) ? 1 : 0;
    float mr = rndf();
    meat_kind = mr < 0.12f ? 1 : mr < 0.32f ? 2 : mr < 0.52f ? 3 : 0;
    meat_angle = rndf() * TAU_F; meat_t = 0; rhythm *= 0.45f;
}
static void start_plate(int lv) {
    level = lv < 1 ? 1 : lv > 6 ? 6 : lv;
    forkfuls_done = 0;
    forkfuls_target = LV()->target + (endless_mode && plate_no > 6 ? (plate_no - 6) : 0);
    plate_time_max = plate_timer = LV()->time + (has_unlock(UN_BIGPLATE) ? 8 : 0);
    mess = 0; heat_meter = 0; face_sauce = 0;
    memset(splats, 0, sizeof(splats));
    new_forkful();
    aud_intensity = (level == 6 || endless_mode) ? 2 : 1;
}
static void reset_run(void) {
    score = 0; combo = 0; combo_best = 0; uncanny = 0; run_banked = 0;
    plate_no = endless_mode ? 6 : sel_level;
    start_plate(endless_mode ? 6 : sel_level);
}
static void bank_run(void) {
    if (run_banked) return;
    run_banked = 1;
    bank_points += score;
    if (score > hi_score) hi_score = score;
    int bl = endless_mode ? 6 : sel_level;
    if (score > level_best[bl]) level_best[bl] = score;
    save_meta();
    printf("BANK +%d bank=%d hi=%d\n", score, bank_points, hi_score);
}
static void game_over(const char *why) {
    bank_run();
    state = ST_OVER; state_t = 0; aud_intensity = 3;
    show_banner(why);
    buzz_seq((const int[]){392, 330, 262}, (const int[]){140, 160, 320}, 3);
    printf("OVER %s score=%d bank=%d\n", why, score, bank_points);
}
static void plate_clear(void) {
    int bonus = (int)plate_timer * 10; if (has_unlock(UN_NAPKIN)) { mess = mess > 25 ? mess - 25 : 0; face_sauce *= 0.4f; }
    score += bonus;
    char buf[36]; snprintf(buf, sizeof(buf), "PLATE CLEAR! +%d", bonus);
    show_banner(buf);
    ev_ding++; buzz_seq((const int[]){659, 880, 1175, 1568}, (const int[]){70, 70, 90, 200}, 4);
    if (!endless_mode && level >= unlocked_level && unlocked_level < 6) {
        unlocked_level = level + 1;
        printf("UNLOCKED LEVEL %d\n", unlocked_level);
    }
    if (level > level_best[0]) level_best[0] = level; // furthest plate (internal)
    save_meta();
    plate_no++;
    if (endless_mode) start_plate(6);
    else if (level >= 6) { endless_mode = 1; start_plate(6); show_banner("ENDLESS!"); }
    else start_plate(level + 1);
    state = ST_COUNT; state_t = 0; count_t = 0.9f;
    printf("PLATE clear bonus=%d next level=%d plate=%d score=%d\n", bonus, level, plate_no, score);
}

// --- core judging (host-testable) ---
static int judge_bite(float open01) { // 3 perfect 2 good 1 ok 0 slap
    if (open01 >= (has_unlock(UN_METRONOME) ? 0.88f : 0.92f)) return 3;
    if (open01 >= 0.74f) return 2;
    if (open01 >= 0.52f) return 1;
    return 0;
}
static int bite_points(float bite, int judge, int combo_now) {
    float mult = judge == 3 ? 2.0f : judge == 2 ? 1.4f : 1.0f;
    float cm = 1.0f + combo_now * 0.12f; if (cm > 3.0f) cm = 3.0f;
    float fever = combo >= 6 ? 1.25f : 1.0f;
    int pts = (int)(100.0f * bite * mult * cm * (1.0f + rhythm * 0.25f) * fever * (has_unlock(UN_PARMESAN) ? 1.15f : 1.0f));
    return (pts + 5) / 10 * 10;
}
static void do_slip(float amt) {
    if (slip_cd > 0) return;
    slip_cd = 0.35f; rhythm = 0;
    bite_size -= amt; if (bite_size < 0) bite_size = 0;
    int sr, sg, sb; sauce_color(&sr, &sg, &sb);
    burst(214, 284, 16, sr, sg, sb, 90, 1);
    burst(214, 284, 8, LV()->noodle[0], LV()->noodle[1], LV()->noodle[2], 70, 1);
    ev_slip++; buzz(220, 50);
    float_text(214, 238, "SLIP!", 2, 255, 170, 90);
    mess += (has_unlock(UN_BIB) ? 0.8f : 1.5f) * (has_unlock(UN_NAPKIN) ? 0.65f : 1.0f);
}
static void enter_bite(void) {
    phase = PH_BITE; phase_t = 0; mouth_phase = 0;
    aud_slurp_pitch = 0.85f + bite_size * 0.45f + (combo > 6 ? 0.12f : 0); ev_slurp++;
    printf("BITE bite=%.2f combo=%d\n", bite_size, combo);
}
static void resolve_bite(int judge) {
    last_judge = judge == 0 ? 4 : judge; judge_t = 1.2f; judge_timing = mouth_open - 0.96f; aud_combo = combo;
    if (judge == 0) { // face-slap
        phase = PH_SLAP; phase_t = 0;
        combo = 0; uncanny = 0; perfect_streak = 0; rhythm = 0; aud_combo = 0;
        int sr, sg, sb; sauce_color(&sr, &sg, &sb);
        burst(180, 154, 42, sr, sg, sb, 150, 1);
        burst(180, 154, 18, LV()->noodle[0], LV()->noodle[1], LV()->noodle[2], 120, 1);
        for (int i = 0; i < 7; i++)
            add_splat(90 + rndf() * 180, 40 + rndf() * 200, 7 + rndf() * 15);
        add_splat(180, 152, 28); add_splat(146, 126, 14); add_splat(216, 132, 12);
        mess += (has_unlock(UN_BIB) ? 11 : 22) * (has_unlock(UN_NAPKIN) ? 0.65f : 1.0f);
        face_sauce = clampf(face_sauce + 0.45f, 0, 1);
        if (LV()->heat) heat_meter = clampf(heat_meter + 0.34f, 0, 1);
        ev_splat++; shake_t = 0.35f; flash_t = 0.12f;
        buzz_seq((const int[]){180, 120}, (const int[]){90, 180}, 2);
        float_text(180, 226, "SPLAT!", 3, 255, 110, 80);
        printf("SLAP mess=%.0f heat=%.2f\n", mess, heat_meter);
        return;
    }
    int pts = bite_points(bite_size, judge, combo) + (int)meat_bonus;
    score += pts;
    combo++; aud_combo = combo; perfect_streak = judge == 3 ? perfect_streak + 1 : 0; if (combo > combo_best) combo_best = combo;
    uncanny = clampf(combo / 11.0f, 0, 1);
    face_sauce = clampf(face_sauce + 0.10f, 0, 1);
    if (LV()->heat && judge == 3) heat_meter = clampf(heat_meter - 0.30f, 0, 1);
    const char *word = judge == 3 ? (perfect_streak >= 3 ? "FEVER PERFECT!" : "PERFECT!") : judge_timing < -0.08f ? "EARLY!" : judge_timing > 0.03f ? "LATE!" : judge == 2 ? "GOOD!" : "OK!";
    char buf[24]; snprintf(buf, sizeof(buf), "%s +%d", word, pts);
    float_text(180, 226, buf, judge == 3 ? 3 : 2,
               judge == 3 ? 255 : 220, judge == 3 ? 224 : 240, judge == 3 ? 90 : 170);
    if (judge == 3) { ev_ding++; buzz_seq((const int[]){1568, 2093}, (const int[]){60, 140}, 2);
        burst(180, 118, 22, 255, 220, 90, 110, 1); }
    else buzz(judge == 2 ? 1175 : 880, 70);
    ev_chew++;
    phase = PH_CHEW; phase_t = 0; chew_t = 0;
    printf("BITE judge=%d pts=%d score=%d combo=%d uncanny=%.2f\n", judge, pts, score, combo, uncanny);
}
static void finish_forkful(int counted) {
    if (counted) forkfuls_done++;
    ev_gulp++;
    if (mess >= 100) { game_over("TOO MESSY!"); return; }
    if (forkfuls_done >= forkfuls_target) { plate_clear(); return; }
    new_forkful();
}
// tap during play (shared by input + attract + host tests)
static void play_tap(void) {
    if (state != ST_PLAY) return;
    if (phase == PH_TWIRL) {
        if (meat_active) {
            float d = fabsf(ang_diff(fork_angle, meat_angle));
            if (d < 0.38f) { // caught the meatball
                meat_active = 0; meat_streak++;
                meat_bonus = meat_kind == 1 ? 300 : meat_kind == 2 ? 200 : meat_kind == 3 ? 0 : 150;
                if (meat_kind == 3) { plate_timer += 4; if (plate_timer > plate_time_max) plate_time_max = plate_timer; }
                if (meat_kind == 2) heat_meter = clampf(heat_meter + 0.18f, 0, 1);
                score += 0; // paid with the bite
                ev_boing++; buzz_seq((const int[]){523, 784, 1046}, (const int[]){60, 60, 120}, 3);
                burst(180 + 82 * cosf(meat_angle), 300 + 42 * sinf(meat_angle), 18, 255, 190, 90, 100, 1);
                float_text(180, 226, meat_kind==1?"GOLDEN +300":meat_kind==2?"SPICY +200":meat_kind==3?"GARLIC +4S":"MEATBALL +150", 2, 255, 205, 110);
                bite_size = clampf(bite_size + 0.18f, 0, 1);
                printf("MEATBALL caught d=%.2f\n", d);
                return;
            }
        }
        if (bite_size >= 0.35f) enter_bite();
        else { float_text(180, 226, "TWIRL MORE!", 2, 255, 220, 150); buzz(330, 50); }
    } else if (phase == PH_BITE) {
        resolve_bite(judge_bite(mouth_open));
    }
}
// detents during twirl (shared)
static void play_detents(int detents, float dt) {
    if (detents == 0) return;
    fork_angle = ang_wrap(fork_angle + detents * (TAU_F / 30.0f)); strand_vel += detents * 2.4f;
    if (state != ST_PLAY || phase != PH_TWIRL) return;
    float rate = fabsf((float)detents) / (dt > 0.001f ? dt : 0.016f);
    // time-constant EMA: bursty per-frame detents average to true det/s
    twirl_rate_ema += (rate - twirl_rate_ema) * clampf(dt / 0.12f, 0, 1);
    int dir = detents > 0 ? 1 : -1;
    if (twirl_dir == 0) twirl_dir = dir;
    else if (dir != twirl_dir) { // direction flip sheds strands
        if (bite_size > 0.12f) do_slip(0.08f);
        twirl_dir = dir;
        return;
    }
    float gain = fabsf((float)detents) * 0.034f * LV()->twirl_rate * (plate_modifier()==2 ? 0.78f : 1.0f);
    // sweet spot: full gain 6..slip det/s, weak below, slip above
    if (twirl_rate_ema > lv_slip()) {
        do_slip(0.10f + (twirl_rate_ema - lv_slip()) * 0.003f);
        gain = 0;
    } else if (twirl_rate_ema < 5.0f) gain *= 0.55f;
    if (twirl_rate_ema >= 6.0f && twirl_rate_ema <= lv_slip()) rhythm = clampf(rhythm + fabsf((float)detents) * 0.035f, 0, 1);
    else rhythm = clampf(rhythm - dt * 0.7f, 0, 1);
    bite_size = clampf(bite_size + gain, 0, 1);
    if (bite_size >= 1.0f) enter_bite();
}

static void game_update(float dt) {
    game_t += dt;
    if (banner_t > 0) banner_t -= dt;
    if (shake_t > 0) shake_t -= dt;
    if (flash_t > 0) flash_t -= dt;
    if (judge_t > 0) judge_t -= dt;
    if (slip_cd > 0) slip_cd -= dt;
    twirl_rate_ema *= expf(-dt * 3.2f);
    strand_vel += (-strand_sway * 42.0f - strand_vel * 5.5f) * dt;
    strand_sway = clampf(strand_sway + strand_vel * dt, -18, 18);
    if (phase != PH_TWIRL) rhythm = clampf(rhythm - dt * 0.25f, 0, 1);
    // particles
    for (int i = 0; i < MAX_PART; i++) if (parts[i].alive) {
        part_t *p = &parts[i];
        p->life -= dt; if (p->life <= 0) { p->alive = 0; continue; }
        if (p->grav) p->vy += 340 * dt;
        p->x += p->vx * dt; p->y += p->vy * dt;
        p->vx *= expf(-dt * 1.6f);
    }
    for (int i = 0; i < 10; i++) if (ftxt[i].life > 0) { ftxt[i].life -= dt; ftxt[i].y -= 26 * dt; }
    for (int i = 0; i < 24; i++) if (splats[i].life > 0) splats[i].life -= dt;
    // steam from plate
    if ((state == ST_PLAY || state == ST_TITLE || state == ST_COUNT) && qlevel < 2) {
        if (rndf() < dt * 14) {
            float sx = 118 + rndf() * 124;
            spawn_part(sx, 266 + rndf() * 14, (rndf() - 0.5f) * 8, -26 - rndf() * 18,
                       1.4f + rndf(), 3.5f + rndf() * 4, 235, 230, 225, 0);
        }
    }
    if (state != ST_PLAY) {
        // title attract autopilot: twirl, lift, bite (mostly perfect)
        if (state == ST_TITLE) {
            attract_t += dt;
            phase_t += dt;
            if (phase == PH_TWIRL) {
                fork_angle = ang_wrap(fork_angle + dt * 5.2f);
                bite_size = clampf(bite_size + dt * 0.30f, 0, 1);
                twirl_rate_ema = 16;
                if (bite_size >= 0.92f) { phase = PH_BITE; phase_t = 0; mouth_phase = 0; }
            } else if (phase == PH_BITE) {
                mouth_phase += dt * lv_mouth_spd() * 0.95f;
                mouth_open = 0.5f - 0.5f * cosf(mouth_phase * TAU_F);
                if (mouth_open > 0.96f) {
                    combo++; if (combo > 9) combo = 0;
                    uncanny = clampf(combo / 11.0f, 0, 1);
                    phase = PH_CHEW; phase_t = 0;
                }
            } else { // chew/slap dwell
                mouth_open = 0.25f + 0.2f * sinf(game_t * 14);
                if (phase_t > 0.9f) { phase = PH_TWIRL; phase_t = 0; bite_size = 0; }
            }
        }
        return;
    }
    // PLAY
    phase_t += dt;
    plate_timer -= dt;
    if (plate_timer <= 0) { plate_timer = 0; game_over("TIME UP!"); return; }
    if (meat_active) { meat_t += dt; meat_angle = ang_wrap(meat_angle + dt * (0.45f + level * 0.05f + meat_streak * 0.03f) * (meat_kind==1 ? 1.35f : 1.0f)); }
    switch (phase) {
        case PH_TWIRL:
            if (has_unlock(UN_AUTOTWIRL) && bite_size > 0.02f && bite_size < 1.0f) {
                bite_size = clampf(bite_size + dt * 0.045f, 0, 1);
                fork_angle = ang_wrap(fork_angle + dt * 1.4f);
                if (bite_size >= 1.0f) enter_bite();
            }
            break;
        case PH_BITE: {
            mouth_phase += dt * lv_mouth_spd() * 0.95f;
            mouth_open = 0.5f - 0.5f * cosf(mouth_phase * TAU_F);
            if (mouth_phase > 3.2f) resolve_bite(0); // waited too long: slap
            break;
        }
        case PH_CHEW:
            chew_t += dt;
            mouth_open = 0.30f + 0.26f * sinf(chew_t * 16.0f);
            if (chew_t >= 0.85f) finish_forkful(1);
            break;
        case PH_SLAP:
            mouth_open = 0.15f;
            if (phase_t >= 0.95f) {
                if (LV()->heat && heat_meter >= 1.0f) {
                    phase = PH_WATER; phase_t = 0;
                    plate_timer -= 5; if (plate_timer < 1) plate_timer = 1;
                    heat_meter = 0; show_banner("WATER BREAK -5S");
                    ev_gulp++; buzz(523, 160);
                    printf("WATER break timer=%.1f\n", plate_timer);
                } else finish_forkful(0);
            }
            break;
        case PH_WATER:
            mouth_open = 0.45f;
            if (phase_t >= 1.1f) finish_forkful(0);
            break;
    }
}


// ---------- photoreal-leaning uncanny face: baked sprite frames ----------
// Procedural PBR-style shading (key light upper-left, subsurface-look
// reddening, pore noise, specular sheen) rendered at 2x supersample into
// RGB565+alpha frames in PSRAM at startup: 14 frames 240x200
// (mouth 4 x uncanny 3 + slurp + slap) ~= 2.0MB (+33% bake vs 200x180,
// justified: head+shoulders must fill upper 2/3 meme-style; lazy bg bake
// unchanged). Design space stays 200x180, scaled in face_shade. Composite is
// opaque-copy / alpha-skip / edge-blend, so 60fps holds. Blink, chin
// sauce, head-scale pulse are cheap per-frame overlays/transforms.
#define FW 240
#define FH 200
#define FACE_X 60
#define FACE_Y 24
#define NFACE 14
static uint16_t *face_rgb[NFACE];
static uint8_t *face_a[NFACE];
static volatile int face_baked[NFACE]; // lazy bake: frame0 before title, rest bg task
static uint8_t face_x0[NFACE][FH], face_x1[NFACE][FH];
static float ell_d(float u, float v, float a, float b) {
    float x = u / a, y = v / b;
    return sqrtf(x * x + y * y);
}
typedef struct { float mouth, unc, slurp, slap; } face_par_t;
// shade one supersample point; sprite coords sx,sy in [0,FW)x[0,FH)
static void face_shade(float sx, float sy, const face_par_t *P,
                       float *out_r, float *out_g, float *out_b, float *out_a) {
    sx *= 200.0f / FW; sy *= 180.0f / FH; // design space
    // head space: center (100,84), rx 60, ry 72
    float u = (sx - 100.0f) / 60.0f;
    float v = (sy - 84.0f) / 72.0f;
    float unc = P->unc;
    float r = 0, g = 0, b = 0, a = 0;
    // --- shoulders / suit / shirt / tie (bottom of sprite) ---
    float sh_y = 160.0f - 15.0f * (fabsf(sx - 100.0f) / 100.0f);
    if (fabsf(sx - 100.0f) > 88.0f) sh_y += (fabsf(sx - 100.0f) - 88.0f) * 1.4f;
    if (sy > sh_y) {
        float fold = vnoise(sx * 0.06f, sy * 0.02f);
        r = 44 + fold * 26; g = 46 + fold * 26; b = 58 + fold * 30; // suit
        float shirt_w = 32.0f - (sy - 150.0f) * 0.24f;
        if (fabsf(sx - 100.0f) < shirt_w && sy > 146) { // shirt V
            float sh = 0.82f + vnoise(sx * 0.09f, sy * 0.09f) * 0.18f;
            r = 238 * sh; g = 236 * sh; b = 228 * sh;
            if (fabsf(sx - 100.0f) < 6.5f - (sy - 150) * 0.01f && sy > 152) {
                r = 150; g = 34; b = 40; // tie
                if (fabsf(sx - 100.0f) < 2) { r += 34; g += 10; b += 10; }
            }
        }
        float lapel = fabsf(sx - 100.0f) - (38.0f - (sy - 148.0f) * 0.55f);
        if (sy > 148 && lapel > 0 && lapel < 15.0f) { r *= 1.22f; g *= 1.22f; b *= 1.24f; }
        // collar edges
        float cd = fabsf(fabsf(sx - 100.0f) - (36.0f - (sy - 148.0f) * 0.27f));
        if (sy > 146 && sy < 168 && cd < 3.0f) { r = 246; g = 244; b = 236; }
        a = 1;
    }
    // --- neck ---
    float neck_w = 21.0f + (sy - 140.0f) * 0.10f;
    if (sy > 132 && sy < 162 && fabsf(sx - 100.0f) < neck_w) {
        float sh = 0.62f + 0.30f * (1.0f - fabsf(sx - 100.0f) / neck_w);
        sh *= 0.8f + 0.2f * sstep(132, 156, sy); // jaw shadow at top
        r = 172 * sh; g = 112 * sh; b = 80 * sh;
        a = 1;
    }
    // --- ears (behind head edge) ---
    for (int s = -1; s <= 1; s += 2) {
        float ear_s = 1.0f + unc * (s < 0 ? 0.10f : 0.22f); // asymmetric growth
        float eu = (sx - (100.0f + s * 60.0f)) / (13.5f * ear_s);
        float ev = (sy - 82.0f) / (21.0f * ear_s);
        float ed = sqrtf(eu * eu + ev * ev);
        if (ed < 1.0f) {
            float sh = 0.78f + 0.22f * (1.0f - ed);
            r = 176 * sh + 26 * sstep(0.7f, 1.0f, ed); // subsurface rim
            g = 114 * sh; b = 82 * sh;
            float fold = ell_d(eu - s * 0.15f, ev + 0.05f, 0.45f, 0.62f);
            if (fold > 0.75f && fold < 1.0f) { r *= 0.72f; g *= 0.70f; b *= 0.72f; }
            float inner = ell_d(eu, ev - 0.1f, 0.34f, 0.44f);
            if (inner < 1.0f) { r *= 0.80f; g *= 0.76f; b *= 0.78f; }
            a = 1;
        }
    }
    // --- head base ---
    // jaw narrows below v=0.25; cheeks widen slightly (slurp hollows them)
    float jaw = 1.0f - 0.19f * sstep(0.25f, 1.0f, v); // strong square jaw
    float cheek = 1.0f + 0.05f * expf(-powf((v - 0.15f) / 0.3f, 2.0f))
                + 0.07f * expf(-powf((v + 0.55f) / 0.36f, 2.0f)); // broad forehead
    if (P->slurp > 0) cheek -= 0.10f * P->slurp * expf(-powf((v - 0.28f) / 0.25f, 2.0f));
    float hu = u / (jaw * cheek);
    float hd = sqrtf(hu * hu + v * v);
    if (hd < 1.02f) {
        float nz = sqrtf(clampf(1.0f - hd * hd, 0, 1));
        // key light upper-left, warm
        float lam = clampf(0.42f + 0.62f * (-hu * 0.42f - v * 0.55f + nz * 0.72f), 0.18f, 1.12f);
        float pore = hash2((int)(sx * 2.7f), (int)(sy * 2.7f)) * 0.055f;
        float blotch = vnoise(sx * 0.045f, sy * 0.045f) * 0.09f;
        float sh = lam - pore + blotch - 0.045f;
        r = 188 * sh; g = 124 * sh; b = 88 * sh;
        // subsurface: cheeks, nose bridge area, forehead warmth
        float cheek_red = expf(-powf((fabsf(u) - 0.52f) / 0.30f, 2.0f) - powf((v - 0.22f) / 0.28f, 2.0f));
        r += 20 * cheek_red; g -= 5 * cheek_red; b -= 7 * cheek_red;
        // specular sheen (forehead + cheekbone), grows with uncanny
        float spec = expf(-powf((u + 0.28f) / 0.42f, 2.0f) - powf((v + 0.52f) / 0.34f, 2.0f));
        spec += 0.7f * expf(-powf((u + 0.48f) / 0.30f, 2.0f) - powf((v - 0.05f) / 0.30f, 2.0f));
        float sheen = spec * (0.16f + 0.30f * unc);
        r += 132 * sheen; g += 104 * sheen; b += 78 * sheen;
        // forehead wrinkles
        if (v > -0.62f && v < -0.34f) {
            float wr = sinf(v * 46.0f + u * 2.0f);
            if (wr > 0.86f) { float k = (wr - 0.86f) * 1.6f * (1 - fabsf(u)); r *= 1 - 0.16f * k; g *= 1 - 0.16f * k; b *= 1 - 0.14f * k; }
        }
        // nasolabial folds
        if (v > 0.02f && v < 0.62f) {
            float fold_x = 0.30f + 0.30f * (v - 0.02f);
            float fd = fabsf(fabsf(u) - fold_x);
            if (fd < 0.045f) { float k = (1 - fd / 0.045f) * 0.20f; r *= 1 - k; g *= 1 - k; b *= 1 - k; }
        }
        // stubble on jaw/chin
        if (v > 0.58f && fabsf(u) < 0.36f) { // light goatee, clean jaw
            float st = hash2((int)(sx * 3.1f), (int)(sy * 3.1f));
            float k = sstep(0.58f, 0.88f, v) * (1 - fabsf(u) / 0.36f) * (st > 0.4f ? 0.16f : 0.06f);
            r *= 1 - k; g *= 1 - k; b *= 1 - k * 0.8f;
        }
        // chin/jaw underside shadow
        float under = sstep(0.72f, 1.0f, v) * 0.11f;
        r *= 1 - under; g *= 1 - under; b *= 1 - under;
        a = sstep(1.02f, 0.99f, hd);
        if (a < 1 && sy > sh_y) a = 1; // shoulders already opaque
    }
    if (a <= 0) { *out_r = *out_g = *out_b = *out_a = 0; return; }
    // --- hair ---
    float hairline = -0.74f + 0.22f * u * u + 0.06f * sstep(0.55f, 0.95f, fabsf(u))
        + 0.012f * sinf(u * 40.0f); // short crop, high straight hairline
    float hair_d = hd;
    if (v < hairline && hair_d < 1.06f && v > -1.12f) {
        float strand = vnoise(sx * 0.55f, sy * 0.045f);       // vertical streaks
        float strand2 = vnoise(sx * 1.6f + 40, sy * 0.10f);
        float sheen = expf(-powf((u + 0.30f) / 0.55f, 2.0f) - powf((v + 0.82f) / 0.30f, 2.0f));
        float base = 0.55f + strand * 0.55f + strand2 * 0.25f;
        r = 34 * base + 66 * sheen; g = 27 * base + 52 * sheen; b = 24 * base + 44 * sheen;
        if (hash2((int)(sx * 2.2f), (int)(sy * 0.8f)) > 0.97f) { r += 46; g += 44; b += 42; } // rare gray flecks
        // hairline edge: blend a few px
        float edge = sstep(hairline + 0.035f, hairline - 0.035f, v);
        // (already skin underneath; hard-ish edge reads as hairline)
        if (edge < 1) { /* keep hair color, supersample AAs it */ }
        a = 1;
    }
    // --- brows ---
    for (int s = -1; s <= 1; s += 2) {
        float drift = unc * 0.075f;
        float ex = s * (0.34f + drift);
        float raise = (s > 0 ? unc * 0.045f : 0) + (P->slap ? 0.05f : 0);
        float bu = (u - ex) / 0.20f;
        float bv = (v - (-0.335f - raise + 0.028f * bu * bu)) / 0.068f;
        float bd = sqrtf(bu * bu + bv * bv);
        if (bd < 1.0f && fabsf(bu) < 1.15f) {
            float hair = vnoise(sx * 1.9f, sy * 0.35f);
            float k = sstep(1.0f, 0.55f, bd) * (0.55f + hair * 0.45f);
            r = lerpf(r, 24, k); g = lerpf(g, 18, k); b = lerpf(b, 15, k);
        }
    }
    // --- eyes ---
    for (int s = -1; s <= 1; s += 2) {
        float drift = unc * 0.075f;
        float ex = s * (0.34f + drift);
        float ey = -0.175f + (s > 0 ? unc * 0.028f : -unc * 0.012f); // asymmetric height
        float esc = 1.0f + (s < 0 ? unc * 0.16f : -unc * 0.06f);     // one eye bigger
        float eu = (u - ex) / (0.165f * esc);
        float ev = (v - ey) / (0.088f * esc);
        float ed = sqrtf(eu * eu + ev * ev);
        // socket + under-eye bag shading
        float sock = ell_d(u - ex, v - ey + 0.01f, 0.23f, 0.15f);
        if (sock < 1.0f && ed >= 1.0f) {
            float k = (1 - sock) * 0.16f;
            r *= 1 - k; g *= 1 - k; b *= 1 - k * 0.8f;
        }
        if (ed < 1.0f) {
            // sclera with vein tint + corner shadow
            float sh = 0.88f - 0.20f * fabsf(eu) - 0.10f * ev;
            r = 242 * sh; g = 238 * sh; b = 230 * sh;
            if (eu * s < -0.72f) { r += 18; g -= 26; b -= 22; } // tear duct pink
            // iris (gaze slightly toward plate / camera)
            float gx = (s < 0 ? 0.10f : -0.02f) + unc * s * 0.10f; // drift apart gaze
            float iu = (u - ex - gx * 0.05f) / (0.058f * esc);
            float iv = (v - ey - 0.012f) / (0.058f * esc);
            float id = sqrtf(iu * iu + iv * iv);
            if (id < 1.0f) {
                float ang = atan2f(iv, iu);
                float spokes = 0.5f + 0.5f * sinf(ang * 23.0f + id * 6.0f);
                float t = id;
                r = lerpf(84, 42, t) + spokes * 20 * (1 - t);
                g = lerpf(54, 28, t) + spokes * 12 * (1 - t);
                b = lerpf(32, 20, t);
                if (t > 0.86f) { r *= 0.45f; g *= 0.45f; b *= 0.5f; } // limbal ring
                if (id < 0.42f) { r = 12; g = 10; b = 10; }            // pupil
                // catchlights
                float cl = ell_d(iu + 0.34f, iv + 0.38f, 0.20f, 0.20f);
                if (cl < 1.0f) { float k = (1 - cl); r += 200 * k; g += 200 * k; b += 195 * k; }
                float cl2 = ell_d(iu - 0.30f, iv - 0.34f, 0.11f, 0.11f);
                if (cl2 < 1.0f) { float k = (1 - cl2) * 0.6f; r += 160 * k; g += 155 * k; b += 150 * k; }
            }
            // upper lid + lashes: dark band at top edge, lid skin above
            float lid = P->slap ? 0.55f : -0.52f; // slap: squeezed shut
            if (ev < lid) {
                float sh2 = 0.86f - 0.10f * (-ev);
                r = 180 * sh2; g = 118 * sh2; b = 84 * sh2;
                if (ev > lid - 0.22f) { r *= 0.38f; g *= 0.34f; b *= 0.36f; } // lash line
            }
            if (ev > 0.82f) { r *= 0.82f; g *= 0.80f; b *= 0.82f; } // lower lid line
        }
        // eyelid crease
        float crease = ell_d(u - ex, v - ey + 0.105f, 0.20f, 0.10f);
        if (crease > 0.88f && crease < 1.05f && v < ey - 0.05f) {
            float k = 0.18f * (1 - fabsf(crease - 0.96f) / 0.09f);
            if (k > 0) { r *= 1 - k; g *= 1 - k; b *= 1 - k; }
        }
    }
    // --- nose ---
    {
        float bridge = expf(-powf(u / 0.095f, 2.0f)) * sstep(-0.30f, -0.05f, v) * sstep(0.30f, 0.10f, v);
        r += 26 * bridge; g += 22 * bridge; b += 18 * bridge;
        float side = expf(-powf((fabsf(u) - 0.17f) / 0.07f, 2.0f)) * sstep(-0.15f, 0.15f, v) * sstep(0.38f, 0.22f, v);
        r *= 1 - 0.13f * side; g *= 1 - 0.13f * side; b *= 1 - 0.12f * side;
        float tip = ell_d(u, v - 0.20f, 0.175f, 0.12f);
        if (tip < 1.0f) {
            float k = 1 - tip;
            r += 30 * k + 14; g += 10 * k - 4; b += 4 * k - 8; // subsurface tip
            float spec = ell_d(u + 0.045f, v - 0.16f, 0.05f, 0.04f);
            if (spec < 1.0f) { float s2 = (1 - spec) * (0.35f + 0.4f * unc); r += 110 * s2; g += 100 * s2; b += 90 * s2; }
        }
        for (int s = -1; s <= 1; s += 2) { // nostrils + alar fold
            float nd = ell_d(u - s * 0.115f, v - 0.285f, 0.058f, 0.034f);
            if (nd < 1.0f) { float k = 1 - nd * 0.5f; r = lerpf(r, 74, k); g = lerpf(g, 44, k); b = lerpf(b, 40, k); }
            float alar = ell_d(u - s * 0.205f, v - 0.24f, 0.08f, 0.11f);
            if (alar > 0.8f && alar < 1.1f) { r *= 0.90f; g *= 0.90f; b *= 0.90f; }
        }
        float under_nose = sstep(0.30f, 0.34f, v) * sstep(0.42f, 0.36f, v) * expf(-powf(u / 0.16f, 2.0f));
        r *= 1 - 0.10f * under_nose; g *= 1 - 0.10f * under_nose; b *= 1 - 0.10f * under_nose;
    }
    // --- mouth ---
    {
        float my = 0.50f;
        float mw = 0.365f + 0.17f * unc;                    // grin too wide
        float grin_up = 0.05f + 0.05f * unc;
        float asym = unc * 0.035f;                          // one corner higher
        float corner_y = my - grin_up - asym * (u > 0 ? 1 : -0.4f);
        float curve_y = my + (corner_y - my) * powf(clampf(fabsf(u) / mw, 0, 1), 2.2f);
        float mh = P->slurp > 0 ? 0.085f : 0.018f + 0.30f * P->mouth;
        if (P->slap) mh = 0.16f;
        float mu = u / (P->slurp > 0 ? 0.085f : mw);
        float mv = (v - curve_y) / mh;
        float md = sqrtf(mu * mu + mv * mv);
        // lips: band around mouth opening
        float lip_d = ell_d(u, v - curve_y, (P->slurp > 0 ? 0.13f : mw + 0.035f), mh + 0.052f);
        if (lip_d < 1.0f && md >= 1.0f) {
            float upper = v < curve_y;
            float stri = 0.92f + 0.08f * sinf(u * 160.0f);
            float sh = (upper ? 0.82f : 1.0f) * stri;
            r = 150 * sh; g = 84 * sh; b = 76 * sh;
            if (!upper) { // lower lip highlight
                float hl = expf(-powf(u / 0.20f, 2.0f) - powf((v - curve_y - mh - 0.02f) / 0.035f, 2.0f));
                r += 52 * hl; g += 40 * hl; b += 36 * hl;
            }
            if (upper && fabsf(u) < 0.05f) { r *= 0.9f; g *= 0.9f; b *= 0.9f; } // cupid bow shadow
        }
        if (md < 1.0f) {
            // mouth interior
            float depth = 1.0f - md;
            r = 96 - 40 * depth; g = 34 - 16 * depth; b = 36 - 14 * depth;
            float open = P->mouth;
            // tongue (lower interior, glossy)
            float td = ell_d(u, v - curve_y - mh * 0.52f, mw * 0.62f, mh * 0.55f + 0.02f);
            if (td < 1.0f && open > 0.18f) {
                float k = 1 - td;
                r = 188 - 30 * td; g = 96 - 22 * td; b = 98 - 18 * td;
                float gloss = ell_d(u + 0.08f, v - curve_y - mh * 0.42f, 0.16f, 0.05f);
                if (gloss < 1.0f) { float s2 = (1 - gloss) * 0.7f; r += 70 * s2; g += 58 * s2; b += 56 * s2; }
                (void)k;
            }
            // upper teeth: per-tooth shading; wrong count when uncanny
            float teeth_h = mh * (open > 0.25f ? 0.62f : 0.9f);
            if (v < curve_y - mh + teeth_h && open > 0.10f && P->slurp == 0) {
                int nteeth = unc > 0.7f ? 13 : unc > 0.35f ? 10 : 8;
                float tx = (u / mw * 0.5f + 0.5f) * nteeth;
                int ti = (int)tx; float tf = tx - ti;
                float gap = (tf < 0.07f || tf > 0.93f) ? 0.55f : 1.0f;
                float tvar = 0.92f + hash2(ti * 7 + 3, 11) * 0.10f;
                float vshade = 1.0f - 0.22f * clampf((v - (curve_y - mh)) / teeth_h, 0, 1);
                float sh = gap * tvar * vshade;
                // front two bigger
                if (ti == nteeth / 2 - 1 || ti == nteeth / 2) sh *= 1.04f;
                r = 246 * sh; g = 242 * sh; b = 228 * sh;
            }
            // lower teeth hint when wide open
            if (open > 0.62f && v > curve_y + mh * 0.72f && fabsf(u) < mw * 0.55f) {
                int nteeth = unc > 0.7f ? 11 : 8;
                float tx = (u / (mw * 0.55f) * 0.5f + 0.5f) * nteeth;
                float tf = tx - (int)tx;
                float sh = (tf < 0.08f || tf > 0.92f) ? 0.6f : 0.94f;
                r = 238 * sh; g = 234 * sh; b = 220 * sh;
            }
            if (P->slurp > 0) { r = 70; g = 30; b = 32; } // dark O
        }
        // chin crease
        float cc = expf(-powf(u / 0.22f, 2.0f)) * expf(-powf((v - 0.78f) / 0.035f, 2.0f));
        r *= 1 - 0.12f * cc; g *= 1 - 0.12f * cc; b *= 1 - 0.12f * cc;
    }
    *out_r = clampf(r, 0, 255); *out_g = clampf(g, 0, 255);
    *out_b = clampf(b, 0, 255); *out_a = clampf(a, 0, 1);
}
static const face_par_t FACE_PARS[NFACE] = {
    {0.06f,0,0,0},{0.35f,0,0,0},{0.65f,0,0,0},{1.0f,0,0,0},
    {0.06f,0.5f,0,0},{0.35f,0.5f,0,0},{0.65f,0.5f,0,0},{1.0f,0.5f,0,0},
    {0.06f,1,0,0},{0.35f,1,0,0},{0.65f,1,0,0},{1.0f,1,0,0},
    {0.15f,0.3f,1,0},   // slurp
    {0.5f,0,0,1},       // slap wince
};
static void face_bake_frame_ss(int f, int ss) {
        if (!face_rgb[f]) {
#ifdef SPAGHETTI_HOST
        face_rgb[f] = malloc(FW * FH * 2);
        face_a[f] = malloc(FW * FH);
#else
        face_rgb[f] = heap_caps_malloc(FW * FH * 2, MALLOC_CAP_SPIRAM);
        face_a[f] = heap_caps_malloc(FW * FH, MALLOC_CAP_SPIRAM);
#endif
        }
        for (int y = 0; y < FH; y++) {
#ifndef SPAGHETTI_HOST
            if ((y & 3) == 0) vTaskDelay(2); // yield PSRAM/CPU to render+audio
#endif
            for (int x = 0; x < FW; x++) {
                if (y < 161 && (x < 32 || x > 208)) { // transparent corners
                    face_rgb[f][y * FW + x] = 0; face_a[f][y * FW + x] = 0; continue;
                }
                float R = 0, G = 0, B = 0, A = 0;
                for (int j = 0; j < ss; j++)
                    for (int i = 0; i < ss; i++) {
                        float r, g, b, a;
                        face_shade(x + (i + 0.5f) / ss, y + (j + 0.5f) / ss,
                                   &FACE_PARS[f], &r, &g, &b, &a);
                        R += r * a; G += g * a; B += b * a; A += a;
                    }
                float inv = A > 0.001f ? 1.0f / A : 0;
                face_rgb[f][y * FW + x] = C((int)(R * inv), (int)(G * inv), (int)(B * inv));
                face_a[f][y * FW + x] = (uint8_t)(A * 255.0f / (ss * ss));
            }
        }
        for (int y = 0; y < FH; y++) {
            int x0 = FW, x1 = 0;
            for (int x = 0; x < FW; x++) if (face_a[f][y * FW + x]) { if (x < x0) x0 = x; x1 = x; }
            face_x0[f][y] = x0 >= FW ? 0 : x0; face_x1[f][y] = x1;
        }
        face_baked[f] = 1;
        printf("FACE bake frame %d/%d\n", f + 1, NFACE);
}
static void face_bake_frame(int f) { face_bake_frame_ss(f, 2); }
static void face_bake(void) {
    for (int f = 0; f < NFACE; f++) face_bake_frame(f);
    printf("FACE baked %d frames %dx%d 2xSSAA mem=%dKB\n", NFACE, FW, FH,
           NFACE * FW * FH * 3 / 1024);
}
#ifndef SPAGHETTI_HOST
static void face_bake_task(void *arg) {
    (void)arg;
    static const int order[NFACE] = {0,1,2,3,12,13,4,5,6,7,8,9,10,11};
    for (int i = 0; i < NFACE; i++) face_bake_frame(order[i]); // frame0 rebake 2xSS
    printf("FACE lazy bake complete\n");
    vTaskDelete(NULL);
}
#endif
static int face_frame_pick(float mouth, float unc) {
    int mi = mouth < 0.20f ? 0 : mouth < 0.50f ? 1 : mouth < 0.82f ? 2 : 3;
    int ui = unc < 0.25f ? 0 : unc < 0.75f ? 1 : 2;
    return ui * 4 + mi;
}


// ---------- render ----------
static void ellipse_disc(float cx, float cy, float rx, float ry, uint16_t c) {
    int y0 = (int)(cy - ry), y1 = (int)(cy + ry + 0.5f);
    for (int y = y0; y <= y1; y++) {
        float dy = (y - cy) / ry, t = 1.0f - dy * dy;
        if (t < 0) continue;
        int dx = (int)(rx * sqrtf(t));
        span(y, (int)cx - dx, (int)cx + dx, c);
    }
}
static void ellipse_shaded(float cx, float cy, float rx, float ry,
                           int r0, int g0, int b0, int r1, int g1, int b1) {
    int y0 = (int)(cy - ry), y1 = (int)(cy + ry + 0.5f);
    for (int y = y0; y <= y1; y++) {
        float dy = (y - cy) / ry, t = 1.0f - dy * dy;
        if (t < 0) continue;
        int dx = (int)(rx * sqrtf(t));
        float f = clampf((y - (cy - ry)) / (2 * ry), 0, 1);
        span(y, (int)cx - dx, (int)cx + dx,
             C((int)lerpf(r0, r1, f), (int)lerpf(g0, g1, f), (int)lerpf(b0, b1, f)));
    }
}
static void thick_line(float x0, float y0, float x1, float y1, float w, int r, int g, int b) {
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    int steps = (int)(len / (w > 1.2f ? w * 0.85f : 1.0f)) + 1;
    for (int i = 0; i <= steps; i++) {
        float t = (float)i / steps;
        disc(x0 + dx * t, y0 + dy * t, w, C(r, g, b));
    }
}
static void thick_line_hi(float x0, float y0, float x1, float y1, float w,
                          int r, int g, int b, int hr, int hg, int hb) {
    thick_line(x0, y0, x1, y1, w, r, g, b);
    thick_line(x0 - w * 0.35f, y0 - w * 0.35f, x1 - w * 0.35f, y1 - w * 0.35f,
               w * 0.45f, hr, hg, hb);
}
static void bezier_strand(float x0, float y0, float cx, float cy, float x1, float y1,
                          float w, int r, int g, int b) {
    float px = x0, py = y0;
    for (int i = 1; i <= 10; i++) {
        float t = i / 10.0f, mt = 1 - t;
        float x = mt * mt * x0 + 2 * mt * t * cx + t * t * x1;
        float y = mt * mt * y0 + 2 * mt * t * cy + t * t * y1;
        thick_line(px, py, x, y, w, r, g, b);
        px = x; py = y;
    }
}
static void text_s(int cx, int y, const char *s, int scale, int r, int g, int b) {
    draw_text_c(cx + scale, y + scale, s, scale, 30, 12, 8);
    draw_text_c(cx, y, s, scale, r, g, b);
}
static void panel(int x, int y, int w, int h) {
    for (int j = y; j < y + h; j++) span(j, x, x + w - 1, C(38, 20, 16));
    glow_line(x, y, x + w, y, 255, 190, 90, 0.8f);
    glow_line(x, y + h, x + w, y + h, 255, 190, 90, 0.8f);
    glow_line(x, y, x, y + h, 255, 190, 90, 0.8f);
    glow_line(x + w, y, x + w, y + h, 255, 190, 90, 0.8f);
}
static void draw_gear(int cx, int cy) {
    disc(cx, cy, 13, C(40, 24, 18));
    for (int k = 0; k < 8; k++) {
        float a = k * TAU_F / 8;
        glow_line(cx + 6 * cosf(a), cy + 6 * sinf(a), cx + 11 * cosf(a), cy + 11 * sinf(a),
                  240, 210, 160, 0.9f);
    }
    ring_glow(cx, cy, 6, 2.5f, 240, 210, 160, 0.9f);
    disc(cx, cy, 2.5f, C(255, 240, 210));
}
// precomputed noodle mound strands
#define NSTRAND 54
static float strand_par[NSTRAND][4];
static int strands_init_done;
static void strands_init(void) {
    if (strands_init_done) return;
    strands_init_done = 1;
    uint32_t save = rng_state; rng_state = 424242;
    for (int i = 0; i < NSTRAND; i++) {
        strand_par[i][0] = (rndf() - 0.5f) * 78;   // cx offset
        strand_par[i][1] = (rndf() - 0.5f) * 34;   // cy offset
        strand_par[i][2] = 12 + rndf() * 26;       // radius
        strand_par[i][3] = rndf() * TAU_F;         // phase
    }
    rng_state = save;
}
// wide seated torso behind the table (shoulders fill frame width)
static void draw_torso(float t) {
    (void)t;
    ellipse_shaded(180, 262, 142, 66, 52, 54, 68, 34, 36, 48); // suit mass
    // shirt V + tie + lapels
    float sx_[3] = {140, 220, 180}, sy_[3] = {198, 198, 262};
    poly_fill(sx_, sy_, 3, C(236, 232, 222));
    float tx_[4] = {172, 188, 184, 176}, ty_[4] = {206, 206, 254, 254};
    poly_fill(tx_, ty_, 4, C(148, 34, 40));
    thick_line(140, 198, 176, 254, 3.2f, 66, 68, 84);
    thick_line(220, 198, 184, 254, 3.2f, 66, 68, 84);
    thick_line(180, 210, 180, 250, 1.4f, 196, 90, 92); // tie sheen
    if (has_unlock(UN_BIB)) {
        float bx[4] = {132, 228, 246, 114}, by[4] = {202, 202, 258, 258};
        poly_fill(bx, by, 4, C(244, 240, 230));
        for (int i = 0; i < 6; i++)
            disc(142 + i * 16, 222 + (i % 3) * 11, 4, C(178, 52, 36));
    }
}
static void draw_table_front(void) {
    for (int y = 248; y < H; y++) {
        float ty = (y - 248) / 112.0f;
        int r = (int)lerpf(96, 128, ty), g = (int)lerpf(60, 80, ty), b = (int)lerpf(34, 46, ty);
        span(y, 0, W - 1, C(r, g, b));
        float rw = 84.0f + ty * 58.0f; // runner widening to camera
        int cs = (int)lerpf(146, 198, ty);
        span(y, (int)(180 - rw), (int)(180 + rw), C(cs, (int)(cs * 0.89f), (int)(cs * 0.72f)));
        span(y, (int)(180 - rw - 7), (int)(180 - rw - 3), C(140, 46, 38));
        span(y, (int)(180 + rw + 3), (int)(180 + rw + 7), C(140, 46, 38));
    }
    glow_line(0, 248, W, 248, 255, 196, 130, 0.32f); // table edge highlight
    for (int i = 0; i < 5; i++) // wood plank seams radiating
        glow_line(180 + (i - 2) * 46, 250, 180 + (i - 2) * 86, 359, 60, 36, 20, 0.5f);
}
static float plate_remain_override = -1;
static int plate_baking;
static void draw_plate(float t) {
    strands_init();
    float remain = plate_remain_override >= 0 ? plate_remain_override : 1.0f - 0.72f * (forkfuls_target ? (float)forkfuls_done / forkfuls_target : 0);
    if (state == ST_TITLE && plate_remain_override < 0) remain = 0.92f;
    int sr, sg, sb; sauce_color(&sr, &sg, &sb);
    // large foreground plate, cropped by frame bottom (meme close-up)
    ellipse_shaded(180, 306, 122, 52, 254, 250, 242, 192, 184, 174);
    ellipse_shaded(180, 304, 108, 44, 242, 236, 224, 204, 196, 186);
    for (int i = 0; i < 110; i++) {
        float a = i * TAU_F / 110;
        add_px((int)(180 + 115 * cosf(a)), (int)(305 + 47 * sinf(a)), 52, 84, 52);
        add_px((int)(180 + 100 * cosf(a)), (int)(304 + 40 * sinf(a)), -34, -34, -30);
    }
    // glossy sauce pool
    ellipse_shaded(180, 302, 90, 37, sr + 42, sg + 26, sb + 18, sr - 40, sg - 18, sb - 14);
    ellipse_disc(146, 288, 34, 10, C(sr + 58, sg + 40, sb + 30)); // sauce sheen
    // noodle mound, tall and glossy
    int nr = LV()->noodle[0], ng = LV()->noodle[1], nb = LV()->noodle[2];
    float wide = level == 3 ? 3.0f : level == 2 ? 1.5f : 2.1f;
    int ndraw = (int)(NSTRAND * remain); if (qlevel == 1) ndraw = ndraw * 3 / 4; else if (qlevel >= 2) ndraw = ndraw / 2;
    for (int i = 0; i < ndraw; i++) {
        float cx = 180 + strand_par[i][0] * 1.45f * remain;
        float cy = 296 + strand_par[i][1] * remain - 8 * remain;
        float rr = strand_par[i][2] * 1.25f * (0.45f + 0.55f * remain);
        float ph = strand_par[i][3];
        float px = 0, py = 0;
        int shade = (i % 3) * 16;
        for (int k = 0; k <= 12; k++) {
            float a = ph + k / 12.0f * TAU_F * 0.85f;
            float x = cx + rr * cosf(a);
            float y = cy + rr * 0.40f * sinf(a) - 4.0f * sinf(a * 2 + ph);
            if (k > 0) {
                thick_line(px, py + 2.0f, x, y + 2.0f, wide, nr - 78 - shade, ng - 64 - shade, nb - 44);
                thick_line(px, py, x, y, wide, nr - shade, ng - shade, nb - shade / 2);
                thick_line(px - 0.8f, py - 1.2f, x - 0.8f, y - 1.2f, wide * 0.38f,
                           nr + 10, ng + 22, nb + 34); // glossy strand top
            }
            px = x; py = y;
        }
    }
    for (int i = 0; i < 8; i++) { // sauce dollops
        float a = i * 2.4f + 0.7f;
        float x = 180 + 52 * remain * cosf(a), y = 294 + 22 * remain * sinf(a);
        ellipse_disc(x, y, 9, 5, C(sr + 10, sg + 5, sb + 4));
        disc(x - 4, y - 2.5f, 2.8f, C(sr + 100, sg + 80, sb + 68));
    }
    for (int i = 0; i < 6; i++) { // basil
        float x = 128 + i * 21 + sinf(i * 7.0f) * 7, y = 282 + (i % 3) * 11;
        ellipse_disc(x, y, 5.8f, 3.4f, C(42, 108, 44));
        glow_line(x - 6, y, x + 6, y - 1, 96, 196, 92, 0.55f);
    }
    for (int i = 0; i < 34; i++) { // parmesan
        float a = hash2(i, 77) * TAU_F, rr = hash2(i, 78) * 70 * remain;
        add_px((int)(180 + rr * cosf(a)), (int)(296 + rr * 0.40f * sinf(a)), 96, 90, 64);
    }
    for (int i = 0; i < 3; i++) { // meatballs, glossy
        float x = 126 + i * 54, y = 316 - (i % 2) * 15;
        disc(x, y, 14.5f, C(104, 56, 36));
        disc(x - 4, y - 5, 8, C(146, 88, 56));
        disc(x - 5, y - 7, 3.2f, C(210, 152, 108));
        ellipse_disc(x + 3, y + 6, 8, 4, C(sr + 10, sg + 4, sb + 3));
    }
    arc_glow(180, 304, 112, PI_F * 1.08f, PI_F * 1.48f, 255, 255, 250, 0.35f);
    // steam wisps rising off the mound (animated, translucent)
    if (!plate_baking && qlevel < 2) for (int i = 0; i < 3; i++) {
        float bx = 128 + i * 48 + sinf(t * 1.3f + i * 2.1f) * 5;
        for (int k = 0; k < 16; k++) {
            float f = k / 15.0f;
            float x = bx + sinf(f * 5.2f + t * 2.0f + i * 1.9f) * (3 + f * 7);
            float y = 282 - f * 44;
            int a = (int)(52 * (1 - f) * (0.4f + 0.6f * f));
            blend_px((int)x, (int)y, 245, 240, 235, a);
            blend_px((int)x + 3, (int)y + 2, 245, 240, 235, a * 2 / 3);
            blend_px((int)x - 3, (int)y + 2, 245, 240, 235, a * 2 / 3);
        }
    }
}
static float fork_hx, fork_hy;
static void draw_face(float t) {
    int frame;
    if (phase == PH_SLAP) frame = 13;
    else if (phase == PH_CHEW && bite_size > 0.3f) frame = 12; // slurp cheeks
    else frame = face_frame_pick(mouth_open, uncanny);
    // head bob / pulse / slap shake
    float bob = 0;
    if (phase == PH_CHEW) bob = sinf(chew_t * 16.0f) * 2.2f;
    if (phase == PH_SLAP) bob = sinf(phase_t * 40.0f) * 3.0f * (1 - phase_t);
    float pulse = 1.0f + uncanny * 0.02f * sinf(t * 2.1f);
    float ox = FACE_X + FW * 0.5f * (1 - pulse);
    float oy = FACE_Y + bob + FH * 0.5f * (1 - pulse);
    if (!face_baked[frame]) frame = 0; // lazy bake fallback
    uint16_t *rgb = face_rgb[frame];
    uint8_t *al = face_a[frame];
    if (!rgb) return;
    if (pulse > 0.999f && pulse < 1.001f) {
        for (int y = 0; y < FH; y++) {
            int sy = (int)(oy) + y;
            if ((unsigned)sy >= H) continue;
            uint16_t *row = &g_fb[sy * W];
            uint16_t *srow = &rgb[y * FW];
            uint8_t *arow = &al[y * FW];
            for (int x = face_x0[frame][y]; x <= face_x1[frame][y]; x++) {
                uint8_t a = arow[x];
                if (!a) continue;
                int sx = FACE_X + x;
                if ((unsigned)sx >= W) continue;
                if (a == 255) row[sx] = srow[x];
                else {
                    int r, g, b; unpack(srow[x], &r, &g, &b);
                    blend_px(sx, sy, r, g, b, a);
                }
            }
        }
    } else {
        for (int y = 0; y < FH; y++)
            for (int x = 0; x < FW; x++) {
                int srcx = (int)((x - FW * 0.5f) / pulse + FW * 0.5f);
                int srcy = (int)((y - FH * 0.5f) / pulse + FH * 0.5f);
                if ((unsigned)srcx >= FW || (unsigned)srcy >= FH) continue;
                uint8_t a = al[srcy * FW + srcx];
                if (!a) continue;
                int sx = (int)ox + x, sy = (int)oy + y;
                if ((unsigned)sx >= W || (unsigned)sy >= H) continue;
                if (a == 255) g_fb[sy * W + sx] = rgb[srcy * FW + srcx];
                else {
                    int r, g, b; unpack(rgb[srcy * FW + srcx], &r, &g, &b);
                    blend_px(sx, sy, r, g, b, a);
                }
            }
    }
    float fx = FACE_X + FW / 2, fy = FACE_Y + bob; // face center x, sprite top y
    // accumulated sauce on lips/chin (glossy drips)
    if (face_sauce > 0.03f) {
        int sr, sg, sb; sauce_color(&sr, &sg, &sb);
        float my = fy + 133; // mouth screen y
        for (int i = 0; i < 4; i++) {
            float dx = (i - 1.5f) * 15.0f;
            float len = face_sauce * (10 + hash2(i, 5) * 26);
            if (len < 3) continue;
            thick_line(fx + dx, my + 10, fx + dx + sinf(i * 3.0f) * 3, my + 10 + len,
                       1.8f, sr - 18, sg - 8, sb - 6);
            disc(fx + dx + sinf(i * 3.0f) * 3, my + 11 + len, 2.5f, C(sr + 6, sg + 2, sb));
            add_px((int)(fx + dx - 1), (int)(my + 4 + len * 0.5f), 90, 60, 50);
        }
        ellipse_disc(fx - 26, my - 2, 7 * face_sauce + 2, 4, C(sr, sg, sb));
        ellipse_disc(fx + 28, my + 2, 6 * face_sauce + 2, 3.6f, C(sr, sg, sb));
    }
    // gaze follows fork + heat sweat (uncanny life)
    { float gx = clampf((fork_hx - 180) * 0.018f, -3, 3);
      for (int s=-1;s<=1;s+=2) { float ex=fx+s*(24.5f+uncanny*5.4f), ey=fy+79.3f+(s>0?uncanny*2.2f:0);
        add_px((int)(ex+gx),(int)(ey-3),90,90,80); add_px((int)(ex+gx+1),(int)(ey-3),70,70,60); }
      if (heat_meter > 0.25f || mess > 55) for (int i=0;i<3;i++) {
        float sx=fx-44+i*42, sy=fy+48+fmodf(t*22+i*17,34);
        disc(sx,sy,2.2f,C(190,220,235)); add_px((int)sx-1,(int)sy-1,80,80,70); } }
    // blink overlay (slightly wrong: desync + occasional double)
    float bt = fmodf(t, 3.7f);
    for (int s = -1; s <= 1; s += 2) {
        float off = uncanny * (s > 0 ? 0.14f : 0.0f);
        float ph = bt - off;
        float close_amt = 0;
        if (ph > 3.45f && ph < 3.62f) close_amt = sinf((ph - 3.45f) / 0.17f * PI_F);
        if (uncanny > 0.55f && ph > 1.80f && ph < 1.94f && s > 0)
            close_amt = sinf((ph - 1.80f) / 0.14f * PI_F); // one-eye extra blink
        if (close_amt > 0.05f && phase != PH_SLAP) {
            float ex = fx + s * (24.5f + uncanny * 5.4f);
            float ey = fy + 79.3f + (s > 0 ? uncanny * 2.2f : 0);
            ellipse_disc(ex, ey - 2 + close_amt * 2.5f, 11.5f, 2.8f + close_amt * 4.2f,
                         C(156, 100, 68));
            glow_line(ex - 12, ey + close_amt * 4, ex + 12, ey + close_amt * 4,
                      60, 40, 34, 0.85f);
        }
    }
}
// fork + hand + wound noodles; returns fork head pos via globals
static void draw_fork(float t) {
    float tx, ty, hx, hy; // fork head, hand
    float lift = 0;
    if (phase == PH_BITE) lift = clampf(phase_t * 3.2f, 0, 1);
    else if (phase == PH_CHEW || phase == PH_SLAP || phase == PH_WATER) lift = 1;
    lift = lift * lift * (3 - 2 * lift);
    // twirl: fork in the mound; bite: raised to the mouth, meme-style
    tx = lerpf(224, 232, lift);
    ty = lerpf(284, 164 + sinf(t * 3.0f) * 2.5f, lift);
    hx = lerpf(314, 316, lift); hy = lerpf(230, 208, lift);
    if (phase == PH_SLAP) { tx += sinf(phase_t * 22) * 14 * (1 - phase_t); ty -= 18 * (1 - phase_t); }
    fork_hx = tx; fork_hy = ty;
    int nr = LV()->noodle[0], ng = LV()->noodle[1], nb = LV()->noodle[2];
    int sr, sg, sb; sauce_color(&sr, &sg, &sb);
    float ballx = tx - 9, bally = ty - 7;
    if (bite_size > 0.04f || phase == PH_BITE) {
        if (lift > 0.25f) {
            // long hanging strands fork -> plate (the meme drape)
            int nstr = (qlevel >= 1 ? 4 : 5) + (int)(bite_size * (qlevel >= 1 ? 3 : 6));
            for (int i = 0; i < nstr; i++) {
                float f = nstr > 1 ? i / (float)(nstr - 1) : 0.5f;
                float sx0 = 148 + f * 74, sy0 = 292 + sinf(i * 2.1f) * 6;
                float ex = ballx - 8 + f * 18, ey = bally + 8;
                float cxp = (sx0 + ex) / 2 + sinf(t * 2.2f + i * 1.7f) * 7 - 6 + strand_sway * (0.4f + f * 0.6f);
                float cyp = (sy0 + ey) / 2 + 24 + bite_size * 14 + i * 3; // sag grows with bite
                if (uncanny > 0.62f && i == 1) { cxp = 180; cyp = 202; } // through chin
                int shade = (i % 3) * 18;
                if (qlevel == 0) bezier_strand(sx0, sy0, cxp + 1.6f, cyp + 1.6f, ex, ey,
                              1.9f, nr - 72 - shade, ng - 60 - shade, nb - 42);
                bezier_strand(sx0, sy0, cxp, cyp, ex, ey,
                              1.9f, nr - shade, ng - shade, nb - shade / 2);
                if (qlevel == 0) bezier_strand(sx0 - 0.9f, sy0 - 1, cxp - 0.9f, cyp - 1, ex - 0.9f, ey - 1,
                              0.75f, nr + 12, ng + 26, nb + 40); // glossy edge
                if (i % 2 == 0) { // sauce drip bead sliding down
                    float dp = fmodf(t * 0.35f + i * 0.23f, 1.0f), mt = 1 - dp;
                    float dxp = mt * mt * ex + 2 * mt * dp * cxp + dp * dp * sx0;
                    float dyp = mt * mt * ey + 2 * mt * dp * cyp + dp * dp * sy0;
                    disc(dxp, dyp, 2.6f, C(sr + 14, sg + 7, sb + 5));
                    add_px((int)dxp - 1, (int)dyp - 1, 110, 84, 66);
                }
            }
        } else { // twirl: short strands mound -> fork
            int nstr = 3 + (int)(bite_size * 7);
            for (int i = 0; i < nstr; i++) {
                float sx0 = 188 + i * 6.0f, sy0 = 292;
                float cxp = (sx0 + tx) / 2 + sinf(t * 2.4f + i * 1.7f) * 5;
                float cyp = (sy0 + ty) / 2 + 20 + i * 3;
                int shade = (i % 3) * 18;
                bezier_strand(sx0, sy0, cxp, cyp, ballx + (i - nstr / 2) * 2.4f, bally + 6,
                              1.8f, nr - shade, ng - shade, nb - shade / 2);
            }
        }
    }
    // fork handle (metallic, bends when uncanny)
    float bend = uncanny > 0.18f ? sinf(t * 1.8f) * 9 * uncanny : 0;
    float mx = (tx + hx) / 2, my = (ty + hy) / 2 - 10 + bend;
    int gold = has_unlock(UN_GOLDFORK);
    int mr = gold ? 226 : 196, mg = gold ? 178 : 204, mb = gold ? 84 : 214;
    int hr2 = gold ? 255 : 244, hg2 = gold ? 232 : 248, hb2 = gold ? 160 : 252;
    thick_line_hi(tx, ty, mx, my, 3.6f, mr - 60, mg - 60, mb - 56, hr2, hg2, hb2);
    thick_line_hi(mx, my, hx, hy, 4.2f, mr - 46, mg - 46, mb - 42, hr2, hg2, hb2);
    // tines pointing at the mouth
    float tang = phase == PH_TWIRL ? fork_angle : -0.7f;
    for (int i = 0; i < 4; i++) {
        float off = (i - 1.5f) * 5.0f;
        float pxv = cosf(tang + PI_F / 2) * off, pyv = sinf(tang + PI_F / 2) * off * 0.6f;
        float tipx = tx + pxv - 19 + cosf(tang) * 5;
        float tipy = ty + pyv - 14 + sinf(tang) * 5;
        thick_line_hi(tx + pxv * 0.5f, ty + pyv * 0.5f, tipx, tipy, 1.8f,
                      mr - 40, mg - 40, mb - 36, hr2, hg2, hb2);
    }
    // wound noodle ball on fork
    float ball_r = 5 + bite_size * 21;
    if (phase == PH_CHEW) ball_r *= clampf(1.0f - chew_t * 1.1f, 0.15f, 1);
    if (bite_size > 0.03f) {
        disc(ballx, bally, ball_r, C(nr - 96, ng - 84, nb - 56));
        int nball = qlevel >= 1 ? 9 : 14;
        for (int i = 0; i < nball; i++) {
            float a0 = fork_angle * 1.6f + i * TAU_F / nball + hash2(i, 9) * 0.8f;
            float rr = ball_r * (0.22f + 0.78f * hash2(i, 31));
            float px = 0, py = 0;
            int shade = (i % 3) * 20;
            for (int k = 0; k <= 8; k++) {
                float a = a0 + k / 8.0f * PI_F * 1.25f;
                float x = ballx + rr * cosf(a);
                float y = bally + rr * 0.80f * sinf(a);
                if (k > 0) {
                    thick_line(px, py, x, y, 2.1f, nr - shade, ng - shade, nb - shade / 2);
                    thick_line(px - 0.7f, py - 1.0f, x - 0.7f, y - 1.0f, 0.8f,
                               nr + 10, ng + 24, nb + 36);
                }
                px = x; py = y;
            }
        }
        ellipse_disc(ballx - 6, bally - 8, ball_r * 0.36f, ball_r * 0.23f, C(sr + 16, sg + 8, sb + 6));
        ellipse_disc(ballx + 7, bally + 4, ball_r * 0.27f, ball_r * 0.18f, C(sr + 8, sg + 4, sb + 3));
        disc(ballx - 9, bally - 10, ball_r * 0.11f + 1, C(sr + 104, sg + 82, sb + 68));
    }
    if (lift > 0.25f && bite_size > 0.04f) {
        // strands fork -> mouth draped over ball edge into the grin
        for (int i = 0; i < 5; i++) {
            float my2 = 150 + i * 3.4f;
            float sx0 = ballx - ball_r * 0.72f, sy0 = bally + 2 + i * 3.0f;
            float cxp = (sx0 + 192) / 2 + sinf(t * 3.1f + i * 2.0f) * 3;
            float cyp = my2 + 24 + i * 5;
            int shade = (i % 3) * 16;
            if (qlevel == 0) bezier_strand(sx0, sy0 + 1.5f, cxp, cyp + 1.5f, 194, my2,
                          1.8f, nr - 70 - shade, ng - 58 - shade, nb - 40);
            bezier_strand(sx0, sy0, cxp, cyp, 194, my2 - 1,
                          1.8f, nr - shade, ng - shade, nb - shade / 2);
            if (qlevel == 0) bezier_strand(sx0 - 0.8f, sy0 - 1, cxp - 0.8f, cyp - 1, 193, my2 - 2,
                          0.7f, nr + 12, ng + 26, nb + 40);
        }
    }
    // hand gripping handle (+ extra finger when uncanny), suit cuff
    ellipse_disc(hx + 26, hy + 12, 17, 13, C(44, 46, 60));      // cuff/sleeve
    ellipse_disc(hx + 19, hy + 11, 15, 11.5f, C(162, 104, 72)); // palm/wrist
    int nfing = uncanny > 0.34f ? 5 : 4;
    for (int i = 0; i < nfing; i++) {
        float ft = i / (float)(nfing - 1);
        float fx0 = hx - 7 + ft * 21, fy0 = hy - 15 + ft * 7;
        float wig = sinf(t * 2.2f + i * 1.3f) * (uncanny > 0.34f && i == nfing - 1 ? 3.5f : 0.8f);
        thick_line_hi(fx0, fy0 + wig, fx0 - 7, fy0 + 15 + wig, 6.0f,
                      166, 108, 74, 198, 138, 98);
        ellipse_disc(fx0 - 7, fy0 + 16 + wig, 3.4f, 2.6f, C(222, 182, 164)); // nail
    }
    thick_line_hi(hx - 17, hy + 17, hx + 2, hy + 4, 5.8f, 172, 114, 80, 202, 142, 102); // thumb
}
static void draw_meatball_bonus(float t) {
    if (!meat_active || phase != PH_TWIRL) return;
    float mx = 180 + 82 * cosf(meat_angle), my = 300 + 42 * sinf(meat_angle);
    float d = fabsf(ang_diff(fork_angle, meat_angle));
    int aligned = d < 0.38f;
    // fork angle marker on same ellipse
    float fx = 180 + 82 * cosf(fork_angle), fy = 300 + 42 * sinf(fork_angle);
    ring_glow(fx, fy, 8, 2.5f, aligned ? 120 : 255, aligned ? 255 : 220, 90, 0.95f);
    if (meat_kind==3) { ellipse_disc(mx,my,16,10,C(226,178,104)); thick_line(mx-12,my-3,mx+12,my-5,2.2f,150,104,52); }
    else disc(mx, my, 13, meat_kind==1?C(214,164,52):meat_kind==2?C(176,52,34):C(112, 62, 40));
    disc(mx - 4, my - 5, 7, C(150, 92, 58));
    disc(mx - 5, my - 6, 2.8f, C(205, 150, 108));
    if (aligned && ((int)(t * 6) & 1)) text_s(102, 208, "TAP!", 3, 40, 190, 70);
    else text_s(102, 216, meat_kind==1?"GOLDEN! ALIGN!":meat_kind==2?"SPICY! ALIGN!":meat_kind==3?"GARLIC! ALIGN!":"ALIGN FORK!", 1, 255, 220, 160);
}
static void draw_particles(void) {
    for (int i = 0; i < MAX_PART; i++) if (parts[i].alive) {
        part_t *p = &parts[i];
        float f = clampf(p->life / p->maxlife, 0, 1);
        if (p->grav == 0) { // steam: soft alpha puff (shape at high uncanny)
            int a = (int)(46 * f);
            if (uncanny > 0.78f && (i % 17 == 0)) { // steam heart-ish
                blend_px((int)p->x - 3, (int)p->y, 255, 240, 240, a + 40);
                blend_px((int)p->x + 3, (int)p->y, 255, 240, 240, a + 40);
                blend_px((int)p->x, (int)p->y + 4, 255, 240, 240, a + 40);
            }
            for (int j = -1; j <= 1; j++)
                blend_px((int)p->x + j * 3, (int)p->y, p->r, p->g, p->b, a);
            blend_px((int)p->x, (int)p->y - 3, p->r, p->g, p->b, a);
        } else {
            disc(p->x, p->y, p->size * (0.5f + 0.5f * f), C(p->r, p->g, p->b));
        }
    }
    // splatter decals on screen
    int sr, sg, sb; sauce_color(&sr, &sg, &sb);
    for (int i = 0; i < 24; i++) if (splats[i].life > 0) {
        splat_t *s = &splats[i];
        float f = clampf(s->life / 4.5f, 0, 1);
        int a = (int)(215 * f);
        for (int k = 0; k < 9; k++) {
            float ang = hash2(s->seed, k) * TAU_F;
            float rr = s->r * (0.3f + hash2(s->seed, k + 20) * 0.8f);
            float x = s->x + rr * cosf(ang), y = s->y + rr * 0.8f * sinf(ang);
            float rad = s->r * (0.22f + hash2(s->seed, k + 40) * 0.3f);
            int y0 = (int)(y - rad), y1 = (int)(y + rad);
            for (int yy = y0; yy <= y1; yy++) {
                float dy = yy - y, tt = rad * rad - dy * dy;
                if (tt < 0) continue;
                int dx = (int)sqrtf(tt);
                for (int xx = (int)x - dx; xx <= (int)x + dx; xx++)
                    blend_px(xx, yy, sr, sg, sb, a);
            }
        }
        add_px((int)s->x - 2, (int)s->y - 2, 70, 50, 40); // gloss dot
    }
}
static void draw_hud(float t) {
    char buf[48];
    // timer arc across top
    float tf = plate_time_max > 0 ? clampf(plate_timer / plate_time_max, 0, 1) : 0;
    arc_glow(CX, CY, 171, -PI_F * 0.78f, -PI_F * 0.78f + PI_F * 0.56f * tf,
             plate_timer < 8 ? 255 : 120, plate_timer < 8 ? 80 : 230, 110, 0.95f);
    // mess arc left, heat arc right
    arc_glow(CX, CY, 171, PI_F * 0.62f, PI_F * 0.62f + PI_F * 0.42f * clampf(mess / 100, 0, 1),
             230, 90, 60, 0.9f);
    if (LV()->heat)
        arc_glow(CX, CY, 171, -PI_F * 0.06f, -PI_F * 0.06f + PI_F * 0.42f * heat_meter,
                 255, 130, 40, 0.95f);
    snprintf(buf, sizeof(buf), "%d", score);
    draw_text(62, 50, buf, 3, 255, 244, 214);
    snprintf(buf, sizeof(buf), "LV%d", level);
    draw_text(62, 76, buf, 2, 255, 220, 150);
    if (combo >= 2) {
        snprintf(buf, sizeof(buf), combo>=6?"FEVER x%d":"COMBO x%d", combo);
        text_s(180, 16, buf, 2, 255, 214, 90);
    }
    // forkful pips
    for (int i = 0; i < forkfuls_target; i++) {
        float x = 180 + (i - (forkfuls_target - 1) / 2.0f) * 17;
        if (i < forkfuls_done) { disc(x, 340, 5.5f, C(255, 196, 84)); disc(x - 1.5f, 338, 2, C(255, 244, 210)); }
        else ring_glow(x, 340, 5.5f, 1.8f, 220, 200, 170, 0.55f);
    }
    draw_text(24, 196, "MESS", 1, 255, 170, 140);
    if (LV()->heat) draw_text(306, 196, "HEAT", 1, 255, 170, 110);
    if (rhythm > 0.05f) { rect(126, 306, 108, 5, C(44,28,22)); rect(126,306,(int)(108*rhythm),5,C(255,214,90)); text_s(180,296,"RHYTHM",1,255,230,160); }
    // bite meter + sweet-spot needle (twirl) / mouth meter (bite)
    if (phase == PH_TWIRL) {
        rect(96, 318, 168, 9, C(44, 28, 22));
        rect(96, 318, (int)(168 * bite_size), 9,
             bite_size >= 0.35f ? C(140, 230, 110) : C(240, 196, 90));
        rect(96 + (int)(168 * 0.35f), 316, 2, 13, C(255, 255, 240));
        // speed needle: green zone 6..slip
        float rate = clampf(twirl_rate_ema, 0, 55);
        int nx = 96 + (int)(168 * rate / 55.0f);
        int gx0 = 96 + (int)(168 * 6 / 55.0f), gx1 = 96 + (int)(168 * lv_slip() / 55.0f);
        rect(gx0, 330, gx1 - gx0, 4, C(70, 160, 80));
        rect(nx - 1, 328, 3, 8, rate > lv_slip() ? C(255, 70, 60) : C(255, 244, 214));
        rect(84, 229, 192, 19, C(38, 21, 14));
        text_s(180, 232, bite_size >= 0.35f ? "TAP TO LIFT!" : "TWIRL THE KNOB!", 2, 255, 240, 200);
    } else if (phase == PH_BITE) {
        rect(96, 318, 168, 9, C(44, 28, 22));
        int j = judge_bite(mouth_open);
        rect(96, 318, (int)(168 * mouth_open), 9,
             j == 3 ? C(255, 220, 80) : j == 2 ? C(140, 230, 110) : j == 1 ? C(240, 196, 90) : C(220, 90, 70));
        rect(96 + (int)(168 * 0.92f), 316, 2, 13, C(255, 255, 240));
        rect(84, 229, 192, 19, C(38, 21, 14));
        text_s(180, 232, j == 3 ? "NOW!" : "TAP AT WIDE OPEN!", 2,
               j == 3 ? 255 : 255, j == 3 ? 230 : 240, j == 3 ? 110 : 200);
    }
    if (banner_t > 0) {
        float f = clampf(banner_t, 0, 1);
        text_s(180, 216, banner, 2, (int)(255 * f), (int)(230 * f), (int)(160 * f));
    }
    (void)t;
}
static uint16_t *scene_fb;
static int scene_key = -1;
static float prof_scene, prof_face, prof_fork;
#ifndef SPAGHETTI_HOST
static int64_t prof_now(void){ return esp_timer_get_time(); }
#else
static int64_t prof_now(void){ return 0; }
#endif
static void render_scene(float t) {
    int64_t _p0 = prof_now();
    // baked static layer: bg+torso+table+plate (rebaked only when plate
    // fullness bucket / sauce / level / bib changes) — plate strands were
    // the #1 render cost every frame.
    float remain = state == ST_TITLE ? 0.92f :
        1.0f - 0.72f * (forkfuls_target ? (float)forkfuls_done / forkfuls_target : 0);
    int bucket = (int)(remain * 5.0f);
    int key = bucket * 1000 + sauce_skin * 100 + level * 10 + (has_unlock(UN_BIB) ? 1 : 0);
    if (!scene_fb) {
#ifdef SPAGHETTI_HOST
        scene_fb = malloc(W * H * 2);
#else
        scene_fb = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM);
#endif
    }
    if (scene_fb && key != scene_key) {
        scene_key = key;
        uint16_t *save = g_fb;
        memcpy(scene_fb, bg_fb, W * H * 2);
        g_fb = scene_fb;
        plate_baking = 1;
        plate_remain_override = 0.18f + bucket * 0.18f;
        draw_torso(0); draw_table_front(); draw_plate(0);
        plate_remain_override = -1; plate_baking = 0;
        g_fb = save;
    }
    memcpy(g_fb, scene_fb ? scene_fb : bg_fb, W * H * 2);
    int64_t _p1 = prof_now(); prof_scene += (_p1-_p0)/1000.0f;
    float shx = shake_t > 0 ? (rndf() - 0.5f) * 7 * shake_t : 0;
    (void)shx; // shake applied via face bob; bg stays put for readability
    if (!scene_fb) { draw_torso(t); draw_table_front(); draw_plate(t); }
    else if (qlevel < 2) { // steam wisps only (plate is baked)
        plate_baking = 0;
        for (int i = 0; i < 3; i++) {
            float bx = 128 + i * 48 + sinf(t * 1.3f + i * 2.1f) * 5;
            for (int k = 0; k < 12; k++) {
                float f = k / 11.0f;
                float x = bx + sinf(f * 5.2f + t * 2.0f + i * 1.9f) * (3 + f * 7);
                float y = 282 - f * 44;
                int a = (int)(46 * (1 - f));
                blend_px((int)x, (int)y, 245, 240, 235, a);
                blend_px((int)x + 3, (int)y + 2, 245, 240, 235, a * 2 / 3);
            }
        }
    }
    draw_face(t);
    int64_t _p2 = prof_now(); prof_face += (_p2-_p1)/1000.0f;
    draw_fork(t);
    prof_fork += (prof_now()-_p2)/1000.0f;
    draw_meatball_bonus(t);
    draw_particles();
    for (int i = 0; i < 10; i++) if (ftxt[i].life > 0) {
        float f = clampf(ftxt[i].life / ftxt[i].maxlife, 0, 1);
        text_s((int)ftxt[i].x, (int)ftxt[i].y, ftxt[i].txt, ftxt[i].scale,
               (int)(ftxt[i].r * f + 40), (int)(ftxt[i].g * f + 30), (int)(ftxt[i].b * f + 24));
    }
    if (flash_t > 0) {
        for (int y = 0; y < H; y += 2)
            for (int x = 0; x < W; x += 2)
                add_px(x, y, 46, 18, 10);
    }
}
static void draw_settings(void) {
    panel(55, 42, 250, 276);
    text_s(180, 54, "SETTINGS", 3, 255, 240, 210);
    char buf[40];
    snprintf(buf, sizeof(buf), "VOLUME %d%%", aud_vol_pct);
    draw_text_c(180, 92, buf, 2, 255, 232, 200);
    rect(95, 116, 170, 8, C(80, 54, 40));
    rect(95, 116, 170 * aud_vol_pct / 100, 8, C(255, 196, 84));
    draw_text_c(78, 108, "-", 3, 255, 255, 255);
    draw_text_c(282, 108, "+", 3, 255, 255, 255);
    snprintf(buf, sizeof(buf), "AUDIO %s", aud_mode == 0 ? "MUSIC+SFX" : aud_mode == 1 ? "SFX" : "MUTE");
    draw_text_c(180, 136, buf, 2, 255, 232, 200);
    snprintf(buf, sizeof(buf), "BUZZER %s", buzzer_on ? "ON" : "OFF");
    draw_text_c(180, 162, buf, 2, 255, 232, 200);
    snprintf(buf, sizeof(buf), "BRIGHT %d%%", bright_pct);
    draw_text_c(180, 188, buf, 2, 255, 232, 200);
    draw_text_c(78, 182, "-", 3, 255, 255, 255);
    draw_text_c(282, 182, "+", 3, 255, 255, 255);
    rect(105, 214, 150, 30, C(70, 42, 30));
    rect(105, 214, 150, 2, C(255, 196, 84));
    rect(105, 242, 150, 2, C(255, 196, 84));
    text_s(180, 219, "LAUNCHER", 3, 255, 226, 170);
    text_s(180, 256, "CLOSE", 3, 255, 224, 120);
    draw_text_c(180, 288, "KNOB = VOLUME", 1, 220, 196, 160);
}
static int unl_sel, unl_arm; static float unl_arm_t;
static void draw_unlocks(float t) {
    panel(34, 30, 292, 300);
    char buf[52];
    text_s(180, 40, "UNLOCKS", 3, 255, 224, 120);
    snprintf(buf, sizeof(buf), "BANK %d PTS  %d/%d OWNED", bank_points, unlocks_owned(), UN_COUNT);
    draw_text_c(180, 68, buf, 1, 255, 236, 200);
    for (int row = 0; row < 7; row++) {
        int idx = unl_sel - 3 + row;
        if (idx < 0 || idx >= UN_COUNT) continue;
        int y = 92 + row * 30;
        int sel = idx == unl_sel;
        if (sel) rect(48, y - 3, 264, 26, C(84, 48, 30));
        int owned = has_unlock(idx);
        int afford = bank_points >= UN_COST[idx];
        snprintf(buf, sizeof(buf), "%s%s", sel ? "> " : "  ", UN_NAMES[idx]);
        draw_text(54, y, buf, 2, owned ? 150 : afford ? 248 : 160,
                  owned ? 240 : afford ? 238 : 150, owned ? 160 : 190);
        if (owned) {
            const char *st = "OWNED";
            if (idx == UN_PESTO) st = sauce_skin == 1 ? "EQUIPPED" : "TAP EQUIP";
            if (idx == UN_ALFREDO) st = sauce_skin == 2 ? "EQUIPPED" : "TAP EQUIP";
            draw_text_c(268, y + 2, st, 1, 150, 240, 160);
        } else {
            snprintf(buf, sizeof(buf), "%d", UN_COST[idx]);
            draw_text_c(268, y + 2, buf, 2, 255, afford ? 224 : 110, afford ? 120 : 110);
        }
    }
    if (unl_arm && t < unl_arm_t)
        text_s(180, 304, "TAP AGAIN TO BUY", 2, 255, 200, 90);
    else
        draw_text_c(180, 306, "KNOB SCROLL  TAP BUY  GEAR BACK", 1, 226, 204, 170);
}
static void render_ui(float t) {
    char buf[64];
    if (state == ST_UNLOCKS) {
        draw_unlocks(t);
    } else if (state == ST_HOWTO) {
        panel(40, 44, 280, 272);
        text_s(180, 56, "HOW TO EAT", 3, 255, 232, 180);
        draw_text_c(180, 96, "1. TWIRL KNOB STEADY", 2, 255, 240, 210);
        draw_text_c(180, 118, "TOO FAST OR FLIP = SLIP!", 1, 255, 200, 160);
        draw_text_c(180, 140, "2. TAP TO LIFT FORK", 2, 255, 240, 210);
        draw_text_c(180, 162, "3. TAP AT WIDE OPEN", 2, 255, 240, 210);
        draw_text_c(180, 184, "MISTIME = FACE SPLAT", 1, 255, 200, 160);
        draw_text_c(180, 206, "ALIGN FORK TO MEATBALL", 2, 255, 240, 210);
        draw_text_c(180, 228, "THEN TAP TO CATCH IT", 1, 255, 200, 160);
        draw_text_c(180, 252, "CLEAR THE PLATE IN TIME", 2, 255, 240, 210);
        if ((int)(t * 1.6f) & 1) text_s(180, 284, "TAP TO START", 2, 255, 224, 120);
    } else if (state == ST_TITLE) {
        text_s(180, 30, "SPAGHETTI SMITH", 2, 255, 238, 180);
        { int rank = bank_points + hi_score; const char *rn = rank>12000?"NONNA LEGEND":rank>6000?"HEAD CHEF":rank>2500?"SOUS CHEF":rank>800?"LINE COOK":"DISHWASHER";
          draw_text_c(180, 48, rn, 1, 255, 220, 150); }
        snprintf(buf, sizeof(buf), "BANK %d  UNLOCKS %d/%d  HI %d",
                 bank_points, unlocks_owned(), UN_COUNT, hi_score);
        if (sel_level > 6) snprintf(buf, sizeof(buf), "< ENDLESS >");
        else snprintf(buf, sizeof(buf), "< LV%d %s >", sel_level, LEVELS[sel_level].name);
        // level select sits over plate bottom area
        rect(86, 318, 188, 38, C(40, 22, 16));
        text_s(180, 321, buf, 2, 190, 255, 200);
        snprintf(buf, sizeof(buf), "BANK %d UNL %d/%d HI %d",
                 bank_points, unlocks_owned(), UN_COUNT, hi_score);
        draw_text_c(180, 339, buf, 1, 255, 236, 196);
        // buttons row
        rect(44, 288, 92, 26, C(58, 34, 20));
        rect(44, 288, 92, 2, C(255, 196, 84));
        text_s(90, 293, "HOWTO", 2, 255, 232, 180);
        rect(224, 288, 92, 26, C(58, 34, 20));
        rect(224, 288, 92, 2, C(255, 196, 84));
        text_s(270, 293, "UNLOCKS", 2, 255, 224, 120);
        { rect(62, 224, 236, 30, C(38, 21, 14)); text_s(180, 228, ((int)(t*1.6f)&1) ? "TAP TO EAT!" : "TWIRL TO EAT!", 3, 255, 240, 170); }
    } else if (state == ST_COUNT) {
        draw_hud(t);
        panel(48, 96, 264, 128);
        snprintf(buf, sizeof(buf), "LV%d %s", level, LV()->name);
        text_s(180, 108, buf, 3, 255, 232, 180);
        text_s(180, 140, LV()->dish, 2, 255, 214, 130);
        draw_text_c(180, 168, LV()->desc, 1, 255, 236, 206);
        snprintf(buf, sizeof(buf), "%d FORKFULS  %d SEC", forkfuls_target, (int)plate_time_max);
        draw_text_c(180, 190, buf, 1, 220, 240, 200);
        if (plate_modifier()) text_s(180, 206, modifier_name(), 2, 255, 190, 110);
    } else if (state == ST_PLAY) {
        draw_hud(t);
    } else if (state == ST_OVER) {
        panel(42, 84, 276, 196);
        text_s(180, 98, banner[0] ? banner : "GAME OVER", 3, 255, 150, 110);
        snprintf(buf, sizeof(buf), "SCORE %d", score);
        text_s(180, 136, buf, 3, 255, 244, 214);
        snprintf(buf, sizeof(buf), "LV%d  COMBO BEST %d", level, combo_best);
        draw_text_c(180, 170, buf, 2, 255, 226, 190);
        snprintf(buf, sizeof(buf), "+%d BANKED  BANK %d", score, bank_points);
        draw_text_c(180, 196, buf, 1, 255, 224, 150);
        int nc = next_unlock_cost();
        if (nc >= 0 && bank_points >= nc)
            draw_text_c(180, 212, "NEW UNLOCK AVAILABLE!", 1, 150, 255, 170);
        snprintf(buf, sizeof(buf), "HI %d", hi_score);
        draw_text_c(180, 226, buf, 2, 255, 214, 90);
        if (state_t > 1.2f && ((int)(t * 1.6f) & 1))
            text_s(180, 250, "TAP FOR TITLE", 2, 255, 240, 200);
    }
    if (!settings_open) draw_gear(306, 58);
    if (settings_open) draw_settings();
    if (t < osd_until) text_s(180, 330, osd_text, 2, 255, 236, 170);
}


// ---------- encoder: shared knob_controls (direction-switch) ----------
// Module raw: A fall = +1, B fall = -1. KC_ENC_SIGN=-1 makes CW knob =
// +detents = clockwise fork/menus (Erik-verified convention, see Ringfall).
#define KC_ENC_SIGN (-1)
static float knob_gain(float det_per_sec) {
    if (det_per_sec <= 15.0f) return 1.0f;
    float g = 1.0f + (det_per_sec - 15.0f) / 55.0f;
    return g > 1.8f ? 1.8f : g;
}

// ---------- input / state transitions (shared host+device) ----------
#ifndef SPAGHETTI_HOST
static void save_settings(void);
static int goto_launcher(void);
static void haptic(uint8_t effect, int min_gap_ms);
static void set_brightness(int pct);
#else
static void save_settings(void) {}
static void save_meta(void) {}
static int goto_launcher(void) { return 0; }
static void haptic(uint8_t e, int g) { (void)e; (void)g; }
static void set_brightness(int p) { (void)p; }
#endif
static void to_title(void) {
    state = ST_TITLE; state_t = 0; attract = 1; aud_intensity = 0;
    combo = 0; uncanny = 0; mess = 0; face_sauce = 0;
    memset(splats, 0, sizeof(splats));
    level = sel_level > 6 ? 6 : sel_level;
    forkfuls_done = 0; forkfuls_target = LV()->target;
    plate_time_max = plate_timer = LV()->time;
    new_forkful();
    printf("TITLE bank=%d hi=%d lvl_unlocked=%d\n", bank_points, hi_score, unlocked_level);
}
static void start_game(void) {
    attract = 0;
    endless_mode = sel_level > 6;
    reset_run();
    state = ST_COUNT; state_t = 0; count_t = 0.9f;
    printf("START lv=%d endless=%d target=%d time=%.0f\n",
           level, endless_mode, forkfuls_target, plate_timer);
}
static void handle_input(int detents, float knob_steps, int touching, int tx, int ty, int touch_edge, float dt, float t) {
    (void)touching; (void)knob_steps;
    // gear: settings overlay; in UNLOCKS gear = back
    if (touch_edge) {
        int dx = tx - 306, dy = ty - 58;
        if (dx * dx + dy * dy < 28 * 28) {
            if (state == ST_UNLOCKS && !settings_open) {
                to_title(); ev_tick++; buzz(1175, 40); return;
            }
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
            if (ty > 80 && ty < 128) {
                if (tx < 110) aud_vol_pct = aud_vol_pct > 10 ? aud_vol_pct - 10 : 0;
                else if (tx > 250) aud_vol_pct = aud_vol_pct < 90 ? aud_vol_pct + 10 : 100;
                ev_tick++; buzz(1568, 35);
            } else if (ty >= 128 && ty < 154) {
                aud_mode = (aud_mode + 1) % 3;
                snprintf(osd_text, sizeof(osd_text), "AUDIO %s",
                         aud_mode == 0 ? "MUSIC+SFX" : aud_mode == 1 ? "SFX" : "MUTE");
                osd_until = t + 1.6f; ev_tick++; buzz(1175, 45);
            } else if (ty >= 154 && ty < 180) {
                buzzer_on = !buzzer_on; ev_tick++; buzz(1319, 60);
            } else if (ty >= 180 && ty < 210) {
                if (tx < 110) bright_pct = bright_pct > 30 ? bright_pct - 10 : 20;
                else if (tx > 250) bright_pct = bright_pct < 90 ? bright_pct + 10 : 100;
                set_brightness(bright_pct); ev_tick++; buzz(1568, 35);
            } else if (ty >= 210 && ty < 250) {
                save_settings(); ev_tick++; buzz(1568, 60);
                printf("SETTINGS LAUNCHER pressed\n");
                if (!goto_launcher()) {
                    snprintf(osd_text, sizeof(osd_text), "NO LAUNCHER FOUND");
                    osd_until = t + 1.6f;
                }
            } else if (ty >= 250) {
                settings_open = 0; save_settings(); ev_tick++; buzz(1319, 40);
            }
        }
        return;
    }
    switch (state) {
        case ST_TITLE:
            if (detents) { start_game(); break; } // knob turn = eat NOW
            if (touch_edge) {
                if (tx > 36 && tx < 144 && ty > 280 && ty < 322) {
                    state = ST_HOWTO; state_t = 0; ev_tick++; buzz(1568, 45);
                } else if (tx > 216 && tx < 324 && ty > 280 && ty < 322) {
                    state = ST_UNLOCKS; state_t = 0; unl_arm = 0;
                    ev_tick++; buzz(1568, 45);
                    printf("UNLOCKS open bank=%d owned=%d/%d\n", bank_points, unlocks_owned(), UN_COUNT);
                } else start_game();
            }
            break;
        case ST_HOWTO:
            if (touch_edge || detents) start_game();
            break;
        case ST_UNLOCKS:
            if (detents) {
                unl_sel += detents > 0 ? 1 : -1;
                if (unl_sel < 0) unl_sel = 0;
                if (unl_sel >= UN_COUNT) unl_sel = UN_COUNT - 1;
                unl_arm = 0; ev_tick++; buzz(1319, 30);
            }
            if (touch_edge) {
                if (ty < 80) { to_title(); ev_tick++; buzz(1175, 40); }
                else {
                    int idx = unl_sel;
                    if (has_unlock(idx)) {
                        if (idx == UN_PESTO) { sauce_skin = sauce_skin == 1 ? 0 : 1; show_banner(sauce_skin ? "PESTO ON" : "TOMATO ON"); ev_boing++; }
                        else if (idx == UN_ALFREDO) { sauce_skin = sauce_skin == 2 ? 0 : 2; show_banner(sauce_skin ? "ALFREDO ON" : "TOMATO ON"); ev_boing++; }
                        else buzz(880, 40);
                        unl_arm = 0;
                    } else if (bank_points < UN_COST[idx]) {
                        show_banner("NOT ENOUGH PTS");
                        buzz_seq((const int[]){196, 147}, (const int[]){80, 140}, 2);
                        printf("UNLOCK denied %s cost=%d bank=%d\n", UN_NAMES[idx], UN_COST[idx], bank_points);
                        unl_arm = 0;
                    } else if (!unl_arm || t > unl_arm_t) {
                        unl_arm = 1; unl_arm_t = t + 3.0f;
                        ev_tick++; buzz(1175, 45);
                    } else {
                        bank_points -= UN_COST[idx];
                        unlock_mask |= (1 << idx);
                        if (idx == UN_PESTO) sauce_skin = 1;
                        if (idx == UN_ALFREDO) sauce_skin = 2;
                        save_meta();
                        show_banner("UNLOCKED!");
                        ev_ding++;
                        buzz_seq((const int[]){659, 880, 1175, 1568}, (const int[]){70, 70, 90, 180}, 4);
                        printf("UNLOCK bought %s cost=%d bank=%d owned=%d/%d\n",
                               UN_NAMES[idx], UN_COST[idx], bank_points, unlocks_owned(), UN_COUNT);
                        unl_arm = 0;
                    }
                }
            }
            break;
        case ST_COUNT:
            if (touch_edge || detents) count_t = 0; // any input skips intro
            break;
        case ST_PLAY:
            if (detents) {
                play_detents(detents, dt);
                if (phase == PH_TWIRL && bite_size > 0.3f) haptic(24, 160);
            }
            if (touch_edge) play_tap();
            break;
        case ST_OVER:
            if (state_t > 1.2f && (touch_edge || detents)) to_title();
            break;
    }
}
static void state_update(float dt) {
    state_t += dt;
    if (state == ST_COUNT) {
        count_t -= dt;
        if (count_t <= 0) {
            state = ST_PLAY; state_t = 0;
            ev_beep += 1; buzz(1046, 200); haptic(24, 0);
            printf("GO lv=%d plate=%d\n", level, plate_no);
        }
    }
}

#ifndef SPAGHETTI_HOST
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
    printf("ENCODER knob_controls direction-switch A=GPIO7 B=GPIO6 debounce=1.5ms sign=%d (CW knob=CW fork) gain<=1.8x\n",
           KC_ENC_SIGN);
}
// NVS
static void load_nvs(void) {
    nvs_handle_t h;
    int32_t v;
    if (nvs_open("spaghetti", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "hi", &v) == ESP_OK) hi_score = v;
        if (nvs_get_i32(h, "bank", &v) == ESP_OK) bank_points = v;
        if (nvs_get_i32(h, "unl", &v) == ESP_OK) unlock_mask = v;
        if (nvs_get_i32(h, "lvl", &v) == ESP_OK) unlocked_level = v;
        for (int i = 1; i <= 6; i++) {
            char k[12]; snprintf(k, sizeof(k), "lvbest%d", i);
            if (nvs_get_i32(h, k, &v) == ESP_OK) level_best[i] = v;
        }
        if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
        if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
        nvs_close(h);
    }
    if (unlocked_level < 1) unlocked_level = 1;
    if (unlocked_level > 6) unlocked_level = 6;
    sel_level = unlocked_level;
    if (bank_points < 0) bank_points = 0;
    if (has_unlock(UN_ALFREDO)) sauce_skin = 2;
    else if (has_unlock(UN_PESTO)) sauce_skin = 1;
    // shared knob-launcher settings override when present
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
    printf("NVS hi=%d vol=%d mode=%d buzz=%d bright=%d bank=%d unl=%d/%d lvl=%d\n",
           hi_score, aud_vol_pct, aud_mode, buzzer_on, bright_pct,
           bank_points, unlocks_owned(), UN_COUNT, unlocked_level);
}
static void save_meta(void) {
    nvs_handle_t h;
    if (nvs_open("spaghetti", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "hi", hi_score);
        nvs_set_i32(h, "bank", bank_points);
        nvs_set_i32(h, "unl", unlock_mask);
        nvs_set_i32(h, "lvl", unlocked_level);
        for (int i = 1; i <= 6; i++) {
            char k[12]; snprintf(k, sizeof(k), "lvbest%d", i);
            nvs_set_i32(h, k, level_best[i]);
        }
        nvs_commit(h); nvs_close(h);
    }
}
static void save_settings(void) {
    nvs_handle_t h;
    // own namespace (unchanged keys; hi-score/initials live here too)
    if (nvs_open("spaghetti", NVS_READWRITE, &h) == ESP_OK) {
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
static void save_hi(void) { save_meta(); }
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
    printf("\n=== SPAGHETTI SMITH knob twirl-and-bite ===\n");
    printf("Controls: knob=twirl/select, tap=lift/bite/confirm, gear=settings\n");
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
    if (!fb[0]) fb[0] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    if (!fb[1]) fb[1] = heap_caps_malloc(W * H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    printf("Framebuffers %p %p bg %p heap_psram_free=%u heap_int_free=%u\n",
           fb[0], fb[1], bg_fb,
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    lcd_init();
    // splash first paint (<0.5s): title follows after 1 face frame,
    // remaining 13 frames bake in background task during title attract
    g_fb = fb[0];
    rect(0, 0, W, H, C(46, 18, 14));
    disc(180, 150, 74, C(238, 234, 224));
    disc(180, 150, 58, C(176, 52, 30));
    draw_text_c(180, 238, "SPAGHETTI", 4, 255, 220, 150);
    draw_text_c(180, 272, "SMITH", 4, 255, 220, 150);
    draw_text_c(180, 312, "TWIRLING...", 2, 255, 180, 120);
    xSemaphoreTake(trans_done, portMAX_DELAY);
    push_start_us = esp_timer_get_time();
    lcd_push_async(fb[0]);
    bg_prerender();
    face_bake_frame_ss(0, 1); // quick first face; bg task rebakes 2xSS
    buzzer_init();
    i2c_init();
    launcher_escape_check(); // touch-held-at-boot -> factory launcher
    encoder_init();
    xTaskCreatePinnedToCore(haptic_task, "haptic", 4096, NULL, 3, &hap_task_handle, 1);
    xTaskCreatePinnedToCore(audio_task, "audio", 8192, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(face_bake_task, "facebake", 8192, NULL, 1, NULL, 1);
    to_title();
    printf("TITLE attract hi=%d bank=%d\n", hi_score, bank_points);
    // Title reached = healthy: cancel OTA rollback for this slot.
    // (ESP_ERR_INVALID_STATE on later boots = nothing pending, harmless.)
    printf("OTA mark-valid at title: %s\n",
           esp_err_to_name(esp_ota_mark_app_valid_cancel_rollback()));

    int cur = 1; // splash occupies fb[0]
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
            game_update(dt);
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
        // timeout: a lost DMA completion callback must never freeze the game
        if (xSemaphoreTake(trans_done, pdMS_TO_TICKS(50)) != pdTRUE)
            printf("DMA wait timeout frame=%d (recovered)\n", frames);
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
            printf("STATS fps=%d frame_ms avg=%.2f max=%.2f render_ms avg=%.2f max=%.2f pushwait_ms=%.2f pushdma_ms=%.2f q=%d state=%s(%d) phase=%s(%d) score=%d combo=%d uncanny=%.2f bite=%.2f plate=%d/%d timer=%.0f mess=%.0f bank=%d parts=%d det_s=%.0f enc_total=%ld enc_rate=%lu gain=%.2f touch_int=%lu audio=%d aud_under=%d aud_peak=%.2f aud_wr_fail=%d heap_int=%u heap_psram=%u prof_scene=%.2f prof_face=%.2f prof_fork=%.2f\n",
                   frames, frame_ms_sum / frames, frame_ms_max,
                   render_ms_sum / frames, render_ms_max,
                   pushwait_ms_sum / frames, pushdma_ms_sum / frames, qlevel,
                   state==0?"TITLE":state==1?"HOWTO":state==2?"COUNT":state==3?"PLAY":state==4?"OVER":"UNLOCKS", state,
                   phase==0?"TWIRL":phase==1?"BITE":phase==2?"CHEW":phase==3?"SLAP":"WATER", phase,
                   score, combo, uncanny, bite_size,
                   forkfuls_done, forkfuls_target, plate_timer, mess,
                   bank_points, count_parts(),
                   det_window / win_s,
                   (long)(KC_ENC_SIGN * kc_encoder_total()),
                   (unsigned long)kc_encoder_rate(), knob_gain(enc_rate_ema),
                   (unsigned long)kc_touch_int_edges(),
                   aud_ok, aud_underruns, aud_peak_milli / 1000.0f, aud_wr_fail,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                   prof_scene/frames, prof_face/frames, prof_fork/frames);
            prof_scene=prof_face=prof_fork=0;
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
#include <time.h>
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
static int fails;
#define CHECK(cond, name) do { if (!(cond)) { printf("TEST FAIL %s\n", name); fails++; } \
    else printf("TEST PASS %s\n", name); } while (0)
static void logic_tests(void) {
    // bite windows
    CHECK(judge_bite(0.99f) == 3 && judge_bite(0.92f) == 3, "bite perfect window");
    CHECK(judge_bite(0.80f) == 2 && judge_bite(0.60f) == 1 && judge_bite(0.30f) == 0,
          "bite good/ok/slap windows");
    CHECK(bite_points(1.0f, 3, 0) == 200 && bite_points(0.5f, 1, 0) == 50 &&
          bite_points(1.0f, 3, 10) > bite_points(1.0f, 3, 0), "bite points scale");
    // twirl: steady same-direction grows bite, flip slips, too fast slips
    attract = 0; endless_mode = 0; sel_level = 1; reset_run();
    state = ST_PLAY;
    for (int i = 0; i < 120; i++) { if (i % 3 == 0) play_detents(1, 1.0f / 60); game_update(1.0f / 60); } // 20 det/s
    float grown = bite_size;
    CHECK(grown > 0.4f, "twirl steady grows bite");
    slip_cd = 0; phase = PH_TWIRL; bite_size = grown = 0.8f; twirl_dir = 1;
    play_detents(-2, 1.0f / 60);
    CHECK(bite_size < grown, "direction flip slips");
    bite_size = 0.3f; twirl_dir = 1; slip_cd = 0; twirl_rate_ema = 90;
    phase = PH_TWIRL;
    for (int i = 0; i < 30; i++) { play_detents(2, 1.0f / 60); game_update(1.0f / 60); } // 120 det/s sustained
    CHECK(bite_size < 0.3f, "too-fast twirl slips");
    // tap lift + perfect bite scoring + combo/uncanny
    bite_size = 0.9f; phase = PH_TWIRL; combo = 0; score = 0; meat_active = 0;
    play_tap();
    CHECK(phase == PH_BITE, "tap lifts fork at bite>=0.35");
    mouth_open = 0.98f; play_tap();
    CHECK(phase == PH_CHEW && combo == 1 && score > 100, "perfect bite scores");
    // slap resets combo/uncanny, adds mess + splats
    combo = 8; uncanny = 0.7f; mess = 0; phase = PH_BITE; bite_size = 0.8f;
    mouth_open = 0.1f; play_tap();
    CHECK(phase == PH_SLAP && combo == 0 && uncanny == 0 && mess > 0, "mistime slaps");
    // meatball catch window
    phase = PH_TWIRL; bite_size = 0.2f; meat_active = 1;
    meat_angle = 1.0f; fork_angle = 1.1f; meat_bonus = 0; meat_kind = 0;
    play_tap();
    CHECK(meat_active == 0 && meat_bonus == 150, "meatball aligned catch");
    meat_active = 1; meat_angle = 1.0f; fork_angle = 2.5f; bite_size = 0.2f;
    play_tap();
    CHECK(meat_active == 1 && phase == PH_TWIRL, "meatball misaligned no catch");
    // bank once
    score = 1234; bank_points = 100; run_banked = 0; hi_score = 0;
    bank_run(); bank_run();
    CHECK(bank_points == 1334 && hi_score == 1234, "bank once + hi");
    // encoder sign/gain
    CHECK(KC_ENC_SIGN * 1 == -1 && KC_ENC_SIGN * -1 == 1, "encoder sign CW=CW");
    float prev = 0; int gain_ok = 1;
    for (float r = 0; r <= 200; r += 5) {
        float gg = knob_gain(r);
        if (gg < prev || gg < 1.0f || gg > 1.8f) gain_ok = 0;
        prev = gg;
    }
    CHECK(gain_ok, "knob gain curve");
    // level params sanity
    CHECK(LEVELS[2].slip < LEVELS[1].slip && LEVELS[3].twirl_rate < 1.0f &&
          LEVELS[6].mouth_spd > LEVELS[1].mouth_spd && LEVELS[5].heat == 1,
          "level tuning distinct");
    // scripted end-to-end: title -> knob start -> count -> twirl -> lift
    // -> bite -> chew -> score>0 -> plate progress
    {
        sel_level = 1; unlocked_level = 1; to_title();
        CHECK(state == ST_TITLE, "script title");
        handle_input(1, 1, 0, 180, 180, 0, 1.0f/60, 0);
        CHECK(state == ST_COUNT, "script knob starts game");
        for (int i = 0; i < 70 && state == ST_COUNT; i++) { state_update(1.0f/60); game_update(1.0f/60); }
        CHECK(state == ST_PLAY && phase == PH_TWIRL, "script reaches twirl");
        score = 0;
        for (int i = 0; i < 240 && phase == PH_TWIRL; i++) {
            if (i % 3 == 0) handle_input(1, 1, 0, 180, 180, 0, 1.0f/60, i/60.0f);
            game_update(1.0f/60);
            if (bite_size >= 0.55f) handle_input(0, 0, 1, 180, 180, 1, 1.0f/60, i/60.0f);
        }
        CHECK(phase == PH_BITE, "script twirl+tap lifts");
        for (int i = 0; i < 240 && phase == PH_BITE; i++) {
            game_update(1.0f/60);
            if (mouth_open > 0.95f) handle_input(0, 0, 1, 180, 180, 1, 1.0f/60, i/60.0f);
        }
        CHECK(phase == PH_CHEW && score > 0, "script bite scores");
        int done0 = forkfuls_done;
        for (int i = 0; i < 90; i++) game_update(1.0f/60);
        CHECK(forkfuls_done > done0 || phase == PH_TWIRL, "script plate progresses");
        printf("SCRIPTED score=%d combo=%d plate=%d/%d phase=%d\n", score, combo, forkfuls_done, forkfuls_target, phase);
    }
    // improvements: rhythm/fever/parmesan/metronome/meat kinds/modifier
    rhythm=1; combo=6; unlock_mask |= (1<<UN_PARMESAN);
    CHECK(bite_points(1,3,6) > bite_points(1,3,0), "rhythm fever parmesan points");
    unlock_mask |= (1<<UN_METRONOME); CHECK(judge_bite(0.89f)==3, "metronome wider perfect");
    unlock_mask=0; rhythm=0;
    phase=PH_TWIRL; bite_size=0.2f; meat_active=1; meat_kind=1; meat_angle=1; fork_angle=1.05f; play_tap();
    CHECK(meat_bonus==300, "golden meatball 300");
    meat_active=1; meat_kind=3; meat_angle=1; fork_angle=1.05f; plate_timer=20; plate_time_max=45; play_tap();
    CHECK(plate_timer>23.9f, "garlic bread +4s");
    endless_mode=1; plate_no=7; CHECK(plate_modifier()==3, "endless modifier rotates");
    endless_mode=0;
    printf("LOGIC TESTS %s (%d fails)\n", fails ? "FAIL" : "PASS", fails);
}
static void write_video_frames(void) {
    hi_score=4820; bank_points=640; unlocked_level=6; sel_level=1; to_title();
    for (int fr=0; fr<540; fr++) {
        float t=fr/30.0f, dt=1.0f/30.0f;
        if (fr==30) handle_input(0,0,1,180,180,1,dt,t);
        if (state==ST_PLAY && phase==PH_TWIRL) {
            if (fr%2==0) handle_input(1,1,0,180,180,0,dt,t);
            if (bite_size>=0.72f) handle_input(0,0,1,180,180,1,dt,t);
        } else if (state==ST_PLAY && phase==PH_BITE && mouth_open>0.95f)
            handle_input(0,0,1,180,180,1,dt,t);
        state_update(dt); game_update(dt); render_scene(t); render_ui(t);
        char path[64]; snprintf(path,sizeof(path),"frames/frame_%04d.ppm",fr); write_ppm(path);
    }
    printf("VIDEO frames=540 score=%d combo=%d plate=%d/%d\n",score,combo,forkfuls_done,forkfuls_target);
}
int main(void) {
    g_fb = malloc(W * H * 2);
    bg_fb = malloc(W * H * 2);
    clock_t b0 = clock();
    bg_prerender();
    face_bake();
    printf("host bake %.0f ms\n", (double)(clock() - b0) * 1000.0 / CLOCKS_PER_SEC);
    audio_engine_init();
    if (getenv("SPAG_VIDEO")) { write_video_frames(); return 0; }
    logic_tests();
    if (fails) return 1;
    float dt = 1.0f / 60.0f, t = 0;
    // title attract
    hi_score = 4820; bank_points = 640; unlocked_level = 3; sel_level = 1;
    to_title();
    for (int i = 0; i < 150; i++) { t += dt; state_update(dt); game_update(dt); }
    // pose: fork raised to mouth, strands hanging (title attract hero)
    phase = PH_BITE; phase_t = 0.6f; bite_size = 0.92f; combo = 3; uncanny = 0.27f; mouth_open = 0.88f;
    t = 3.4f; // TAP TO EAT blink phase on
    render_scene(t); render_ui(t);
    write_ppm("spaghetti-title.ppm");
    // gameplay twirl with meatball
    attract = 0; endless_mode = 0; sel_level = 1; reset_run();
    state = ST_PLAY; score = 1240; combo = 5; uncanny = 0.45f;
    forkfuls_done = 2; bite_size = 0.72f; phase = PH_TWIRL;
    twirl_rate_ema = 17; meat_active = 1; meat_angle = 0.9f; fork_angle = 0.55f;
    face_sauce = 0.25f; mouth_open = 0.35f; plate_timer = 31;
    for (int i = 0; i < 50; i++) { t += dt; game_update(dt); }
    meat_angle = 0.9f; fork_angle = 0.55f; bite_size = 0.72f; twirl_rate_ema = 17;
    render_scene(t); render_ui(t);
    write_ppm("spaghetti-gameplay.ppm");
    // bite perfect moment
    phase = PH_BITE; phase_t = 0.6f; mouth_open = 0.99f; bite_size = 0.95f;
    combo = 7; uncanny = 0.64f; meat_active = 0; score = 2310;
    for (int i = 0; i < 20; i++) { t += dt; game_update(dt); }
    phase = PH_BITE; mouth_open = 0.99f; phase_t = 0.6f;
    render_scene(t); render_ui(t);
    write_ppm("spaghetti-bite.ppm");
    // slap splatter
    phase = PH_BITE; mouth_open = 0.08f; bite_size = 0.9f;
    resolve_bite(0);
    for (int i = 0; i < 16; i++) { t += dt; game_update(dt); }
    phase = PH_SLAP; phase_t = 0.25f;
    render_scene(t); render_ui(t);
    write_ppm("spaghetti-slap.ppm");
    // uncanny high: combo 11+, wide grin, drift eyes, extra finger
    reset_run(); state = ST_PLAY; level = 6; start_plate(6);
    score = 5840; combo = 12; uncanny = 1.0f; forkfuls_done = 5;
    phase = PH_BITE; phase_t = 0.6f; mouth_open = 0.85f; bite_size = 1.0f;
    face_sauce = 0.55f; plate_timer = 18; heat_meter = 0.5f; mess = 34;
    for (int i = 0; i < 40; i++) { t += dt; game_update(dt); }
    phase = PH_BITE; mouth_open = 0.85f; phase_t = 0.6f; uncanny = 1.0f; combo = 12;
    memset(splats, 0, sizeof(splats)); mess = 34; heat_meter = 0.5f; face_sauce = 0.55f; score = 5840; forkfuls_done = 5;
    render_scene(t); render_ui(t);
    write_ppm("spaghetti-uncanny.ppm");
    // render bench worst-ish: uncanny + splats + particles
    for (int i = 0; i < 8; i++) add_splat(60 + rndf() * 240, 40 + rndf() * 260, 14);
    burst(180, 200, 200, 220, 80, 50, 160, 1);
    double bench_ms = 0;
    for (int i = 0; i < 600; i++) {
        t += dt; game_update(dt);
        clock_t c0 = clock();
        render_scene(t); render_ui(t);
        bench_ms += (double)(clock() - c0) * 1000.0 / CLOCKS_PER_SEC;
        if (i % 60 == 0) burst(180, 220, 60, 240, 200, 110, 140, 1);
    }
    printf("host render bench avg=%.3f ms/frame (x86, not device) parts=%d\n",
           bench_ms / 600, count_parts());
    // audio sanity
    static float abuf[24000];
    aud_mode = 0; aud_intensity = 1; ev_slurp++; ev_ding++; ev_splat++;
    audio_render(abuf, 24000);
    float peak = 0, rms = 0;
    for (int i = 0; i < 24000; i++) {
        float a = fabsf(abuf[i]); if (a > peak) peak = a; rms += abuf[i] * abuf[i];
    }
    printf("audio 1s peak=%.3f rms=%.3f\n", peak, sqrtf(rms / 24000));
    return fails ? 1 : 0;
}
#endif

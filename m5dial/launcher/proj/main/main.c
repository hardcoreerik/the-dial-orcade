// M5DIAL LAUNCHER -- The Dial Orcade OTA-slot launcher, M5Stack Dial port
// (ESP32-S3FN8, 8MB flash, NO PSRAM, GC9A01 240x240). Branch m5dial;
// main/Guition knob build untouched. Platform via components/m5dial_hal.
// factory (512KB) = this launcher; ota_0..7 = 768KB game slots.
// Scene/layout/hit-testing stay in 360x360 VIRTUAL coords (identical to
// the knob build); drawing primitives scale 2/3 into the 240x240
// framebuffer(s). fb+bg are 240x240 internal SRAM (115200 B each);
// second fb allocated only if heap allows (else single-buffer + wait).
// Controls: quadrature encoder CW+ selects (wraps 8), FT3267 touch tap
// card/centre launches, encoder BUTTON press = tap centre (launch /
// close settings), gear top-right = settings (NVS namespace "m5knob").
// Audio: piezo GPIO3 -- buzzer SFX + quiet arp via m5_audio_write
// (SFX wins). No haptics on M5Dial (no-op). Invalid slots shown EMPTY.
// Host build: -DLAUNCHER_HOST renders 240x240 preview PPM, fake slots.
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#ifndef LAUNCHER_HOST
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_image_format.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "knob_controls.h"
#include "m5dial_hal.h"
#endif

#define W 360
#define H 360
#define PW 240
#define PH 240
// virtual(360) -> physical(240) coordinate mapping, 2/3 scale
static inline int sx_(int x) { return x * 2 / 3; }
static inline int sx1_(int x) { int v = (x + 1) * 2 / 3 - 1; return v; }
#define CX 180.0f
#define CY 180.0f
#define PI_F 3.14159265f
#define TAU_F 6.2831853f
#define NSLOTS 8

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
static uint32_t rng_state = 0x51AB3C9Du;
static inline uint32_t rnd32(void) {
    rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5;
    return rng_state;
}
static inline float rndf(void) { return (rnd32() >> 8) * (1.0f / 16777216.0f); }
static inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
static inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }

// ---------- drawing primitives (ElfOffRoad/RINGFALL proven) ----------
// Integer RGB565 add/blend (byte-swapped storage). Same visual result as
// the old unpack->C() path within 1 LSB/channel, ~5x fewer ops, no clamps
// branches on 8-bit channels. Sequential row loops below use these on raw
// pointers so PSRAM/SRAM accesses stay cache-line friendly.
static inline uint16_t add565(uint16_t c, int r, int g, int b) {
    uint16_t v = swap16(c);
    int R = (int)(v >> 11) + (r >> 3); if (R > 31) R = 31; if (R < 0) R = 0;
    int G = (int)((v >> 5) & 63) + (g >> 2); if (G > 63) G = 63; if (G < 0) G = 0;
    int B = (int)(v & 31) + (b >> 3); if (B > 31) B = 31; if (B < 0) B = 0;
    return swap16((uint16_t)((R << 11) | (G << 5) | B));
}
static inline uint16_t blend565(uint16_t c, int r, int g, int b, int a) {
    uint16_t v = swap16(c);
    int cr = v >> 11, cg = (v >> 5) & 63, cb = v & 31;
    int R = cr + (((r >> 3) - cr) * a >> 8);
    int G = cg + (((g >> 2) - cg) * a >> 8);
    int B = cb + (((b >> 3) - cb) * a >> 8);
    return swap16((uint16_t)((R << 11) | (G << 5) | B));
}
static inline void add_px(int x, int y, int r, int g, int b) {
    if ((unsigned)x >= W || (unsigned)y >= H) return;
    uint16_t *p = &g_fb[sx_(y) * PW + sx_(x)];
    *p = add565(*p, r, g, b);
}
static inline void blend_px(int x, int y, int r, int g, int b, int a) {
    if ((unsigned)x >= W || (unsigned)y >= H) return;
    uint16_t *p = &g_fb[sx_(y) * PW + sx_(x)];
    *p = blend565(*p, r, g, b, a);
}
// additive horizontal run (text glyph rows): one bounds check, sequential
static void add_span(int y, int x0, int x1, int r, int g, int b) {
    if (y < 0 || y >= H) return;
    if (x0 < 0) x0 = 0;
    if (x1 >= W) x1 = W - 1;
    if (x1 < x0) return;
    int py = sx_(y), px0 = sx_(x0), px1 = sx1_(x1);
    if (px1 < px0) px1 = px0;
    if (px1 >= PW) px1 = PW - 1;
    uint16_t *row = &g_fb[py * PW];
    for (int x = px0; x <= px1; x++) row[x] = add565(row[x], r, g, b);
}
static void span(int y, int x0, int x1, uint16_t c) {
    if (y < 0 || y >= H) return;
    if (x0 < 0) x0 = 0;
    if (x1 >= W) x1 = W - 1;
    if (x1 < x0) return;
    int py = sx_(y);
    x0 = sx_(x0); x1 = sx1_(x1);
    if (x1 < x0) x1 = x0;
    if (x1 >= PW) x1 = PW - 1;
    uint16_t *row = &g_fb[py * PW];
    int x = x0;
    if (x & 1) row[x++] = c;               // align for 32-bit pair writes
    uint32_t pair = (uint32_t)c | ((uint32_t)c << 16);
    uint32_t *row32 = (uint32_t *)(row + x);
    int n32 = (x1 - x + 1) >> 1;
    for (int i = 0; i < n32; i++) row32[i] = pair;
    if (((x1 - x + 1) & 1) && x + n32 * 2 <= x1) row[x1] = c;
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
static void ring_glow(float cx, float cy, float r, float width, int cr, int cg, int cb, float gain) {
    // Annulus rows only (was: full bounding square + sqrtf per pixel).
    // Per row solve the x-intervals where |d-r|<width with 2 sqrtf; alpha
    // from d2 via |d-r| ~= |d2-r2|/(2r) (exact at d=r, <2% off in band).
    float ro = r + width, ri = r - width;
    int y0 = (int)(cy - ro - 1), y1 = (int)(cy + ro + 1);
    if (y0 < 0) y0 = 0;
    if (y1 >= H) y1 = H - 1;
    float r2 = r * r, inv2r = r > 0.5f ? 1.0f / (2.0f * r) : 0.0f;
    for (int y = y0; y <= y1; y++) {
        float dy = y - cy, dy2 = dy * dy;
        if (dy2 >= ro * ro) continue;
        int dxo = (int)sqrtf(ro * ro - dy2);
        int dxi = (ri > 0 && dy2 < ri * ri) ? (int)sqrtf(ri * ri - dy2) : -1;
        for (int side = 0; side < 2; side++) {
            int xa = side ? (int)cx + dxi + 1 : (int)cx - dxo;
            int xb = side ? (int)cx + dxo : (int)cx - dxi - 1;
            if (dxi < 0 && side) continue;
            if (dxi < 0) { xa = (int)cx - dxo; xb = (int)cx + dxo; }
            if (xa < 0) xa = 0;
            if (xb >= W) xb = W - 1;
            // direct fb row: map virtual row/cols to 240 physical.
            // (x stays virtual for the distance maths; px is physical.)
            uint16_t *prow = &g_fb[sx_(y) * PW];
            for (int x = xa; x <= xb; x++) {
                float dx = x - cx;
                float dist = fabsf(dx * dx + dy2 - r2) * inv2r;
                float a = 1.0f - dist / width;
                if (a <= 0) continue;
                a = a * a * gain;
                int px = sx_(x);
                prow[px] = add565(prow[px], (int)(cr * a), (int)(cg * a), (int)(cb * a));
            }
        }
    }
}
static void glow_line(float x0, float y0, float x1, float y1, int cr, int cg, int cb, float gain) {
    float dx = x1 - x0, dy = y1 - y0;
    float len = sqrtf(dx * dx + dy * dy);
    int steps = (int)(len * 1.4f) + 1;
    int ir = (int)(cr * gain), ig = (int)(cg * gain), ib = (int)(cb * gain);
    int jr = (int)(cr * gain * 0.35f), jg = (int)(cg * gain * 0.35f), jb = (int)(cb * gain * 0.35f);
    float inv = 1.0f / steps;
    for (int i = 0; i <= steps; i++) {
        float t = (float)i * inv;
        int x = (int)(x0 + dx * t), y = (int)(y0 + dy * t);
        add_px(x, y, ir, ig, ib);
        add_px(x + 1, y, jr, jg, jb);
        add_px(x - 1, y, jr, jg, jb);
        add_px(x, y + 1, jr, jg, jb);
        add_px(x, y - 1, jr, jg, jb);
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
static void arc_glow(float cx, float cy, float r, float a0, float a1, int cr, int cg, int cb, float gain) {
    int steps = (int)(fabsf(a1 - a0) * r * 1.2f) + 1;
    float da = (a1 - a0) / steps;
    float ux = cosf(a0), uy = sinf(a0);          // rotate incrementally:
    float cd = cosf(da), sd = sinf(da);          // 4 trig total, not 2/step
    int ir = (int)(cr * gain), ig = (int)(cg * gain), ib = (int)(cb * gain);
    int jr = (int)(cr * gain * 0.4f), jg = (int)(cg * gain * 0.4f), jb = (int)(cb * gain * 0.4f);
    for (int i = 0; i <= steps; i++) {
        int x = (int)(cx + r * ux), y = (int)(cy + r * uy);
        add_px(x, y, ir, ig, ib);
        add_px(x + 1, y, jr, jg, jb);
        add_px(x, y + 1, jr, jg, jb);
        float nx = ux * cd - uy * sd;
        uy = ux * sd + uy * cd;
        ux = nx;
    }
}
// rounded-rect panel, alpha blend fill + glow border.
// Row-analytic: interior rows are one sequential blend565 run; the exact
// SDF is evaluated only on the ~2px AA edge band (was: sqrtf+fmaxf+fminf
// for every pixel of every card = the 13fps root cause).
static void panel_edge_px(int x, int y, float cx, float cy, float w, float h, float rad,
                          int fr, int fg, int fb_, int alpha,
                          int br, int bg, int bb, float border_gain) {
    if ((unsigned)x >= W || (unsigned)y >= H) return;
    float qx = fabsf(x - cx) - (w / 2 - rad);
    float qy = fabsf(y - cy) - (h / 2 - rad);
    float d = sqrtf(fmaxf(qx, 0) * fmaxf(qx, 0) + fmaxf(qy, 0) * fmaxf(qy, 0))
            + fminf(fmaxf(qx, qy), 0.0f) - rad;
    if (d > 1.5f) return;
    uint16_t *p = &g_fb[sx_(y) * PW + sx_(x)];
    if (d < -1.5f) { *p = blend565(*p, fr, fg, fb_, alpha); return; }
    float a = clampf(1.0f - fabsf(d) / 1.5f, 0, 1);
    *p = blend565(*p, fr, fg, fb_, (int)(alpha * a));
    *p = add565(*p, (int)(br * border_gain * a), (int)(bg * border_gain * a),
                (int)(bb * border_gain * a));
}
static void panel(float cx, float cy, float w, float h, float rad,
                  int fr, int fg, int fb_, int alpha,
                  int br, int bg, int bb, float border_gain) {
    int y0 = (int)(cy - h / 2), y1 = (int)(cy + h / 2); // original bbox
    if (y0 < 0) y0 = 0;
    if (y1 >= H) y1 = H - 1;
    float straight_y = h / 2 - rad, straight_x = w / 2 - rad;
    for (int y = y0; y <= y1; y++) {
        float dy = fabsf(y - cy);
        if (dy > h / 2 + 1.5f) continue;
        float half, half_in;
        if (dy <= straight_y) { half = w / 2; half_in = w / 2 - 2; }
        else {
            float q = dy - straight_y;
            float ro = rad + 1.5f, ri = rad - 1.5f;
            half = straight_x + (q < ro ? sqrtf(ro * ro - q * q) : 0.0f);
            half_in = straight_x + (q < ri ? sqrtf(ri * ri - q * q) : 0.0f) - 1;
        }
        int xa = (int)(cx - half) - 1, xb = (int)(cx + half) + 1;
        if (xa < (int)(cx - w / 2)) xa = (int)(cx - w / 2);
        if (xb > (int)(cx + w / 2)) xb = (int)(cx + w / 2);
        if (dy > h / 2 - 1.5f) {  // top/bottom AA band: exact SDF row
            for (int x = xa; x <= xb; x++)
                panel_edge_px(x, y, cx, cy, w, h, rad, fr, fg, fb_, alpha,
                              br, bg, bb, border_gain);
            continue;
        }
        int ix0 = (int)(cx - half_in), ix1 = (int)(cx + half_in);
        for (int x = xa; x < ix0; x++)
            panel_edge_px(x, y, cx, cy, w, h, rad, fr, fg, fb_, alpha,
                          br, bg, bb, border_gain);
        int bx0 = ix0 < 0 ? 0 : ix0, bx1 = ix1 >= W ? W - 1 : ix1;
        uint16_t *row = &g_fb[sx_(y) * PW];
        int pbx0 = sx_(bx0), pbx1 = sx1_(bx1);
        if (pbx1 < pbx0) pbx1 = pbx0;
        if (pbx1 >= PW) pbx1 = PW - 1;
        for (int x = pbx0; x <= pbx1; x++) row[x] = blend565(row[x], fr, fg, fb_, alpha);
        for (int x = ix1 + 1; x <= xb; x++)
            panel_edge_px(x, y, cx, cy, w, h, rad, fr, fg, fb_, alpha,
                          br, bg, bb, border_gain);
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
 {'?',{" ### ","#   #","    #","   # ","  #  ","     ","  #  "}},
 {'-',{"     ","     ","     ","#####","     ","     ","     "}},
 {'+',{"     ","  #  ","  #  ","#####","  #  ","  #  ","     "}},
 {'%',{"##  #","## # ","    #","   # ","  #  "," # ##","#  ##"}},
 {'x',{"     ","     ","#   #"," # # ","  #  "," # # ","#   #"}},
 {'_',{"     ","     ","     ","     ","     ","     ","#####"}},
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
                    add_span(y + row * scale + j, x + c0 * scale,
                             x + col * scale - 1, r, g, b);
            }
        }
        x += 6 * scale;
    }
}
static void draw_text_c(int cx, int y, const char *s, int scale, int r, int g, int b) {
    draw_text(cx - text_w(s, scale) / 2, y, s, scale, r, g, b);
}

// ---------- background: nebula + stars (pre-rendered) ----------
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
static void bg_prerender(void) {
    // Rendered directly at 240x240 physical; noise/vignette maths in
    // 360-virtual coords so the nebula matches the knob build.
    for (int py = 0; py < PH; py++)
        for (int px = 0; px < PW; px++) {
            float x = px * 1.5f, y = py * 1.5f;
            float dx = (x - CX) / 180.0f, dy = (y - CY) / 180.0f;
            float d = sqrtf(dx * dx + dy * dy);
            float n = vnoise(x * 0.012f, y * 0.012f) * 0.55f
                    + vnoise(x * 0.035f + 7, y * 0.035f) * 0.30f
                    + vnoise(x * 0.09f, y * 0.09f + 3) * 0.15f;
            float n2 = vnoise(x * 0.02f + 31, y * 0.02f + 17);
            float vig = clampf(1.15f - d * d * 0.85f, 0.05f, 1.0f);
            float mixlr = clampf(dx * 0.5f + 0.5f, 0, 1);
            int r = (int)((5 + n * 20 + n2 * 8) * vig);
            int g = (int)((10 + n * 30 * (1 - mixlr) + n2 * 18) * vig);
            int b = (int)((14 + n * 58 * mixlr + n2 * 26) * vig);
            float core = clampf(1.0f - d * 2.4f, 0, 1); core *= core;
            r += (int)(36 * core); g += (int)(30 * core); b += (int)(52 * core);
            bg_fb[py * PW + px] = C(r, g, b);
        }
    for (int i = 0; i < 320; i++) {
        float a = rndf() * TAU_F, rr = sqrtf(rndf()) * 176.0f;
        int x = (int)(CX + rr * cosf(a)), y = (int)(CY + rr * sinf(a));
        int br = 36 + (int)(rndf() * 140);
        uint16_t *p = &bg_fb[sx_(y) * PW + sx_(x)];
        int cr, cg, cb; unpack(*p, &cr, &cg, &cb);
        *p = C(cr + br, cg + br, cb + br + 18);
    }
}
typedef struct { float ux, uy, rad, tw; } star_t;
static star_t stars[70];
static void stars_init(void) {
    for (int i = 0; i < 70; i++) {
        float a = rndf() * TAU_F;
        stars[i].ux = cosf(a); stars[i].uy = sinf(a);
        stars[i].rad = 24 + sqrtf(rndf()) * 150;
        stars[i].tw = rndf() * TAU_F;
    }
}

// ---------- shared settings (NVS "m5knob") + slots ----------
static volatile int aud_mode;        // 0 music+sfx 1 sfx 2 mute
static volatile int aud_vol_pct = 100;
static volatile int buzzer_on = 1;
static volatile int bright_pct = 100;
static int last_game;                // slot index highlighted at boot
static int auto_launch;              // 0 off (default) 1 = 5s idle -> last game
static volatile int aud_underruns, aud_peak_milli, aud_wr_fail;

typedef struct {
    const char *label;      // card title
    const char *sub;        // card subtitle
    const char *part_name;  // partition label ota_0...
    int subtype;            // ESP_PARTITION_SUBTYPE_APP_OTA_x
    int valid;
    char version[32];
    char project[32];
    int img_kb;
    int slot_kb;
    int r, g, b;            // accent
    const void *part;  // const esp_partition_t* on device
} slot_t;
static slot_t slots[NSLOTS] = {
    {"ELFOFFROAD",    "KNOB EDITION",  "ota_0", 0x10, 0, "", "", 0, 768, 120, 255, 150, NULL},
    {"RINGWARDEN",    "ARENA SHOOTER", "ota_1", 0x11, 0, "", "", 0, 768, 110, 210, 255, NULL},
    {"SIGNAL HUNTER", "RF SPECTRUM",   "ota_2", 0x12, 0, "", "", 0, 768, 255, 170,  60, NULL},
    {"VAULTBREAKER",  "SAFE CRACKER",  "ota_3", 0x13, 0, "", "", 0, 768, 255, 200,  80, NULL},
    {"RINGBREAK",     "360 BREAKOUT",  "ota_4", 0x14, 0, "", "", 0, 768, 255, 110, 150, NULL},
    {"TUBEFALL",      "TUBE FLYER",    "ota_5", 0x15, 0, "", "", 0, 768,  40, 230, 255, NULL},
    {"SPAGHETTI",     "SMITH TWIRL",   "ota_6", 0x16, 0, "", "", 0, 768, 255, 120,  60, NULL},
    {"GRAND THEFT DIAL",         "DIALAMI CITY",  "ota_7", 0x17, 0, "", "", 0, 768, 255, 110, 190, NULL},
};
static int selected;          // card index
static float carousel;        // animated position (spring toward carousel_target)
static float carousel_target; // unbounded: keeps turning past 5->0 / 0->5
static float carousel_vel;
// wrapped card offset from carousel centre, in (-NSLOTS/2, NSLOTS/2]
static float wrap_off(int i) {
    float off = fmodf((float)i - carousel, (float)NSLOTS);
    if (off > NSLOTS / 2.0f) off -= NSLOTS;
    if (off <= -NSLOTS / 2.0f) off += NSLOTS;
    return off;
}
// move selection by dir (+1/-1), wrapping around all 8 cards
static void select_move(int dir) {
    selected = (selected + dir + NSLOTS) % NSLOTS;
    carousel_target += (float)dir;
}
static int settings_open;
static float launch_t = -1;   // >=0: launch animation running
static int launch_slot = -1;
static float shake_t;
static char osd_text[40];
static float osd_until;
static float idle_t;          // seconds since last input (auto-launch)
static int auto_cancelled;    // any input cancels auto-launch this boot

static void osd(const char *s, float t) {
    snprintf(osd_text, sizeof(osd_text), "%s", s);
    osd_until = t + 2.2f;
}

// ---------- buzzer queue (GPIO3 piezo via HAL; host no-op) ----------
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
#ifndef LAUNCHER_HOST
static void buzzer_hw_set(int freq) { m5_buzzer_set(freq); }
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
// No haptic motor on M5Dial: keep call sites, do nothing.
static void haptic(uint8_t e, int g) { (void)e; (void)g; }

// ---------- jack menu arp synth (24k mono -> 48k) ----------
#define AUD_SR 24000.0f
static float arp_phase, arp_env, pad_phase[3], master_ramp;
static int arp_step;
static float arp_t;
static void audio_render(float *out, int n) {
    // quiet A-minor arp: A3 C4 E4 A4 E4 C4 ... + soft pad root
    static const float notes[] = {220.0f, 261.63f, 329.63f, 440.0f,
                                  329.63f, 261.63f, 196.0f, 246.94f};
    for (int i = 0; i < n; i++) {
        arp_t += 1.0f / AUD_SR;
        if (arp_t >= 0.42f) { arp_t = 0; arp_step = (arp_step + 1) & 7; arp_env = 1.0f; }
        arp_env *= 0.99972f;
        arp_phase += notes[arp_step] / AUD_SR;
        if (arp_phase > 1) arp_phase -= 1;
        float tri = 1.0f - 4.0f * fabsf(arp_phase - 0.5f);
        float s = tri * arp_env * 0.16f;
        static const float padf[3] = {110.0f, 164.81f, 261.63f};
        for (int k = 0; k < 3; k++) {
            pad_phase[k] += padf[k] / AUD_SR;
            if (pad_phase[k] > 1) pad_phase[k] -= 1;
            s += sinf(pad_phase[k] * TAU_F) * 0.035f;
        }
        if (aud_mode != 0) s = 0;
        if (master_ramp < 1.0f) master_ramp += 1.0f / (0.15f * AUD_SR);
        float v = s * (aud_vol_pct / 100.0f) * (master_ramp > 1 ? 1 : master_ramp);
        out[i] = clampf(v, -0.9f, 0.9f);
    }
}

// ---------- card icons (drawn, scale s around cx,cy; dim 0..1) ----------
static void icon_elf(float cx, float cy, float s, float dim, float t) {
    // sky disc, mountains, pines, road, cart + elf hat
    disc(cx, cy, 52 * s, C((int)(16 * dim), (int)(42 * dim), (int)(66 * dim)));
    float mx[] = {cx - 50*s, cx - 22*s, cx - 4*s, cx + 18*s, cx + 34*s, cx + 50*s};
    float my[] = {cy + 6*s,  cy - 30*s, cy - 8*s, cy - 36*s, cy - 12*s, cy + 6*s};
    poly_fill(mx, my, 6, C((int)(38*dim), (int)(74*dim), (int)(96*dim)));
    disc(cx - 22*s, cy - 30*s, 5*s, C((int)(220*dim), (int)(240*dim), (int)(250*dim)));
    disc(cx + 18*s, cy - 36*s, 6*s, C((int)(220*dim), (int)(240*dim), (int)(250*dim)));
    for (int i = 0; i < 5; i++) { // pines
        float px_ = cx + (-44 + i * 22) * s, ph = (20 + (i % 3) * 6) * s;
        float tx[] = {px_ - 7*s, px_ + 7*s, px_};
        float ty[] = {cy + 18*s, cy + 18*s, cy + 18*s - ph};
        poly_fill(tx, ty, 3, C((int)(24*dim), (int)(110*dim), (int)(52*dim)));
    }
    float rx[] = {cx - 30*s, cx + 30*s, cx + 11*s, cx - 11*s}; // dirt road
    float ry[] = {cy + 50*s, cy + 50*s, cy + 14*s, cy + 14*s};
    poly_fill(rx, ry, 4, C((int)(128*dim), (int)(92*dim), (int)(56*dim)));
    glow_line(cx, cy + 16*s, cx, cy + 48*s, 255, 230, 170, 0.35f * dim);
    float bob = sinf(t * 3.2f) * 1.6f * s; // cart
    float bx[] = {cx - 17*s, cx + 17*s, cx + 13*s, cx - 13*s};
    float by[] = {cy + 34*s + bob, cy + 34*s + bob, cy + 20*s + bob, cy + 20*s + bob};
    poly_fill(bx, by, 4, C((int)(196*dim), (int)(52*dim), (int)(44*dim)));
    disc(cx - 13*s, cy + 38*s + bob, 6.5f*s, C((int)(26*dim), (int)(26*dim), (int)(30*dim)));
    disc(cx + 13*s, cy + 38*s + bob, 6.5f*s, C((int)(26*dim), (int)(26*dim), (int)(30*dim)));
    disc(cx - 13*s, cy + 38*s + bob, 2.6f*s, C((int)(200*dim), (int)(200*dim), (int)(210*dim)));
    disc(cx + 13*s, cy + 38*s + bob, 2.6f*s, C((int)(200*dim), (int)(200*dim), (int)(210*dim)));
    disc(cx, cy + 12*s + bob, 7*s, C((int)(242*dim), (int)(196*dim), (int)(150*dim))); // head
    float hx[] = {cx - 8*s, cx + 8*s, cx + 3*s}; // elf hat
    float hy[] = {cy + 8*s + bob, cy + 8*s + bob, cy - 8*s + bob};
    poly_fill(hx, hy, 3, C((int)(40*dim), (int)(168*dim), (int)(72*dim)));
    disc(cx + 3*s, cy - 8*s + bob, 2.6f*s, C((int)(255*dim), (int)(214*dim), (int)(90*dim)));
    ring_glow(cx, cy, 52 * s, 5 * s, 120, 255, 150, 0.55f * dim);
}
static void icon_ringfall(float cx, float cy, float s, float dim, float t) {
    disc(cx, cy, 52 * s, C((int)(10*dim), (int)(18*dim), (int)(44*dim)));
    static float star_dx[26], star_dy[26];
    static int star_init;
    if (!star_init) {
        star_init = 1;
        for (int i = 0; i < 26; i++) {
            float a = i * 2.39996f, rr = 10 + (i * 37 % 40);
            star_dx[i] = rr * cosf(a); star_dy[i] = rr * sinf(a);
        }
    }
    for (int i = 0; i < 26; i++)
        add_px((int)(cx + star_dx[i] * s), (int)(cy + star_dy[i] * s),
               (int)(150*dim), (int)(190*dim), (int)(255*dim));
    ring_glow(cx, cy, 44 * s, 6 * s, 110, 210, 255, 0.8f * dim);      // arena ring
    ring_glow(cx, cy, 30 * s, 3 * s, 90, 140, 255, 0.35f * dim);
    float pulse = 1.0f + 0.12f * sinf(t * 4.0f);                       // core
    disc(cx, cy, 11 * s * pulse, C((int)(255*dim), (int)(120*dim), (int)(90*dim)));
    ring_glow(cx, cy, 14 * s * pulse, 7 * s, 255, 130, 80, 0.7f * dim);
    for (int i = 0; i < 5; i++) { // enemies spiraling out
        float a = t * 0.7f + i * TAU_F / 5, rr = (20 + 6 * sinf(t * 2 + i)) * s;
        float ex = cx + rr * cosf(a), ey = cy + rr * sinf(a);
        float exs[] = {ex, ex + 6*s, ex, ex - 6*s};
        float eys[] = {ey - 7*s, ey, ey + 7*s, ey};
        poly_fill(exs, eys, 4, C((int)(255*dim), (int)(90*dim), (int)(160*dim)));
    }
    float sa = -PI_F / 2 + sinf(t * 0.9f) * 0.7f;                      // ship on ring
    float sx = cx + 44*s * cosf(sa), sy = cy + 44*s * sinf(sa);
    float tx_ = -sinf(sa), ty_ = cosf(sa);
    float shx[] = {sx + tx_*11*s, sx - tx_*8*s - cosf(sa)*5*s, sx - cosf(sa)*2*s, sx - tx_*8*s + cosf(sa)*5*s};
    float shy[] = {sy + ty_*11*s, sy - ty_*8*s - sinf(sa)*5*s, sy - sinf(sa)*2*s, sy - ty_*8*s + sinf(sa)*5*s};
    poly_fill(shx, shy, 4, C((int)(170*dim), (int)(240*dim), (int)(255*dim)));
    glow_line(sx, sy, cx + 18*s*cosf(sa), cy + 18*s*sinf(sa), 160, 240, 255, 0.5f * dim);
}
static void icon_signal(float cx, float cy, float s, float dim, float t) {
    // spectrum trace (top) over scrolling waterfall (bottom), amber ring
    disc(cx, cy, 52 * s, C((int)(8*dim), (int)(14*dim), (int)(34*dim)));
    float x0 = cx - 38*s, x1 = cx + 38*s;          // plot bounds
    float spec_base = cy - 4*s, spec_top = cy - 40*s;
    float wf_top = cy + 2*s, wf_bot = cy + 36*s;
    // signal peaks (centre offsets in units of s, height 0..1)
    static const float pk_x[3] = {-24, 2, 26};
    static const float pk_h[3] = {0.72f, 1.0f, 0.55f};
    // waterfall: rows scroll down with time, colour = intensity ramp.
    // Peak profile depends only on column, scroll sin only on (row,peak):
    // hoist both out of the cell loop (was 3x expf + 3x sinf per cell).
    // Cells are written as solid spans (alpha-235 blend over the dark
    // disc precomputed into the colour) instead of per-pixel blend_px.
    int cell = (int)(4 * s); if (cell < 2) cell = 2;
    int ncols = (int)((x1 - x0) / cell) + 1, nrows = (int)((wf_bot - wf_top) / cell) + 1;
    if (ncols > 40) ncols = 40;
    if (nrows > 24) nrows = 24;
    float col_pk[40][3], row_sin[24][3];
    for (int ci = 0; ci < ncols; ci++) {
        float u = (x0 + ci * cell - cx) / s;
        for (int k = 0; k < 3; k++) {
            float d = (u - pk_x[k]) / 5.5f;
            col_pk[ci][k] = pk_h[k] * expf(-d * d);
        }
    }
    for (int ri = 0; ri < nrows; ri++) {
        float row = ri + t * 2.2f;   // scroll phase
        for (int k = 0; k < 3; k++)
            row_sin[ri][k] = 0.55f + 0.45f * sinf(row * 0.9f + k * 2.1f);
    }
    for (int ri = 0; ri < nrows; ri++) {
        float wy = wf_top + ri * cell;
        if (wy >= wf_bot) break;
        float row = ri + t * 2.2f;
        for (int ci = 0; ci < ncols; ci++) {
            float wx = x0 + ci * cell;
            if (wx >= x1) break;
            float inten = 0.06f;
            for (int k = 0; k < 3; k++) inten += col_pk[ci][k] * row_sin[ri][k];
            inten += hash2((int)(wx / cell), (int)row) * 0.14f;
            if (inten > 1) inten = 1;
            int r, g, b;  // navy -> blue -> cyan -> green -> yellow -> red
            if (inten < 0.3f)      { r = 0;   g = (int)(60*inten/0.3f);        b = 90 + (int)(140*inten/0.3f); }
            else if (inten < 0.55f){ r = 0;   g = 60 + (int)(180*(inten-0.3f)/0.25f); b = 230; }
            else if (inten < 0.8f) { r = (int)(255*(inten-0.55f)/0.25f); g = 240; b = (int)(230*(1-(inten-0.55f)/0.25f)); }
            else                   { r = 255; g = (int)(240*(1-(inten-0.8f)/0.2f)); b = 0; }
            // pre-blend alpha 235 over disc colour (8,14,34)*dim
            r = (int)(((r * dim) * 235 + 8 * dim * 21) / 256);
            g = (int)(((g * dim) * 235 + 14 * dim * 21) / 256);
            b = (int)(((b * dim) * 235 + 34 * dim * 21) / 256);
            uint16_t cc = C(r, g, b);
            for (int j = 0; j < cell; j++)
                span((int)wy + j, (int)wx, (int)wx + cell - 1, cc);
        }
    }
    // graticule
    for (int i = 0; i <= 4; i++) {
        float gx = x0 + (x1 - x0) * i / 4;
        glow_line(gx, spec_top, gx, spec_base, 70, 110, 170, 0.16f * dim);
    }
    glow_line(x0, spec_base, x1, spec_base, 120, 170, 230, 0.5f * dim);
    // spectrum trace with animated noise floor
    float px = x0, py = spec_base;
    for (float wx = x0; wx <= x1; wx += 2.0f * s) {
        float u = (wx - cx) / s, inten = 0.05f;
        for (int k = 0; k < 3; k++) {
            float d = (u - pk_x[k]) / 4.5f;
            inten += pk_h[k] * expf(-d * d);
        }
        inten += hash2((int)(u * 2), (int)(t * 8)) * 0.08f;
        if (inten > 1) inten = 1;
        float yy = spec_base - inten * (spec_base - spec_top);
        if (wx > x0) glow_line(px, py, wx, yy, 120, 255, 220, 0.85f * dim);
        px = wx; py = yy;
    }
    // sweep cursor
    float swx = x0 + (x1 - x0) * (0.5f + 0.5f * sinf(t * 1.4f));
    glow_line(swx, spec_top, swx, wf_bot, 255, 200, 90, 0.35f * dim);
    ring_glow(cx, cy, 52 * s, 5 * s, 255, 170, 60, 0.55f * dim);
}

static void icon_vault(float cx, float cy, float s, float dim, float t) {
    // steel door disc, brass combination dial, tick ring, hub, marker
    disc(cx, cy, 52 * s, C((int)(30*dim), (int)(34*dim), (int)(42*dim)));
    ring_glow(cx, cy, 50 * s, 3 * s, 150, 165, 185, 0.5f * dim);   // door rim
    for (int i = 0; i < 6; i++) { // door bolts
        float a = i * TAU_F / 6 + 0.26f;
        disc(cx + 45*s*cosf(a), cy + 45*s*sinf(a), 3.2f*s,
             C((int)(120*dim), (int)(132*dim), (int)(150*dim)));
    }
    disc(cx, cy, 38 * s, C((int)(92*dim), (int)(70*dim), (int)(34*dim)));  // brass dial
    disc(cx, cy, 34 * s, C((int)(150*dim), (int)(116*dim), (int)(52*dim)));
    float rot = sinf(t * 0.45f) * 0.55f; // dial hunting back and forth
    for (int i = 0; i < 40; i++) { // numeral ticks, every 5th long
        float a = rot + i * TAU_F / 40;
        float r0 = (i % 5 == 0) ? 27 * s : 30.5f * s;
        glow_line(cx + r0*cosf(a), cy + r0*sinf(a),
                  cx + 33*s*cosf(a), cy + 33*s*sinf(a),
                  40, 30, 14, 0.85f * dim);
    }
    ring_glow(cx, cy, 38 * s, 4 * s, 255, 200, 80, 0.65f * dim);   // brass glow
    disc(cx, cy, 15 * s, C((int)(58*dim), (int)(64*dim), (int)(78*dim)));  // hub
    ring_glow(cx, cy, 15 * s, 3 * s, 190, 205, 225, 0.55f * dim);
    for (int i = 0; i < 3; i++) { // handle spokes
        float a = rot * 0.6f + i * TAU_F / 3;
        glow_line(cx, cy, cx + 14*s*cosf(a), cy + 14*s*sinf(a),
                  215, 228, 245, 0.8f * dim);
    }
    disc(cx, cy, 4.5f * s, C((int)(235*dim), (int)(242*dim), (int)(252*dim)));
    float mx[] = {cx - 6*s, cx + 6*s, cx}; // fixed marker at top
    float my[] = {cy - 50*s, cy - 50*s, cy - 41*s};
    poly_fill(mx, my, 3, C((int)(255*dim), (int)(90*dim), (int)(70*dim)));
}

static void icon_encoder(float cx, float cy, float s, float dim, float t) {
    // knob disc with detent ticks + A/B direction-switch pulse traces
    disc(cx, cy, 52 * s, C((int)(30*dim), (int)(32*dim), (int)(40*dim)));
    ring_glow(cx, cy, 50 * s, 3 * s, 255, 190, 110, 0.55f * dim);
    float rot = sinf(t * 0.7f) * 0.8f;
    for (int i = 0; i < 24; i++) {
        float a = rot + i * TAU_F / 24;
        glow_line(cx + 40*s*cosf(a), cy + 40*s*sinf(a),
                  cx + 47*s*cosf(a), cy + 47*s*sinf(a), 230, 200, 150, 0.8f * dim);
    }
    disc(cx, cy, 30 * s, C((int)(58*dim), (int)(62*dim), (int)(74*dim)));
    ring_glow(cx, cy, 30 * s, 3 * s, 255, 205, 130, 0.6f * dim);
    glow_line(cx, cy, cx + 26*s*cosf(rot - 1.57f), cy + 26*s*sinf(rot - 1.57f),
              255, 240, 210, 0.95f * dim);
    disc(cx, cy, 5 * s, C((int)(240*dim), (int)(245*dim), (int)(255*dim)));
    // pulse traces under the knob
    for (int k = 0; k < 2; k++) {
        float y0 = cy + (40 + k * 11) * s;
        float px = cx - 34 * s, py = y0;
        for (int i = 1; i <= 24; i++) {
            float x = cx - 34 * s + i * 68 * s / 24;
            float ph = fmodf(i * 0.55f + t * 2.2f + k * 1.7f, 3.2f);
            float y = y0 - (ph < 0.7f ? 6 * s : 0);
            glow_line(px, py, x, y, k ? 120 : 255, k ? 220 : 190, k ? 255 : 110, 0.85f * dim);
            px = x; py = y;
        }
    }
}

static void icon_ringbreak(float cx, float cy, float s, float dim, float t) {
    // jeweled brick rings, chrome ball, machined paddle arc on rim
    disc(cx, cy, 52 * s, C((int)(24*dim), (int)(8*dim), (int)(20*dim)));
    static const int cols[3][3] = {{235,60,95},{255,140,60},{255,205,80}};
    for (int ring = 0; ring < 3; ring++) {
        float r = (38 - ring * 10) * s;
        int segs = 16 - ring * 3;
        for (int i = 0; i < segs; i++) {
            if ((i + ring) % 7 == 3) continue; // broken gap
            float a0 = i * TAU_F / segs + ring * 0.2f + t * 0.05f;
            arc_glow(cx, cy, r, a0, a0 + TAU_F / segs * 0.82f,
                     cols[ring][0], cols[ring][1], cols[ring][2], 0.85f * dim);
            arc_glow(cx, cy, r - 2.5f * s, a0, a0 + TAU_F / segs * 0.82f,
                     255, 255, 255, 0.22f * dim);
        }
    }
    disc(cx, cy, 7 * s, C((int)(255*dim), (int)(215*dim), (int)(120*dim)));
    disc(cx - 2*s, cy - 2*s, 2.4f * s, C(255, 255, 255));
    float ba = t * 0.9f;
    float bx = cx + 44 * s * cosf(ba), by = cy + 44 * s * sinf(ba);
    disc(bx, by, 6 * s, C((int)(215*dim), (int)(228*dim), (int)(242*dim)));
    disc(bx - 2*s, by - 2*s, 2 * s, C(255, 255, 255));
    float pa = ba + 2.4f;
    arc_glow(cx, cy, 49 * s, pa - 0.42f, pa + 0.42f, 235, 242, 255, 0.95f * dim);
    arc_glow(cx, cy, 45.5f * s, pa - 0.42f, pa + 0.42f, 255, 110, 150, 0.8f * dim);
}
static void icon_tube(float cx, float cy, float s, float dim, float t) {
    // tube rings rushing at viewer, panel spokes, laser arc, ship on wall
    disc(cx, cy, 52 * s, C((int)(10*dim), (int)(22*dim), (int)(40*dim)));
    for (int i = 0; i < 8; i++) { // longitudinal panel rails
        float a = i * TAU_F / 8 + 0.2f;
        glow_line(cx + 9*s*cosf(a), cy + 9*s*sinf(a),
                  cx + 51*s*cosf(a), cy + 51*s*sinf(a),
                  i % 2 ? 60 : 40, i % 2 ? 110 : 200, 200, (i % 2 ? 0.35f : 0.75f) * dim);
    }
    float ph = fmodf(t * 0.85f, 1.0f);
    for (int i = 0; i < 5; i++) { // concentric rings, geometric spacing
        float f = (i + ph) / 5.0f;
        float r = 7 * s + f * f * 45 * s;
        ring_glow(cx, cy, r, (1.8f + f * 3.6f) * s, 40, 230, 255, (0.35f + f * 0.85f) * dim);
    }
    disc(cx, cy, 8 * s, C((int)(70*dim), (int)(40*dim), (int)(110*dim))); // nebula core
    ring_glow(cx, cy, 10 * s, 5 * s, 255, 80, 200, 0.55f * dim);
    // laser gate arc with gap at upper-left where the ship rides
    arc_glow(cx, cy, 37 * s, -1.55f, 3.55f, 255, 60, 90, 0.55f * dim);
    arc_glow(cx, cy, 40 * s, -1.55f, 3.55f, 255, 60, 90, 1.05f * dim);
    arc_glow(cx, cy, 43 * s, -1.55f, 3.55f, 255, 60, 90, 0.55f * dim);
    arc_glow(cx, cy, 40 * s, -1.55f, 3.55f, 255, 230, 238, 0.75f * dim);
    float sa = -2.25f + sinf(t * 1.3f) * 0.22f; // ship on inner wall
    float sx = cx + 44*s*cosf(sa), sy = cy + 44*s*sinf(sa);
    float ox = cosf(sa), oy = sinf(sa), tx = -oy, ty = ox;
    float wx[3] = {sx - ox*15*s, sx + ox*9*s - tx*15*s, sx + ox*9*s + tx*15*s};
    float wy[3] = {sy - oy*15*s, sy + oy*9*s - ty*15*s, sy + oy*9*s + ty*15*s};
    poly_fill(wx, wy, 3, C((int)(205*dim), (int)(220*dim), (int)(238*dim)));
    disc(sx - ox*2*s, sy - oy*2*s, 3.4f*s, C((int)(90*dim), (int)(200*dim), (int)(255*dim)));
    disc(sx + ox*10*s, sy + oy*10*s, 4.5f*s, C((int)(255*dim), (int)(150*dim), (int)(50*dim))); // flame
}
static void icon_spaghetti(float cx, float cy, float s, float dim, float t) {
    // plate of spaghetti, fork twirling noodles, meatballs, steam
    disc(cx, cy, 52 * s, C((int)(46*dim), (int)(18*dim), (int)(14*dim)));
    disc(cx, cy + 8*s, 44 * s, C((int)(238*dim), (int)(234*dim), (int)(224*dim))); // plate
    disc(cx, cy + 8*s, 36 * s, C((int)(214*dim), (int)(208*dim), (int)(196*dim)));
    disc(cx, cy + 8*s, 31 * s, C((int)(176*dim), (int)(52*dim), (int)(30*dim)));  // sauce pool
    disc(cx - 10*s, cy - 2*s, 12 * s, C((int)(205*dim), (int)(72*dim), (int)(38*dim)));
    // noodle mound: wavy strands
    for (int k = 0; k < 9; k++) {
        float yy = cy - 8*s + k * 3.4f * s;
        float px = cx - 26*s, py = yy;
        for (int i = 1; i <= 16; i++) {
            float x = cx - 26*s + i * 52*s / 16;
            float y = yy + sinf(i * 1.15f + k * 2.0f + t * 1.6f) * 2.6f * s;
            glow_line(px, py, x, y, 248, 205, 110, 0.9f * dim);
            px = x; py = y;
        }
    }
    // meatballs
    disc(cx - 17*s, cy + 2*s, 8 * s, C((int)(122*dim), (int)(66*dim), (int)(38*dim)));
    disc(cx - 19*s, cy - 1*s, 2.6f * s, C((int)(215*dim), (int)(160*dim), (int)(110*dim)));
    disc(cx + 15*s, cy + 12*s, 7 * s, C((int)(112*dim), (int)(60*dim), (int)(34*dim)));
    disc(cx + 13*s, cy + 9*s, 2.2f * s, C((int)(205*dim), (int)(150*dim), (int)(100*dim)));
    // fork angled in from top-right, wound noodle ball on tines
    float fx = cx + 20*s, fy = cy - 18*s;
    glow_line(fx + 26*s, fy - 30*s, fx, fy, 225, 232, 242, 0.95f * dim);
    glow_line(fx + 29*s, fy - 27*s, fx + 3*s, fy + 3*s, 180, 190, 205, 0.7f * dim);
    for (int i = -1; i <= 1; i++)
        glow_line(fx + i*4*s, fy, fx + i*4*s - 3*s, fy + 11*s, 225, 232, 242, 0.9f * dim);
    float tw = t * 3.0f;
    for (int k = 0; k < 5; k++) { // wound strands wrapping fork
        float a0 = tw + k * 1.26f;
        arc_glow(fx, fy + 2*s, (7 + k * 1.6f) * s, a0, a0 + 4.4f, 250, 212, 118, 0.85f * dim);
    }
    // dangling strand to plate
    float px = fx - 4*s, py = fy + 10*s;
    for (int i = 1; i <= 10; i++) {
        float x = fx - 4*s - i * 1.6f * s + sinf(i * 0.9f + t * 2.4f) * 3.0f * s;
        float y = fy + 10*s + i * 2.2f * s;
        glow_line(px, py, x, y, 248, 205, 110, 0.9f * dim);
        px = x; py = y;
    }
    // steam curls
    for (int k = 0; k < 3; k++) {
        float bx = cx - 20*s + k * 18*s;
        float px2 = bx, py2 = cy - 22*s;
        for (int i = 1; i <= 8; i++) {
            float x = bx + sinf(i * 0.85f + t * 2.0f + k * 2.1f) * 4.0f * s;
            float y = cy - 22*s - i * 3.2f * s;
            glow_line(px2, py2, x, y, 235, 240, 248, 0.34f * dim);
            px2 = x; py2 = y;
        }
    }
    ring_glow(cx, cy, 50 * s, 3 * s, 255, 140, 70, 0.55f * dim);
}

static void icon_gta7(float cx, float cy, float s, float dim, float t) {
    // Dialami sunset: skyline, palm silhouettes, road, sports car, stars
    disc(cx, cy, 52 * s, C((int)(26*dim), (int)(20*dim), (int)(52*dim)));
    disc(cx, cy - 8*s, 34 * s, C((int)(255*dim), (int)(150*dim), (int)(80*dim))); // sun
    disc(cx, cy - 8*s, 27 * s, C((int)(255*dim), (int)(110*dim), (int)(170*dim)));
    for (int i = 0; i < 4; i++) // sunset scanlines
        for (int j = 0; j < (int)(3*s)+1; j++)
            span((int)(cy + (2 + i*7)*s) + j, (int)(cx - 30*s), (int)(cx + 30*s),
                 C((int)(26*dim), (int)(20*dim), (int)(52*dim)));
    // skyline blocks
    static const float bld[7][3] = {{-46,18,13},{-34,30,11},{-22,14,12},{-9,36,12},
                                    {4,22,11},{16,32,12},{29,16,13}};
    for (int i = 0; i < 7; i++) {
        float bx = cx + bld[i][0]*s, bh = bld[i][1]*s, bw = bld[i][2]*s;
        for (int j = 0; j < (int)bh; j++)
            span((int)(cy + 26*s) - j, (int)bx, (int)(bx + bw),
                 C((int)(38*dim), (int)(44*dim), (int)(84*dim)));
        for (int wnd = 0; wnd < 5; wnd++) { // lit windows
            int wx = (int)(bx + (2 + (wnd*7 + i*3) % 8)*s);
            int wy = (int)(cy + 22*s - ((wnd*11 + i*5) % (int)(bld[i][1]-4))*s);
            add_px(wx, wy, (int)(90*dim), (int)(70*dim), (int)(26*dim));
        }
    }
    // road trapezoid + dashes
    float rx[4] = {cx - 13*s, cx + 13*s, cx + 44*s, cx - 44*s};
    float ry[4] = {cy + 24*s, cy + 24*s, cy + 52*s, cy + 52*s};
    poly_fill(rx, ry, 4, C((int)(40*dim), (int)(42*dim), (int)(52*dim)));
    for (int i = 0; i < 3; i++) {
        float yy = cy + (30 + i*8)*s, ww = (2 + i*1.6f)*s;
        for (int j = 0; j < (int)(4*s)+1; j++)
            span((int)yy + j, (int)(cx - ww/2), (int)(cx + ww/2),
                 C((int)(250*dim), (int)(215*dim), (int)(90*dim)));
    }
    // sports car (rear 3/4 silhouette) with neon underglow
    float bob = sinf(t * 7.0f) * 0.8f * s;
    ring_glow(cx, cy + 40*s + bob, 21*s, 4*s, 255, 70, 190, 0.65f * dim);
    float carx[4] = {cx - 21*s, cx + 21*s, cx + 17*s, cx - 17*s};
    float cary[4] = {cy + 38*s + bob, cy + 38*s + bob, cy + 26*s + bob, cy + 26*s + bob};
    poly_fill(carx, cary, 4, C((int)(225*dim), (int)(45*dim), (int)(90*dim)));
    float cabx[4] = {cx - 12*s, cx + 12*s, cx + 9*s, cx - 9*s};
    float caby[4] = {cy + 27*s + bob, cy + 27*s + bob, cy + 19*s + bob, cy + 19*s + bob};
    poly_fill(cabx, caby, 4, C((int)(30*dim), (int)(42*dim), (int)(62*dim)));
    disc(cx - 15*s, cy + 34*s + bob, 3.2f*s, C((int)(255*dim), (int)(60*dim), (int)(50*dim)));
    disc(cx + 15*s, cy + 34*s + bob, 3.2f*s, C((int)(255*dim), (int)(60*dim), (int)(50*dim)));
    disc(cx - 18*s, cy + 41*s + bob, 4.6f*s, C((int)(14*dim), (int)(14*dim), (int)(18*dim)));
    disc(cx + 18*s, cy + 41*s + bob, 4.6f*s, C((int)(14*dim), (int)(14*dim), (int)(18*dim)));
    // wanted stars
    for (int i = 0; i < 3; i++) {
        float sx = cx + (i - 1) * 17*s, sy = cy - 40*s;
        for (int k = 0; k < 5; k++) {
            float a = -1.5708f + k * TAU_F / 5;
            glow_line(sx, sy, sx + cosf(a)*6*s, sy + sinf(a)*6*s, 255, 214, 80, 0.95f * dim);
        }
        disc(sx, sy, 2.2f*s, C((int)(255*dim), (int)(214*dim), (int)(80*dim)));
    }
    ring_glow(cx, cy, 50 * s, 3 * s, 255, 110, 190, 0.6f * dim);
}

static void icon_empty(float cx, float cy, float s, float dim, float t) {
    disc(cx, cy, 52 * s, C((int)(22*dim), (int)(22*dim), (int)(30*dim)));
    for (int i = 0; i < 24; i++) { // dashed ring
        float a0 = i * TAU_F / 24 + t * 0.15f;
        if (i & 1) continue;
        arc_glow(cx, cy, 44 * s, a0, a0 + TAU_F / 24 * 0.8f, 255, 190, 110, 0.45f * dim);
    }
    int sc = (int)(9 * s);
    if (sc < 2) sc = 2;
    draw_text_c((int)cx, (int)(cy - 3.5f * sc), "?", sc,
                (int)(255*dim), (int)(205*dim), (int)(130*dim));
}

// ---------- render ----------
static void draw_gear(float cx, float cy, float r, float t) {
    static const float dir8[8][2] = {{1,0},{0.7071f,0.7071f},{0,1},{-0.7071f,0.7071f},
                                     {-1,0},{-0.7071f,-0.7071f},{0,-1},{0.7071f,-0.7071f}};
    float gc = cosf(t * 0.25f), gs = sinf(t * 0.25f);
    for (int i = 0; i < 8; i++) {
        float ux = dir8[i][0] * gc - dir8[i][1] * gs;
        float uy = dir8[i][0] * gs + dir8[i][1] * gc;
        glow_line(cx + r * 0.62f * ux, cy + r * 0.62f * uy,
                  cx + r * ux, cy + r * uy, 190, 220, 255, 0.8f);
    }
    ring_glow(cx, cy, r * 0.62f, 4, 190, 220, 255, 0.8f);
    disc(cx, cy, r * 0.28f, C(190, 220, 255));
}
static void render(float t) {
    memcpy(g_fb, bg_fb, PW * PH * 2);
    float drift_c = cosf(t * 0.008f), drift_s = sinf(t * 0.008f);
    for (int i = 0; i < 70; i++) { // twinkling stars (precomputed dirs)
        int x = (int)(CX + stars[i].rad * (stars[i].ux * drift_c - stars[i].uy * drift_s));
        int y = (int)(CY + stars[i].rad * (stars[i].ux * drift_s + stars[i].uy * drift_c));
        int br = (int)(50 + 60 * (0.5f + 0.5f * sinf(t * 2 + stars[i].tw)));
        add_px(x, y, br, br, br + 20);
    }
    float shx = shake_t > 0 ? sinf(t * 90) * shake_t * 14 : 0;
    // title
    draw_text_c(181, 15, "THE DIAL", 2, 30, 60, 110);
    draw_text_c(180, 14, "THE DIAL", 2, 180, 215, 255);
    draw_text_c(181, 33, "ORCADE", 3, 30, 60, 110);
    draw_text_c(180, 32, "ORCADE", 3, 225, 245, 255);
    draw_text_c(180, 60, "8 GAMES - TURN TO PICK - TAP TO PLAY", 1, 150, 190, 230);
    // cards (side first, selected last/on top)
    for (int pass = 0; pass < 2; pass++)
        for (int i = 0; i < NSLOTS; i++) {
            float off = wrap_off(i);                // wrapped, -3..3
            if (fabsf(off) > 1.6f) continue;
            int is_sel = (i == selected);
            if ((pass == 0) == is_sel) continue;
            float zoom = launch_t >= 0 && i == launch_slot
                       ? 1.0f + launch_t * 1.6f : 1.0f;
            float scale = (1.0f - fabsf(off) * 0.34f) * zoom;
            float cx = CX + off * 168.0f + shx * (is_sel ? 1 : 0);
            float cy = 196.0f + fabsf(off) * 26.0f;
            float dim = clampf(1.0f - fabsf(off) * 0.45f, 0.3f, 1.0f);
            float cw = 196 * scale, ch = 216 * scale;
            slot_t *sl = &slots[i];
            panel(cx, cy, cw, ch, 26 * scale,
                  (int)(14 * dim), (int)(20 * dim), (int)(34 * dim), is_sel ? 205 : 165,
                  sl->r, sl->g, sl->b, is_sel ? 0.95f : 0.4f);
            if (i == 0) icon_elf(cx, cy - 34 * scale, scale, dim, t);
            else if (i == 1) icon_ringfall(cx, cy - 34 * scale, scale, dim, t);
            else if (i == 2) icon_signal(cx, cy - 34 * scale, scale, dim, t);
            else if (i == 3) icon_vault(cx, cy - 34 * scale, scale, dim, t);
            else if (i == 4) icon_ringbreak(cx, cy - 34 * scale, scale, dim, t);
            else if (i == 5) icon_tube(cx, cy - 34 * scale, scale, dim, t);
            else if (i == 6) icon_spaghetti(cx, cy - 34 * scale, scale, dim, t);
            else icon_gta7(cx, cy - 34 * scale, scale, dim, t);
            const char *title = sl->label;
            int ts = (scale > 0.8f && strlen(title) <= 10) ? 3 : 2;
            draw_text_c((int)cx, (int)(cy + 34 * scale), title, ts,
                        (int)(240 * dim), (int)(248 * dim), (int)(255 * dim));
            if (scale > 0.72f) {
                draw_text_c((int)cx, (int)(cy + 34 * scale) + 7 * ts + 6, sl->sub, 1,
                            (int)(sl->r * dim), (int)(sl->g * dim), (int)(sl->b * dim));
                char buf[48];
                if (sl->valid)
                    snprintf(buf, sizeof(buf), "%s V%s %dKB", sl->part_name, sl->version, sl->img_kb);
                else if (i >= 4)
                    snprintf(buf, sizeof(buf), "%s EMPTY %dKB", sl->part_name, sl->slot_kb);
                else
                    snprintf(buf, sizeof(buf), "%s EMPTY %dKB", sl->part_name, sl->slot_kb);
                draw_text_c((int)cx, (int)(cy + 34 * scale) + 7 * ts + 20, buf, 1,
                            (int)(150 * dim), (int)(175 * dim), (int)(205 * dim));
                if (!sl->valid)
                    draw_text_c((int)cx, (int)(cy + 34 * scale) + 7 * ts + 34,
                                "FLASH VIA USB", 1, (int)(255*dim), (int)(190*dim), (int)(110*dim));
                else if (i == last_game)
                    draw_text_c((int)cx, (int)(cy + 34 * scale) + 7 * ts + 34,
                                "LAST PLAYED", 1, (int)(255*dim), (int)(230*dim), (int)(150*dim));
            }
        }
    // page dots
    for (int i = 0; i < NSLOTS; i++) {
        float x = CX + (i - (NSLOTS - 1) / 2.0f) * 22;
        if (i == selected) disc(x, 330, 6, C(240, 250, 255));
        else ring_glow(x, 330, 5, 2.5f, 140, 175, 215, 0.7f);
    }
    draw_gear(306, 66, 17, t);
    // auto-launch countdown ring
    if (auto_launch && !auto_cancelled && !settings_open && launch_t < 0 &&
        slots[last_game].valid) {
        float frac = clampf(1.0f - idle_t / 5.0f, 0, 1);
        arc_glow(CX, CY, 168, -PI_F / 2, -PI_F / 2 + frac * TAU_F, 255, 220, 130, 0.85f);
        char buf[40];
        snprintf(buf, sizeof(buf), "AUTO %s %d", slots[last_game].label,
                 (int)ceilf(5.0f - idle_t));
        draw_text_c(180, 300, buf, 2, 255, 230, 160);
    }
    if (launch_t >= 0) { // white flash on launch
        int a = (int)(launch_t * 340);
        if (a > 255) a = 255;
        for (int y = 0; y < PH; y++) {
            uint16_t *row = &g_fb[y * PW];
            for (int x = 0; x < PW; x++) row[x] = blend565(row[x], 255, 255, 255, a);
        }
        draw_text_c(180, 168, "LOADING", 4, 40, 60, 90);
    }
    if (settings_open) {
        panel(CX, CY, 272, 292, 30, 10, 14, 26, 225, 150, 200, 255, 0.8f);
        draw_text_c(180, 52, "SETTINGS", 3, 235, 250, 255);
        char buf[48];
        snprintf(buf, sizeof(buf), "VOLUME %d%%", aud_vol_pct);
        draw_text_c(180, 92, buf, 2, 200, 230, 255);
        draw_text_c(78, 86, "-", 3, 255, 255, 255);
        draw_text_c(282, 86, "+", 3, 255, 255, 255);
        snprintf(buf, sizeof(buf), "AUDIO %s",
                 aud_mode == 0 ? "MUSIC+SFX" : aud_mode == 1 ? "SFX ONLY" : "MUTED");
        draw_text_c(180, 128, buf, 2, 200, 230, 255);
        snprintf(buf, sizeof(buf), "BUZZER %s", buzzer_on ? "ON" : "OFF");
        draw_text_c(180, 160, buf, 2, 200, 230, 255);
        snprintf(buf, sizeof(buf), "BRIGHT %d%%", bright_pct);
        draw_text_c(180, 192, buf, 2, 200, 230, 255);
        draw_text_c(78, 186, "-", 3, 255, 255, 255);
        draw_text_c(282, 186, "+", 3, 255, 255, 255);
        snprintf(buf, sizeof(buf), "AUTO-LAUNCH %s", auto_launch ? "ON 5S" : "OFF");
        draw_text_c(180, 224, buf, 2, 255, 230, 170);
        draw_text_c(180, 262, "CLOSE", 3, 255, 224, 120);
        draw_text_c(180, 292, "DIAL = VOLUME", 1, 140, 180, 220);
    }
    if (t < osd_until) draw_text_c(180, 84, osd_text, 2, 255, 236, 170);
}

// ---------- input logic ----------
static void save_shared(void);
static void set_brightness_hw(int pct);
#ifdef LAUNCHER_HOST
static void save_shared(void) {}
static void set_brightness_hw(int pct) { (void)pct; }
#endif
static void try_launch(int idx, float t) {
    if (launch_t >= 0) return;
    if (!slots[idx].valid) {
        shake_t = 0.35f;
        osd("EMPTY SLOT - FLASH VIA USB", t);
        static const int f[] = {220, 185}, m[] = {90, 140};
        buzz_seq(f, m, 2);
        haptic(47, 0); // strong buzz
        printf("LAUNCH refused slot=%d %s invalid/empty\n", idx, slots[idx].part_name);
        return;
    }
    launch_slot = idx;
    launch_t = 0;
    last_game = idx;
    save_shared();
    static const int f[] = {660, 880, 1320}, m[] = {70, 70, 160};
    buzz_seq(f, m, 3);
    haptic(24, 0);
    printf("LAUNCH slot=%d %s %s\n", idx, slots[idx].label, slots[idx].part_name);
}
static void do_launch_restart(void) {
#ifndef LAUNCHER_HOST
    const esp_partition_t *p = (const esp_partition_t *)slots[launch_slot].part;
    if (!p) p = esp_partition_find_first(ESP_PARTITION_TYPE_APP,
                     (esp_partition_subtype_t)slots[launch_slot].subtype, NULL);
    esp_err_t err = p ? esp_ota_set_boot_partition(p) : ESP_ERR_NOT_FOUND;
    printf("OTA set_boot %s err=%d, restarting\n", slots[launch_slot].part_name, err);
    fflush(stdout);
    if (err == ESP_OK) esp_restart();
    launch_t = -1; // failed: stay in launcher
#else
    printf("HOST launch slot=%d (no restart)\n", launch_slot);
    launch_t = -1;
#endif
}
static void handle_input(int detents, int touching, int tx, int ty,
                         int touch_edge, float dt, float t) {
    if (detents || touch_edge) { idle_t = 0; auto_cancelled = 1; }
    else idle_t += dt;
    if (shake_t > 0) shake_t -= dt;
    // Carousel: exact critically-damped integration (omega=30/s).
    // Zero overshoot by construction: fast spin streams multiple cards
    // monotonically, never bounces/reverses past the target (the old
    // spring overshot ~22%). Per-frame step scales with detents/frame,
    // so no teleport jumps; at extreme spin the carousel lags the
    // selection and settles ~0.2s after the knob stops.
    {
        const float w = 30.0f;
        float d = carousel - carousel_target;
        float b = carousel_vel + w * d;
        float e = expf(-w * dt);
        float ssum = d + b * dt;
        carousel = carousel_target + ssum * e;
        carousel_vel = (b - w * ssum) * e;
        if (fabsf(carousel_target - carousel) < 0.002f &&
            fabsf(carousel_vel) < 0.1f) {
            carousel = carousel_target; carousel_vel = 0;
        }
    }
    if (launch_t >= 0) {
        launch_t += dt / 0.45f;
        if (launch_t >= 1.0f) do_launch_restart();
        return;
    }
    if (settings_open) {
        if (detents) {
            aud_vol_pct += detents * 10;
            if (aud_vol_pct < 0) aud_vol_pct = 0;
            if (aud_vol_pct > 100) aud_vol_pct = 100;
            for (int i = 0; i < abs(detents); i++) haptic(24, 35);
            buzz(1200, 35); save_shared();
        }
        if (touch_edge) {
            if (ty > 78 && ty < 118) {          // volume row
                if (tx < 120) aud_vol_pct -= 10;
                else if (tx > 240) aud_vol_pct += 10;
                if (aud_vol_pct < 0) aud_vol_pct = 0;
                if (aud_vol_pct > 100) aud_vol_pct = 100;
                buzz(1200, 35);
            } else if (ty >= 118 && ty < 150) {  // audio mode
                aud_mode = (aud_mode + 1) % 3; buzz(990, 45);
            } else if (ty >= 150 && ty < 182) {  // buzzer
                buzzer_on = !buzzer_on; buzz(990, 45);
            } else if (ty >= 182 && ty < 214) {  // brightness
                if (tx < 120) bright_pct -= 10;
                else if (tx > 240) bright_pct += 10;
                if (bright_pct < 20) bright_pct = 20;
                if (bright_pct > 100) bright_pct = 100;
                set_brightness_hw(bright_pct); buzz(1100, 35);
            } else if (ty >= 214 && ty < 246) {  // auto-launch
                auto_launch = !auto_launch; buzz(1320, 50);
            } else if (ty >= 246) {              // close
                settings_open = 0; buzz(740, 45);
            }
            save_shared();
        }
        return;
    }
    if (detents) {
        // fast spin: apply every detent (multiple cards), no coalescing
        int dir = detents > 0 ? 1 : -1;
        for (int i = 0; i < abs(detents); i++) {
            select_move(dir);
            haptic(24, 35); // tick per detent, throttled to 35ms in haptic()
        }
        buzz(1568, 28);
        printf("SELECT %d %s valid=%d\n", selected, slots[selected].label,
               slots[selected].valid);
    }
    if (touch_edge) {
        float dgx = tx - 306, dgy = ty - 66;
        if (dgx * dgx + dgy * dgy < 38 * 38) { settings_open = 1; buzz(990, 40); return; }
        // first-contact tap: rim/side card = select it (side cards sit
        // mostly off-screen at the rim), center/selected card = launch
        int tap_dir = tx < 105 ? -1 : tx > 255 ? 1 : 0;
        if (tap_dir && ty > 64 && ty < 332) {
            select_move(tap_dir);
            buzz(1568, 28); haptic(24, 35);
        } else if (ty > 64 && ty < 332) {
            try_launch(selected, t);
        }
    }
    // auto-launch last game after 5s idle (only if enabled in settings)
    if (auto_launch && !auto_cancelled && idle_t >= 5.0f && slots[last_game].valid) {
        int delta = last_game - selected;   // shortest wrapped move
        if (delta > NSLOTS / 2) delta -= NSLOTS;
        if (delta < -NSLOTS / 2) delta += NSLOTS;
        carousel_target += (float)delta;
        selected = last_game;
        try_launch(last_game, t);
    }
}

#ifndef LAUNCHER_HOST
// ---------- platform: M5Dial HAL (components/m5dial_hal) ----------
static uint16_t *fb[2];
static int nfb = 1; // 2 if heap allowed a second 240x240 buffer
static void set_brightness_hw(int pct) { m5_set_brightness(pct); }
// Encoder/touch decoding lives in knob_controls (M5Dial quadrature
// x4, CW positive; FT3267 touch in 360-virtual coords).
static int32_t detent_total;
// shared NVS "m5knob"
static void load_shared(void) {
    nvs_handle_t h;
    if (nvs_open("m5knob", NVS_READONLY, &h) == ESP_OK) {
        int32_t v;
        if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
        if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
        if (nvs_get_i32(h, "last", &v) == ESP_OK) last_game = v;
        if (nvs_get_i32(h, "auto", &v) == ESP_OK) auto_launch = v;
        nvs_close(h);
    }
    if (last_game < 0 || last_game >= NSLOTS) last_game = 0;
    if (aud_vol_pct < 0) aud_vol_pct = 0;
    if (aud_vol_pct > 100) aud_vol_pct = 100;
    if (bright_pct < 20) bright_pct = 20;
    if (bright_pct > 100) bright_pct = 100;
    printf("SHARED vol=%d mode=%d buzz=%d bright=%d last=%d auto=%d\n",
           aud_vol_pct, aud_mode, buzzer_on, bright_pct, last_game, auto_launch);
}
static void save_shared(void) {
    nvs_handle_t h;
    if (nvs_open("m5knob", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "vol", aud_vol_pct);
    nvs_set_i32(h, "mode", aud_mode);
    nvs_set_i32(h, "buzz", buzzer_on);
    nvs_set_i32(h, "bright", bright_pct);
    nvs_set_i32(h, "last", last_game);
    nvs_set_i32(h, "auto", auto_launch);
    nvs_commit(h); nvs_close(h);
}
// slot scan: partition exists + image verifies + app desc readable
static void scan_slots(void) {
    for (int i = 0; i < NSLOTS; i++) {
        slot_t *sl = &slots[i];
        sl->part = (const void *)esp_partition_find_first(ESP_PARTITION_TYPE_APP,
                        (esp_partition_subtype_t)sl->subtype, NULL);
        sl->valid = 0; sl->img_kb = 0;
        sl->version[0] = sl->project[0] = 0;
        if (!sl->part) {
            printf("SLOT %d %s partition MISSING\n", i, sl->part_name);
            continue;
        }
        const esp_partition_t *part = (const esp_partition_t *)sl->part;
        sl->slot_kb = (int)(part->size / 1024);
        esp_app_desc_t desc;
        esp_err_t derr = esp_ota_get_partition_description(part, &desc);
        esp_partition_pos_t pos = {.offset = part->address, .size = part->size};
        esp_image_metadata_t meta;
        esp_err_t verr = esp_image_verify(ESP_IMAGE_VERIFY, &pos, &meta);
        if (derr == ESP_OK && verr == ESP_OK) {
            sl->valid = 1;
            snprintf(sl->version, sizeof(sl->version), "%s", desc.version);
            snprintf(sl->project, sizeof(sl->project), "%s", desc.project_name);
            sl->img_kb = (int)(meta.image_len / 1024);
        }
        esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
        esp_ota_get_state_partition(part, &st);
        printf("SLOT %d %s @0x%lx %dKB valid=%d proj=%s ver=%s img=%dKB state=%d\n",
               i, sl->part_name, (unsigned long)part->address, sl->slot_kb,
               sl->valid, sl->project, sl->version, sl->img_kb, (int)st);
    }
    const esp_partition_t *run = esp_ota_get_running_partition();
    printf("RUNNING %s subtype=0x%x\n", run ? run->label : "?", run ? run->subtype : -1);
}
// audio task core1: quiet arp -> piezo GPIO3 via m5_audio_write
// (24kHz mono render upsampled x2 to 48kHz stereo contract rate;
// HAL downmixes/downsample + paces the ring; buzzer SFX pre-empts).
static bool aud_ok;
static void audio_task(void *arg) {
    (void)arg;
    m5_buzzer_init();
    aud_ok = true;
    printf("AUDIO piezo GPIO3 48k mode=%d vol=%d\n", aud_mode, aud_vol_pct);
    static int16_t buf[512 * 2];
    static float mono[256];
    while (1) {
        int64_t t0 = esp_timer_get_time();
        audio_render(mono, 256);
        if (esp_timer_get_time() - t0 > 10000) aud_underruns++;
        float peak = 0;
        for (int i = 0; i < 256; i++) {
            float a = fabsf(mono[i]);
            if (a > peak) peak = a;
            // piezo is harsh: halve again vs the jack build
            int32_t smp = (int32_t)(mono[i] * 15000.0f);
            if (smp > 32767) smp = 32767;
            if (smp < -32768) smp = -32768;
            buf[(i * 2) * 2] = (int16_t)smp;
            buf[(i * 2) * 2 + 1] = (int16_t)smp;
            buf[(i * 2 + 1) * 2] = (int16_t)smp;
            buf[(i * 2 + 1) * 2 + 1] = (int16_t)smp;
        }
        int pm = (int)(peak * 1000.0f);
        if (pm > aud_peak_milli) aud_peak_milli = pm;
        int wr = m5_audio_write(buf, 512);
        if (wr != 512) {
            aud_wr_fail++;
            vTaskDelay(pdMS_TO_TICKS(10)); // never spin if HAL drops
        }
    }
}

void app_main(void) {
    m5_power_hold(); // GPIO46: latch battery power before anything else
    printf("\n=== M5DIAL LAUNCHER (factory) ===\n");
    printf("Controls: dial=select, press/tap centre=launch, gear=settings\n");
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase(); nvs_flash_init();
    }
    load_shared();
    scan_slots();
    selected = slots[last_game].valid ? last_game : 0;
    if (!slots[selected].valid)
        for (int i = 0; i < NSLOTS; i++) if (slots[i].valid) { selected = i; break; }
    carousel = carousel_target = (float)selected;
    // No PSRAM: fb/bg are 240x240x2 = 115200 B each in internal SRAM.
    // Priority: fb[0] + bg first (230KB), fb[1] only if heap allows
    // (double-buffer overlap); else single-buffer + m5_lcd_wait()
    // before each render. Mode is printed + in STATS (nfb).
    fb[0] = heap_caps_malloc(PW * PH * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    bg_fb = heap_caps_malloc(PW * PH * 2, MALLOC_CAP_INTERNAL);
    if (fb[0] && bg_fb)
        fb[1] = heap_caps_malloc(PW * PH * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    nfb = fb[1] ? 2 : 1;
    printf("Framebuffers %p %p bg %p nfb=%d heap_int_free=%u largest=%u\n",
           fb[0], fb[1], bg_fb, nfb,
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    if (!fb[0] || !bg_fb) {
        printf("FATAL framebuffer alloc failed (no PSRAM on M5Dial)\n");
        return;
    }
    bg_prerender();
    stars_init();
    m5_lcd_init(bright_pct);
    m5_buzzer_init();
    kc_touch_init(m5_i2c_init()); // FT3267 @0x38 + INT GPIO14
    kc_encoder_init();            // quadrature A41/B40, CW+
    (void)m5_button_down();       // init GPIO42
    xTaskCreatePinnedToCore(audio_task, "audio", 6144, NULL, 5, NULL, 1);
    static const int bf[] = {880, 1175, 1568}, bm[] = {60, 60, 120};
    buzz_seq(bf, bm, 3);
    printf("MENU selected=%d %s auto=%d\n", selected, slots[selected].label, auto_launch);

    int cur = 0;
    int64_t stat_us = esp_timer_get_time();
    int frames = 0; double frame_ms_sum = 0, frame_ms_max = 0;
    double render_ms_sum = 0, render_ms_max = 0, wait_ms_sum = 0, push_ms_sum = 0;
    int push_samples = 0;
    float t = 0;
    int was_touching = 0;
    while (1) {
        int64_t frame_start = esp_timer_get_time();
        float dt = 1.0f / 60.0f;
        t += dt;
        // M5Dial quadrature is CW-positive already: CW = next card
        // (arrives from the right), CCW = previous (left).
        float enc_vel = 0;
        int detents = kc_encoder_poll(&enc_vel);
        detent_total += detents;
        int tx = -1, ty = -1;
        int touching = kc_touch_poll(&tx, &ty) ? 1 : 0;
        int touch_edge = touching && !was_touching;
        was_touching = touching;
        // Encoder button press = tap centre (launch selected), or
        // tap CLOSE row when settings are open.
        static int was_btn;
        int btn = m5_button_down() ? 1 : 0;
        if (btn && !was_btn && !touch_edge) {
            tx = 180; ty = settings_open ? 270 : 196;
            touching = 1; touch_edge = 1;
        }
        was_btn = btn;
        handle_input(detents, touching, tx, ty, touch_edge, dt, t);
        buzzer_update(17);
        if (nfb == 1) m5_lcd_wait(); // single buffer: DMA done before reuse
        g_fb = fb[cur];
        int64_t render_start = esp_timer_get_time();
        render(t);
        int64_t render_end = esp_timer_get_time();
        double render_ms = (render_end - render_start) / 1000.0;
        render_ms_sum += render_ms;
        if (render_ms > render_ms_max) render_ms_max = render_ms;
        int64_t wait_start = esp_timer_get_time();
        if (nfb == 2) m5_lcd_push_async(fb[cur]); else m5_lcd_push(fb[cur]);
        wait_ms_sum += (esp_timer_get_time() - wait_start) / 1000.0;
        push_ms_sum += m5_lcd_last_push_us() / 1000.0;
        push_samples++;
        if (nfb == 2) cur ^= 1;
        int64_t elapsed = esp_timer_get_time() - frame_start;
        double ms = elapsed / 1000.0;
        frame_ms_sum += ms;
        if (ms > frame_ms_max) frame_ms_max = ms;
        frames++;
        if (frame_start - stat_us >= 1000000) {
            printf("STATS fps=%d frame_ms avg=%.2f max=%.2f render_ms avg=%.2f max=%.2f wait_ms avg=%.2f push_ms avg=%.2f sel=%d settings=%d detents=%ld audio=%d aud_under=%d aud_peak=%.2f aud_wr_fail=%d heap_int=%u nfb=%d enc_rate=%lu touch_int=%lu\n",
                   frames, frame_ms_sum / frames, frame_ms_max,
                   render_ms_sum / frames, render_ms_max, wait_ms_sum / frames,
                   push_samples ? push_ms_sum / push_samples : 0.0,
                   selected, settings_open,
                   (long)detent_total, aud_ok, aud_underruns,
                   aud_peak_milli / 1000.0f, aud_wr_fail,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                   nfb,
                   (unsigned long)kc_encoder_rate(),
                   (unsigned long)kc_touch_int_edges());
            aud_peak_milli = 0;
            frames = 0; frame_ms_sum = 0; frame_ms_max = 0;
            render_ms_sum = 0; render_ms_max = 0; wait_ms_sum = 0;
            push_ms_sum = 0; push_samples = 0;
            stat_us = frame_start;
        }
        if (elapsed < 15800) vTaskDelay(pdMS_TO_TICKS((15800 - elapsed) / 1000));
    }
}
#else
// ---------- host preview harness ----------
static void write_ppm(const char *path) {
    FILE *f = fopen(path, "wb");
    fprintf(f, "P6\n%d %d\n255\n", PW, PH);
    for (int i = 0; i < PW * PH; i++) {
        int r, g, b; unpack(g_fb[i], &r, &g, &b);
        int x = i % PW, y = i / PW;
        float dx = x - 120.0f, dy = y - 120.0f;
        if (dx * dx + dy * dy > 119.0f * 119.0f) { r = g = b = 0; }
        fputc(r, f); fputc(g, f); fputc(b, f);
    }
    fclose(f);
    printf("wrote %s\n", path);
}
int main(void) {
    g_fb = malloc(PW * PH * 2);
    bg_fb = malloc(PW * PH * 2);
    bg_prerender();
    stars_init();
    // fake slot data mirroring expected install
    slots[0].valid = 1; snprintf(slots[0].version, 24, "1"); slots[0].img_kb = 512;
    slots[1].valid = 1; snprintf(slots[1].version, 24, "1"); slots[1].img_kb = 377;
    slots[2].valid = 1; snprintf(slots[2].version, 24, "1"); slots[2].img_kb = 512;
    slots[3].valid = 1; snprintf(slots[3].version, 24, "1"); slots[3].img_kb = 390;
    slots[4].valid = 1; snprintf(slots[4].version, 24, "1"); slots[4].img_kb = 360;
    slots[5].valid = 1; snprintf(slots[5].version, 24, "1"); slots[5].img_kb = 410;
    slots[6].valid = 1; snprintf(slots[6].version, 24, "1"); slots[6].img_kb = 420;
    slots[7].valid = 1; snprintf(slots[7].version, 24, "1"); slots[7].img_kb = 430;
    last_game = 1; selected = 1; carousel = carousel_target = 1.0f;
    float t = 2.4f;
    for (int i = 0; i < 30; i++) { t += 1.0f / 60; handle_input(0, 0, -1, -1, 0, 1.0f / 60, t); }
    render(t);
    write_ppm("m5dial-launcher.ppm");
    selected = 0; carousel = carousel_target = 0.0f; t += 1.0f;
    render(t);
    write_ppm("m5dial-launcher-elf.ppm");
    selected = 2; carousel = carousel_target = 2.0f; t += 1.0f;
    render(t);
    write_ppm("m5dial-launcher-signal.ppm");
    selected = 5; carousel = carousel_target = 5.0f; t += 1.0f;
    render(t);
    write_ppm("m5dial-launcher-tubefall.ppm");
    selected = 6; carousel = carousel_target = 6.0f; t += 1.0f;
    render(t);
    write_ppm("m5dial-launcher-spaghetti.ppm");
    selected = 7; carousel = carousel_target = 7.0f; t += 1.0f;
    render(t);
    write_ppm("m5dial-launcher-gta7.ppm");
    settings_open = 1; render(t);
    write_ppm("m5dial-launcher-settings.ppm");
    printf("host preview done\n");
    return 0;
}
#endif

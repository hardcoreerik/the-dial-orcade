// GRAND THEFT DIAL - open-world dial driving parody for Guition JC3636F118C
// (ESP32-S31 knob, 360x360 round). City of Dialami: road grid + diagonal
// avenue, river/bridges, Neon East, beach/boardwalk, airport, parks.
// KNOB steers (velocity gain), HOLD RIGHT gas, HOLD LEFT brake/reverse,
// CENTER handbrake/drift, tap top radio, stop+tap parked car swaps.
// Traffic, peds, wanted stars + cop chase, taxi/delivery/race/getaway/
// stunt missions, cash, garage unlocks + paint, district gates, day
// cycle, rain, synth radio stations on the jack (no speaker on F118).
// Platform reused from Spaghetti/Ringfall: QSPI LCD, knob_controls
// direction-switch encoder (KC_ENC_SIGN=-1, CW=CW), CST816 touch,
// DRV2605L haptics, I2S jack synth, NVS "gta7" + shared "knob"
// settings, launcher escape, OTA mark-valid at title, STATS, deadline
// pacing. Host build: -DGTA7_HOST renders preview PPMs + logic tests.
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#ifndef GTA7_HOST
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
#ifdef GTA7_HOST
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
    int y0 = y < 0 ? 0 : y, y1 = y + h > H ? H : y + h;
    for (int j = y0; j < y1; j++) span(j, x, x + w - 1, c);
}
static void disc(float cx, float cy, float r, uint16_t c) {
    int y0 = (int)(cy - r), y1 = (int)(cy + r + 0.5f);
    if (y0 < 0) y0 = 0;
    if (y1 >= H) y1 = H - 1;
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
 {'$',{"  #  "," ####","# #  "," ### ","  # #","#### ","  #  "}},
 {'*',{"     ","# # #"," ### ","#####"," ### ","# # #","     "}},
 {'<',{"    #","   # ","  #  "," #   ","  #  ","   # ","    #"}},
 {'>',{"#    "," #   ","  #  ","   # ","  #  "," #   ","#    "}},
 {'?',{" ### ","#   #","    #","   # ","  #  ","     ","  #  "}},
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
// ---------- audio synth (24kHz mono, upsampled to 48k jack) ----------
// Radio stations + engine + siren, all synthesized. No speaker on the
// F118: this feeds the 3.5mm jack (PCM5100A) only. Buzzer queue kept
// for shared-settings parity but nothing depends on it.
#define AUD_SR 24000.0f
static volatile int aud_mode;        // 0 music+sfx 1 sfx 2 mute
static volatile int aud_vol_pct = 100;
static volatile int buzzer_on = 0;   // parked by default on this game
static volatile int aud_intensity;   // 0 title 1 play 2 chase 3 over
static volatile int aud_station;     // 0 funk 1 synth 2 country 3 talk
static volatile float aud_speed01;   // engine pitch
static volatile int aud_siren;       // wanted>0 in play
static volatile int ev_crash, ev_cash, ev_horn, ev_check, ev_splash;
static volatile int aud_underruns, aud_peak_milli, aud_wr_fail;
static float mfreq[128];
static uint32_t aud_rng = 2244668899u;
static inline float aud_noise(void) {
    aud_rng = aud_rng * 1664525u + 1013904223u;
    return ((int32_t)(aud_rng >> 9) & 0xFFFF) / 32768.0f - 1.0f;
}
static inline float soft_clip(float x) { return x / (1.0f + fabsf(x)); }
static const char *STATION_NAMES[4] = { "FUNK 99", "NEON FM", "DUSTY 66", "TALK 7" };
// 16-step patterns, semitone offsets from root (99 = rest)
static const int8_t pat_bass[4][16] = {
    {0,99,0,99, 3,99,0,99, 5,99,3,99, 0,99,10,99},          // funk
    {0,0,12,0, 0,0,12,0, -4,-4,8,-4, -2,-2,10,-2},          // synthwave
    {0,99,7,99, 0,99,7,99, 5,99,7,99, 0,99,7,99},           // country boom-chick
    {99,99,99,99, 99,99,99,99, 99,99,99,99, 99,99,99,99},   // talk: no bass
};
static const int8_t pat_lead[4][16] = {
    {12,99,15,99, 99,12,99,10, 12,99,99,15, 17,99,15,12},
    {24,99,22,99, 20,99,22,99, 19,99,20,99, 22,99,24,99},
    {12,16,19,16, 12,16,19,24, 17,21,24,21, 19,16,12,99},
    {99,99,99,99, 99,99,99,99, 99,99,99,99, 99,99,99,99},
};
static const int8_t pat_root[4] = { 41, 45, 43, 50 }; // F2 A2 G2 D3
static int mus_step; static float mus_acc;
static float v_bass_ph, v_bass_fr, v_bass_env, v_lead_ph, v_lead_fr, v_lead_env;
static float d_kick_env, d_kick_ph, d_hat_env, d_noise_lp;
static float eng_ph, eng_lp, sir_ph;
static float s_crash_env, s_crash_lp, s_cash_env, s_cash_ph;
static float s_horn_env, s_horn_ph, s_check_env, s_check_ph, s_splash_env, s_splash_lp;
static float master_ramp, duck_env;
static int seen_crash, seen_cash, seen_horn, seen_check, seen_splash;
static int prev_station = -1; static float jingle_env, jingle_ph;
static void mus_step_trig(void) {
    int st = aud_station & 3, step = mus_step & 15;
    int b = pat_bass[st][step], l = pat_lead[st][step];
    if (b != 99) { v_bass_fr = mfreq[pat_root[st] + b]; v_bass_env = 0.9f; }
    if (l != 99) { v_lead_fr = mfreq[pat_root[st] + l]; v_lead_env = 0.55f; }
    if (step % 4 == 0) { d_kick_env = 0.8f; d_kick_ph = 0; }
    if (step % 2 == 1) d_hat_env = 0.35f;
    if (st == 3 && (mus_step % 4) != 3) { // talk-radio formant blips
        v_lead_fr = 110.0f + (aud_rng % 140);
        v_lead_env = 0.5f;
    }
}
static void audio_engine_init(void) {
    for (int i = 0; i < 128; i++) mfreq[i] = 440.0f * powf(2.0f, (i - 69) / 12.0f);
}
static void audio_render(float *out, int n) {
    if (ev_crash != seen_crash) { seen_crash = ev_crash; s_crash_env = 1.0f; duck_env = 0.8f; }
    if (ev_cash != seen_cash) { seen_cash = ev_cash; s_cash_env = 1.0f; }
    if (ev_horn != seen_horn) { seen_horn = ev_horn; s_horn_env = 1.0f; }
    if (ev_check != seen_check) { seen_check = ev_check; s_check_env = 1.0f; }
    if (ev_splash != seen_splash) { seen_splash = ev_splash; s_splash_env = 1.0f; }
    if (prev_station != (aud_station & 3)) { if (prev_station >= 0) jingle_env = 1.0f; prev_station = aud_station & 3; }
    int inten = aud_intensity;
    float bpm16 = aud_station == 1 ? 560.0f : 480.0f; // 16ths/min
    float sps = AUD_SR * 60.0f / bpm16;
    for (int i = 0; i < n; i++) {
        float music = 0, sfx = 0;
        if (aud_mode == 0 && inten != 3) {
            mus_acc += 1.0f;
            if (mus_acc >= sps) { mus_acc -= sps; mus_step_trig(); mus_step++; }
            v_bass_ph += v_bass_fr / AUD_SR; if (v_bass_ph >= 1) v_bass_ph -= 1;
            float bsq = v_bass_ph < 0.5f ? 0.7f : -0.7f;
            music += (sinf(v_bass_ph * TAU_F) * 0.8f + bsq * 0.25f) * v_bass_env * 0.40f;
            v_bass_env *= 0.99955f;
            v_lead_ph += v_lead_fr / AUD_SR; if (v_lead_ph >= 1) v_lead_ph -= 1;
            float ltri = v_lead_ph < 0.5f ? v_lead_ph * 4 - 1 : 3 - v_lead_ph * 4;
            music += ltri * v_lead_env * (aud_station == 3 ? 0.30f : 0.20f);
            v_lead_env *= aud_station == 3 ? 0.99920f : 0.99945f;
            float nz = aud_noise();
            d_noise_lp += 0.30f * (nz - d_noise_lp);
            if (d_hat_env > 0.001f) { music += (nz - d_noise_lp) * d_hat_env * 0.16f; d_hat_env *= 0.9982f; }
            if (d_kick_env > 0.001f) {
                d_kick_ph += (50 + 80 * d_kick_env) / AUD_SR;
                music += sinf(d_kick_ph * TAU_F) * d_kick_env * 0.55f;
                d_kick_env *= 0.99935f;
            }
        }
        if (aud_mode < 2) {
            // engine: saw through one-pole, pitch follows speed
            float efr = 55.0f + aud_speed01 * 220.0f + (inten == 2 ? 18.0f : 0); // chase load
            if (jingle_env > 0.001f) { // station ident arpeggio
                float jf = jingle_env > 0.66f ? 880.0f : jingle_env > 0.33f ? 1175.0f : 1568.0f;
                jingle_ph += jf / AUD_SR; if (jingle_ph >= 1) jingle_ph -= 1;
                sfx += sinf(jingle_ph * TAU_F) * jingle_env * 0.20f;
                jingle_env *= 0.99955f;
            }
            eng_ph += efr / AUD_SR; if (eng_ph >= 1) eng_ph -= 1;
            float saw = eng_ph * 2 - 1;
            eng_lp += (0.08f + aud_speed01 * 0.25f) * (saw - eng_lp);
            if (inten >= 1 && inten != 3) sfx += eng_lp * 0.16f;
            if (aud_siren && inten >= 1) {
                sir_ph += 0.55f / AUD_SR; if (sir_ph >= 1) sir_ph -= 1;
                float sfr = sir_ph < 0.5f ? 660.0f : 880.0f;
                static float sir_osc;
                sir_osc += sfr / AUD_SR; if (sir_osc >= 1) sir_osc -= 1;
                sfx += sinf(sir_osc * TAU_F) * 0.05f;
            }
            float nz = aud_noise();
            if (s_crash_env > 0.001f) {
                s_crash_lp += 0.10f * (nz - s_crash_lp);
                sfx += s_crash_lp * s_crash_env * 1.6f;
                s_crash_env *= 0.99915f;
            }
            if (s_splash_env > 0.001f) {
                s_splash_lp += 0.25f * (nz - s_splash_lp);
                sfx += s_splash_lp * s_splash_env * 0.7f;
                s_splash_env *= 0.99930f;
            }
            if (s_cash_env > 0.001f) {
                float fr = s_cash_env > 0.6f ? 1319.0f : 1760.0f;
                s_cash_ph += fr / AUD_SR; if (s_cash_ph >= 1) s_cash_ph -= 1;
                sfx += sinf(s_cash_ph * TAU_F) * s_cash_env * 0.22f;
                s_cash_env *= 0.99945f;
            }
            if (s_check_env > 0.001f) {
                s_check_ph += 1046.0f / AUD_SR; if (s_check_ph >= 1) s_check_ph -= 1;
                sfx += sinf(s_check_ph * TAU_F) * s_check_env * 0.25f;
                s_check_env *= 0.99950f;
            }
            if (s_horn_env > 0.001f) {
                s_horn_ph += 370.0f / AUD_SR; if (s_horn_ph >= 1) s_horn_ph -= 1;
                float h2 = s_horn_ph < 0.5f ? 0.5f : -0.5f;
                sfx += h2 * s_horn_env * 0.20f;
                s_horn_env *= 0.99955f;
            }
        }
        duck_env *= 0.99985f;
        if (master_ramp < 1.0f) master_ramp += 1.0f / (0.12f * AUD_SR);
        float mix = music * (1.0f - 0.45f * duck_env) + sfx;
        out[i] = soft_clip(mix * 1.15f) * 0.92f * (aud_vol_pct / 100.0f)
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
#ifndef GTA7_HOST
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
static void haptic(uint8_t effect, int min_gap_ms);

// ---------- GRAND THEFT DIAL: dial-native open-world driving parody ----------
// City of Dialami, 3200x3200 world px (~9 screens across): road grid +
// diagonal avenue, river + bridges to Neon East, beach/boardwalk,
// airport strip, parks, 4 district palettes. Knob steers (velocity
// gain), hold right = gas, hold left = brake/reverse, center = hand-
// brake/drift. Traffic, peds, wanted stars, cop chase, missions,
// cash, garage car unlocks + paint, district gates, day cycle, rain,
// radio stations. All art procedural; minimap + roof tiles baked to
// PSRAM at boot.
enum { ST_TITLE, ST_HOWTO, ST_PLAY, ST_OVER, ST_GARAGE };
#define WORLD 3200.0f
#define MAX_PART 256
typedef struct { int alive; float x, y, vx, vy, life, maxlife, size; int r, g, b; } part_t;
typedef struct { float x, y, life; char txt[24]; int r, g, b; } float_txt_t;
static part_t parts[MAX_PART];
static float_txt_t ftxt[10];
static int part_cursor, ftxt_cursor;
static int state = ST_TITLE;
static float state_t, game_t;
static int attract = 1;
static int force_autopilot; // host video / attract driving
static int settings_open;
static int bright_pct = 100;
static int auto_gas;
static float osd_until; static char osd_text[40];
static float banner_t; static char banner[44];
static float shake_t, flash_t;
static int count_parts(void) { int n = 0; for (int i = 0; i < MAX_PART; i++) n += parts[i].alive; return n; }

// meta (NVS "gta7")
static int cash = 250, total_earned, car_mask = 1, sel_car, paint_idx;
static int missions_done, hi_earned;
static void save_meta(void);
static void save_settings(void);

// cars: compact / muscle / sports / cop / limo / monster
typedef struct { const char *name; int cost; float top, accel, grip, turn, len, wid, armor; } car_t;
static const car_t CARS[6] = {
    { "COMPACT", 0,    235, 150, 7.5f, 1.00f, 42, 20, 1.0f },
    { "MUSCLE",  600,  285, 205, 5.2f, 0.92f, 47, 22, 1.2f },
    { "SPORTS",  1500, 345, 260, 8.5f, 1.12f, 45, 21, 0.9f },
    { "CRUISER", 2500, 320, 240, 7.8f, 1.05f, 47, 22, 1.4f },
    { "LIMO",    3500, 260, 175, 6.5f, 0.80f, 58, 22, 1.3f },
    { "MONSTER", 5000, 275, 220, 6.0f, 0.95f, 50, 30, 2.2f },
};
static const int PAINTS[8][3] = {
    {220,40,50},{40,110,230},{250,190,30},{40,200,120},
    {240,110,200},{245,245,245},{30,30,40},{250,120,30},
};
static const char *PAINT_NAMES[8] = { "RED","BLUE","GOLD","MINT","PINK","WHITE","BLACK","ORANGE" };
static int cars_owned(void) { int n = 0; for (int i = 0; i < 6; i++) n += (car_mask >> i) & 1; return n; }
#define EAST_UNLOCK_EARN 800
#define AIR_UNLOCK_EARN 2000
static int east_unlocked(void) { return total_earned >= EAST_UNLOCK_EARN; }
static int air_unlocked(void) { return total_earned >= AIR_UNLOCK_EARN; }
static int districts_open(void) { return 2 + east_unlocked() + air_unlocked(); } // downtown+suburb+east+airport/beach

// player
static float px_, py_, pvx, pvy, heading, steer_vis;
static float damage, busted_meter, drift_score, nitro_t, air_z, air_vz, air_time;
static int wanted;
static float wanted_cool, crash_cd, near_cd, horn_cd;
static float cam_x, cam_y;
static int cur_car; // == sel_car in play, may differ after swap
static int cur_paint;
// input latches set by handle_input, consumed by game_update
static float in_steer;      // knob steps this frame (velocity gained)
static int in_gas, in_brake, in_hand;
static float hand_pulse;    // center-tap handbrake pulse timer

// traffic / cops / peds / parked
#define NTRAF 14
typedef struct { float x, y, vx, vy, ang, spd, turn_cd; int col, alive, honk_cd, braking, signal; } traf_t;
static traf_t traf[NTRAF];
#define NCOP 5
typedef struct { float x, y, vx, vy, ang; int alive; } cop_t;
static cop_t cops[NCOP];
#define NPED 16
typedef struct { float x, y, ang, spd, dodge_t, fall_t; int col, alive; } ped_t;
static ped_t peds[NPED];
#define NPARK 10
typedef struct { float x, y, ang; int car, col, alive; } park_t;
static park_t parked[NPARK];
static const int TRAF_COLS[8][3] = {
    {200,200,210},{90,90,110},{180,60,60},{60,100,180},
    {70,160,90},{230,180,60},{150,80,180},{240,130,50},
};

// pickups: 0 cash 1 wrench 2 bribe 3 nitro
#define NPICK 14
typedef struct { float x, y, respawn; int kind; } pick_t;
static pick_t picks[NPICK];

// skid marks
#define NSKID 160
typedef struct { float x, y, life; } skid_t;
static skid_t skids[NSKID]; static int skid_cursor; static float skid_acc;

// missions
enum { M_TAXI, M_DELIVER, M_RACE, M_GETAWAY, M_STUNT, M_NONE };
static const char *M_NAMES[5] = { "TAXI FARE", "DELIVERY", "CHECKPOINT RACE", "GETAWAY", "STUNT JUMP" };
static int mission = M_NONE, mission_stage, mission_seq;
static float mission_x, mission_y, mission_t, mission_delay = 4.0f;
static int race_left;
static int mission_streak, combo_chain; static float combo_t, roadblock_x, roadblock_y, roadblock_cd;
static float over_t; static char over_why[24];
static int session_cash;

// weather / day
static float day_t = 0.30f;      // 0..1, 0.25 noon-ish start
static float rain_amt, rain_target, rain_timer = 50.0f;
static float day_k = 1.0f, night_k; // palette scale / darkness 0..1
static uint16_t DC(int r, int g, int b) { // day-tinted world color
    float warm = night_k > 0.2f && night_k < 0.8f ? 14.0f : 0.0f;
    return C((int)(r * day_k + warm), (int)(g * day_k + warm * 0.4f), (int)(b * (day_k + night_k * 0.25f)));
}

// ---------- world model ----------
static float road_dist(float v) { // distance to nearest grid road centerline
    float m = fmodf(v, 400.0f); if (m < 0) m += 400.0f;
    return m < 200.0f ? m : 400.0f - m;
}
static int block_hash(int bx, int by) {
    uint32_t h = 0x9E3779B9u + (uint32_t)bx * 374761393u + (uint32_t)by * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return (int)((h >> 16) & 0xFFFF);
}
enum { Z_CITY, Z_PARK, Z_RIVER, Z_BEACH, Z_WATER, Z_AIRPORT, Z_BOARD };
static int zone_at(float x, float y) {
    if (x > 3060) return Z_WATER;
    if (x > 2880) return Z_BEACH;
    if (x > 2810) return Z_BOARD;
    if (x > 2080 && x < 2260) return Z_RIVER;
    if (y > 2720 && x < 1500) return Z_AIRPORT;
    int bx = (int)(x / 400), by = (int)(y / 400);
    if (bx == 3 && by == 3) return Z_PARK;             // central park
    if (block_hash(bx, by) % 9 == 0) return Z_PARK;    // pocket parks
    return Z_CITY;
}
static int on_bridge(float x, float y) {
    if (x <= 2040 || x >= 2300) return 0;
    if (road_dist(y) < 42) return 1;                    // grid bridges
    if (fabsf(x + y - 2600.0f) < 60) return 1;          // diagonal bridge
    return 0;
}
static int on_road(float x, float y) {
    if (road_dist(x) < 40 || road_dist(y) < 40) return 1;
    if (fabsf(x + y - 2600.0f) / 1.4142f < 44) return 1; // diagonal avenue
    if (on_bridge(x, y)) return 1;
    int z = zone_at(x, y);
    if (z == Z_BOARD || z == Z_AIRPORT || z == Z_BEACH) return 1;
    return 0;
}
// building footprint inside a block quadrant; returns 1 if solid building
static int building_at(float x, float y) {
    int bx = (int)(x / 400), by = (int)(y / 400);
    if (bx < 0 || by < 0 || bx > 7 || by > 7) return 0;
    if (zone_at(x, y) != Z_CITY) return 0;
    // diagonal avenue clears its blocks into plazas
    float bcx = bx * 400 + 200, bcy = by * 400 + 200;
    if (fabsf(bcx + bcy - 2600.0f) / 1.4142f < 290) return 0;
    float lx = x - bx * 400, ly = y - by * 400;
    int qx = lx > 200 ? 1 : 0, qy = ly > 200 ? 1 : 0;
    float fx = qx ? lx - 212 : lx - 62;   // footprint local 62..188 / 212..338
    float fy = qy ? ly - 212 : ly - 62;
    if (fx < 0 || fx > 126 || fy < 0 || fy > 126) return 0;
    int h = block_hash(bx * 2 + qx, by * 2 + qy);
    if (h % 7 == 0) return 0;             // parking lot / plaza quadrant
    return 1;
}
static int solid_at(float x, float y) {
    if (x < 30 || y < 30 || x > WORLD - 30 || y > WORLD - 30) return 1;
    int z = zone_at(x, y);
    if (z == Z_WATER) return 1;
    if (z == Z_RIVER && !on_bridge(x, y)) return 1;
    // district gates: bridge barriers until Neon East unlocks
    if (!east_unlocked() && x > 2060 && x < 2100 && on_bridge(x, y)) return 1;
    // airport gate on the three southbound grid roads
    if (!air_unlocked() && y > 2700 && y < 2740 && x < 1500 && road_dist(x) < 44) return 1;
    if (on_road(x, y)) return 0;
    return building_at(x, y);
}
static int district_at(float x, float y) { // 0 downtown 1 suburb 2 neon east 3 industrial
    if (x > 2260) return 2;
    if (y > 2000 && x < 1600) return 3;
    if (x < 1600 && y < 1600) return 0;
    return 1;
}
static const char *DISTRICT_NAMES[4] = { "DOWNTOWN", "PALM SUBURBS", "NEON EAST", "DOCKSIDE" };
// garage / pay-n-spray + hideout
#define GARAGE_X 600.0f
#define GARAGE_Y 600.0f
// stunt ramps (on roads, facing +x or +y)
static const float RAMPS[4][3] = { // x, y, ang
    {1000, 400, 0}, {400, 1400, 1.5708f}, {2400, 800, 0}, {800, 2400, 0},
};

static void show_banner(const char *txt) { snprintf(banner, sizeof(banner), "%.43s", txt); banner_t = 2.4f; }
static void float_text(float x, float y, const char *txt, int r, int g, int b) {
    float_txt_t *f = &ftxt[ftxt_cursor]; ftxt_cursor = (ftxt_cursor + 1) % 10;
    f->x = x; f->y = y; f->life = 1.4f; f->r = r; f->g = g; f->b = b;
    snprintf(f->txt, sizeof(f->txt), "%.23s", txt);
}
static void spawn_part(float x, float y, float vx, float vy, float life, float size, int r, int g, int b) {
    part_t *p = &parts[part_cursor]; part_cursor = (part_cursor + 1) % MAX_PART;
    p->alive = 1; p->x = x; p->y = y; p->vx = vx; p->vy = vy;
    p->life = p->maxlife = life; p->size = size; p->r = r; p->g = g; p->b = b;
}
static void burst(float x, float y, int n, int r, int g, int b, float spd) {
    for (int i = 0; i < n; i++) {
        float a = rndf() * TAU_F, s = spd * (0.3f + rndf());
        spawn_part(x, y, cosf(a) * s, sinf(a) * s, 0.4f + rndf() * 0.7f,
                   1.5f + rndf() * 2.5f, r, g, b);
    }
}
static void add_cash(int amt, float x, float y, const char *why) {
    if (attract) return;
    cash += amt; session_cash += amt;
    if (amt > 0) { total_earned += amt; if (total_earned > hi_earned) hi_earned = total_earned; }
    char buf[28]; snprintf(buf, sizeof(buf), "%s$%d", amt >= 0 ? "+" : "-", amt >= 0 ? amt : -amt);
    float_text(x, y - 30, buf, 120, 255, 140);
    if (why) printf("CASH %+d %s cash=%d earned=%d\n", amt, why, cash, total_earned);
    ev_cash++;
    save_meta();
}
static void add_wanted(int n, const char *why) {
    if (attract) return;
    int before = wanted;
    wanted += n; if (wanted > 5) wanted = 5; if (wanted < 0) wanted = 0;
    if (wanted != before) printf("WANTED %d->%d %s\n", before, wanted, why);
    if (n > 0) wanted_cool = 0;
}

// ---------- spawning ----------
static void road_point_near(float cx, float cy, float min_d, float max_d, float *ox, float *oy, float *oang) {
    for (int tries = 0; tries < 40; tries++) {
        float a = rndf() * TAU_F, d = min_d + rndf() * (max_d - min_d);
        float x = cx + cosf(a) * d, y = cy + sinf(a) * d;
        if (x < 80 || y < 80 || x > WORLD - 80 || y > WORLD - 80) continue;
        // snap to nearest grid road, right-hand lane
        int vertical = rnd32() & 1;
        if (vertical) {
            float rx = floorf(x / 400.0f + 0.5f) * 400.0f;
            int south = rnd32() & 1;
            *ox = rx + (south ? -18 : 18); *oy = y;
            *oang = south ? PI_F / 2 : -PI_F / 2;
        } else {
            float ry = floorf(y / 400.0f + 0.5f) * 400.0f;
            int east = rnd32() & 1;
            *ox = x; *oy = ry + (east ? 18 : -18);
            *oang = east ? 0 : PI_F;
        }
        if (!east_unlocked() && *ox > 2000) continue;
        if (solid_at(*ox, *oy)) continue;
        return;
    }
    *ox = 418; *oy = 800; *oang = -PI_F / 2;
}
static void spawn_traffic_one(traf_t *t, float min_d) {
    float ang; road_point_near(px_, py_, min_d, min_d + 420, &t->x, &t->y, &ang);
    t->ang = ang; t->spd = 70 + rndf() * 55;
    t->vx = cosf(ang) * t->spd; t->vy = sinf(ang) * t->spd;
    t->col = rnd32() % 8; t->alive = 1; t->turn_cd = 2 + rndf() * 4; t->honk_cd = 0;
}
static void spawn_ped_one(ped_t *p) {
    // sidewalk: offset 52 from a road centerline
    float x, y, ang; road_point_near(px_, py_, 240, 620, &x, &y, &ang);
    p->x = x + cosf(ang + PI_F / 2) * 34; p->y = y + sinf(ang + PI_F / 2) * 34;
    if (solid_at(p->x, p->y)) { p->x = x; p->y = y; }
    p->ang = ang + (rnd32() & 1 ? 0 : PI_F);
    p->spd = 16 + rndf() * 14; p->col = rnd32() % 8;
    p->alive = 1; p->dodge_t = 0; p->fall_t = 0;
}
static void spawn_parked(void) {
    static const float spots[NPARK][3] = {
        {452, 640, 1.5708f}, {748, 1050, 1.5708f}, {1252, 350, 1.5708f},
        {350, 1652, 0}, {1652, 750, 0}, {2052, 1250, 1.5708f},
        {2452, 450, 1.5708f}, {2852, 1050, 1.5708f}, {650, 2452, 0},
        {1450, 2052, 0},
    };
    for (int i = 0; i < NPARK; i++) {
        parked[i].x = spots[i][0]; parked[i].y = spots[i][1]; parked[i].ang = spots[i][2];
        parked[i].car = i % 6; parked[i].col = (i * 3) % 8; parked[i].alive = 1;
    }
}
static void spawn_pickups(void) {
    static const float spots[NPICK][3] = { // x,y,kind
        {800, 800, 0}, {1600, 400, 3}, {400, 1600, 1}, {1200, 1200, 2},
        {2000, 1200, 0}, {2400, 400, 2}, {2800, 1600, 0}, {600, 2000, 3},
        {1400, 2400, 1}, {2600, 2400, 0}, {2950, 800, 0}, {800, 2950, 0},
        {1800, 1800, 2}, {1000, 600, 3},
    };
    for (int i = 0; i < NPICK; i++) {
        picks[i].x = spots[i][0]; picks[i].y = spots[i][1];
        picks[i].kind = (int)spots[i][2]; picks[i].respawn = 0;
    }
}
static void reset_world(int keep_cash) {
    (void)keep_cash;
    px_ = 418; py_ = 1000; pvx = pvy = 0; heading = -PI_F / 2;
    cur_car = sel_car; cur_paint = paint_idx;
    damage = 0; wanted = 0; busted_meter = 0; drift_score = 0;
    nitro_t = 0; air_z = air_vz = air_time = 0; session_cash = 0;
    mission = M_NONE; mission_delay = 5.0f; combo_chain = 0; combo_t = 0; roadblock_cd = 0;
    cam_x = px_; cam_y = py_;
    memset(parts, 0, sizeof(parts)); memset(skids, 0, sizeof(skids));
    memset(cops, 0, sizeof(cops));
    for (int i = 0; i < NTRAF; i++) spawn_traffic_one(&traf[i], 320);
    for (int i = 0; i < NPED; i++) spawn_ped_one(&peds[i]);
    spawn_parked(); spawn_pickups();
}

// ---------- missions ----------
static void mission_target_random(void) {
    float ang; road_point_near(px_, py_, 500, 1300, &mission_x, &mission_y, &ang);
}
static void start_mission(void) {
    mission = mission_seq % 5; mission_seq++;
    mission_stage = 0;
    char buf[48];
    if (mission == M_RACE) {
        race_left = 5; mission_target_random();
        mission_t = 95;
        snprintf(buf, sizeof(buf), "RACE: 5 CHECKPOINTS!");
    } else if (mission == M_GETAWAY) {
        if (wanted < 2) add_wanted(2 - wanted, "getaway job");
        mission_x = GARAGE_X; mission_y = GARAGE_Y; mission_t = 90;
        snprintf(buf, sizeof(buf), "GETAWAY: LOSE COPS, REACH GARAGE");
    } else if (mission == M_STUNT) {
        int r = rnd32() % 4;
        if (!east_unlocked() && RAMPS[r][0] > 2000) r = 0;
        mission_x = RAMPS[r][0]; mission_y = RAMPS[r][1]; mission_t = 75;
        snprintf(buf, sizeof(buf), "STUNT: HIT THE RAMP FAST!");
    } else {
        mission_target_random(); mission_t = 80;
        snprintf(buf, sizeof(buf), "%s: FOLLOW THE BLIP", M_NAMES[mission]);
    }
    show_banner(buf);
    printf("MISSION start %s target=%.0f,%.0f t=%.0f\n", M_NAMES[mission], mission_x, mission_y, mission_t);
    ev_check++;
}
static void mission_complete(int reward) {
    int time_bonus = mission_t > 0 ? (int)(mission_t * 2) : 0;
    int streak_bonus = mission_streak * 75;
    reward += time_bonus + streak_bonus;
    mission_streak++;
    missions_done++;
    char buf[48]; snprintf(buf, sizeof(buf), "%s DONE!", M_NAMES[mission]);
    show_banner(buf);
    add_cash(reward, px_, py_, "mission");
    burst(px_, py_, 26, 120, 255, 140, 130);
    printf("MISSION complete reward=%d time_bonus=%d streak=%d done=%d cash=%d\n", reward, time_bonus, mission_streak, missions_done, cash);
    mission = M_NONE; mission_delay = 9.0f;
    save_meta();
}
static void mission_fail(const char *why) {
    mission_streak = 0;
    char buf[48]; snprintf(buf, sizeof(buf), "%s FAILED: %s", M_NAMES[mission], why);
    show_banner(buf);
    printf("MISSION fail %s %s\n", M_NAMES[mission], why);
    mission = M_NONE; mission_delay = 7.0f;
}
static void game_over(const char *why) {
    snprintf(over_why, sizeof(over_why), "%s", why);
    state = ST_OVER; state_t = 0; aud_intensity = 3; aud_siren = 0;
    int fine = cash > 200 ? 200 : cash;
    cash -= fine;
    printf("GAMEOVER %s fine=%d cash=%d session=%d\n", why, fine, cash, session_cash);
    save_meta();
    buzz_seq((const int[]){392, 311, 233}, (const int[]){160, 160, 320}, 3);
}

// ---------- update ----------
static float player_speed(void) { return sqrtf(pvx * pvx + pvy * pvy); }
static void crash_effect(float sev, float x, float y) {
    if (crash_cd > 0) return;
    crash_cd = 0.35f;
    float dmg = attract ? 0 : sev * 0.055f / CARS[cur_car].armor;
    if (dmg > 22) dmg = 22;
    damage += dmg;
    shake_t = clampf(sev / 260.0f, 0.08f, 0.5f);
    burst(x, y, 10 + (int)(sev / 18), 255, 190, 80, 90 + sev * 0.5f);
    ev_crash++;
    haptic(47, 120);
    printf("CRASH sev=%.0f dmg=%.1f total=%.0f\n", sev, dmg, damage);
}
static void update_player(float dt, int autopilot) {
    const car_t *car = &CARS[cur_car];
    float spd = player_speed();
    float fx = cosf(heading), fy = sinf(heading);
    float fwd_spd = pvx * fx + pvy * fy;
    int gas = in_gas, brake = in_brake, hand = in_hand || hand_pulse > 0;
    if (autopilot) {
        // attract: follow right-hand lanes intersection to intersection
        static float ap_ang = -PI_F / 2, ap_tx = 418, ap_ty = 400;
        static int ap_init;
        if (!ap_init || (px_ - ap_tx) * (px_ - ap_tx) + (py_ - ap_ty) * (py_ - ap_ty) < 52 * 52) {
            // choose next cardinal direction (no U-turn, respect gates)
            float dirs[4] = {0, PI_F / 2, PI_F, -PI_F / 2};
            float cur = ap_init ? ap_ang : heading;
            int best = -1; float best_score = -1e9f;
            for (int i = 0; i < 4; i++) {
                if (ap_init && fabsf(ang_diff(dirs[i], cur)) > 2.6f) continue;
                float nx = px_ + cosf(dirs[i]) * 400, ny = py_ + sinf(dirs[i]) * 400;
                if (nx < 200 || ny < 200 || nx > WORLD - 200 || ny > WORLD - 200) continue;
                if (!east_unlocked() && nx > 2000) continue;
                if (!air_unlocked() && ny > 2650 && nx < 1500) continue;
                float score = rndf() * 2.0f - fabsf(ang_diff(dirs[i], cur)) * 0.55f;
                // bias back toward city center so attract stays downtown
                score -= ((nx - 1300) * (nx - 1300) + (ny - 1300) * (ny - 1300)) / 4000000.0f;
                if (score > best_score) { best_score = score; best = i; }
            }
            if (best >= 0) ap_ang = dirs[best];
            // target: next intersection center + right-lane offset
            float ix = floorf(px_ / 400.0f + 0.5f) * 400.0f;
            float iy = floorf(py_ / 400.0f + 0.5f) * 400.0f;
            if (fabsf(cosf(ap_ang)) > 0.5f) ix += cosf(ap_ang) > 0 ? 400 : -400;
            else iy += sinf(ap_ang) > 0 ? 400 : -400;
            ap_tx = ix - sinf(ap_ang) * 18.0f;
            ap_ty = iy + cosf(ap_ang) * 18.0f;
            ap_init = 1;
        }
        float want = atan2f(ap_ty - py_, ap_tx - px_);
        float diff = ang_diff(want, heading);
        in_steer = clampf(diff * 2.4f, -1.5f, 1.5f) * dt * 14.0f;
        gas = fabsf(diff) < 1.0f && spd < 205;
        brake = (fabsf(diff) >= 1.0f && spd > 95) || spd > 240;
        hand = 0;
        // unstuck: wedged on a wall -> reverse out, then re-pick route
        static float stuck_t, reverse_t;
        if (reverse_t > 0) {
            reverse_t -= dt;
            gas = 0; brake = 1; in_steer = -in_steer;
            if (reverse_t <= 0) ap_init = 0;
        } else if (spd < 14 && gas) {
            stuck_t += dt;
            if (stuck_t > 2.2f) { stuck_t = 0; reverse_t = 0.9f; }
        } else stuck_t = 0;
    }
    // steering: knob steps, velocity-gained upstream; authority scales
    // with speed (parked = no turn, highway = planted), handbrake frees it
    float auth = clampf(spd / 130.0f, 0.0f, 1.0f) * (hand ? 1.55f : 1.0f);
    if (fwd_spd < -4) auth = -auth; // reversing flips steering like a car
    static float steer_smooth;
    float steer_in = fabsf(in_steer) < 0.03f ? 0 : in_steer; // knob deadband
    steer_smooth += (steer_in - steer_smooth) * clampf(dt * 18.0f, 0, 1);
    heading += steer_smooth * 0.115f * car->turn * auth;
    steer_vis += (clampf(in_steer * 2.2f, -1, 1) - steer_vis) * clampf(dt * 10, 0, 1);
    in_steer = 0;
    fx = cosf(heading); fy = sinf(heading);
    float top = car->top * (nitro_t > 0 ? 1.45f : 1.0f);
    if (gas && air_z <= 0) {
        float a = car->accel * (nitro_t > 0 ? 1.7f : 1.0f);
        if (fwd_spd < top) { pvx += fx * a * dt; pvy += fy * a * dt; }
    }
    if (brake && air_z <= 0) {
        if (fwd_spd > 12) { pvx -= fx * 330 * dt; pvy -= fy * 330 * dt; }
        else if (fwd_spd > -95) { pvx -= fx * 130 * dt; pvy -= fy * 130 * dt; }
    }
    // grip: kill lateral velocity (less with handbrake / rain = drift)
    float rx = -fy, ry = fx;
    float lat = pvx * rx + pvy * ry;
    float grip = car->grip * (hand ? 0.16f : 1.0f) * (rain_amt > 0.4f ? 0.72f : 1.0f);
    if (air_z > 0) grip = 0;
    float kill = clampf(grip * dt, 0, 1);
    pvx -= rx * lat * kill; pvy -= ry * lat * kill;
    // drag + rolling resistance
    float drag = hand ? 0.55f : 0.16f;
    if (!gas && !brake) drag += 0.22f;
    float dk = 1.0f - clampf(drag * dt, 0, 0.9f);
    pvx *= dk; pvy *= dk;
    if (hand && spd > 90 && fabsf(lat) > 45) {
        drift_score += fabsf(lat) * dt;
        skid_acc += spd * dt;
        if (skid_acc > 9) {
            skid_acc = 0;
            skid_t *s = &skids[skid_cursor]; skid_cursor = (skid_cursor + 1) % NSKID;
            s->x = px_ - fx * 16; s->y = py_ - fy * 16; s->life = 7;
        }
        if (drift_score > 260) {
            drift_score = 0;
            if (!autopilot) add_cash(50, px_, py_, "drift");
            show_banner("DRIFT BONUS +$50");
        }
    }
    // ramps -> airborne
    if (air_z <= 0 && spd > 165) {
        for (int i = 0; i < 4; i++) {
            float dx = px_ - RAMPS[i][0], dy = py_ - RAMPS[i][1];
            if (dx * dx + dy * dy < 34 * 34 &&
                fabsf(ang_diff(heading, RAMPS[i][2])) < 0.7f) {
                air_vz = spd * 0.62f; air_z = 1; air_time = 0;
                printf("STUNT launch spd=%.0f\n", spd);
                ev_horn++;
                break;
            }
        }
    }
    if (air_z > 0) {
        air_time += dt;
        air_z += air_vz * dt; air_vz -= 620 * dt;
        if (air_z <= 0) {
            air_z = 0;
            burst(px_, py_, 14, 200, 200, 210, 80);
            haptic(24, 0);
            if (air_time > 0.55f && !autopilot) {
                int bonus = 100 + (int)(air_time * 160);
                add_cash(bonus, px_, py_, "stunt land");
                show_banner("STUNT LANDED!");
                if (mission == M_STUNT) mission_complete(450);
            }
            printf("STUNT land air=%.2fs\n", air_time);
        }
    }
    // integrate with axis-separated collision (slide along walls)
    float r = cur_car == 5 ? 21 : 15;
    float nx = px_ + pvx * dt, ny = py_ + pvy * dt;
    if (air_z > 26) { px_ = nx; py_ = ny; } // flying over buildings
    else {
        int hit_x = solid_at(nx + (pvx > 0 ? r : -r), py_) || solid_at(nx, py_ - r * 0.7f) || solid_at(nx, py_ + r * 0.7f);
        int hit_y = solid_at(px_, ny + (pvy > 0 ? r : -r)) || solid_at(px_ - r * 0.7f, ny) || solid_at(px_ + r * 0.7f, ny);
        if (hit_x && fabsf(pvx) > 40) { crash_effect(fabsf(pvx), nx, py_); pvx = -pvx * 0.22f; }
        else if (!hit_x) px_ = nx; else pvx = 0;
        if (hit_y && fabsf(pvy) > 40) { crash_effect(fabsf(pvy), px_, ny); pvy = -pvy * 0.22f; }
        else if (!hit_y) py_ = ny; else pvy = 0;
    }
    px_ = clampf(px_, 40, WORLD - 40); py_ = clampf(py_, 40, WORLD - 40);
    // camera: smooth follow + velocity lookahead
    float tx = px_ + pvx * 0.34f, ty = py_ + pvy * 0.34f;
    float ck = clampf(dt * 4.2f, 0, 1);
    cam_x += (tx - cam_x) * ck; cam_y += (ty - cam_y) * ck;
    aud_speed01 = clampf(player_speed() / 340.0f, 0, 1);
    if (nitro_t > 0) {
        nitro_t -= dt;
        spawn_part(px_ - fx * 24, py_ - fy * 24, -pvx * 0.4f, -pvy * 0.4f,
                   0.35f, 4.5f, 90, 190, 255);
    }
    if (damage > 52 && (rnd32() & 3) == 0)
        spawn_part(px_ + fx * 18, py_ + fy * 18, rndf() * 20 - 10, -26 - rndf() * 20,
                   0.9f, damage > 82 ? 5.0f : 3.6f,
                   damage > 82 ? 255 : 120, damage > 82 ? 120 : 120, 120);
}
static void update_traffic(float dt) {
    for (int i = 0; i < NTRAF; i++) {
        traf_t *t = &traf[i];
        if (!t->alive) continue;
        float dx = t->x - px_, dy = t->y - py_;
        float d2 = dx * dx + dy * dy;
        if (d2 > 950 * 950) { spawn_traffic_one(t, 620); continue; }
        // brake for player ahead
        float fx = cosf(t->ang), fy = sinf(t->ang);
        float ahead = -(dx * fx + dy * fy);
        float side = fabsf(-dx * fy + dy * fx);
        float want_spd = 70 + (i % 5) * 14;
        if (ahead > 0 && ahead < 85 && side < 26) {
            want_spd = 0;
            if (t->honk_cd <= 0 && ahead < 60) { ev_horn++; t->honk_cd = 3; }
        }
        t->honk_cd -= dt;
        float cur = sqrtf(t->vx * t->vx + t->vy * t->vy);
        t->braking = want_spd < cur - 8;
        t->signal = (t->turn_cd < 1.2f && road_dist(t->x) < 90 && road_dist(t->y) < 90) ? ((int)(game_t * 3) & 1) : 0;
        cur += clampf(want_spd - cur, -190 * dt, 90 * dt);
        t->vx = fx * cur; t->vy = fy * cur;
        t->x += t->vx * dt; t->y += t->vy * dt;
        // turn at intersections
        t->turn_cd -= dt;
        if (t->turn_cd <= 0 && road_dist(t->x) < 22 && road_dist(t->y) < 22) {
            t->turn_cd = 3 + rndf() * 5;
            if (rnd32() % 100 < 42) {
                int dir = (rnd32() & 1) ? 1 : -1;
                float na = t->ang + dir * PI_F / 2;
                // snap into the new right-hand lane
                float rx = floorf(t->x / 400.0f + 0.5f) * 400.0f;
                float ry = floorf(t->y / 400.0f + 0.5f) * 400.0f;
                float nx = rx + cosf(na + PI_F / 2) * -18.0f + cosf(na) * 30;
                float ny = ry + sinf(na + PI_F / 2) * -18.0f + sinf(na) * 30;
                if (!solid_at(nx, ny) && (east_unlocked() || nx < 2000)) {
                    t->ang = na; t->x = nx; t->y = ny;
                }
            }
        }
        if (t->x < 60 || t->y < 60 || t->x > WORLD - 60 || t->y > WORLD - 60)
            spawn_traffic_one(t, 620);
        // collision with player
        if (d2 < 34 * 34 && air_z < 20) {
            float spd = player_speed();
            if (cur_car == 5 && spd > 110) { // monster crushes
                burst(t->x, t->y, 22, 255, 170, 60, 150);
                add_cash(75, t->x, t->y, "crush");
                show_banner("CRUSHED! +$75");
                add_wanted(1, "crush");
                spawn_traffic_one(t, 700);
                pvx *= 0.82f; pvy *= 0.82f;
            } else if (spd > 45) {
                crash_effect(spd * 0.8f, t->x, t->y);
                float push = 130;
                float inv = 1.0f / (sqrtf(d2) + 1);
                t->x += dx * inv * 14; t->y += dy * inv * 14;
                pvx = pvx * 0.45f - dx * inv * push * 0.3f;
                pvy = pvy * 0.45f - dy * inv * push * 0.3f;
                if (spd > 150) add_wanted(1, "hit traffic");
            } else {
                pvx *= 0.6f; pvy *= 0.6f;
            }
        } else if (d2 < 62 * 62 && player_speed() > 175 && near_cd <= 0) {
            near_cd = 1.2f;
            combo_chain = combo_t > 0 ? combo_chain + 1 : 1; combo_t = 6.0f;
            int amt = 25 * (combo_chain > 4 ? 4 : combo_chain);
            add_cash(amt, px_, py_, "near miss combo");
            char cb[32]; snprintf(cb, sizeof(cb), "NEAR MISS x%d +$%d", combo_chain, amt);
            float_text(px_, py_ - 44, cb, 255, 230, 120);
        }
    }
}
static void update_peds(float dt) {
    for (int i = 0; i < NPED; i++) {
        ped_t *p = &peds[i];
        if (!p->alive) continue;
        float dx = p->x - px_, dy = p->y - py_;
        float d2 = dx * dx + dy * dy;
        if (d2 > 850 * 850) { spawn_ped_one(p); continue; }
        if (p->fall_t > 0) { p->fall_t -= dt; continue; }
        float spd = player_speed();
        if (d2 < 95 * 95 && spd > 80) { // dodge away from the car
            if (p->dodge_t <= 0) {
                p->dodge_t = 0.8f;
                if (d2 > 30 * 30 && near_cd <= 0) {
                    near_cd = 1.5f;
                    combo_chain = combo_t > 0 ? combo_chain + 1 : 1; combo_t = 6.0f;
                    int amt = 15 * (combo_chain > 4 ? 4 : combo_chain);
                    add_cash(amt, p->x, p->y, "ped near miss combo");
                    char cb[32]; snprintf(cb, sizeof(cb), "CLOSE x%d +$%d", combo_chain, amt);
                    float_text(p->x, p->y - 26, cb, 255, 230, 120);
                }
            }
            float inv = 1.0f / (sqrtf(d2) + 1);
            p->x += dx * inv * 130 * dt; p->y += dy * inv * 130 * dt;
        } else {
            p->x += cosf(p->ang) * p->spd * dt;
            p->y += sinf(p->ang) * p->spd * dt;
            if (solid_at(p->x, p->y) || (rnd32() % 900) == 0) p->ang += PI_F;
        }
        p->dodge_t -= dt;
        if (d2 < 20 * 20 && spd > 35 && air_z < 16) {
            p->fall_t = 4.0f; // cartoon tumble, stars, gets up later
            burst(p->x, p->y, 10, 255, 240, 160, 70);
            add_wanted(1, "hit ped");
            show_banner("PEDESTRIAN DOWN! +1 STAR");
            crash_effect(60, p->x, p->y);
        }
    }
}
static void update_cops(float dt) {
    int want_cops = attract ? 0 : wanted;
    for (int i = 0; i < NCOP; i++) {
        cop_t *c = &cops[i];
        if (i < want_cops && !c->alive) {
            float ang; road_point_near(px_, py_, 430, 560, &c->x, &c->y, &ang);
            c->ang = ang; c->vx = c->vy = 0; c->alive = 1;
            printf("COP spawn %d wanted=%d\n", i, wanted);
        }
        if (i >= want_cops) { c->alive = 0; continue; }
        if (!c->alive) continue;
        float lead = 0.30f + wanted * 0.10f; float tx = px_ + pvx * lead, ty = py_ + pvy * lead; // intercept course
        float dx = tx - c->x, dy = ty - c->y;
        float dist = sqrtf(dx * dx + dy * dy) + 1;
        if (dist > 1100) { // rubber-band respawn ahead
            float ang; road_point_near(px_, py_, 430, 560, &c->x, &c->y, &ang);
            c->vx = c->vy = 0; continue;
        }
        float want = atan2f(dy, dx);
        float diff = ang_diff(want, c->ang);
        c->ang += clampf(diff, -2.6f * dt, 2.6f * dt);
        float top = 292 + wanted * 13; // more stars = faster cruisers
        float fx = cosf(c->ang), fy = sinf(c->ang);
        c->vx += fx * 235 * dt; c->vy += fy * 235 * dt;
        float cs = sqrtf(c->vx * c->vx + c->vy * c->vy);
        if (cs > top) { c->vx *= top / cs; c->vy *= top / cs; }
        // grip toward heading
        float rx = -fy, ry = fx, lat = c->vx * rx + c->vy * ry;
        c->vx -= rx * lat * clampf(6.5f * dt, 0, 1);
        c->vy -= ry * lat * clampf(6.5f * dt, 0, 1);
        float nx = c->x + c->vx * dt, ny = c->y + c->vy * dt;
        if (!solid_at(nx, c->y)) c->x = nx; else c->vx = -c->vx * 0.3f;
        if (!solid_at(c->x, ny)) c->y = ny; else c->vy = -c->vy * 0.3f;
        // ram player
        float pdx = px_ - c->x, pdy = py_ - c->y;
        float pd2 = pdx * pdx + pdy * pdy;
        if (pd2 < 36 * 36 && air_z < 20) {
            float rel = fabsf((pvx - c->vx) * fx + (pvy - c->vy) * fy);
            if (rel > 70) crash_effect(rel * 0.55f, px_, py_);
            pvx += c->vx * 0.16f; pvy += c->vy * 0.16f;
            c->vx *= 0.55f; c->vy *= 0.55f;
        }
    }
    aud_siren = wanted > 0 && state == ST_PLAY && !attract;
    aud_intensity = state == ST_PLAY ? (wanted > 0 ? 2 : 1) : state == ST_OVER ? 3 : 0;
}
static void update_mission_pickups(float dt) {
    for (int i = 0; i < NPICK; i++) {
        pick_t *p = &picks[i];
        if (p->respawn > 0) { p->respawn -= dt; continue; }
        float dx = p->x - px_, dy = p->y - py_;
        if (dx * dx + dy * dy < 34 * 34 && !attract) {
            p->respawn = 45;
            burst(p->x, p->y, 16, 255, 230, 120, 110);
            if (p->kind == 0) { add_cash(100, p->x, p->y, "cash pickup"); show_banner("CASH +$100"); }
            else if (p->kind == 1) { damage = damage > 45 ? damage - 45 : 0; show_banner("REPAIRED!"); ev_check++; }
            else if (p->kind == 2) {
                if (wanted > 0) { add_wanted(-1, "bribe"); show_banner("BRIBE: -1 STAR"); }
                else { add_cash(50, p->x, p->y, "bribe unused"); show_banner("BRIBE +$50"); }
            } else { nitro_t = 4.0f; show_banner("NITRO!"); ev_horn++; }
        }
    }
    // garage pay-n-spray: repair + clear wanted for $150
    {
        float dx = px_ - GARAGE_X, dy = py_ - GARAGE_Y;
        static float garage_cd;
        garage_cd -= dt;
        if (dx * dx + dy * dy < 46 * 46 && !attract && garage_cd <= 0 &&
            (damage > 8 || wanted > 0) && player_speed() < 60) {
            garage_cd = 6;
            if (cash >= 150) {
                add_cash(-150, px_, py_, "pay n spray");
                damage = 0; wanted = 0; busted_meter = 0;
                show_banner("PAY-N-SPRAY: CLEAN + FIXED");
                burst(px_, py_, 24, 140, 220, 255, 120);
            } else show_banner("PAY-N-SPRAY NEEDS $150");
        }
    }
    if (attract) return;
    if (mission == M_NONE) {
        mission_delay -= dt;
        if (mission_delay <= 0) start_mission();
        return;
    }
    mission_t -= dt;
    if (mission_t <= 0) { mission_fail("TIME UP"); return; }
    float dx = mission_x - px_, dy = mission_y - py_;
    float d2 = dx * dx + dy * dy;
    if (mission == M_TAXI || mission == M_DELIVER) {
        if (d2 < 42 * 42 && player_speed() < 55) {
            if (mission_stage == 0) {
                mission_stage = 1;
                mission_target_random();
                mission_t = 65;
                show_banner(mission == M_TAXI ? "FARE IN! DRIVE TO BLIP" : "PACKAGE IN! DRIVE TO BLIP");
                ev_check++;
            } else mission_complete(mission == M_TAXI ? 350 : 400);
        }
    } else if (mission == M_RACE) {
        if (d2 < 52 * 52) {
            race_left--;
            ev_check++;
            burst(mission_x, mission_y, 18, 120, 255, 200, 120);
            if (race_left <= 0) mission_complete(650);
            else {
                mission_target_random(); mission_t += 22;
                char buf[36]; snprintf(buf, sizeof(buf), "CHECKPOINT! %d LEFT", race_left);
                show_banner(buf);
            }
        }
    } else if (mission == M_GETAWAY) {
        if (wanted == 0 && d2 < 60 * 60) mission_complete(700);
        else if (d2 < 60 * 60 && wanted > 0 && ((int)(game_t * 2) & 1) == 0)
            show_banner("LOSE THE COPS FIRST!");
    }
    // stunt completes on landing (update_player)
}
static void game_update(float dt) {
    game_t += dt;
    if (banner_t > 0) banner_t -= dt;
    if (shake_t > 0) shake_t -= dt;
    if (flash_t > 0) flash_t -= dt;
    if (crash_cd > 0) crash_cd -= dt;
    if (near_cd > 0) near_cd -= dt;
    if (hand_pulse > 0) hand_pulse -= dt;
    // day cycle: full loop 240s
    day_t += dt / 240.0f; if (day_t > 1) day_t -= 1;
    float sun = sinf(day_t * TAU_F); // -1 midnight .. 1 noon
    night_k = clampf(0.55f - sun * 0.75f, 0, 1);
    day_k = 1.0f - night_k * 0.58f;
    // rain comes and goes
    rain_timer -= dt;
    if (rain_timer <= 0) {
        rain_timer = 45 + rndf() * 70;
        rain_target = rain_target > 0.5f ? 0 : (rnd32() % 100 < 45 ? 1.0f : 0.0f);
        if (rain_target > 0.5f) printf("WEATHER rain start\n");
    }
    rain_amt += clampf(rain_target - rain_amt, -dt * 0.25f, dt * 0.25f);
    int playing = state == ST_PLAY || state == ST_TITLE || state == ST_HOWTO || state == ST_GARAGE;
    if (playing) {
        update_player(dt, attract || force_autopilot || state != ST_PLAY);
        update_traffic(dt);
        update_peds(dt);
        update_cops(dt);
        if (state == ST_PLAY) update_mission_pickups(dt);
    }
    // particles / skids / floaters
    for (int i = 0; i < MAX_PART; i++) {
        part_t *p = &parts[i];
        if (!p->alive) continue;
        p->life -= dt;
        if (p->life <= 0) { p->alive = 0; continue; }
        p->x += p->vx * dt; p->y += p->vy * dt;
        p->vx *= 0.96f; p->vy *= 0.96f;
    }
    for (int i = 0; i < NSKID; i++) if (skids[i].life > 0) skids[i].life -= dt;
    for (int i = 0; i < 10; i++) if (ftxt[i].life > 0) { ftxt[i].life -= dt; ftxt[i].y -= 26 * dt; }
    if (combo_t > 0) { combo_t -= dt; if (combo_t <= 0) combo_chain = 0; }
    if (state != ST_PLAY || attract) return;
    // roadblock ahead at 3+ stars: cones on next intersection, slows + shakes
    roadblock_cd -= dt;
    if (wanted >= 3) {
        float fx2 = cosf(heading), fy2 = sinf(heading);
        roadblock_x = floorf((px_ + fx2 * 520) / 400.0f + 0.5f) * 400.0f;
        roadblock_y = floorf((py_ + fy2 * 520) / 400.0f + 0.5f) * 400.0f;
        float rdx = px_ - roadblock_x, rdy = py_ - roadblock_y;
        if (roadblock_cd <= 0 && rdx * rdx + rdy * rdy < 54 * 54 && player_speed() > 70 && air_z < 12) {
            roadblock_cd = 5.0f; pvx *= 0.55f; pvy *= 0.55f; shake_t = 0.35f;
            burst(px_, py_, 18, 255, 140, 50, 120); show_banner("ROADBLOCK!");
            printf("ROADBLOCK hit wanted=%d\n", wanted);
        }
    }
    // wanted decay when unseen
    int cop_near = 0;
    for (int i = 0; i < NCOP; i++) {
        if (!cops[i].alive) continue;
        float dx = cops[i].x - px_, dy = cops[i].y - py_;
        if (dx * dx + dy * dy < 300 * 300) cop_near = 1;
    }
    if (wanted > 0 && !cop_near) {
        wanted_cool += dt;
        if (wanted_cool > 12) { wanted_cool = 0; add_wanted(-1, "lost cops"); show_banner("COPS LOST: -1 STAR"); }
    } else wanted_cool = 0;
    // busted: pinned by cops at low speed
    if (wanted > 0 && cop_near && player_speed() < 26) {
        busted_meter += dt / 2.6f;
        if (busted_meter >= 1) { game_over("BUSTED"); return; }
    } else busted_meter = clampf(busted_meter - dt * 0.5f, 0, 1);
    if (damage >= 100) { burst(px_, py_, 60, 255, 140, 50, 220); game_over("WASTED"); return; }
    // district unlock announcements (once per threshold crossing)
    static int announced_east, announced_air;
    if (east_unlocked() && !announced_east) {
        announced_east = 1; show_banner("NEON EAST UNLOCKED! BRIDGES OPEN");
        printf("DISTRICT east unlocked earned=%d\n", total_earned);
    }
    if (air_unlocked() && !announced_air) {
        announced_air = 1; show_banner("AIRPORT + BEACH UNLOCKED!");
        printf("DISTRICT airport unlocked earned=%d\n", total_earned);
    }
}

// ---------- 3D chase-camera renderer ----------
// True free-yaw polygon city: camera behind/above the car, yaw follows
// heading smoothly. Ground/roads/buildings are projected 3D quads and
// extruded boxes with facades/windows/roofs, painter-sorted far->near,
// camera-space clipped, fog-faded. Cars are shaded boxes, trees/palms/
// streetlights billboards. Minimap HUD keeps open-world navigation.
// Adaptive quality: draw distance + window/detail shedding by qlevel.
static float view_x, view_y; // approx top-down view origin (HUD floaters)
static inline int SX(float wx) { return (int)(wx - view_x); }
static inline int SY(float wy) { return (int)(wy - view_y); }
static float cam_yaw = -PI_F / 2;
#define FOCAL 350.0f
static float cam_dist_dyn = 138.0f;
#define CAM_DIST cam_dist_dyn
#define CAM_H 76.0f
#define HORIZON 90.0f
static float c3_x, c3_y, c3_fx, c3_fy, c3_rx, c3_ry;
typedef struct { float x, y, z; } v3_t;
// project world point; returns camera-space depth (<=0 behind)
static float proj(float wx, float wy, float wz, float *sx, float *sy) {
    float dx = wx - c3_x, dy = wy - c3_y;
    float z = dx * c3_fx + dy * c3_fy;
    float x = dx * c3_rx + dy * c3_ry;
    if (z < 1.0f) z = 1.0f;
    *sx = 180.0f + x / z * FOCAL;
    *sy = HORIZON + (CAM_H - wz) / z * FOCAL;
    return z;
}
static uint16_t fog_c(int r, int g, int b, float dist) {
    float f = clampf((dist - 420.0f) / 520.0f, 0, 0.82f);
    int fr = (int)(150 * day_k + 30), fg = (int)(170 * day_k + 30), fb = (int)(205 * day_k + 40);
    return C((int)((r * day_k) * (1 - f) + fr * f),
             (int)((g * day_k) * (1 - f) + fg * f),
             (int)((b * (day_k + night_k * 0.2f)) * (1 - f) + fb * f));
}
// camera-space clipped polygon (near plane z>=14), then screen fill
static void poly3d(const v3_t *pts, int n, uint16_t c) {
    v3_t in[8], out[10];
    for (int i = 0; i < n && i < 8; i++) {
        float dx = pts[i].x - c3_x, dy = pts[i].y - c3_y;
        in[i].x = dx * c3_rx + dy * c3_ry;   // camera right
        in[i].y = pts[i].z;                  // height
        in[i].z = dx * c3_fx + dy * c3_fy;   // depth
    }
    int m = n > 8 ? 8 : n;
    int on = 0;
    for (int i = 0; i < m; i++) {
        v3_t a = in[i], b = in[(i + 1) % m];
        int ain = a.z >= 14.0f, bin = b.z >= 14.0f;
        if (ain && on < 10) out[on++] = a;
        if (ain != bin && on < 10) {
            float t = (14.0f - a.z) / (b.z - a.z);
            out[on].x = a.x + (b.x - a.x) * t;
            out[on].y = a.y + (b.y - a.y) * t;
            out[on].z = 14.0f; on++;
        }
    }
    if (on < 3) return;
    float xs[10], ys[10];
    for (int i = 0; i < on; i++) {
        xs[i] = 180.0f + out[i].x / out[i].z * FOCAL;
        ys[i] = HORIZON + (CAM_H - out[i].y) / out[i].z * FOCAL;
    }
    poly_fill(xs, ys, on, c);
}
static void quad3d(float x0, float y0, float x1, float y1, float z, int r, int g, int b, float dist) {
    v3_t p[4] = {{x0, y0, z}, {x1, y0, z}, {x1, y1, z}, {x0, y1, z}};
    poly3d(p, 4, fog_c(r, g, b, dist));
}
static void box3d(float x, float y, float w, float h, float ht,
                  int r, int g, int b, int roof_r, int roof_g, int roof_b,
                  float dist, int windows, int seed) {
    // faces: south (y+h), north (y), east (x+w), west (x); draw facing ones
    float cxm = x + w / 2, cym = y + h / 2;
    struct { v3_t p[4]; float shade; int win; } faces[4];
    int nf = 0;
    if (c3_y > y + h) { // south face visible
        faces[nf].p[0] = (v3_t){x, y + h, 0}; faces[nf].p[1] = (v3_t){x + w, y + h, 0};
        faces[nf].p[2] = (v3_t){x + w, y + h, ht}; faces[nf].p[3] = (v3_t){x, y + h, ht};
        faces[nf].shade = 0.82f; faces[nf].win = 1; nf++;
    }
    if (c3_y < y) {
        faces[nf].p[0] = (v3_t){x + w, y, 0}; faces[nf].p[1] = (v3_t){x, y, 0};
        faces[nf].p[2] = (v3_t){x, y, ht}; faces[nf].p[3] = (v3_t){x + w, y, ht};
        faces[nf].shade = 0.66f; faces[nf].win = 1; nf++;
    }
    if (c3_x > x + w) {
        faces[nf].p[0] = (v3_t){x + w, y + h, 0}; faces[nf].p[1] = (v3_t){x + w, y, 0};
        faces[nf].p[2] = (v3_t){x + w, y, ht}; faces[nf].p[3] = (v3_t){x + w, y + h, ht};
        faces[nf].shade = 0.58f; faces[nf].win = 2; nf++;
    }
    if (c3_x < x) {
        faces[nf].p[0] = (v3_t){x, y, 0}; faces[nf].p[1] = (v3_t){x, y + h, 0};
        faces[nf].p[2] = (v3_t){x, y + h, ht}; faces[nf].p[3] = (v3_t){x, y, ht};
        faces[nf].shade = 0.74f; faces[nf].win = 2; nf++;
    }
    for (int i = 0; i < nf; i++) {
        float sh = faces[i].shade;
        poly3d(faces[i].p, 4, fog_c((int)(r * sh), (int)(g * sh), (int)(b * sh), dist));
        if (windows && qlevel < 2 && dist < (qlevel == 0 ? 540 : 400)) {
            // window grid on the facade (projected dots/quads)
            int cols = (int)(w / (qlevel ? 24 : 17)), rows = (int)(ht / (qlevel ? 28 : 21));
            if (cols > 7) cols = 7;
            if (rows > 7) rows = 7;
            for (int wy2 = 0; wy2 < rows; wy2++) for (int wx2 = 0; wx2 < cols; wx2++) {
                if (((seed >> ((wx2 + wy2 * 3) & 7)) + wx2 * 7 + wy2 * 13) % 3 == 0) continue;
                float fx0 = (wx2 + 0.30f) / cols, fx1 = (wx2 + 0.70f) / cols;
                float fz0 = (wy2 + 0.35f) / (rows + 0.4f), fz1 = (wy2 + 0.68f) / (rows + 0.4f);
                v3_t a = faces[i].p[0], bb = faces[i].p[1];
                v3_t wp[4];
                wp[0] = (v3_t){a.x + (bb.x - a.x) * fx0, a.y + (bb.y - a.y) * fx0, ht * fz0};
                wp[1] = (v3_t){a.x + (bb.x - a.x) * fx1, a.y + (bb.y - a.y) * fx1, ht * fz0};
                wp[2] = (v3_t){wp[1].x, wp[1].y, ht * fz1};
                wp[3] = (v3_t){wp[0].x, wp[0].y, ht * fz1};
                int lit = night_k > 0.35f && ((seed + wx2 * 31 + wy2 * 17) % 3 != 0);
                poly3d(wp, 4, lit ? C(255, 214, 130) : fog_c(52, 78, 104, dist));
            }
        }
    }
    if (windows && qlevel < 2 && dist < 520) { // awning band + roof AC unit
        v3_t aw[4] = {{x+4,y+h+2,18},{x+w-4,y+h+2,18},{x+w-4,y+h+10,13},{x+4,y+h+10,13}};
        if (c3_y > y + h) poly3d(aw, 4, fog_c(190, 70, 90, dist));
    }
    // roof
    v3_t roof[4] = {{x, y, ht}, {x + w, y, ht}, {x + w, y + h, ht}, {x, y + h, ht}};
    poly3d(roof, 4, fog_c(roof_r, roof_g, roof_b, dist));
    if (windows && qlevel < 2 && dist < 500)
        box3d(x + w * 0.38f, y + h * 0.38f, 26, 26, 12, 150, 156, 164, 120, 126, 134, dist, 0, seed + 9);
    (void)cxm; (void)cym;
}
// oriented box (cars): center, heading, len/wid/height, base z
static void obox(float x, float y, float ang, float len, float wid, float ht, float z0,
                 int r, int g, int b, float dist) {
    float fx = cosf(ang), fy = sinf(ang), rx = -fy, ry = fx;
    float hl = len / 2, hw = wid / 2;
    float cx_[4], cy_[4];
    const float sgn[4][2] = {{1,1},{1,-1},{-1,-1},{-1,1}};
    for (int i = 0; i < 4; i++) {
        cx_[i] = x + fx * hl * sgn[i][0] + rx * hw * sgn[i][1];
        cy_[i] = y + fy * hl * sgn[i][0] + ry * hw * sgn[i][1];
    }
    // side faces (all 4, painter within car is fine at this size)
    static const float shades[4] = {0.62f, 0.78f, 0.92f, 0.70f};
    for (int i = 0; i < 4; i++) {
        int j = (i + 1) & 3;
        // skip faces pointing away: outward normal vs camera
        float mx = (cx_[i] + cx_[j]) / 2 - x, my = (cy_[i] + cy_[j]) / 2 - y;
        if (mx * (c3_x - x) + my * (c3_y - y) < 0) continue;
        v3_t p[4] = {{cx_[i], cy_[i], z0}, {cx_[j], cy_[j], z0},
                     {cx_[j], cy_[j], z0 + ht}, {cx_[i], cy_[i], z0 + ht}};
        poly3d(p, 4, fog_c((int)(r * shades[i]), (int)(g * shades[i]), (int)(b * shades[i]), dist));
    }
    v3_t top[4];
    for (int i = 0; i < 4; i++) top[i] = (v3_t){cx_[i], cy_[i], z0 + ht};
    poly3d(top, 4, fog_c(r * 112 / 100 + 10, g * 112 / 100 + 10, b * 112 / 100 + 10, dist));
}
static void draw_car3d(float x, float y, float ang, float len, float wid,
                       int r, int g, int b, int kind, float z) {
    float dx = x - c3_x, dy = y - c3_y;
    float dist = sqrtf(dx * dx + dy * dy);
    float fx = cosf(ang), fy = sinf(ang);
    if (dist > (qlevel >= 2 ? 270 : 380) && kind != 1) { // far car: single shaded box
        obox(x, y, ang, len, wid, wid * 0.52f, z + 3, r, g, b, dist);
        return;
    }
    // shadow
    obox(x + 4, y + 5, ang, len, wid, 0.5f, 0.2f, 22, 24, 30, dist);
    // body + cabin
    obox(x, y, ang, len, wid, wid * 0.34f, z + 3, r, g, b, dist);
    obox(x - fx * len * 0.05f, y - fy * len * 0.05f, ang, len * 0.46f, wid * 0.80f,
         wid * 0.30f, z + 3 + wid * 0.34f, 30, 44, 62, dist);
    if (kind == 1) // player stripe on roof/body top
        obox(x, y, ang, len * 0.98f, wid * 0.20f, 1.2f, z + 3 + wid * 0.34f, 245, 245, 245, dist);
    if (kind == 2) { // cop lightbar
        int phase = (int)(game_t * 6) & 1;
        float sx, sy;
        proj(x, y, z + wid * 0.78f, &sx, &sy);
        float sc = FOCAL / (dist > 30 ? dist : 30);
        disc(sx - wid * 0.20f * sc * 0.5f, sy, 3.4f * sc * 0.14f + 1.6f,
             phase ? C(255, 40, 40) : C(120, 20, 20));
        disc(sx + wid * 0.20f * sc * 0.5f, sy, 3.4f * sc * 0.14f + 1.6f,
             phase ? C(30, 30, 120) : C(60, 120, 255));
    }
    // wheels (billboard discs at corners)
    float rx = -fy, ry = fx;
    for (int s = -1; s <= 1; s += 2) for (int e = -1; e <= 1; e += 2) {
        float wx = x + fx * len * 0.33f * e + rx * wid * 0.48f * s;
        float wy = y + fy * len * 0.33f * e + ry * wid * 0.48f * s;
        float sx, sy; float d = proj(wx, wy, z + 4, &sx, &sy);
        if (d > 16) disc(sx, sy, clampf(FOCAL * 2.7f / d, 1.0f, 9), fog_c(16, 16, 20, dist));
    }
    // tail/head lights
    float sx, sy;
    proj(x - fx * len * 0.5f, y - fy * len * 0.5f, z + 7, &sx, &sy);
    if (dist < 700) {
        float sc = clampf(FOCAL / (dist > 40 ? dist : 40), 0.4f, 3.2f);
        int br = kind == 4 ? 255 : 190;
        disc(sx - wid * 0.30f * sc * 0.5f, sy, (kind == 4 ? 1.8f : 1.15f) * sc, C(br, 50, 42));
        disc(sx + wid * 0.30f * sc * 0.5f, sy, (kind == 4 ? 1.8f : 1.15f) * sc, C(br, 50, 42));
        if (kind == 5) disc(sx + wid * 0.42f * sc * 0.5f, sy, 1.5f * sc, C(255, 180, 40));
    }
    if (night_k > 0.3f && dist < 520) { // headlight pool ahead
        float hx = x + fx * len * 0.92f, hy = y + fy * len * 0.92f;
        v3_t p[4] = {{x + fx * len * 0.5f - rx * wid * 0.3f, y + fy * len * 0.5f - ry * wid * 0.3f, 1},
                     {x + fx * len * 0.5f + rx * wid * 0.3f, y + fy * len * 0.5f + ry * wid * 0.3f, 1},
                     {hx + rx * wid * 0.9f, hy + ry * wid * 0.9f, 1},
                     {hx - rx * wid * 0.9f, hy - ry * wid * 0.9f, 1}};
        poly3d(p, 4, C((int)(62 * night_k), (int)(58 * night_k), (int)(36 * night_k)));
    }
}
static void billboard_tree(float x, float y, int seed, float dist) {
    float sx, syb, syt;
    float d = proj(x, y, 0, &sx, &syb);
    if (d < 18) return;
    proj(x, y, 30, &sx, &syt);
    float sc = FOCAL / d;
    glow_line(sx, syb, sx, syt + 10 * sc * 0.1f, 96, 66, 40, 0.9f);
    int dist_id = district_at(x, y);
    if (dist_id == 1 || x > 2700) { // palm fronds
        for (int k = 0; k < 6; k++) {
            float a = k * TAU_F / 6 + seed * 0.3f;
            glow_line(sx, syt, sx + cosf(a) * 15 * sc * 0.16f,
                      syt + sinf(a) * 7 * sc * 0.16f + 4 * sc * 0.16f,
                      46, 150, 70, 0.95f);
        }
        disc(sx, syt, clampf(3.2f * sc * 0.16f, 1.5f, 9), fog_c(70, 120, 52, dist));
    } else {
        disc(sx, syt, clampf(11 * sc * 0.16f, 2, 30), fog_c(38, 110, 52, dist));
        disc(sx - 4 * sc * 0.16f, syt - 4 * sc * 0.16f, clampf(7 * sc * 0.16f, 1.5f, 20),
             fog_c(64, 150, 72, dist));
    }
}
// sorted draw list
enum { O_BUILDING, O_CAR_TRAF, O_CAR_COP, O_CAR_PARK, O_PED, O_TREE, O_LIGHT, O_PICK, O_GARAGE, O_RAMP };
typedef struct { float dist; int kind, idx; float x, y, w, h, ht; int bx, by, q; } obj_t;
static obj_t objs[192];
static int nobjs;
static void push_obj(int kind, int idx, float x, float y, float w, float h, float ht, int bx, int by, int q) {
    if (nobjs >= 192) return;
    float dx = x + w / 2 - c3_x, dy = y + h / 2 - c3_y;
    float z = dx * c3_fx + dy * c3_fy;
    if (z < -60) return;
    float xx = dx * c3_rx + dy * c3_ry;
    if (z > 40 && fabsf(xx) > z * 1.25f + 180) return; // frustum cull
    objs[nobjs].dist = sqrtf(dx * dx + dy * dy);
    objs[nobjs].kind = kind; objs[nobjs].idx = idx;
    objs[nobjs].x = x; objs[nobjs].y = y; objs[nobjs].w = w; objs[nobjs].h = h; objs[nobjs].ht = ht;
    objs[nobjs].bx = bx; objs[nobjs].by = by; objs[nobjs].q = q;
    nobjs++;
}
static void draw_sky(float t) {
    // gradient bands by day phase
    int top_r = (int)(52 * day_k + 8), top_g = (int)(104 * day_k + 12), top_b = (int)(190 * day_k + 34);
    int hor_r = (int)(196 * day_k + night_k * 70 + 10), hor_g = (int)(178 * day_k + night_k * 36 + 10),
        hor_b = (int)(190 * day_k + 26);
    if (night_k > 0.25f && night_k < 0.85f) { hor_r += 52; hor_g += 8; hor_b -= 22; } // sunset
    for (int i = 0; i < 8; i++) {
        float f = i / 7.0f;
        rect(0, (int)(HORIZON * i / 8), W, (int)(HORIZON / 8) + 1,
             C((int)(top_r + (hor_r - top_r) * f), (int)(top_g + (hor_g - top_g) * f),
               (int)(top_b + (hor_b - top_b) * f)));
    }
    rect(0, (int)HORIZON, W, H - (int)HORIZON, fog_c(96, 104, 96, 700));
    // sun / moon opposite-ish camera yaw
    float sun_ang = day_t * TAU_F;
    float rel = ang_diff(sun_ang, cam_yaw);
    if (fabsf(rel) < 1.35f) {
        float sx = 180 + rel * 190;
        float sy = HORIZON - 18 - fabsf(sinf(day_t * TAU_F)) * 52;
        if (night_k < 0.75f) {
            disc(sx, sy, 25, C(255, 176, 92));
            disc(sx, sy, 18, C(255, 214, 140));
        } else {
            disc(sx, sy, 14, C(232, 238, 248));
            disc(sx + 6, sy - 4, 12, C(top_r, top_g, top_b));
        }
    }
    if (night_k > 0.45f && qlevel < 3) { // stars
        for (int i = 0; i < (qlevel >= 2 ? 22 : 46); i++) {
            int sx = (i * 79 + 23) % 360, sy = (i * 37 + 11) % 88;
            int br = (int)(night_k * (120 + (i % 5) * 24));
            add_px(sx, sy, br, br, br);
        }
    }
    if (qlevel >= 3) return;
    // far skyline silhouette ring (parallax by yaw)
    int sky_n = qlevel >= 2 ? 16 : 26;
    for (int i = 0; i < sky_n; i++) {
        float a = i * TAU_F / sky_n;
        float rel2 = ang_diff(a, cam_yaw);
        if (fabsf(rel2) > 1.25f) continue;
        int sx = (int)(180 + rel2 * 205);
        int bh = 26 + (block_hash(i, 77) % 58);
        int bw = 17 + (block_hash(i, 78) % 15);
        rect(sx - bw / 2, (int)HORIZON - bh, bw, bh,
             C((int)(58 * day_k + 16), (int)(66 * day_k + 18), (int)(96 * day_k + 30)));
        if (night_k > 0.35f)
            for (int wnd = 0; wnd < 4; wnd++)
                add_px(sx - bw / 2 + 3 + (wnd * 7 + i) % (bw - 5),
                       (int)HORIZON - bh + 5 + (wnd * 13 + i * 3) % (bh - 9), 130, 104, 44);
    }
    (void)t;
}
static void render_world(float t) {
    // camera yaw follows heading smoothly (faster when drifting)
    float dyaw = ang_diff(heading, cam_yaw);
    cam_yaw += dyaw * clampf(0.085f + fabsf(dyaw) * 0.05f, 0, 0.30f);
    float shx = shake_t > 0 ? (rndf() - 0.5f) * shake_t * 16 : 0;
    float shy = shake_t > 0 ? (rndf() - 0.5f) * shake_t * 16 : 0;
    float spd01 = clampf(player_speed() / 340.0f, 0, 1);
    cam_dist_dyn += ((128.0f + spd01 * 52.0f) - cam_dist_dyn) * 0.045f; // speed pull-back
    c3_fx = cosf(cam_yaw); c3_fy = sinf(cam_yaw);
    c3_rx = -c3_fy; c3_ry = c3_fx;
    c3_x = px_ - c3_fx * CAM_DIST + shx;
    c3_y = py_ - c3_fy * CAM_DIST + shy;
    view_x = px_ - 180; view_y = py_ - 180;
    float draw_dist = qlevel == 0 ? 820 : qlevel == 1 ? 600 : qlevel == 2 ? 430 : 320;
    draw_sky(t);
    // ---- ground: base + district/zone quads in view radius ----
    float gx0 = px_ - draw_dist, gy0 = py_ - draw_dist;
    float gx1 = px_ + draw_dist, gy1 = py_ + draw_dist;
    // river / beach / ocean / boardwalk / airport slabs
    if (gx1 > 2040 && gx0 < 2320) {
        quad3d(2080, gy0, 2260, gy1, 0.2f, 28, 92, 156, 480);
        for (int i = 0; i < (qlevel >= 2 ? 10 : 20); i++) {
            float wy = py_ - 500 + fmodf(i * 53.0f + t * 30, 1000);
            quad3d(2100 + (i * 61) % 130, wy, 2130 + (i * 61) % 130, wy + 3, 0.6f,
                   110, 190, 240, 420);
        }
    }
    if (gx1 > 2780) {
        quad3d(2810, gy0, 2880, gy1, 0.3f, 176, 140, 96, 480);
        quad3d(2880, gy0, 3060, gy1, 0.3f, 236, 208, 152, 480);
        quad3d(3060, gy0, gx1, gy1, 0.2f, 26, 110, 180, 520);
    }
    if (gy1 > 2680 && gx0 < 1560) {
        quad3d(60, 2720, 1500, 3200, 0.3f, 120, 124, 128, 480);
        quad3d(120, 2860, 1400, 2952, 0.7f, 52, 54, 60, 440);
        for (int i = 0; i < 16; i++)
            quad3d(160 + i * 78, 2901, 202 + i * 78, 2908, 0.9f, 245, 245, 240, 440);
    }
    // block grounds + parks (clipped quads)
    int bx0 = (int)floorf(gx0 / 400), bx1 = (int)floorf(gx1 / 400);
    int by0 = (int)floorf(gy0 / 400), by1 = (int)floorf(gy1 / 400);
    for (int by = by0; by <= by1; by++) for (int bx = bx0; bx <= bx1; bx++) {
        float x0 = bx * 400.0f, y0 = by * 400.0f;
        float dcx = x0 + 200 - px_, dcy = y0 + 200 - py_;
        if (dcx * dcx + dcy * dcy > (draw_dist + 280) * (draw_dist + 280)) continue;
        int z = zone_at(x0 + 200, y0 + 200);
        int dist = district_at(x0 + 200, y0 + 200);
        static const int ground[4][3] = {{104,108,116},{96,140,80},{88,76,110},{110,104,92}};
        float dd = sqrtf(dcx * dcx + dcy * dcy);
        if (dd > 400 || qlevel >= 3) continue;
        if (z == Z_PARK) {
            quad3d(x0 + 40, y0 + 40, x0 + 360, y0 + 360, 0.4f, 62, 138, 66, dd);
            quad3d(x0 + 186, y0 + 40, x0 + 214, y0 + 360, 0.6f, 196, 180, 140, dd);
            quad3d(x0 + 40, y0 + 186, x0 + 360, y0 + 214, 0.6f, 196, 180, 140, dd);
        } else if (z == Z_CITY) {
            quad3d(x0 + 40, y0 + 40, x0 + 360, y0 + 360, 0.4f,
                   ground[dist][0] + 18, ground[dist][1] + 18, ground[dist][2] + 16, dd);
        }
    }
    // ---- roads: grid strips + diagonal + bridges ----
    for (int k = bx0; k <= bx1 + 1; k++) {
        float rx = k * 400.0f;
        if (rx < 0 || rx > WORLD) continue;
        if (rx > 2040 && rx < 2320) continue;
        float dd = fabsf(rx - px_);
        float ry0 = py_ - 300, ry1 = py_ + draw_dist;
        if (qlevel < 2) { quad3d(rx - 44, ry0, rx - 40, ry1, 0.8f, 168, 164, 152, dd + 200);
        quad3d(rx + 40, ry0, rx + 44, ry1, 0.8f, 168, 164, 152, dd + 200); }
        quad3d(rx - 40, ry0, rx + 40, ry1, 1.0f, 52, 54, 62, dd + 200);
        if (dd < 420 && qlevel < 3)
            for (int i = 0; i < (qlevel >= 2 ? 12 : 22); i++) {
                float dy2 = floorf(gy0 / 44) * 44 + i * 44;
                if (fabsf(dy2 - py_) > 460) continue;
                if (road_dist(dy2) < 48) continue;
                quad3d(rx - 2, dy2, rx + 2, dy2 + 22, 1.3f, 240, 210, 90, fabsf(dy2 - py_) + 120);
            }
    }
    for (int k = by0; k <= by1 + 1; k++) {
        float ry = k * 400.0f;
        if (ry < 0 || ry > WORLD) continue;
        float dd = fabsf(ry - py_);
        float rx0 = px_ - 300, rx1 = px_ + draw_dist;
        if (qlevel < 2) { quad3d(rx0, ry - 44, rx1, ry - 40, 0.8f, 168, 164, 152, dd + 200);
        quad3d(rx0, ry + 40, rx1, ry + 44, 0.8f, 168, 164, 152, dd + 200); }
        quad3d(rx0, ry - 40, rx1, ry + 40, 1.0f, 52, 54, 62, dd + 200);
        if (dd < 420 && qlevel < 3)
            for (int i = 0; i < (qlevel >= 2 ? 12 : 22); i++) {
                float dx2 = floorf(gx0 / 44) * 44 + i * 44;
                if (fabsf(dx2 - px_) > 460) continue;
                if (road_dist(dx2) < 48) continue;
                quad3d(dx2, ry - 2, dx2 + 22, ry + 2, 1.3f, 240, 210, 90, fabsf(dx2 - px_) + 120);
            }
        // bridge deck + rails + gate
        if (gx1 > 2040 && gx0 < 2320) {
            quad3d(2056, ry - 44, 2264, ry + 44, 3.0f, 58, 60, 68, dd + 160);
            obox(2160, ry - 44, 0, 208, 4, 9, 3, 200, 204, 210, dd + 160);
            obox(2160, ry + 44, 0, 208, 4, 9, 3, 200, 204, 210, dd + 160);
            if (!east_unlocked())
                for (int i = 0; i < 6; i++)
                    obox(2076, ry - 35 + i * 14, PI_F / 2, 12, 8, 16, 0,
                         i & 1 ? 245 : 230, i & 1 ? 245 : 60, i & 1 ? 245 : 40, dd + 160);
        }
    }
    { // diagonal avenue as a long oriented quad
        float cxm = px_, cym = py_;
        float d = (cxm + cym - 2600.0f) / 2.0f;
        float ax = cxm - d, ay = cym - d; // closest point on avenue
        float ex = 0.7071f, ey = -0.7071f;
        float L = draw_dist;
        v3_t p[4] = {{ax - ex * L - 31, ay - ey * L - 31, 1.0f},
                     {ax - ex * L + 31, ay - ey * L + 31, 1.0f},
                     {ax + ex * L + 31, ay + ey * L + 31, 1.0f},
                     {ax + ex * L - 31, ay + ey * L - 31, 1.0f}};
        poly3d(p, 4, fog_c(52, 54, 62, 380));
    }
    if (qlevel < 2) { // crosswalk stripes at nearest intersection
        float ix = floorf(px_ / 400.0f + 0.5f) * 400.0f;
        float iy = floorf(py_ / 400.0f + 0.5f) * 400.0f;
        for (int s2 = -3; s2 <= 3; s2++) {
            quad3d(ix - 38, iy - 58 + s2 * 4, ix + 38, iy - 55 + s2 * 4, 1.25f, 225, 228, 232, 260);
            quad3d(ix - 58 + s2 * 4, iy - 38, ix - 55 + s2 * 4, iy + 38, 1.25f, 225, 228, 232, 260);
        }
    }
    if (!air_unlocked() && gy1 > 2660 && gx0 < 1560)
        for (int gx = 400; gx <= 1200; gx += 400)
            for (int i = 0; i < 6; i++)
                obox(gx - 35 + i * 14, 2716, 0, 12, 8, 16, 0,
                     i & 1 ? 245 : 230, i & 1 ? 245 : 60, i & 1 ? 245 : 40, fabsf(2716 - py_) + 140);
    // ---- collect sorted objects ----
    nobjs = 0;
    for (int by = by0; by <= by1; by++) for (int bx = bx0; bx <= bx1; bx++) {
        float x0 = bx * 400.0f, y0 = by * 400.0f;
        float dcx = x0 + 200 - px_, dcy = y0 + 200 - py_;
        if (dcx * dcx + dcy * dcy > draw_dist * draw_dist) continue;
        int z = zone_at(x0 + 200, y0 + 200);
        if (z == Z_PARK) {
            for (int i = 0; i < 7; i++) {
                int hh = block_hash(bx * 9 + i, by * 9 + i);
                push_obj(O_TREE, hh, x0 + 70 + hh % 260, y0 + 70 + (hh >> 4) % 260, 0, 0, 0, bx, by, i);
            }
            continue;
        }
        if (z != Z_CITY) continue;
        if (fabsf(x0 + 200 + y0 + 200 - 2600.0f) / 1.4142f < 290) {
            for (int i = 0; i < 4; i++) {
                int hh = block_hash(bx * 5 + i, by * 5 + i);
                push_obj(O_TREE, hh, x0 + 80 + hh % 240, y0 + 80 + (hh >> 4) % 240, 0, 0, 0, bx, by, i);
            }
            continue;
        }
        for (int q = 0; q < 4; q++) {
            float qx = x0 + (q & 1 ? 212 : 62), qy = y0 + (q & 2 ? 212 : 62);
            int hh = block_hash(bx * 2 + (q & 1), by * 2 + (q >> 1));
            if (hh % 7 == 0) continue; // parking lot (flat, drawn as ground tint below)
            int dist = district_at(qx + 63, qy + 63);
            float ht = dist == 0 ? 104 + (hh % 112) : dist == 2 ? 82 + (hh % 96) : 44 + (hh % 50);
            push_obj(O_BUILDING, hh, qx, qy, 126, 126, ht, bx, by, q);
        }
        push_obj(O_TREE, bx + by, x0 + 52, y0 + 52, 0, 0, 0, bx, by, 0);
        push_obj(O_TREE, bx * 3 + by, x0 + 348, y0 + 348, 0, 0, 0, bx, by, 1);
        if (night_k > 0.2f) {
            push_obj(O_LIGHT, 0, x0 + 46, y0 + 46, 0, 0, 0, bx, by, 0);
            push_obj(O_LIGHT, 1, x0 + 354, y0 + 354, 0, 0, 0, bx, by, 1);
        }
    }
    for (int i = 0; i < NTRAF; i++) if (traf[i].alive)
        push_obj(O_CAR_TRAF, i, traf[i].x, traf[i].y, 0, 0, 0, 0, 0, 0);
    for (int i = 0; i < NCOP; i++) if (cops[i].alive)
        push_obj(O_CAR_COP, i, cops[i].x, cops[i].y, 0, 0, 0, 0, 0, 0);
    for (int i = 0; i < NPARK; i++) if (parked[i].alive)
        push_obj(O_CAR_PARK, i, parked[i].x, parked[i].y, 0, 0, 0, 0, 0, 0);
    for (int i = 0; i < NPED; i++) if (peds[i].alive)
        push_obj(O_PED, i, peds[i].x, peds[i].y, 0, 0, 0, 0, 0, 0);
    for (int i = 0; i < NPICK; i++) if (picks[i].respawn <= 0)
        push_obj(O_PICK, i, picks[i].x, picks[i].y, 0, 0, 0, 0, 0, 0);
    push_obj(O_GARAGE, 0, GARAGE_X - 52, GARAGE_Y - 52, 104, 104, 54, 0, 0, 0);
    for (int i = 0; i < 4; i++)
        push_obj(O_RAMP, i, RAMPS[i][0], RAMPS[i][1], 0, 0, 0, 0, 0, 0);
    // sort far -> near (insertion sort, n small)
    for (int i = 1; i < nobjs; i++) {
        obj_t tmp = objs[i]; int j = i - 1;
        while (j >= 0 && objs[j].dist < tmp.dist) { objs[j + 1] = objs[j]; j--; }
        objs[j + 1] = tmp;
    }
    // skid marks on ground
    for (int i = 0; i < NSKID; i++) {
        if (skids[i].life <= 0) continue;
        quad3d(skids[i].x - 5, skids[i].y - 5, skids[i].x + 5, skids[i].y + 5, 1.4f,
               24, 24, 28, 200);
    }
    for (int oi = 0; oi < nobjs; oi++) {
        obj_t *o = &objs[oi];
        if (o->dist > draw_dist + 160) continue;
        if (qlevel >= 3 && o->dist > 300 && (o->kind == O_TREE || o->kind == O_LIGHT || o->kind == O_PED)) continue;
        switch (o->kind) {
        case O_BUILDING: {
            int dist = district_at(o->x + 63, o->y + 63);
            static const int walls[4][4][3] = {
                {{96,104,128},{80,92,120},{110,100,96},{70,86,110}},
                {{196,150,110},{210,170,130},{186,132,104},{220,186,146}},
                {{120,60,140},{80,50,130},{150,70,120},{60,80,150}},
                {{130,120,108},{116,108,96},{142,128,112},{104,100,92}},
            };
            const int *wc = walls[dist][o->idx % 4];
            box3d(o->x, o->y, o->w, o->h, o->ht, wc[0], wc[1], wc[2],
                  wc[0] * 62 / 100, wc[1] * 62 / 100, wc[2] * 68 / 100,
                  o->dist, 1, o->idx);
            if (dist == 2 && qlevel < 2) { // neon sign band
                static const int neon[4][3] = {{255,60,180},{60,230,255},{255,200,60},{140,80,255}};
                const int *nc = neon[o->idx % 4];
                float sx, sy; float d = proj(o->x + 63, o->y + 126, o->ht * 0.72f, &sx, &sy);
                if (d > 20 && sx > -40 && sx < 400) {
                    float ww = FOCAL * 52 / d;
                    float g = 0.4f + night_k;
                    glow_line(sx - ww, sy, sx + ww, sy,
                              (int)(nc[0] * g), (int)(nc[1] * g), (int)(nc[2] * g), 0.9f);
                }
            }
            break;
        }
        case O_TREE: billboard_tree(o->x, o->y, o->idx, o->dist); break;
        case O_LIGHT: {
            float sx, syb, syt;
            float d = proj(o->x, o->y, 0, &sx, &syb);
            if (d < 18) break;
            proj(o->x, o->y, 34, &sx, &syt);
            glow_line(sx, syb, sx, syt, 70, 74, 84, 0.9f);
            disc(sx, syt, clampf(FOCAL * 3.4f / d, 1.4f, 8), C(255, 224, 150));
            add_px((int)sx, (int)syt, 90, 70, 30);
            break;
        }
        case O_CAR_TRAF: {
            traf_t *tr = &traf[o->idx];
            const int *col = TRAF_COLS[tr->col];
            draw_car3d(tr->x, tr->y, tr->ang, 44, 21, col[0], col[1], col[2],
                       tr->braking ? 4 : tr->signal ? 5 : tr->col == 5 ? 3 : 0, 0);
            break;
        }
        case O_CAR_COP:
            draw_car3d(cops[o->idx].x, cops[o->idx].y, cops[o->idx].ang, 47, 22,
                       30, 34, 48, 2, 0);
            break;
        case O_CAR_PARK: {
            park_t *pk = &parked[o->idx];
            const car_t *pc = &CARS[pk->car];
            const int *col = PAINTS[pk->col % 8];
            draw_car3d(pk->x, pk->y, pk->ang, pc->len, pc->wid, col[0], col[1], col[2],
                       pk->car == 3 ? 2 : 0, 0);
            break;
        }
        case O_PED: {
            ped_t *pd = &peds[o->idx];
            float sx, syb, syt;
            float d = proj(pd->x, pd->y, 0, &sx, &syb);
            if (d < 16) break;
            proj(pd->x, pd->y, 17, &sx, &syt);
            const int *col = TRAF_COLS[pd->col];
            float sc = FOCAL / d;
            if (pd->fall_t > 0) {
                disc(sx, syb - 3 * sc * 0.1f, clampf(6 * sc * 0.14f, 2, 14),
                     fog_c(col[0], col[1], col[2], o->dist));
            } else {
                float bob = sinf(game_t * 9 + o->idx * 2) * sc * 0.35f;
                glow_line(sx, syb, sx, syt + bob * 0.3f, col[0], col[1], col[2], 1.0f);
                disc(sx, (syb + syt) / 2 + bob * 0.3f, clampf(5.4f * sc * 0.14f, 1.6f, 12),
                     fog_c(col[0], col[1], col[2], o->dist));
                disc(sx, syt + bob * 0.3f, clampf(3.4f * sc * 0.14f, 1.2f, 8),
                     fog_c(232, 190, 150, o->dist));
                if (pd->dodge_t > 0) { // arms up while dodging
                    glow_line(sx, (syb+syt)/2, sx - 7*sc*0.14f, syt, col[0], col[1], col[2], 0.9f);
                    glow_line(sx, (syb+syt)/2, sx + 7*sc*0.14f, syt, col[0], col[1], col[2], 0.9f);
                }
                if (rain_amt > 0.35f) disc(sx, syt - 5*sc*0.14f, clampf(8*sc*0.14f,2,16), fog_c(70,90,200,o->dist));
            }
            break;
        }
        case O_PICK: {
            pick_t *pk = &picks[o->idx];
            float bob = 12 + sinf(t * 4 + o->idx) * 3;
            float sx, sy;
            float d = proj(pk->x, pk->y, bob, &sx, &sy);
            if (d < 18 || sx < -30 || sx > 390) break;
            float r = clampf(FOCAL * 9 / d, 3, 22);
            if (pk->kind == 0) { disc(sx, sy, r, C(60, 200, 90)); draw_text_c((int)sx, (int)sy - 7, "$", 2, 240, 255, 240); }
            else if (pk->kind == 1) { disc(sx, sy, r, C(230, 230, 235)); draw_text_c((int)sx, (int)sy - 7, "+", 2, 220, 50, 50); }
            else if (pk->kind == 2) { disc(sx, sy, r, C(250, 205, 60)); draw_text_c((int)sx, (int)sy - 7, "*", 2, 90, 60, 10); }
            else { disc(sx, sy, r, C(60, 160, 255)); draw_text_c((int)sx, (int)sy - 7, "N", 2, 240, 250, 255); }
            break;
        }
        case O_GARAGE: {
            box3d(o->x, o->y, o->w, o->h, o->ht, 96, 140, 170, 60, 76, 92, o->dist, 0, 7);
            float sx, sy;
            float d = proj(GARAGE_X, GARAGE_Y, 66, &sx, &sy);
            if (d > 24 && sx > 20 && sx < 340) {
                int sc = d < 260 ? 2 : 1;
                draw_text_c((int)sx, (int)sy, "PAY-N-SPRAY $150", sc, 245, 250, 255);
            }
            break;
        }
        case O_RAMP: {
            float rx = RAMPS[o->idx][0], ry = RAMPS[o->idx][1], ra = RAMPS[o->idx][2];
            float fx = cosf(ra), fy = sinf(ra), rxv = -fy, ryv = fx;
            v3_t p[4] = {{rx - fx * 26 - rxv * 22, ry - fy * 26 - ryv * 22, 0},
                         {rx - fx * 26 + rxv * 22, ry - fy * 26 + ryv * 22, 0},
                         {rx + fx * 26 + rxv * 22, ry + fy * 26 + ryv * 22, 20},
                         {rx + fx * 26 - rxv * 22, ry + fy * 26 - ryv * 22, 20}};
            poly3d(p, 4, fog_c(150, 154, 162, o->dist));
            for (int s2 = 0; s2 < 3; s2++) {
                float off = -14 + s2 * 14;
                obox(rx + fx * off, ry + fy * off, ra, 5, 44, 2, 6 + s2 * 5,
                     s2 & 1 ? 40 : 240, s2 & 1 ? 40 : 200, s2 & 1 ? 46 : 50, o->dist);
            }
            break;
        }
        }
    }
    if (wanted >= 3 && state == ST_PLAY) { // roadblock cones + cruiser bar
        for (int i = -3; i <= 3; i++)
            obox(roadblock_x + i * 16, roadblock_y, 0, 9, 9, 15, 0, 245, 120, 35, 420);
        float sx, sy; float d = proj(roadblock_x, roadblock_y, 42, &sx, &sy);
        if (d > 24 && sx > 30 && sx < 330) draw_text_c((int)sx, (int)sy, "ROADBLOCK", 1, 255, 190, 110);
    }
    // mission beacon (beam + ring)
    if (mission != M_NONE && state == ST_PLAY) {
        float sx, sy0, sy1;
        float d = proj(mission_x, mission_y, 0, &sx, &sy0);
        proj(mission_x, mission_y, 130, &sx, &sy1);
        if (d > 20 && sx > -60 && sx < 420) {
            float ww = clampf(FOCAL * 26 / d, 4, 60);
            for (int i = -2; i <= 2; i++)
                glow_line(sx + i * ww / 2, sy0, sx + i * ww / 3, sy1, 255, 210, 60, 0.5f);
            ring_glow(sx, sy0, ww, 3, 255, 210, 60, 0.9f);
            draw_text_c((int)sx, (int)sy1 - 22, "!", 3, 255, 230, 120);
        } else if (d <= 20) {
            ring_glow(180, 300, 44 + 8 * sinf(t * 5), 4, 255, 210, 60, 0.8f);
        }
    }
    // player car (always nearest, drawn last)
    {
        const car_t *pc = &CARS[cur_car];
        const int *col = cur_car == 3 ? (const int[]){30,34,48} : PAINTS[cur_paint % 8];
        draw_car3d(px_, py_, heading, pc->len, pc->wid, col[0], col[1], col[2],
                   cur_car == 3 ? 2 : 1, air_z);
        if (nitro_t > 0) {
            float fx = cosf(heading), fy = sinf(heading);
            float sx, sy;
            proj(px_ - fx * pc->len * 0.62f, py_ - fy * pc->len * 0.62f, 7, &sx, &sy);
            disc(sx, sy, 10 + rndf() * 6, C(110, 210, 255));
        }
    }
    // particles (billboards)
    for (int i = 0; i < MAX_PART; i += (qlevel >= 2 ? 2 : 1)) {
        part_t *p = &parts[i];
        if (!p->alive) continue;
        float sx, sy;
        float d = proj(p->x, p->y, 10, &sx, &sy);
        if (d < 18 || sx < -8 || sx > 368 || sy < -8 || sy > 368) continue;
        float f = p->life / p->maxlife;
        disc(sx, sy, clampf(p->size * FOCAL / d * 0.14f, 1, 12),
             C((int)(p->r * f + 30), (int)(p->g * f + 30), (int)(p->b * f + 30)));
    }
    if (rain_amt > 0.05f) {
        int drops = (int)(rain_amt * (qlevel >= 2 ? 40 : 80));
        for (int i = 0; i < drops; i++) {
            int rx = (int)fmodf(i * 137.0f + t * 260, 380) - 10;
            int ry = (int)fmodf(i * 89.0f + t * 520, 380) - 10;
            for (int k = 0; k < 6; k++) add_px(rx + k / 2, ry + k, 26, 34, 48);
        }
    }
    if (flash_t > 0) rect(0, 0, W, H, C(255, 240, 220));
}

// ---------- baked minimap (PSRAM bg_fb, 180x180) ----------
#define MM 180
static void bake_world(void) {
    if (!bg_fb) return;
    for (int y = 0; y < MM; y++) for (int x = 0; x < MM; x++) {
        float wx = x * WORLD / MM, wy = y * WORLD / MM;
        int z = zone_at(wx, wy);
        uint16_t c;
        if (z == Z_WATER || z == Z_RIVER) c = C(28, 92, 156);
        else if (z == Z_BEACH) c = C(232, 204, 150);
        else if (z == Z_BOARD) c = C(176, 140, 96);
        else if (z == Z_AIRPORT) c = C(120, 124, 128);
        else if (z == Z_PARK) c = C(62, 138, 66);
        else {
            int dist = district_at(wx, wy);
            static const int g[4][3] = {{104,108,116},{96,140,80},{88,76,110},{110,104,92}};
            c = C(g[dist][0], g[dist][1], g[dist][2]);
        }
        if (on_road(wx, wy) && z != Z_BEACH) c = C(52, 54, 62);
        bg_fb[y * W + x] = c;
    }
    printf("BAKE minimap %dx%d into PSRAM\n", MM, MM);
}
static void text_s(int cx, int y, const char *s, int scale, int r, int g, int b) {
    draw_text_c(cx + scale, y + scale, s, scale, 12, 14, 22);
    draw_text_c(cx, y, s, scale, r, g, b);
}
static void panel(int x, int y, int w, int h) {
    for (int j = y; j < y + h; j++) span(j, x, x + w - 1, C(18, 22, 36));
    glow_line(x, y, x + w, y, 255, 120, 200, 0.85f);
    glow_line(x, y + h, x + w, y + h, 60, 220, 255, 0.85f);
    glow_line(x, y, x, y + h, 255, 120, 200, 0.6f);
    glow_line(x + w, y, x + w, y + h, 60, 220, 255, 0.6f);
}
static void draw_gear(int cx, int cy) {
    disc(cx, cy, 13, C(20, 26, 42));
    for (int k = 0; k < 8; k++) {
        float a = k * TAU_F / 8;
        glow_line(cx + 6 * cosf(a), cy + 6 * sinf(a), cx + 11 * cosf(a), cy + 11 * sinf(a),
                  220, 235, 255, 0.9f);
    }
    ring_glow(cx, cy, 6, 2.5f, 220, 235, 255, 0.9f);
    disc(cx, cy, 2.5f, C(255, 255, 255));
}
static void draw_minimap(float t) {
    const int cx = 80, cy = 80, r = 38;
    disc(cx, cy, r + 3, C(14, 18, 30));
    if (bg_fb) {
        float mm_span = 1100.0f + clampf(player_speed() / 340.0f, 0, 1) * 800.0f; // zoom out at speed
        float scale = mm_span / (2 * r);
        int mm_step = qlevel >= 1 ? 2 : 1;
        for (int y = -r; y <= r; y += mm_step) {
            int dxm = (int)sqrtf((float)(r * r - y * y));
            for (int x = -dxm; x <= dxm; x += mm_step) {
                float wx = px_ + x * scale, wy = py_ + y * scale;
                int mx = (int)(wx * MM / WORLD), my = (int)(wy * MM / WORLD);
                uint16_t c = (mx < 0 || my < 0 || mx >= MM || my >= MM)
                             ? C(28, 92, 156) : bg_fb[my * W + mx];
                g_fb[(cy + y) * W + cx + x] = c;
                if (mm_step == 2 && cx + x + 1 < W) g_fb[(cy + y) * W + cx + x + 1] = c;
                if (mm_step == 2 && cy + y + 1 < H) g_fb[(cy + y + 1) * W + cx + x] = c;
                if (mm_step == 2 && cx + x + 1 < W && cy + y + 1 < H) g_fb[(cy + y + 1) * W + cx + x + 1] = c;
            }
        }
    }
    ring_glow(cx, cy, r + 1, 2, 220, 235, 255, 0.7f);
    // mission blip (clamped to rim)
    if (mission != M_NONE) {
        float dx = (mission_x - px_) / 1500.0f * 2 * r;
        float dy = (mission_y - py_) / 1500.0f * 2 * r;
        float d = sqrtf(dx * dx + dy * dy);
        if (d > r - 5) { dx *= (r - 5) / d; dy *= (r - 5) / d; }
        if ((int)(t * 3) & 1) disc(cx + dx, cy + dy, 4, C(255, 215, 60));
    }
    for (int i = 0; i < NCOP; i++) {
        if (!cops[i].alive) continue;
        float dx = (cops[i].x - px_) / 1500.0f * 2 * r;
        float dy = (cops[i].y - py_) / 1500.0f * 2 * r;
        if (dx * dx + dy * dy < (r - 4) * (r - 4))
            disc(cx + dx, cy + dy, 3, (int)(t * 6) & 1 ? C(255, 60, 60) : C(80, 140, 255));
    }
    // player arrow + north marker
    float fx = cosf(heading), fy = sinf(heading);
    float xs[3] = { cx + fx * 8, cx - fy * 5 - fx * 4, cx + fy * 5 - fx * 4 };
    float ys[3] = { cy + fy * 8, cy + fx * 5 - fy * 4, cy - fx * 5 - fy * 4 };
    poly_fill(xs, ys, 3, C(255, 255, 255));
    disc(cx, cy - r + 9, 8, C(14, 18, 30)); draw_text_c(cx, cy - r + 3, "N", 1, 255, 240, 200);
}
static void draw_hud(float t) {
    char buf[56];
    draw_minimap(t);
    // cash + wanted stars top center
    snprintf(buf, sizeof(buf), "$%d", cash);
    text_s(180, 12, buf, 3, 120, 255, 150);
    for (int i = 0; i < 5; i++) {
        int sx = 180 + (i - 2) * 26, sy = 52;
        int on = i < wanted;
        int sr = on ? 255 : 84, sg = on ? ((int)(t * 4) & 1 ? 120 : 214) : 92, sb = on ? 70 : 108;
        if (qlevel < 2) for (int k = 0; k < 5; k++) {
            float a = -PI_F / 2 + k * TAU_F / 5;
            glow_line(sx, sy, sx + cosf(a) * 9, sy + sinf(a) * 9, sr, sg, sb, 1.0f);
        }
        disc(sx, sy, 3.2f, C(sr, sg, sb));
    }
    if (wanted > 0 && wanted_cool > 0) { // cop-lost cooldown bar
        rect(140, 98, 80, 5, C(40, 44, 60));
        rect(140, 98, (int)(80 * clampf(wanted_cool / 12.0f, 0, 1)), 5, C(120, 220, 255));
    }
    if (combo_chain > 1 && combo_t > 0) {
        snprintf(buf, sizeof(buf), "COMBO x%d", combo_chain);
        text_s(180, 108, buf, 2, 255, 224, 110);
    }
    if (mission != M_NONE) { // edge arrow toward blip relative heading
        float ma = atan2f(mission_y - py_, mission_x - px_);
        float rel = ang_diff(ma, heading);
        int ax = 180 + (int)(sinf(rel) * 118), ay = 180 - (int)(cosf(rel) * 118);
        disc(ax, ay, 11, C(255, 205, 60));
        draw_text_c(ax, ay - 6, "!", 2, 60, 44, 10);
    }
    // radio station (tap top to cycle)
    snprintf(buf, sizeof(buf), "%s", STATION_NAMES[aud_station & 3]);
    draw_text_c(180, 66, buf, 1, 170, 225, 255);
    // district + clock-ish day icon
    snprintf(buf, sizeof(buf), "%s%s", DISTRICT_NAMES[district_at(px_, py_)],
             rain_amt > 0.4f ? "  RAIN" : night_k > 0.6f ? "  NIGHT" : "");
    draw_text_c(180, 80, buf, 1, 230, 235, 245);
    // speedo arc bottom right
    {
        int cx = 282, cy = 282, r = 36;
        disc(cx, cy, r + 2, C(14, 18, 30));
        float spd = player_speed();
        float frac = clampf(spd / 360.0f, 0, 1);
        arc_glow(cx, cy, r - 4, PI_F * 0.75f, PI_F * 0.75f + PI_F * 1.5f, 70, 80, 100, 0.8f);
        if (frac > 0.01f)
            arc_glow(cx, cy, r - 4, PI_F * 0.75f, PI_F * 0.75f + PI_F * 1.5f * frac,
                     nitro_t > 0 ? 90 : 255, nitro_t > 0 ? 200 : 170, 60, 1.0f);
        snprintf(buf, sizeof(buf), "%d", (int)(spd * 0.42f));
        text_s(cx, cy - 12, buf, 3, 255, 244, 220);
        draw_text_c(cx, cy + 12, "MPH", 1, 200, 215, 235);
    }
    // damage bar bottom left-center
    rect(118, 330, 124, 9, C(30, 34, 48));
    rect(118, 330, (int)(124 * clampf(1.0f - damage / 100.0f, 0, 1)), 9,
         damage > 70 ? C(240, 70, 50) : C(90, 220, 130));
    draw_text_c(180, 316, CARS[cur_car].name, 1, 225, 232, 245);
    // mission line bottom center
    if (mission != M_NONE) {
        float dx = mission_x - px_, dy = mission_y - py_;
        int dist = (int)sqrtf(dx * dx + dy * dy);
        snprintf(buf, sizeof(buf), "%s %dm %ds", M_NAMES[mission], dist / 4, (int)mission_t);
        text_s(180, 292, buf, 1, 255, 224, 130);
    } else if (mission_delay > 0) {
        draw_text_c(180, 292, "FREE ROAM - JOB SOON", 1, 190, 210, 230);
    }
    // gas/brake touch indicators
    if (in_gas) { rect(326, 150, 12, 64, C(70, 230, 120)); draw_text_c(332, 222, "GAS", 1, 160, 255, 190); }
    if (in_brake) { rect(22, 150, 12, 64, C(240, 80, 60)); draw_text_c(28, 222, "BRK", 1, 255, 170, 150); }
    if (in_hand || hand_pulse > 0) text_s(180, 104, "HANDBRAKE", 1, 255, 190, 110);
    if (busted_meter > 0.03f) {
        text_s(180, 126, "BUSTED...", 2, 255, 90, 70);
        rect(130, 148, 100, 8, C(40, 30, 40));
        rect(130, 148, (int)(100 * busted_meter), 8, C(255, 70, 50));
    }
    // floaters
    for (int i = 0; i < 10; i++) {
        if (ftxt[i].life <= 0) continue;
        int sx = SX(ftxt[i].x), sy = SY(ftxt[i].y);
        if (sx < 30 || sx > 330 || sy < 20 || sy > 340) continue;
        draw_text_c(sx, sy, ftxt[i].txt, 1, ftxt[i].r, ftxt[i].g, ftxt[i].b);
    }
    if (banner_t > 0) {
        rect(52, 108, 256, 28, C(16, 20, 34));
        glow_line(52, 108, 308, 108, 255, 210, 80, 0.8f);
        glow_line(52, 136, 308, 136, 255, 210, 80, 0.8f);
        text_s(180, 117, banner, 1, 255, 238, 190);
    }
}
static void draw_settings(void) {
    panel(52, 30, 256, 302);
    text_s(180, 40, "SETTINGS", 3, 255, 240, 230);
    char buf[44];
    snprintf(buf, sizeof(buf), "VOLUME %d%%", aud_vol_pct);
    draw_text_c(180, 76, buf, 2, 240, 238, 230);
    rect(95, 98, 170, 8, C(60, 66, 88));
    rect(95, 98, 170 * aud_vol_pct / 100, 8, C(255, 150, 200));
    draw_text_c(78, 90, "-", 3, 255, 255, 255);
    draw_text_c(282, 90, "+", 3, 255, 255, 255);
    snprintf(buf, sizeof(buf), "AUDIO %s", aud_mode == 0 ? "RADIO+SFX" : aud_mode == 1 ? "SFX" : "MUTE");
    draw_text_c(180, 116, buf, 2, 240, 238, 230);
    snprintf(buf, sizeof(buf), "BUZZER %s", buzzer_on ? "ON" : "OFF");
    draw_text_c(180, 140, buf, 2, 240, 238, 230);
    snprintf(buf, sizeof(buf), "BRIGHT %d%%", bright_pct);
    draw_text_c(180, 164, buf, 2, 240, 238, 230);
    draw_text_c(78, 158, "-", 3, 255, 255, 255);
    draw_text_c(282, 158, "+", 3, 255, 255, 255);
    snprintf(buf, sizeof(buf), "AUTO-GAS %s", auto_gas ? "ON" : "OFF");
    draw_text_c(180, 188, buf, 2, auto_gas ? 140 : 240, 255, auto_gas ? 170 : 230);
    rect(105, 212, 150, 30, C(46, 40, 78));
    rect(105, 212, 150, 2, C(255, 150, 200));
    rect(105, 240, 150, 2, C(60, 220, 255));
    text_s(180, 217, "LAUNCHER", 3, 255, 230, 240);
    text_s(180, 252, "CLOSE", 3, 190, 240, 255);
    draw_text_c(180, 286, "KNOB = VOLUME", 1, 190, 205, 230);
    draw_text_c(180, 302, "HOLD TOUCH AT BOOT = LAUNCHER", 1, 150, 170, 200);
}
static int gar_sel, gar_arm; static float gar_arm_t;
static void draw_garage(float t) {
    panel(36, 26, 288, 310);
    char buf[56];
    text_s(180, 36, "GARAGE", 3, 255, 220, 140);
    snprintf(buf, sizeof(buf), "CASH $%d  CARS %d/6  DISTRICTS %d/4",
             cash, cars_owned(), districts_open());
    draw_text_c(180, 64, buf, 1, 220, 240, 220);
    for (int i = 0; i < 6; i++) {
        int y = 84 + i * 31;
        int sel = i == gar_sel;
        if (sel) rect(48, y - 3, 264, 27, C(52, 44, 88));
        int owned = (car_mask >> i) & 1;
        // mini car swatch
        const int *col = i == 3 ? (const int[]){30,34,48} : PAINTS[(paint_idx + i) % 8];
        rect(56, y + 4, 30, 13, C(col[0], col[1], col[2]));
        rect(64, y + 6, 14, 9, C(28, 40, 58));
        snprintf(buf, sizeof(buf), "%s%s", sel ? "> " : "  ", CARS[i].name);
        draw_text(94, y + 2, buf, 2, owned ? 160 : 250, owned ? 255 : 240, owned ? 180 : 220);
        if (owned) draw_text_c(272, y + 4, i == sel_car ? "DRIVING" : "TAP DRIVE", 1, 150, 255, 180);
        else {
            snprintf(buf, sizeof(buf), "$%d", CARS[i].cost);
            draw_text_c(272, y + 2, buf, 2, 255, cash >= CARS[i].cost ? 224 : 110, 120);
        }
    }
    { // selected car stat bars: speed / accel / grip / armor
        const car_t *sc2 = &CARS[gar_sel];
        const char *labs[4] = {"SPD", "ACC", "GRP", "ARM"};
        float vals[4] = {sc2->top / 360.0f, sc2->accel / 280.0f, sc2->grip / 9.0f, sc2->armor / 2.4f};
        for (int i2 = 0; i2 < 4; i2++) {
            int bx2 = 62 + i2 * 66;
            draw_text_c(bx2 + 24, 264, labs[i2], 1, 200, 220, 240);
            rect(bx2, 276, 48, 6, C(48, 54, 76));
            rect(bx2, 276, (int)(48 * clampf(vals[i2], 0, 1)), 6, C(90, 230, 170));
        }
    }
    snprintf(buf, sizeof(buf), "PAINT: %s (TAP HERE)", PAINT_NAMES[paint_idx % 8]);
    draw_text_c(180, 284, buf, 1, 255, 200, 230);
    if (!east_unlocked()) {
        snprintf(buf, sizeof(buf), "NEON EAST AT $%d EARNED (%d)", EAST_UNLOCK_EARN, total_earned);
        draw_text_c(180, 296, buf, 1, 170, 200, 240);
    } else if (!air_unlocked()) {
        snprintf(buf, sizeof(buf), "AIRPORT AT $%d EARNED (%d)", AIR_UNLOCK_EARN, total_earned);
        draw_text_c(180, 296, buf, 1, 170, 200, 240);
    } else draw_text_c(180, 296, "ALL DISTRICTS OPEN", 1, 150, 255, 190);
    if (gar_arm && t < gar_arm_t) text_s(180, 312, "TAP AGAIN TO BUY", 2, 255, 210, 110);
    else draw_text_c(180, 316, "KNOB SCROLL  TAP BUY/DRIVE  GEAR BACK", 1, 190, 205, 230);
}
static void render_ui(float t) {
    char buf[64];
    if (state == ST_GARAGE) {
        draw_garage(t);
    } else if (state == ST_HOWTO) {
        panel(38, 34, 284, 296);
        text_s(180, 46, "HOW TO DRIVE", 3, 255, 232, 190);
        draw_text_c(180, 84, "KNOB = STEER", 2, 255, 244, 220);
        draw_text_c(180, 106, "SPIN FASTER = SHARPER", 1, 200, 220, 245);
        draw_text_c(180, 126, "HOLD RIGHT = GAS", 2, 150, 255, 180);
        draw_text_c(180, 148, "HOLD LEFT = BRAKE/REV", 2, 255, 180, 160);
        draw_text_c(180, 170, "CENTER = HANDBRAKE", 2, 255, 220, 150);
        draw_text_c(180, 192, "STEER WHILE HELD = DRIFT", 1, 200, 220, 245);
        draw_text_c(180, 212, "TAP TOP = RADIO", 2, 170, 225, 255);
        draw_text_c(180, 234, "STOP + CENTER TAP = SWAP CAR", 1, 220, 235, 220);
        draw_text_c(180, 252, "FOLLOW GOLD BLIP FOR JOBS", 1, 255, 224, 150);
        draw_text_c(180, 268, "STARS = COPS. BRIBE/GARAGE CLEARS", 1, 255, 190, 170);
        if ((int)(t * 1.6f) & 1) text_s(180, 292, "TAP TO DRIVE", 2, 255, 230, 140);
    } else if (state == ST_TITLE) {
        // sunset title block over attract drive
        rect(28, 30, 304, 116, C(16, 18, 38));
        glow_line(28, 30, 332, 30, 255, 110, 190, 0.95f);
        glow_line(28, 146, 332, 146, 60, 220, 255, 0.95f);
        text_s(180, 44, "GRAND THEFT", 3, 255, 240, 250);
        text_s(180, 68, "DIAL", 5, 255, 190, 220);
        draw_text_c(180, 118, "DIALAMI CITY", 2, 255, 190, 220);
        draw_text_c(180, 134, "OPEN WORLD DIAL DRIVING", 1, 170, 225, 255);
        snprintf(buf, sizeof(buf), "CASH $%d  CARS %d/6  DISTRICTS %d/4  JOBS %d",
                 cash, cars_owned(), districts_open(), missions_done);
        rect(36, 150, 288, 22, C(16, 20, 36));
        draw_text_c(180, 157, buf, 1, 190, 255, 205);
        rect(62, 238, 236, 32, C(16, 20, 36));
        text_s(180, 243, ((int)(t * 1.6f) & 1) ? "TAP TO DRIVE!" : "TWIST TO DRIVE!", 3, 255, 240, 170);
        rect(44, 284, 92, 28, C(24, 30, 52));
        rect(44, 284, 92, 2, C(255, 150, 200));
        text_s(90, 289, "HOWTO", 2, 255, 232, 200);
        rect(224, 284, 92, 28, C(24, 30, 52));
        rect(224, 284, 92, 2, C(60, 220, 255));
        text_s(270, 289, "GARAGE", 2, 255, 224, 150);
        snprintf(buf, sizeof(buf), "DRIVING: %s  %s", CARS[sel_car].name, PAINT_NAMES[paint_idx % 8]);
        draw_text_c(180, 322, buf, 1, 220, 232, 248);
    } else if (state == ST_PLAY) {
        draw_hud(t);
    } else if (state == ST_OVER) {
        draw_hud(t);
        panel(48, 104, 264, 156);
        text_s(180, 120, over_why, 5, 255, 110, 90);
        snprintf(buf, sizeof(buf), "CASH $%d", cash);
        text_s(180, 172, buf, 3, 255, 244, 214);
        snprintf(buf, sizeof(buf), "JOBS DONE %d  EARNED $%d", missions_done, total_earned);
        draw_text_c(180, 204, buf, 1, 220, 232, 248);
        if (state_t > 1.2f && ((int)(t * 1.6f) & 1))
            text_s(180, 226, "TAP TO DRIVE AGAIN", 2, 255, 240, 200);
    }
    if (!settings_open) draw_gear(306, 58);
    if (settings_open) draw_settings();
    if (t < osd_until) { rect(70, 92, 220, 24, C(16, 20, 36)); text_s(180, 97, osd_text, 2, 255, 240, 200); }
}
static void render_scene(float t) { render_world(t); }

// ---------- encoder: shared knob_controls (direction-switch) ----------
#define KC_ENC_SIGN (-1)
static float knob_gain(float det_per_sec) {
    if (det_per_sec <= 15.0f) return 1.0f;
    float g = 1.0f + (det_per_sec - 15.0f) / 55.0f;
    return g > 1.9f ? 1.9f : g;
}

// ---------- input / state transitions ----------
#ifndef GTA7_HOST
static int goto_launcher(void);
static void set_brightness(int pct);
#else
static void save_meta(void) {}
static void save_settings(void) {}
static int goto_launcher(void) { return 0; }
static void haptic(uint8_t e, int g) { (void)e; (void)g; }
static void set_brightness(int p) { (void)p; }
#endif
static void to_title(void) {
    state = ST_TITLE; state_t = 0; attract = 1; aud_intensity = 0; aud_siren = 0;
    wanted = 0; damage = 0;
    reset_world(1);
    printf("TITLE cash=%d cars=%d/6 districts=%d/4 jobs=%d earned=%d\n",
           cash, cars_owned(), districts_open(), missions_done, total_earned);
}
static void start_game(void) {
    attract = 0;
    reset_world(1);
    state = ST_PLAY; state_t = 0;
    show_banner("DIALAMI CITY - FOLLOW THE BLIP");
    printf("START car=%s cash=%d\n", CARS[cur_car].name, cash);
    ev_horn++;
}
static void handle_input(int detents, float knob_steps, int touching, int tx, int ty, int touch_edge, float dt, float t) {
    (void)dt;
    in_gas = in_brake = in_hand = 0;
    if (touch_edge) {
        int dx = tx - 306, dy = ty - 58;
        if (dx * dx + dy * dy < 28 * 28) {
            if (state == ST_GARAGE && !settings_open) {
                to_title(); ev_check++; buzz(1175, 40); return;
            }
            settings_open = !settings_open;
            ev_check++; buzz(1319, 40);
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
            ev_check++; buzz(1568, 35);
        }
        if (touch_edge) {
            if (ty > 66 && ty < 112) {
                if (tx < 110) aud_vol_pct = aud_vol_pct > 10 ? aud_vol_pct - 10 : 0;
                else if (tx > 250) aud_vol_pct = aud_vol_pct < 90 ? aud_vol_pct + 10 : 100;
                ev_check++; buzz(1568, 35);
            } else if (ty >= 112 && ty < 136) {
                aud_mode = (aud_mode + 1) % 3;
                snprintf(osd_text, sizeof(osd_text), "AUDIO %s",
                         aud_mode == 0 ? "RADIO+SFX" : aud_mode == 1 ? "SFX" : "MUTE");
                osd_until = t + 1.6f; ev_check++; buzz(1175, 45);
            } else if (ty >= 136 && ty < 160) {
                buzzer_on = !buzzer_on; ev_check++; buzz(1319, 60);
            } else if (ty >= 160 && ty < 184) {
                if (tx < 110) bright_pct = bright_pct > 30 ? bright_pct - 10 : 20;
                else if (tx > 250) bright_pct = bright_pct < 90 ? bright_pct + 10 : 100;
                set_brightness(bright_pct); ev_check++; buzz(1568, 35);
            } else if (ty >= 184 && ty < 208) {
                auto_gas = !auto_gas; save_settings();
                snprintf(osd_text, sizeof(osd_text), "AUTO-GAS %s", auto_gas ? "ON" : "OFF");
                osd_until = t + 1.6f; ev_check++; buzz(1319, 50);
                printf("SETTINGS auto_gas=%d\n", auto_gas);
            } else if (ty >= 208 && ty < 248) {
                save_settings(); ev_check++; buzz(1568, 60);
                printf("SETTINGS LAUNCHER pressed\n");
                if (!goto_launcher()) {
                    snprintf(osd_text, sizeof(osd_text), "NO LAUNCHER FOUND");
                    osd_until = t + 1.6f;
                }
            } else if (ty >= 248) {
                settings_open = 0; save_settings(); ev_check++; buzz(1319, 40);
            }
        }
        return;
    }
    switch (state) {
        case ST_TITLE:
            if (detents) { start_game(); break; }
            if (touch_edge) {
                if (tx > 36 && tx < 144 && ty > 276 && ty < 320) {
                    state = ST_HOWTO; state_t = 0; ev_check++; buzz(1568, 45);
                } else if (tx > 216 && tx < 324 && ty > 276 && ty < 320) {
                    state = ST_GARAGE; state_t = 0; gar_sel = sel_car; gar_arm = 0;
                    ev_check++; buzz(1568, 45);
                    printf("GARAGE open cash=%d cars=%d/6\n", cash, cars_owned());
                } else start_game();
            }
            break;
        case ST_HOWTO:
            if (touch_edge || detents) start_game();
            break;
        case ST_GARAGE:
            if (detents) {
                gar_sel += detents > 0 ? 1 : -1;
                if (gar_sel < 0) gar_sel = 0;
                if (gar_sel > 5) gar_sel = 5;
                gar_arm = 0; ev_check++; buzz(1319, 30);
            }
            if (touch_edge) {
                if (ty < 78) { to_title(); ev_check++; buzz(1175, 40); }
                else if (ty > 264 && ty < 290) {
                    paint_idx = (paint_idx + 1) % 8;
                    cur_paint = paint_idx;
                    save_meta(); ev_check++; buzz(1568, 45);
                    printf("PAINT %s\n", PAINT_NAMES[paint_idx]);
                } else {
                    int idx = gar_sel;
                    if ((car_mask >> idx) & 1) {
                        sel_car = idx; cur_car = idx; save_meta();
                        show_banner(CARS[idx].name);
                        ev_horn++; gar_arm = 0;
                        printf("GARAGE drive %s\n", CARS[idx].name);
                    } else if (cash < CARS[idx].cost) {
                        show_banner("NOT ENOUGH CASH");
                        buzz_seq((const int[]){196, 147}, (const int[]){80, 140}, 2);
                        printf("GARAGE denied %s cost=%d cash=%d\n", CARS[idx].name, CARS[idx].cost, cash);
                        gar_arm = 0;
                    } else if (!gar_arm || t > gar_arm_t) {
                        gar_arm = 1; gar_arm_t = t + 3.0f;
                        ev_check++; buzz(1175, 45);
                    } else {
                        cash -= CARS[idx].cost;
                        car_mask |= (1 << idx);
                        sel_car = idx; cur_car = idx;
                        save_meta();
                        show_banner("NEW CAR!");
                        ev_cash++;
                        buzz_seq((const int[]){659, 880, 1175, 1568}, (const int[]){70, 70, 90, 180}, 4);
                        printf("GARAGE bought %s cost=%d cash=%d cars=%d/6\n",
                               CARS[idx].name, CARS[idx].cost, cash, cars_owned());
                        gar_arm = 0;
                    }
                }
            }
            break;
        case ST_PLAY: {
            in_steer += knob_steps;
            if (touching) {
                if (ty < 92 && tx > 120 && tx < 240) {
                    if (touch_edge) { // tap top = radio station
                        aud_station = (aud_station + 1) & 3;
                        snprintf(osd_text, sizeof(osd_text), "RADIO: %s", STATION_NAMES[aud_station]);
                        osd_until = t + 1.8f;
                        ev_check++; buzz(1568, 40);
                        save_settings();
                        printf("RADIO %s\n", STATION_NAMES[aud_station]);
                    }
                } else if (tx > 238) in_gas = 1;
                else if (tx < 122) in_brake = 1;
                else in_hand = 1;
            }
            if (auto_gas && !in_brake) in_gas = 1;
            if (touch_edge && tx >= 122 && tx <= 238 && ty >= 92) {
                // stop + tap a parked car = swap; otherwise handbrake pulse
                int swapped = 0;
                if (player_speed() < 30) {
                    for (int i = 0; i < NPARK; i++) {
                        if (!parked[i].alive) continue;
                        float wx = parked[i].x - px_, wy = parked[i].y - py_;
                        if (wx * wx + wy * wy < 130 * 130) {
                            // leave current car parked there, take theirs
                            int old_car = cur_car, old_paint = cur_paint;
                            cur_car = parked[i].car; cur_paint = parked[i].col % 8;
                            parked[i].car = old_car; parked[i].col = old_paint;
                            heading = parked[i].ang;
                            damage = damage > 30 ? 30 : damage;
                            char buf[40];
                            snprintf(buf, sizeof(buf), "SWAPPED: %s", CARS[cur_car].name);
                            show_banner(buf);
                            ev_horn++; haptic(24, 0);
                            printf("SWAP car=%s at %.0f,%.0f\n", CARS[cur_car].name, px_, py_);
                            swapped = 1;
                            break;
                        }
                    }
                }
                if (!swapped) hand_pulse = 0.65f;
            }
            break;
        }
        case ST_OVER:
            if (state_t > 1.2f && (touch_edge || detents)) start_game();
            break;
    }
}
static void state_update(float dt) { state_t += dt; }

#ifndef GTA7_HOST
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
    printf("ENCODER knob_controls direction-switch A=GPIO7 B=GPIO6 debounce=1.5ms sign=%d (CW knob=CW steer) gain<=1.8x\n",
           KC_ENC_SIGN);
}
// NVS
static void load_nvs(void) {
    nvs_handle_t h;
    int32_t v;
    if (nvs_open("gta7", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "cash", &v) == ESP_OK) cash = v;
        if (nvs_get_i32(h, "earned", &v) == ESP_OK) total_earned = v;
        if (nvs_get_i32(h, "cars", &v) == ESP_OK) car_mask = v;
        if (nvs_get_i32(h, "car", &v) == ESP_OK) sel_car = v;
        if (nvs_get_i32(h, "paint", &v) == ESP_OK) paint_idx = v;
        if (nvs_get_i32(h, "jobs", &v) == ESP_OK) missions_done = v;
        if (nvs_get_i32(h, "hi", &v) == ESP_OK) hi_earned = v;
        if (nvs_get_i32(h, "autogas", &v) == ESP_OK) auto_gas = v;
        if (nvs_get_i32(h, "radio", &v) == ESP_OK) aud_station = v & 3;
        if (nvs_get_i32(h, "vol", &v) == ESP_OK) aud_vol_pct = v;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) aud_mode = v;
        if (nvs_get_i32(h, "buzz", &v) == ESP_OK) buzzer_on = v;
        if (nvs_get_i32(h, "bright", &v) == ESP_OK) bright_pct = v;
        nvs_close(h);
    }
    if (cash < 0) cash = 0;
    if (total_earned < 0) total_earned = 0;
    car_mask |= 1;
    if (sel_car < 0 || sel_car > 5 || !((car_mask >> sel_car) & 1)) sel_car = 0;
    paint_idx &= 7;
    cur_car = sel_car; cur_paint = paint_idx;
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
    printf("NVS cash=%d earned=%d cars=%d/6 car=%s paint=%s jobs=%d autogas=%d radio=%s vol=%d mode=%d buzz=%d bright=%d\n",
           cash, total_earned, cars_owned(), CARS[sel_car].name, PAINT_NAMES[paint_idx],
           missions_done, auto_gas, STATION_NAMES[aud_station & 3],
           aud_vol_pct, aud_mode, buzzer_on, bright_pct);
}
static void save_meta(void) {
    nvs_handle_t h;
    if (nvs_open("gta7", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "cash", cash);
        nvs_set_i32(h, "earned", total_earned);
        nvs_set_i32(h, "cars", car_mask);
        nvs_set_i32(h, "car", sel_car);
        nvs_set_i32(h, "paint", paint_idx);
        nvs_set_i32(h, "jobs", missions_done);
        nvs_set_i32(h, "hi", hi_earned);
        nvs_commit(h); nvs_close(h);
    }
}
static void save_settings(void) {
    nvs_handle_t h;
    if (nvs_open("gta7", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", aud_vol_pct);
        nvs_set_i32(h, "mode", aud_mode);
        nvs_set_i32(h, "buzz", buzzer_on);
        nvs_set_i32(h, "bright", bright_pct);
        nvs_set_i32(h, "autogas", auto_gas);
        nvs_set_i32(h, "radio", aud_station);
        nvs_commit(h); nvs_close(h);
    }
    if (nvs_open("knob", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "vol", aud_vol_pct);
        nvs_set_i32(h, "mode", aud_mode);
        nvs_set_i32(h, "buzz", buzzer_on);
        nvs_set_i32(h, "bright", bright_pct);
        nvs_set_i32(h, "last", 7); // GTA 7 is ota_7: launcher reopens on this card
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
    printf("\n=== GRAND THEFT DIAL Dialami City - open world dial driving ===\n");
    printf("Controls: knob=steer, hold right=gas, hold left=brake/reverse, center=handbrake/drift, tap top=radio, gear=settings\n");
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
    // splash first paint (<0.5s), title attract follows
    g_fb = fb[0];
    rect(0, 0, W, H, C(16, 18, 38));
    disc(180, 138, 72, C(255, 150, 80));
    disc(180, 138, 56, C(255, 110, 170));
    rect(60, 150, 240, 8, C(60, 220, 255));
    draw_text_c(180, 222, "GRAND THEFT DIAL", 3, 255, 240, 250);
    draw_text_c(180, 272, "DIALAMI CITY", 2, 255, 190, 220);
    draw_text_c(180, 302, "LOADING CITY...", 2, 170, 225, 255);
    xSemaphoreTake(trans_done, portMAX_DELAY);
    push_start_us = esp_timer_get_time();
    lcd_push_async(fb[0]);
    bake_world();
    buzzer_init();
    i2c_init();
    launcher_escape_check(); // touch-held-at-boot -> factory launcher
    encoder_init();
    xTaskCreatePinnedToCore(haptic_task, "haptic", 4096, NULL, 3, &hap_task_handle, 1);
    xTaskCreatePinnedToCore(audio_task, "audio", 8192, NULL, 5, NULL, 1);
    to_title();
    printf("TITLE attract cash=%d cars=%d/6 districts=%d/4\n", cash, cars_owned(), districts_open());
    // Title reached = healthy: cancel OTA rollback for this slot.
    // (ESP_ERR_INVALID_STATE on later boots = nothing pending, harmless.)
    printf("OTA mark-valid at title: %s\n",
           esp_err_to_name(esp_ota_mark_app_valid_cancel_rollback()));
    save_settings(); // records knob last=7 for launcher card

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
    float render_ema = 11.0f;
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
        if (render_ema > 10.5f && qlevel < 3 && q_cooldown == 0) {
            qlevel++; q_cooldown = 60; q_up_frames = 0;
            printf("QUALITY down q=%d render_ema=%.2f\n", qlevel, render_ema);
        } else if (render_ema < 6.0f && qlevel > 0) {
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
            printf("STATS fps=%d frame_ms avg=%.2f max=%.2f render_ms avg=%.2f max=%.2f pushwait_ms=%.2f pushdma_ms=%.2f q=%d state=%s(%d) cash=%d wanted=%d damage=%.0f spd=%.0f pos=%.0f,%.0f district=%s mission=%d parts=%d det_s=%.0f enc_total=%ld enc_rate=%lu gain=%.2f touch_int=%lu audio=%d aud_under=%d aud_peak=%.2f aud_wr_fail=%d heap_int=%u heap_psram=%u\n",
                   frames, frame_ms_sum / frames, frame_ms_max,
                   render_ms_sum / frames, render_ms_max,
                   pushwait_ms_sum / frames, pushdma_ms_sum / frames, qlevel,
                   state==0?"TITLE":state==1?"HOWTO":state==2?"PLAY":state==3?"OVER":"GARAGE", state,
                   cash, wanted, damage, player_speed(), px_, py_,
                   DISTRICT_NAMES[district_at(px_, py_)], mission, count_parts(),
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
#include <time.h>
static void write_ppm(const char *path) {
    FILE *f = fopen(path, "wb");
    if (!f) { printf("cannot write %s\n", path); return; }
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
    // world model: roads drivable, buildings solid, river blocked off-bridge
    CHECK(!solid_at(400, 1000) && !solid_at(1000, 400), "grid roads open");
    CHECK(building_at(125, 125) || solid_at(125, 125), "building quadrant solid or plaza");
    CHECK(solid_at(2170, 600), "river solid off bridge");
    CHECK(!solid_at(2170, 800) || !east_unlocked(), "bridge open or gated");
    total_earned = 5000;
    CHECK(east_unlocked() && air_unlocked() && districts_open() == 4, "district unlocks");
    CHECK(!solid_at(2170, 800), "bridge open after unlock");
    total_earned = 0;
    CHECK(solid_at(2080, 800), "east gate locked before unlock");
    CHECK(on_road(1000, 1600) && on_road(800, 1800), "diagonal avenue is road");
    CHECK(zone_at(2950, 800) == Z_BEACH && zone_at(3120, 800) == Z_WATER, "beach/water zones");
    CHECK(zone_at(800, 2950) == Z_AIRPORT, "airport zone");
    // driving: gas accelerates, knob steers, handbrake drifts
    attract = 0; state = ST_PLAY; reset_world(1);
    in_gas = 1; in_brake = 0; in_hand = 0;
    for (int i = 0; i < 180; i++) { in_steer = 0; update_player(1.0f / 60, 0); }
    CHECK(player_speed() > 120, "gas accelerates");
    float h0 = heading;
    for (int i = 0; i < 30; i++) { in_steer = 0.8f; update_player(1.0f / 60, 0); }
    CHECK(fabsf(ang_diff(heading, h0)) > 0.25f, "knob steers at speed");
    // wall collision stops the car
    reset_world(1); px_ = 400; py_ = 950; heading = 0; pvx = 260; pvy = 0;
    damage = 0;
    for (int i = 0; i < 240; i++) { in_gas = 1; in_steer = 0; update_player(1.0f / 60, 0); }
    printf("collision end px=%.0f damage=%.0f\n", px_, damage);
    CHECK(px_ < 1160 && damage > 0, "building collision blocks");
    // wanted / cops / busted
    reset_world(1); state = ST_PLAY; attract = 0;
    add_wanted(3, "test");
    CHECK(wanted == 3, "wanted stars add");
    for (int i = 0; i < 60; i++) game_update(1.0f / 60);
    int cops_alive = 0; for (int i = 0; i < NCOP; i++) cops_alive += cops[i].alive;
    CHECK(cops_alive == 3, "cops spawn per star");
    // mission flow: taxi pickup -> dropoff pays
    reset_world(1); state = ST_PLAY; attract = 0; cash = 250; total_earned = 0;
    mission_seq = 0; start_mission();
    CHECK(mission == M_TAXI, "first mission taxi");
    px_ = mission_x; py_ = mission_y; pvx = pvy = 0;
    update_mission_pickups(1.0f / 60);
    CHECK(mission_stage == 1, "taxi pickup stage");
    px_ = mission_x; py_ = mission_y; pvx = pvy = 0;
    update_mission_pickups(1.0f / 60);
    CHECK(mission == M_NONE && cash > 600 && missions_done >= 1, "taxi pays base+time bonus");
    // garage buy flow via input
    cash = 2000; car_mask = 1; sel_car = 0;
    state = ST_GARAGE; gar_sel = 2; gar_arm = 0;
    handle_input(0, 0, 1, 180, 180, 1, 1.0f / 60, 10);
    CHECK(gar_arm == 1, "garage buy arms first tap");
    handle_input(0, 0, 1, 180, 180, 1, 1.0f / 60, 10.5f);
    CHECK(((car_mask >> 2) & 1) && cash == 500 && sel_car == 2, "garage buys sports");
    // radio cycle + gas/brake zones via input
    state = ST_PLAY; attract = 0; reset_world(1);
    int st0 = aud_station;
    handle_input(0, 0, 1, 180, 40, 1, 1.0f / 60, 20);
    CHECK(aud_station == ((st0 + 1) & 3), "tap top cycles radio");
    handle_input(0, 0, 1, 320, 200, 0, 1.0f / 60, 20);
    CHECK(in_gas == 1 && in_brake == 0, "hold right = gas");
    handle_input(0, 0, 1, 40, 200, 0, 1.0f / 60, 20);
    CHECK(in_brake == 1 && in_gas == 0, "hold left = brake");
    handle_input(0, 0, 1, 180, 200, 0, 1.0f / 60, 20);
    CHECK(in_hand == 1, "center hold = handbrake");
    // encoder sign/gain
    CHECK(KC_ENC_SIGN * 1 == -1, "encoder sign CW=CW");
    float prev = 0; int gain_ok = 1;
    for (float r = 0; r <= 200; r += 5) {
        float gg = knob_gain(r);
        if (gg < prev || gg < 1.0f || gg > 1.9f) gain_ok = 0;
        prev = gg;
    }
    CHECK(gain_ok, "knob gain curve");
    // scripted: title -> knob start -> drive -> mission appears
    cash = 850; total_earned = 900; car_mask = 0x3; sel_car = 1; paint_idx = 0;
    to_title();
    CHECK(state == ST_TITLE, "script title");
    handle_input(1, 1, 0, 180, 180, 0, 1.0f / 60, 0);
    CHECK(state == ST_PLAY, "script knob starts");
    for (int i = 0; i < 60 * 8; i++) {
        handle_input(0, (i % 90 < 12) ? 0.5f : 0, 1, 320, 200, 0, 1.0f / 60, i / 60.0f);
        game_update(1.0f / 60);
    }
    CHECK(mission != M_NONE, "script mission assigned");
    printf("SCRIPTED cash=%d wanted=%d spd=%.0f pos=%.0f,%.0f mission=%d\n",
           cash, wanted, player_speed(), px_, py_, mission);
    reset_world(1); state = ST_PLAY; attract = 0; cash = 0; mission_streak = 2;
    mission = M_TAXI; mission_t = 40; mission_complete(350);
    CHECK(cash == 350 + 80 + 150 && mission_streak == 3, "mission streak+time bonus");
    combo_chain = 3; combo_t = 5; game_update(6.0f);
    CHECK(combo_chain == 0, "combo expires");
    wanted = 3; heading = 0; px_ = 400; py_ = 400; pvx = 200; pvy = 0; roadblock_cd = 0;
    game_update(1.0f / 60);
    CHECK(roadblock_x == 800 && roadblock_y == 400, "roadblock ahead intersection");
    traf[0].x = px_ + 50; traf[0].y = py_; traf[0].ang = 0; traf[0].vx = 100; traf[0].vy = 0; traf[0].alive = 1;
    update_traffic(1.0f / 60);
    CHECK(traf[0].braking == 1, "traffic brake lights");
    printf("LOGIC TESTS %s (%d fails)\n", fails ? "FAIL" : "PASS", fails);
}
static void pose_city(void) {
    cash = 1850; total_earned = 2400; car_mask = 0x7; sel_car = 2; paint_idx = 4;
    missions_done = 6;
    attract = 0; reset_world(1); state = ST_PLAY;
    px_ = 700; py_ = 418; heading = 0; pvx = 205; pvy = 0;
    cam_x = px_ + 66; cam_y = py_;
    mission = M_TAXI; mission_stage = 1; mission_x = 1250; mission_y = 400; mission_t = 48;
    day_t = 0.25f; rain_amt = rain_target = 0;
    // place traffic/peds deterministically in frame
    traf[0].x = 860; traf[0].y = 418; traf[0].ang = 0; traf[0].col = 3; traf[0].alive = 1;
    traf[1].x = 560; traf[1].y = 382; traf[1].ang = PI_F; traf[1].col = 5; traf[1].alive = 1;
    traf[2].x = 818; traf[2].y = 560; traf[2].ang = -PI_F / 2; traf[2].col = 2; traf[2].alive = 1;
    peds[0].x = 760; peds[0].y = 356; peds[0].alive = 1; peds[0].fall_t = 0;
    peds[1].x = 640; peds[1].y = 452; peds[1].alive = 1; peds[1].fall_t = 0;
    wanted = 0; damage = 18; banner_t = 0; busted_meter = 0;
    air_z = air_vz = 0; osd_until = 0;
    for (int i = 0; i < 30; i++) game_update(1.0f / 60);
    px_ = 700; py_ = 418; heading = 0; pvx = 205; pvy = 0;
    cam_x = px_ + 66; cam_y = py_; wanted = 0; damage = 18; cam_yaw = heading;
    banner_t = 0; busted_meter = 0; air_z = air_vz = 0; osd_until = 0;
    cash = 1850; memset(ftxt, 0, sizeof(ftxt));
}
int main(int argc, char **argv) {
    g_fb = malloc(W * H * 2);
    bg_fb = malloc(W * H * 2);
    bake_world();
    audio_engine_init();
    if (argc > 1 && strcmp(argv[1], "video") == 0) {
        // scripted host-render gameplay: title attract -> drive -> chase
        cash = 1850; total_earned = 2400; car_mask = 0x7; sel_car = 2; paint_idx = 0;
        missions_done = 6;
        to_title();
        float t = 0, dt = 1.0f / 30;
        char path[128];
        for (int f = 0; f < 360; f++) {
            t += dt;
            if (f == 60) { start_game(); force_autopilot = 1; }
            if (f >= 60) {
                // autopilot-ish scripted driving: gas + steer to waypoint
                static float wp_x = 1200, wp_y = 400;
                float dx = wp_x - px_, dy = wp_y - py_;
                if (dx * dx + dy * dy < 120 * 120) {
                    float ang; road_point_near(px_, py_, 600, 1000, &wp_x, &wp_y, &ang);
                }
                float diff = ang_diff(atan2f(dy, dx), heading);
                handle_input(0, clampf(diff * 1.6f, -1.2f, 1.2f), 1,
                             fabsf(diff) > 1.2f ? 40 : 320, 200, 0, dt, t);
                if (f == 200) { add_wanted(3, "video chase"); show_banner("COPS INCOMING!"); }
                if (f == 300) { nitro_t = 3; }
            }
            state_update(dt); game_update(dt);
            render_scene(t); render_ui(t);
            snprintf(path, sizeof(path), "frames/f%04d.ppm", f);
            write_ppm(path);
        }
        printf("VIDEO frames done cash=%d wanted=%d\n", cash, wanted);
        return 0;
    }
    logic_tests();
    if (fails) return 1;
    float dt = 1.0f / 60, t = 0;
    // title attract
    cash = 1850; total_earned = 2400; car_mask = 0x7; sel_car = 2; paint_idx = 4;
    missions_done = 6;
    to_title();
    day_t = 0.38f;
    for (int i = 0; i < 240; i++) { t += dt; state_update(dt); game_update(dt); }
    t = 3.4f; osd_until = 0; banner_t = 0; cash = 1850; wanted = 0; damage = 0; cam_yaw = heading;
    render_scene(t); render_ui(t);
    write_ppm("gta7-title.ppm");
    // city driving + mission
    pose_city();
    t = 8.0f; render_scene(t); render_ui(t);
    write_ppm("gta7-city.ppm");
    // chase: neon east night, cops, rain
    pose_city();
    px_ = 2450; py_ = 818; heading = 0; pvx = 260; pvy = 0;
    cam_x = px_ + 80; cam_y = py_;
    wanted = 4; damage = 58; day_t = 0.78f; rain_amt = rain_target = 0.9f;
    mission = M_GETAWAY; mission_x = GARAGE_X; mission_y = GARAGE_Y; mission_t = 42;
    for (int i = 0; i < 150; i++) { t += dt; game_update(dt); }
    px_ = 2450; py_ = 818; heading = 0.15f; pvx = 260; pvy = 30;
    cam_x = px_ + 80; cam_y = py_; wanted = 4; damage = 58;
    banner_t = 0; busted_meter = 0; air_z = air_vz = 0; osd_until = 0; cash = 1850; cam_yaw = heading;
    cops[0].x = 2330; cops[0].y = 790; cops[0].ang = 0.2f; cops[0].alive = 1;
    cops[1].x = 2290; cops[1].y = 860; cops[1].ang = -0.2f; cops[1].alive = 1;
    cops[2].x = 2560; cops[2].y = 760; cops[2].ang = 2.8f; cops[2].alive = 1;
    render_scene(t); render_ui(t);
    write_ppm("gta7-chase.ppm");
    // mission checkpoint race at beach/boardwalk dusk
    pose_city();
    px_ = 2940; py_ = 1200; heading = -PI_F / 2; pvx = 0; pvy = -190;
    cam_x = px_; cam_y = py_ - 60;
    mission = M_RACE; race_left = 3; mission_x = 2940; mission_y = 1040; mission_t = 61;
    day_t = 0.55f; rain_amt = rain_target = 0;
    for (int i = 0; i < 60; i++) { t += dt; game_update(dt); }
    px_ = 2940; py_ = 1200; heading = -PI_F / 2; pvx = 0; pvy = -190; cam_x = px_; cam_y = py_ - 60;
    banner_t = 0; busted_meter = 0; air_z = air_vz = 0; osd_until = 0; cash = 1850; wanted = 0; damage = 10; cam_yaw = heading;
    mission = M_RACE; race_left = 3; mission_x = 2940; mission_y = 1040; mission_t = 61;
    render_scene(t); render_ui(t);
    write_ppm("gta7-mission.ppm");
    // garage
    state = ST_GARAGE; gar_sel = 2;
    render_scene(t); render_ui(t);
    write_ppm("gta7-garage.ppm");
    // render bench: chase scene worst-ish
    pose_city(); wanted = 5; rain_amt = 1; day_t = 0.78f;
    for (int i = 0; i < 120; i++) game_update(dt);
    double bench_ms = 0;
    for (int i = 0; i < 600; i++) {
        t += dt; game_update(dt);
        clock_t c0 = clock();
        render_scene(t); render_ui(t);
        bench_ms += (double)(clock() - c0) * 1000.0 / CLOCKS_PER_SEC;
    }
    printf("host render bench avg=%.3f ms/frame (x86, not device) parts=%d\n",
           bench_ms / 600, count_parts());
    // audio sanity per station
    static float abuf[24000];
    for (int st = 0; st < 4; st++) {
        aud_station = st; aud_mode = 0; aud_intensity = 1; aud_speed01 = 0.6f;
        ev_cash++; ev_crash++;
        audio_render(abuf, 24000);
        float peak = 0, rms = 0;
        for (int i = 0; i < 24000; i++) {
            float a = fabsf(abuf[i]); if (a > peak) peak = a; rms += abuf[i] * abuf[i];
        }
        printf("audio %s 1s peak=%.3f rms=%.3f\n", STATION_NAMES[st], peak, sqrtf(rms / 24000));
    }
    return fails ? 1 : 0;
}
#endif
